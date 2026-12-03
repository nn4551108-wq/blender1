/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <thread>

#include "BLI_math_vector_c.hh"

#include "DNA_action_types.h"
#include "DNA_object_types.h"

#include "BLT_translation.hh"

#include "BKE_anim_visualization.h"
#include "BKE_report.hh"

#include "GPU_batch.hh"

#include "BLO_read_write.hh"

namespace blender::bke {

namespace motionpath {

void async_eval_allocate(bMotionPath &motion_path,
                         wmWindowManager &wm,
                         wmWindow &window,
                         Scene &job_owner,
                         const bke::animviz::EvaluationTarget &target)
{
  if (motion_path.runtime->worker_buffer) {
    /* Data already created for async eval. */
    return;
  }

  WorkerBuffer *buffer = MEM_new<WorkerBuffer>(
      __func__, motion_path.start_frame, motion_path.flag, motion_path.length);
  for (const int i : IndexRange(motion_path.length)) {
    copy_v3_v3(buffer->points[i], motion_path.points[i].co);
    buffer->flags[i] = motion_path.points[i].flag;
    buffer->ready_to_copy[i].store(false, std::memory_order_release);
  }

  motion_path.runtime->worker_buffer = buffer;
  motion_path.runtime->wm = &wm;
  motion_path.runtime->window = &window;
  motion_path.runtime->job_owner = &job_owner;
  motion_path.runtime->target = target;
}

void async_eval_free(bMotionPath &motion_path)
{
  if (!motion_path.runtime->worker_buffer) {
    return;
  }
  MEM_delete(motion_path.runtime->worker_buffer);
  motion_path.runtime->worker_buffer = nullptr;
  motion_path.runtime->wm = nullptr;
  motion_path.runtime->window = nullptr;
  motion_path.runtime->job_owner = nullptr;
}

WorkerBuffer *get_worker_buffer(const bMotionPath &motion_path)
{
  if (!motion_path.runtime) {
    return nullptr;
  }
  return motion_path.runtime->worker_buffer;
}

void set_preview_location(bMotionPath &mpath, const float location[3])
{
  copy_v3_v3(mpath.runtime->preview_location, location);
  mpath.runtime->show_preview = true;
  GPU_VERTBUF_DISCARD_SAFE(mpath.runtime->vbo_preview);
  GPU_BATCH_DISCARD_SAFE(mpath.runtime->batch_preview);
}

void clear_preview_location(bMotionPath &mpath)
{
  mpath.runtime->show_preview = false;
  GPU_VERTBUF_DISCARD_SAFE(mpath.runtime->vbo_preview);
  GPU_BATCH_DISCARD_SAFE(mpath.runtime->batch_preview);
}

/* ------------------- */

void free_cache(bMotionPath *mpath)
{
  if (mpath == nullptr) {
    return;
  }

  /* Free the path if necessary. */
  if (mpath->points) {
    MEM_delete(mpath->points);
  }

  GPU_VERTBUF_DISCARD_SAFE(mpath->points_vbo);
  GPU_BATCH_DISCARD_SAFE(mpath->batch_line);
  GPU_BATCH_DISCARD_SAFE(mpath->batch_points);
  GPU_VERTBUF_DISCARD_SAFE(mpath->runtime->vbo_preview);
  GPU_BATCH_DISCARD_SAFE(mpath->runtime->batch_preview);

  /* Reset the relevant parameters. */
  mpath->points = nullptr;
  mpath->length = 0;
}

void free(bMotionPath *mpath)
{
  if (mpath == nullptr) {
    return;
  }

  if (mpath->runtime->worker_buffer) {
    bke::animviz::background_eval_deregister(*mpath->runtime->wm,
                                             *mpath->runtime->window,
                                             *mpath->runtime->job_owner,
                                             mpath->runtime->target);
    bke::motionpath::async_eval_free(*mpath);
  }

  free_cache(mpath);
  MEM_delete(mpath->runtime);
  MEM_delete(mpath);
}

/* ------------------- */

bMotionPath *copy(const bMotionPath *mpath_src)
{
  bMotionPath *mpath_dst;

  if (mpath_src == nullptr) {
    return nullptr;
  }

  mpath_dst = MEM_dupalloc(mpath_src);
  mpath_dst->points = MEM_dupalloc(mpath_src->points);

  /* Should get recreated on draw... */
  mpath_dst->points_vbo = nullptr;
  mpath_dst->batch_line = nullptr;
  mpath_dst->batch_points = nullptr;

  /* Runtime is always created. */
  BLI_assert(mpath_src->runtime != nullptr);
  mpath_dst->runtime = MEM_new<bke::motionpath::Runtime>(__func__);
  mpath_dst->runtime->show_preview = mpath_src->runtime->show_preview;
  copy_v3_v3(mpath_dst->runtime->preview_location, mpath_src->runtime->preview_location);

  return mpath_dst;
}

/* ------------------- */

bMotionPath *ensure(ReportList *reports, Scene *scene, Object *ob, bPoseChannel *pchan)
{
  if (ELEM(nullptr, scene, ob)) {
    return nullptr;
  }

  bAnimVizSettings *avs;
  bMotionPath *mpath, **dst;
  /* Get destination data. */
  if (pchan) {
    /* Paths for pose-channel - assume that pose-channel belongs to the object. */
    avs = &ob->pose->avs;
    dst = &pchan->mpath;
  }
  else {
    /* Paths for object. */
    avs = &ob->avs;
    dst = &ob->mpath;
  }

  /* Avoid 0 size allocations. */
  if (avs->path_sf >= avs->path_ef) {
    BKE_reportf(reports,
                RPT_ERROR,
                "Motion path frame extents invalid for %s (%d to %d)%s",
                (pchan) ? pchan->name : ob->id.name,
                avs->path_sf,
                avs->path_ef,
                (avs->path_sf == avs->path_ef) ? RPT_(", cannot have single-frame paths") : "");
    return nullptr;
  }

  /* Adding 1 because the avs range is inclusive on both ends. */
  const int expected_length = (avs->path_ef - avs->path_sf) + 1;
  BLI_assert(expected_length > 1); /* Because the `if` above. */

  /* If there is already a motionpath, just return that, provided its settings
   * are ok (saves extra free+alloc). */
  if (*dst != nullptr) {
    mpath = *dst;

    if (avs->path_bakeflag & MOTIONPATH_BAKE_CAMERA_SPACE) {
      mpath->flag |= MOTIONPATH_FLAG_BAKE_CAMERA;
    }
    else {
      mpath->flag &= ~MOTIONPATH_FLAG_BAKE_CAMERA;
    }

    /* Only reuse a path if it was already a valid path, and of the expected length. */
    if (mpath->start_frame != mpath->end_frame && mpath->length == expected_length) {
      mpath->start_frame = avs->path_sf;
      mpath->end_frame = avs->path_ef + 1;
      return mpath;
    }

    /* The path exists, but the allocated buffers are the wrong size. Clear the existing cache, to
     * allocate a new one below. */
    free_cache(mpath);
  }
  else {
    mpath = MEM_new<bMotionPath>("bMotionPath");
    mpath->runtime = MEM_new<bke::motionpath::Runtime>(__func__);
    *dst = mpath;
  }

  /* Copy mpath settings from the viz settings. */
  mpath->start_frame = avs->path_sf;
  mpath->end_frame = avs->path_ef + 1;
  mpath->length = expected_length;

  if (avs->path_bakeflag & MOTIONPATH_BAKE_HEADS) {
    mpath->flag |= MOTIONPATH_FLAG_BHEAD;
  }
  else {
    mpath->flag &= ~MOTIONPATH_FLAG_BHEAD;
  }

  if (avs->path_bakeflag & MOTIONPATH_BAKE_CAMERA_SPACE) {
    mpath->flag |= MOTIONPATH_FLAG_BAKE_CAMERA;
  }
  else {
    mpath->flag &= ~MOTIONPATH_FLAG_BAKE_CAMERA;
  }

  /* Set default custom values (RGB). */
  mpath->color[0] = 1.0;
  mpath->color[1] = 0.0;
  mpath->color[2] = 0.0;

  mpath->color_post[0] = 0.1;
  mpath->color_post[1] = 1.0;
  mpath->color_post[2] = 0.1;

  mpath->line_thickness = 2;
  mpath->flag |= MOTIONPATH_FLAG_LINES;

  /* Allocate a cache. */
  mpath->points = MEM_new_array<bMotionPathVert>(mpath->length, "bMotionPathVerts");

  /* Tag viz settings as currently having some path(s) which use it. */
  avs->path_bakeflag |= MOTIONPATH_BAKE_HAS_PATHS;

  return mpath;
}

void blend_write(BlendWriter *writer, bMotionPath *mpath)
{
  if (mpath == nullptr) {
    return;
  }

  writer->write_struct(mpath, [](BlendStructWriter<bMotionPath> &struct_writer) {
    struct_writer.shallow_data.runtime = {};
  });
  writer->write_struct_array(mpath->length, mpath->points);
}

void blend_read_data(BlendDataReader *reader, bMotionPath *mpath)
{
  if (mpath == nullptr) {
    return;
  }

  /* Relink points cache. */
  BLO_read_array_and_validate_size(reader, &mpath->points, &mpath->length);

  mpath->points_vbo = nullptr;
  mpath->batch_line = nullptr;
  mpath->batch_points = nullptr;
  mpath->runtime = MEM_new<bke::motionpath::Runtime>(__func__);
}

}  // namespace motionpath
}  // namespace blender::bke
