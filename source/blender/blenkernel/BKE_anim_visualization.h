/* SPDX-FileCopyrightText: 2001-2002 NaN Holding BV. All rights reserved.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

/** \file
 * \ingroup bke
 */

#include "BLI_bounds_types.hh"
#include "BLI_function_ref.hh"
#include "BLI_set.hh"

namespace blender {

struct BlendDataReader;
struct BlendWriter;
struct Depsgraph;
struct Object;
struct ReportList;
struct Scene;
struct bAnimVizSettings;
struct bMotionPath;
struct bPoseChannel;
struct wmWindow;
struct wmWindowManager;
struct Main;
struct ViewLayer;

namespace bke {

/* ---------------------------------------------------- */
/* Animation Visualization */

namespace animviz {

/**
 * Uniquely identifies an entity to evaluate over a frame range.
 */
struct EvaluationTarget {
  ID *id;
  std::string component_name;

  uint64_t hash() const
  {
    return get_default_hash(id, component_name);
  }

  bool operator==(const EvaluationTarget &other) const
  {
    return other.id == id && other.component_name == component_name;
  }
};

/**
 * Called for every frame that the worker evaluated.
 *
 * \return True if the evaluation result is different to buffered data. Returning false signals to
 * the thread that for this frame, the evaluation was not required. This is used on the worker
 * thread to dynamically figure out where the evaluation should end.
 */
using EvalCallback = FunctionRef<bool(Depsgraph *dg, const EvaluationTarget &target, int frame)>;
/* Callback that runs on the main thread periodically. Can be used to copy back data from the
 * buffer. The given range is guaranteed to be evaluated and can be read in a thread safe way. */
using UpdateCallback = FunctionRef<void(const EvaluationTarget &target)>;
/* Called when the given target is done with the evaluation. Use to free any heap allocated data
 * passed into the system. */
using FinishCallback = FunctionRef<void(const EvaluationTarget &target)>;

/**
 * Register `targets` to be evaluated over a range of frames in a background thread.
 * It is faster to pass in all targets once instead of one by one, though the latter also works.
 *
 * \param eval_cb Will be called from the worker thread
 * with the evaluated depsgraph for every frame. Don't touch main from this function.
 * \param update_cb Will be called periodically on the main thread. This can be used to copy data
 * from the buffer to a storage in the main thread.
 * \param finish_cb Always called just after the target was removed from the evaluation system. Use
 * to do any last syncronisation and freeing any allocated buffers.
 */
void background_eval_register(Main &bmain,
                              wmWindowManager &wm,
                              wmWindow &window,
                              Scene &scene,
                              ViewLayer &view_layer,
                              Span<EvaluationTarget> targets,
                              EvalCallback eval_cb,
                              UpdateCallback update_cb,
                              FinishCallback finish_cb);

/**
 * Manually deregister a target from background evaluation. This is a no-op if the target is not
 * registered. Needs to be called in case the target is deleted mid evaluation.
 */
void background_eval_deregister(wmWindowManager &wm,
                                wmWindow &window,
                                Scene &scene,
                                const EvaluationTarget &target);

/**
 * Initialize the default settings for animation visualization.
 */
void settings_init(struct bAnimVizSettings *avs);

}  // namespace animviz

namespace motionpath {

/* Data owned by the thread which calculates the motion path. */
struct WorkerBuffer {
  const int start_frame;
  const eMotionPath_Flag motionpath_flag;
  /* Stores the frame on which the motion path owner has keys. While Blender supports subframes,
   * the motion path does not, so using int here is ok. */
  Set<int> keyframes;
  /* All arrays below share the same length. */
  Array<float3> points;
  Array<eMotionPathVert_Flag> flags;
  /* Set once the worker thread has created the data to copy, unset on the main thread once the
   * copying happened. */
  Array<std::atomic<bool>> ready_to_copy;

  WorkerBuffer(const int start_frame, const eMotionPath_Flag motionpath_flag, int length)
      : start_frame(start_frame), motionpath_flag(motionpath_flag)
  {
    points.reinitialize(length);
    flags.reinitialize(length);
    ready_to_copy.reinitialize(length);
  }
};

struct Runtime;

/**
 * Allocate the data required to update the motion path in a worker thread.
 */
void async_eval_allocate(bMotionPath &motionpath,
                         wmWindowManager &wm,
                         wmWindow &window,
                         Scene &job_owner,
                         const bke::animviz::EvaluationTarget &target);
void async_eval_free(bMotionPath &motion_path);
WorkerBuffer *get_worker_buffer(const bMotionPath &motion_path);

}  // namespace motionpath

/* ---------------------------------------------------- */
/* Motion Path */

namespace motionpath {

struct Runtime {
  /* Stores a world space point. This is used during transforming to give the
   * user a notion of their transform delta. It is important to keep this on the motionpath because
   * for pose bones it is also shown when a parent bone is transformed.  */
  float preview_location[3];
  bool show_preview = false;
  gpu::Batch *batch_preview = nullptr;
  gpu::VertBuf *vbo_preview = nullptr;

  /* Heap allocated data for the worker thread to write to. */
  /* TODO maybe not required to heap allocate. */
  WorkerBuffer *worker_buffer;
  /* Async animviz job data. Used to deregister from the job. */
  wmWindowManager *wm;
  wmWindow *window;
  Scene *job_owner;
  bke::animviz::EvaluationTarget target;
};

/* The following functions have to use C-style float3 because the file is still a C header and the
 * functions are added for fix. Once converted to C++ this can be updated. */

/**
 * Sets a world space location to which a line will be drawn from the current frames motion path
 * point. See motionpath::Runtime::preview_location for more info.
 */
void set_preview_location(bMotionPath &mpath, const float location[3]);
/**
 * Remove the edit preview from the motionpath. See motionpath::Runtime::preview_location for more
 * info.
 */
void clear_preview_location(bMotionPath &mpath);

/**
 * Make a copy of motion-path data, so that viewing with copy on write works.
 */
struct bMotionPath *copy(const struct bMotionPath *mpath_src);

/**
 * Free the given motion path's cache.
 */
void free_cache(struct bMotionPath *mpath);
/**
 * Free the given motion path instance and its data.
 * \note this frees the motion path given!
 */
void free(struct bMotionPath *mpath);

/**
 * Ensures that a motion path exists for the given data and that the settings correctly adhere to
 * the animviz settings.
 *
 * \param scene: Current scene (for frame ranges, etc.)
 * \param ob: Object to add paths for (must be provided)
 * \param pchan: Pose-channel to add paths for
 * (optional; if not provided, object-paths are assumed).
 */
struct bMotionPath *ensure(struct ReportList *reports,
                           struct Scene *scene,
                           struct Object *ob,
                           struct bPoseChannel *pchan);

void blend_write(struct BlendWriter *writer, struct bMotionPath *mpath);
void blend_read_data(struct BlendDataReader *reader, struct bMotionPath *mpath);

}  // namespace motionpath

}  // namespace bke
}  // namespace blender
