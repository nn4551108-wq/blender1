/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <algorithm>
#include <cmath>
#include <optional>

#include "BLI_fileops.hh"
#include "BLI_path_utils.hh"
#include "BLI_string.hh"
#include "BLI_threads.hh"

#include "DNA_image_types.h"
#include "DNA_scene_types.h"
#include "DNA_space_enums.h"

#include "BKE_blender_project.hh"
#include "BKE_compositor.hh"
#include "BKE_global.hh"
#include "BKE_image.hh"
#include "BKE_image_format.hh"
#include "BKE_image_render_files.hh"
#include "BKE_main.hh"
#include "BKE_path_templates.hh"
#include "BKE_render_slots.hh"
#include "BKE_report.hh"
#include "BKE_scene.hh"
#include "BKE_scene_runtime.hh"

#include "MOV_write.hh"

#include "RE_pipeline.h"

namespace blender {

/* -------------------------------------------------------------------- */
/** \name File Paths
 * \{ */

static bke::path_templates::VariableMap render_path_template_variables(const Main *bmain,
                                                                       const Scene *scene)
{
  bke::path_templates::VariableMap template_variables;
  BKE_blender_project_read_callback(bmain, [&](const bke::BlenderProject *project) {
    BKE_add_template_variables_general(template_variables, &scene->id, project);
  });
  BKE_add_template_variables_for_render_path(template_variables, *scene);
  return template_variables;
}

bool BKE_image_render_output_filepath(const Main *bmain,
                                      const Scene *scene,
                                      const int frame,
                                      const ImageFormatData *format,
                                      const bool use_frames,
                                      ReportList *reports,
                                      char *r_filepath)
{
  const RenderData &rd = scene->r;
  const bke::path_templates::VariableMap template_variables = render_path_template_variables(
      bmain, scene);
  const Vector<bke::path_templates::Error> errors = BKE_image_path_from_imformat(
      r_filepath,
      rd.pic,
      BKE_main_blendfile_path(bmain),
      &template_variables,
      frame,
      format,
      (rd.scemode & R_EXTENSION) != 0,
      use_frames,
      nullptr);
  if (!errors.is_empty()) {
    BKE_report_path_template_errors(reports, RPT_ERROR, rd.pic, errors);
    return false;
  }
  return true;
}

bool BKE_image_render_cache_filepath(
    const Main *bmain, const Scene *scene, const int frame, ReportList *reports, char *r_filepath)
{
  /* Next to the output by default, for example `render/shot_0001_cache.exr` for
   * `render/shot_####.png`. */
  const RenderData &rd = scene->r;
  const bool use_output_path = rd.exr_cache_path[0] == '\0';
  const char *base = use_output_path ? rd.pic : rd.exr_cache_path;

  const bke::path_templates::VariableMap template_variables = render_path_template_variables(
      bmain, scene);
  const Vector<bke::path_templates::Error> errors = BKE_image_path_from_imtype(
      r_filepath,
      base,
      BKE_main_blendfile_path(bmain),
      &template_variables,
      frame,
      R_IMF_IMTYPE_MULTILAYER,
      true,
      true,
      use_output_path ? "_cache" : nullptr);
  if (!errors.is_empty()) {
    BKE_report_path_template_errors(reports, RPT_ERROR, base, errors);
    return false;
  }
  return true;
}

static bool output_image_filepath(const Scene *scene,
                                  const int frame,
                                  const char *view_suffix,
                                  char *r_filepath)
{
  if (!BKE_image_render_output_filepath(
          G_MAIN, scene, frame, &scene->r.im_format, true, nullptr, r_filepath))
  {
    return false;
  }

  if (view_suffix[0] != '\0') {
    BLI_path_suffix(MutableCStr(r_filepath, FILE_MAX), view_suffix, "");
  }
  return true;
}

/* Find the output file of \a frame and \a view, built like the render pipeline does. */
static bke::RenderOutputFile output_file_find(const Scene *scene, const int frame, const int view)
{
  /* Not written, or written from the sequencer. */
  const RenderData &rd = scene->r;
  if (!(rd.mode & R_SAVE_OUTPUT) || RE_seq_render_active(const_cast<Scene *>(scene), &rd)) {
    return {};
  }

  const bool is_multiview_name = (rd.scemode & R_MULTIVIEW) &&
                                 rd.im_format.views_format == R_IMF_VIEWS_INDIVIDUAL;
  const char *view_suffix = is_multiview_name ? BKE_scene_multiview_view_id_suffix_get(&rd, view) :
                                                "";
  if (view_suffix == nullptr) {
    view_suffix = "";
  }

  /* The movie starts at the first frame of the scene. */
  bke::RenderOutputFile file;
  char filepath[FILE_MAX] = "";
  if (BKE_imtype_is_movie(rd.im_format.imtype)) {
    if (frame < rd.sfra || frame > rd.efra) {
      return {};
    }
    BKE_blender_project_read_callback(G_MAIN, [&](const bke::BlenderProject *project) {
      MOV_filepath_from_settings(filepath, scene, project, &rd, false, view_suffix, nullptr);
    });
    if (filepath[0] == '\0' || !BLI_exists(filepath)) {
      return {};
    }
    file.filepath = filepath;
    file.image_filepath = filepath;
    file.is_movie = true;
    file.image_frame = frame - rd.sfra + 1;
    return file;
  }

  /* Image sequence, named after the first frame. */
  char image_filepath[FILE_MAX];
  if (!output_image_filepath(scene, frame, view_suffix, filepath) ||
      !output_image_filepath(scene, rd.sfra, view_suffix, image_filepath) || !BLI_exists(filepath))
  {
    return {};
  }
  file.filepath = filepath;
  file.image_filepath = image_filepath;
  file.image_frame = frame;
  return file;
}

/* Output file of \a frame and \a view, with an empty path if it doesn't exist. */
static const bke::RenderOutputFile &output_file_get(Scene *scene, const int frame, const int view)
{
  return scene->runtime->render_output_files.lookup_or_add_cb(
      {frame, view}, [&]() { return output_file_find(scene, frame, view); });
}

/* EXR cache file of \a frame, empty if it doesn't exist. Files are read even when writing them
 * is disabled, for example to display an earlier render. */
static const std::string &cache_file_get(Scene *scene, const int frame)
{
  return scene->runtime->render_cache_files.lookup_or_add_cb(frame, [&]() -> std::string {
    char filepath[FILE_MAX];
    if (BKE_image_render_cache_filepath(G_MAIN, scene, frame, nullptr, filepath) &&
        BLI_exists(filepath))
    {
      return filepath;
    }
    return "";
  });
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Render Source
 * \{ */

int BKE_image_render_file_frame(const Scene *scene, const int frame)
{
  return std::max(scene->r.sfra, std::min(frame, scene->r.efra));
}

/* File with render layers and passes for the frame, see #BKE_image_render_source. */
static ImageRenderSource render_file_get(Scene *scene,
                                         const int slot,
                                         int frame,
                                         const std::optional<int> slot_frame,
                                         std::string *r_filepath)
{
  /* Still slots show their render result at any frame. */
  if (!BLI_thread_is_main() || !BKE_render_slot_is_animation(scene, slot)) {
    return ImageRenderSource::Slot;
  }

  /* The animation slot has the frame rendered last in memory, for example while rendering. */
  if (slot_frame == frame) {
    return ImageRenderSource::Slot;
  }

  /* Outside the frame range, for example frame 0 for range 1-10, use the file of frame 1. */
  frame = BKE_image_render_file_frame(scene, frame);
  if (slot_frame == frame) {
    return ImageRenderSource::Slot;
  }

  if (const std::string &filepath = cache_file_get(scene, frame); !filepath.empty()) {
    if (r_filepath) {
      *r_filepath = filepath;
    }
    return ImageRenderSource::Cache;
  }

  if (scene->r.im_format.imtype == R_IMF_IMTYPE_MULTILAYER) {
    if (const bke::RenderOutputFile &file = output_file_get(scene, frame, 0);
        !file.filepath.empty())
    {
      if (r_filepath) {
        *r_filepath = file.filepath;
      }
      return ImageRenderSource::Output;
    }
  }

  return ImageRenderSource::None;
}

/* The image user shows the output of final renders. */
static bool shows_final_output(const Scene *scene, const ImageUser *iuser)
{
  if (iuser == nullptr) {
    return false;
  }
  if (iuser->flag & IMA_SHOW_RENDER_OUTPUT) {
    return true;
  }
  if (iuser->layer != 0) {
    return false;
  }

  /* Image editors other than the Render Viewer show the output as first layer. */
  if (!(iuser->flag & IMA_SHOW_RENDER_LAYERS)) {
    return true;
  }

  /* Without compositing, the output is the combined pass of the first view layer. */
  return iuser->pass == 0 &&
         !bke::compositor::is_enabled(*scene, bke::compositor::ExecutionMode::Render);
}

ImageRenderSource BKE_image_render_source(Scene *scene,
                                          const int frame,
                                          const ImageUser *iuser,
                                          std::string *r_filepath)
{
  const int slot = BKE_render_slot_active_index(scene);
  const ImageRenderSource source = render_file_get(
      scene, slot, frame, BKE_render_slot_frame(scene, slot), r_filepath);
  if (source != ImageRenderSource::None || !shows_final_output(scene, iuser)) {
    return source;
  }

  const bke::RenderOutputFile &file = output_file_get(
      scene, BKE_image_render_file_frame(scene, frame), iuser->view);
  if (file.filepath.empty()) {
    return ImageRenderSource::None;
  }
  if (r_filepath) {
    *r_filepath = file.filepath;
  }
  return ImageRenderSource::Output;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Reading Files
 * \{ */

static RenderResult *render_file_acquire(Scene *scene,
                                         const int frame,
                                         const std::optional<int> slot_frame,
                                         ImageRenderSource *r_source)
{
  std::string filepath;
  const ImageRenderSource source = render_file_get(
      scene, BKE_render_slot_active_index(scene), frame, slot_frame, &filepath);
  if (r_source) {
    *r_source = source;
  }
  if (!BKE_image_render_source_is_file(source)) {
    return nullptr;
  }

  /* Read again when another frame is needed. */
  bke::SceneRuntime &runtime = *scene->runtime;
  if (runtime.render_cache_filepath != filepath) {
    RE_FreeRenderResult(runtime.render_cache);
    runtime.render_cache = RE_ReadRenderResultEXR(filepath.c_str(),
                                                  BKE_image_render_file_frame(scene, frame));
    runtime.render_cache_filepath = filepath;
  }

  if (runtime.render_cache) {
    RE_ReferenceRenderResult(runtime.render_cache);
  }
  return runtime.render_cache;
}

RenderResult *BKE_image_render_file_acquire(Scene *scene, const int frame)
{
  return render_file_acquire(
      scene, frame, BKE_render_slot_frame(scene, BKE_render_slot_active_index(scene)), nullptr);
}

RenderResult *BKE_image_render_file_acquire(Scene *scene,
                                            const int frame,
                                            const std::optional<int> slot_frame,
                                            ImageRenderSource *r_source)
{
  return render_file_acquire(scene, frame, slot_frame, r_source);
}

ImBuf *BKE_image_render_output_acquire(Scene *scene, const int frame, const int view)
{
  if (!BLI_thread_is_main()) {
    return nullptr;
  }
  const bke::RenderOutputFile &file = output_file_get(
      scene, BKE_image_render_file_frame(scene, frame), view);
  if (file.filepath.empty()) {
    return nullptr;
  }

  /* Read through an image, for decoding movies and caching frames. */
  Image *ima = BKE_image_scene_render_output_ensure(
      scene, file.image_filepath.c_str(), file.is_movie);
  ImageUser iuser;
  BKE_imageuser_default(&iuser);
  iuser.framenr = file.image_frame;
  return BKE_image_acquire_ibuf(ima, &iuser, nullptr);
}

bool BKE_image_render_output_is_display_referred(const Scene *scene)
{
  return !BKE_imtype_requires_linear_float(scene->r.im_format.imtype);
}

void BKE_image_render_files_tag_update(Scene *scene)
{
  bke::SceneRuntime &runtime = *scene->runtime;
  runtime.render_cache_files.clear();
  runtime.render_output_files.clear();
}

void BKE_image_render_files_free(Scene *scene)
{
  BKE_image_render_files_tag_update(scene);

  bke::SceneRuntime &runtime = *scene->runtime;
  RE_FreeRenderResult(runtime.render_cache);
  runtime.render_cache = nullptr;
  runtime.render_cache_filepath.clear();

  if (runtime.render_output_image) {
    BKE_image_free_runtime(runtime.render_output_image);
    runtime.render_output_image = nullptr;
  }
}

/** \} */

}  // namespace blender
