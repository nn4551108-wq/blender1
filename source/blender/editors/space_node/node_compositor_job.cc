/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup spnode
 */

#include "BLI_listbase.hh"

#include "DNA_image_types.h"

#include "GPU_capabilities.hh"

#include "IMB_imbuf.hh"

#include "BKE_callbacks.hh"
#include "BKE_compositor.hh"
#include "BKE_context.hh"
#include "BKE_global.hh"
#include "BKE_image.hh"
#include "BKE_image_render_files.hh"
#include "BKE_main.hh"
#include "BKE_render_slots.hh"
#include "BKE_scene.hh"
#include "BKE_scene_runtime.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"
#include "DEG_depsgraph_debug.hh"
#include "DEG_depsgraph_query.hh"

#include "RE_compositor.hh"
#include "RE_pipeline.h"

#include "NOD_eval_log.hh"

#include "ED_image.hh"
#include "ED_node.hh"
#include "ED_screen.hh"

#include "COM_context.hh"

namespace blender {

struct CompositorJob {
  wmWindowManager *window_manager;
  Main *bmain;
  Scene *scene;
  ViewLayer *view_layer;
  Render *render;
  compositor::SideEffectOutputTypes needed_side_effect_outputs;
  Image *viewer_image = nullptr;
  Image *output_image = nullptr;
  /* Render result to composite instead of the one in the renderer, user counted. */
  RenderResult *render_result = nullptr;
  /* Identifies if the compositor is executing due to the user making a modification or if it is
   * executing due to playback or rendering. */
  bool triggered_by_user = false;
};

/* Suspend or resume animation playback if animation is playing. */
static void set_animation_playback(wmWindowManager *window_manager, const bool enabled)
{
  wmWindow *animation_playback_window = ED_window_animation_playing_no_scrub(window_manager);
  if (animation_playback_window) {
    bScreen *screen = WM_window_get_active_screen(animation_playback_window);
    WM_event_timer_sleep(window_manager, animation_playback_window, screen->animtimer, !enabled);
  }
}

static void compositor_job_init(void *compositor_job_data)
{
  CompositorJob *compositor_job = static_cast<CompositorJob *>(compositor_job_data);

  Main *bmain = compositor_job->bmain;
  Scene *scene = compositor_job->scene;
  ViewLayer *view_layer = compositor_job->view_layer;

  bke::CompositorRuntime &compositor_runtime = scene->runtime->compositor;

  if (!compositor_runtime.preview_depsgraph) {
    compositor_runtime.preview_depsgraph = DEG_graph_new(
        bmain, scene, view_layer, DAG_EVAL_RENDER);
    DEG_debug_name_set(compositor_runtime.preview_depsgraph, "COMPOSITOR");
  }

  /* Update the viewer layer of the compositor if it changed since the depsgraph was created. */
  if (DEG_get_input_view_layer(compositor_runtime.preview_depsgraph) != view_layer) {
    DEG_graph_replace_owners(compositor_runtime.preview_depsgraph, bmain, scene, view_layer);
    DEG_graph_tag_relations_update(compositor_runtime.preview_depsgraph);
  }

  DEG_graph_build_for_compositor_preview(compositor_runtime.preview_depsgraph);

  /* NOTE: Don't update animation to preserve unkeyed changes, this means can not use
   * evaluate_on_framechange. */
  DEG_evaluate_on_refresh(compositor_runtime.preview_depsgraph);

  compositor_job->render = RE_NewInteractiveCompositorRender(scene);
  if (scene->r.compositor_device == SCE_COMPOSITOR_DEVICE_GPU) {
    RE_display_ensure_gpu_context(compositor_job->render);
    IMB_ensure_gpu_context();
  }

  /* Suspend animation playback (if any) until the compositor is done to allow frames to be fully
   * processed. */
  set_animation_playback(compositor_job->window_manager, false);
}

static void compositor_job_start(void *compositor_job_data, wmJobWorkerStatus *worker_status)
{
  CompositorJob *compositor_job = static_cast<CompositorJob *>(compositor_job_data);

  RE_test_break_cb(compositor_job->render, &worker_status->stop, [](void *should_stop) -> bool {
    return *static_cast<bool *>(should_stop) || G.is_break;
  });

  BKE_callback_exec_id(
      compositor_job->bmain, &compositor_job->scene->id, BKE_CB_EVT_COMPOSITE_PRE);

  bke::CompositorRuntime &compositor_runtime = compositor_job->scene->runtime->compositor;
  Scene *evaluated_scene = DEG_get_evaluated_scene(compositor_runtime.preview_depsgraph);
  render::CompositorInputData input_data(*compositor_job->render,
                                         *compositor_job->bmain,
                                         *evaluated_scene,
                                         evaluated_scene->r,
                                         "",
                                         nullptr,
                                         compositor_job->needed_side_effect_outputs,
                                         compositor_job->triggered_by_user,
                                         compositor_job->viewer_image,
                                         compositor_job->output_image,
                                         compositor_job->render_result);
  if (!(evaluated_scene->r.scemode & R_MULTIVIEW)) {
    RE_compositor_execute(input_data);
  }
  else {
    for (SceneRenderView &scene_render_view : evaluated_scene->r.views) {
      if (!BKE_scene_multiview_is_render_view_active(&evaluated_scene->r, &scene_render_view)) {
        continue;
      }
      input_data.view_name = scene_render_view.name;
      RE_compositor_execute(input_data);
    }
  }
}

static void compositor_job_complete(void *compositor_job_data)
{
  CompositorJob *compositor_job = static_cast<CompositorJob *>(compositor_job_data);

  Scene *scene = compositor_job->scene;
  BKE_callback_exec_id(compositor_job->bmain, &scene->id, BKE_CB_EVT_COMPOSITE_POST);

  Scene *evaluated_scene = DEG_get_evaluated_scene(scene->runtime->compositor.preview_depsgraph);
  scene->runtime->compositor.nodes_evaluation_log = std::move(
      evaluated_scene->runtime->compositor.nodes_evaluation_log);

  /* Display the output image now that it is computed. */
  if (compositor_job->output_image) {
    scene->runtime->compositor.output_image_computed = true;
  }

  WM_main_add_notifier(NC_SCENE | ND_COMPO_RESULT, nullptr);

  /* Resume animation playback (if any) after the compositor is done. */
  set_animation_playback(compositor_job->window_manager, true);
}

static void compositor_job_cancel(void *compositor_job_data)
{
  CompositorJob *compositor_job = static_cast<CompositorJob *>(compositor_job_data);

  Scene *scene = compositor_job->scene;
  BKE_callback_exec_id(compositor_job->bmain, &scene->id, BKE_CB_EVT_COMPOSITE_CANCEL);

  /* Resume animation playback (if any) after the compositor is done. */
  set_animation_playback(compositor_job->window_manager, true);
}

static void compositor_job_free(void *compositor_job_data)
{
  CompositorJob *compositor_job = static_cast<CompositorJob *>(compositor_job_data);
  RE_FreeRenderResult(compositor_job->render_result);
  MEM_delete(compositor_job);
}

static bool is_compositing_possible(const Scene *scene)
{
  /* CPU compositor can always run. */
  if (scene->r.compositor_device != SCE_COMPOSITOR_DEVICE_GPU) {
    return true;
  }

  /* The render size exceeds what can be allocated as a GPU texture. */
  int width, height;
  BKE_render_resolution(&scene->r, false, &width, &height);
  if (width > 8192 || height > 8192) {
    WM_global_report(RPT_ERROR, "Render size too large for GPU, use CPU compositor instead");
    return false;
  }

  return true;
}

/* Test if the area shows the output of interactive compositing of the scene. */
static bool is_compositor_output_visible(const ScrArea &area, const Scene &scene)
{
  const SpaceLink *space_link = area.spacedata.first();
  if (!space_link || space_link->spacetype != SPACE_IMAGE) {
    return false;
  }
  const SpaceImage *sima = reinterpret_cast<const SpaceImage *>(space_link);
  return sima->iuser_scene == &scene && BKE_image_space_needs_compositor_preview(sima);
}

/* Returns the compositor outputs that need to be computed because their result is visible to the
 * user or required by the render pipeline. */
static compositor::SideEffectOutputTypes get_needed_side_effect_outputs(
    const wmWindowManager *window_manager, const Scene &scene)
{
  if (G.background) {
    return compositor::SideEffectOutputTypes::None;
  }

  compositor::SideEffectOutputTypes needed_side_effect_outputs =
      compositor::SideEffectOutputTypes::None;

  for (wmWindow &window : window_manager->windows) {
    bScreen *screen = WM_window_get_active_screen(&window);
    for (ScrArea &area : screen->areabase) {
      if (bke::compositor::is_compositor_viewer_visible(area)) {
        needed_side_effect_outputs |= compositor::SideEffectOutputTypes::ViewerNode;
      }
      if (bke::compositor::are_compositor_node_previews_visible(area)) {
        needed_side_effect_outputs |= compositor::SideEffectOutputTypes::NodePreviews;
      }
      if (is_compositor_output_visible(area, scene)) {
        needed_side_effect_outputs |= compositor::SideEffectOutputTypes::Output;
      }
    }
  }

  /* None of the outputs are needed except node previews but they are a secondary output that needs
   * another output to be computed with, so this is practically none. */
  if (needed_side_effect_outputs == compositor::SideEffectOutputTypes::NodePreviews) {
    return compositor::SideEffectOutputTypes::None;
  }

  return needed_side_effect_outputs;
}

/* Free the data of the compositor viewer image such that it doesn't display a stale result. A
 * running compositor job is stopped first, since it would write the viewer image when done. */
static void clear_viewer_image(wmWindowManager &window_manager, Scene &scene)
{
  WM_jobs_kill_type(&window_manager, &scene, WM_JOB_TYPE_COMPOSITE);

  Image *image = BKE_image_scene_viewer_ensure(&scene);
  BKE_image_free_buffers_ex(image, true);
  WM_main_add_notifier(NC_SCENE | ND_COMPO_RESULT, nullptr);
}

static eWM_JobFlag get_job_flags(const bool triggered_by_user)
{
  /* Of the job is triggered by the user, report progress. */
  if (triggered_by_user) {
    return WM_JOB_EXCL_RENDER | WM_JOB_PROGRESS;
  }

  return WM_JOB_EXCL_RENDER;
}

void ED_node_compositor_job(Main *bmain,
                            Scene *scene,
                            ViewLayer *view_layer,
                            const bool triggered_by_user)
{
  /* Avoid displaying stale warnings/errors of the previously assigned node group. */
  scene->runtime->compositor.nodes_evaluation_log.reset();

  if (G.background || G.is_rendering) {
    return;
  }

  wmWindowManager *window_manager = bmain->wm.first();

  /* There is nothing to compute if no effect is enabled, but clear the viewer image so it doesn't
   * keep showing the result from when some effects were enabled. A disabled effect should act as
   * if it doesn't exist, so the same is done when no effects exist. */
  if (!bke::compositor::is_enabled(*scene, bke::compositor::ExecutionMode::Preview)) {
    clear_viewer_image(*window_manager, *scene);
    return;
  }

  if (!is_compositing_possible(scene)) {
    return;
  }

  const compositor::SideEffectOutputTypes needed_side_effect_outputs =
      get_needed_side_effect_outputs(window_manager, *scene);
  if (needed_side_effect_outputs == compositor::SideEffectOutputTypes::None) {
    return;
  }

  /* Composite the render result of the last slot, or the files of the animation slot. */
  BKE_image_scene_render_ensure(scene);
  const int slot = BKE_render_slot_active_index(scene);

  /* Nothing to composite at a frame the animation slot has no file for. */
  const int frame = scene->r.cfra;
  const ImageRenderSource source = BKE_image_render_source(scene, frame);
  if (source == ImageRenderSource::None) {
    return;
  }

  /* Create the viewer image on the main thread, the compositor job fills it. */
  Image *viewer_image = nullptr;
  if (flag_is_set(needed_side_effect_outputs, compositor::SideEffectOutputTypes::ViewerNode)) {
    viewer_image = BKE_image_scene_viewer_ensure(scene);
  }
  Image *output_image = nullptr;
  if (flag_is_set(needed_side_effect_outputs, compositor::SideEffectOutputTypes::Output)) {
    output_image = BKE_image_scene_compositor_output_ensure(scene);
  }

  /* Read passes from a file on the main thread, unless the frame cache has the result. It only
   * has the viewer, so the output is always computed. */
  const bool use_render_file = BKE_image_render_source_is_file(source);
  scene->runtime->compositor.input_file_frame = use_render_file ? std::optional<int>(frame) :
                                                                  std::nullopt;
  RenderResult *render_result = nullptr;
  if (use_render_file) {
    ImBuf *cached_frame = output_image ? nullptr :
                                         scene->runtime->compositor.cache.get_frame(frame, 0);
    if (cached_frame) {
      IMB_freeImBuf(cached_frame);
    }
    else {
      render_result = BKE_image_render_file_acquire(scene, frame);
    }
  }
  else if (BKE_render_slot_is_animation(scene, slot) && !BKE_render_slot_in_renderer(scene, slot))
  {
    /* The animation slot has the frame in memory, rather than the renderer. */
    render_result = BKE_render_slot_get(scene, slot)->render;
    if (render_result) {
      RE_ReferenceRenderResult(render_result);
    }
  }

  wmWindow *window = window_manager->runtime->winactive ? window_manager->runtime->winactive :
                                                          window_manager->windows.first();
  wmJob *job = WM_jobs_get(window_manager,
                           window,
                           scene,
                           "Compositing...",
                           get_job_flags(triggered_by_user),
                           WM_JOB_TYPE_COMPOSITE);

  CompositorJob *compositor_job = MEM_new<CompositorJob>("Compositor Job");
  compositor_job->window_manager = window_manager;
  compositor_job->bmain = bmain;
  compositor_job->scene = scene;
  compositor_job->view_layer = view_layer;
  compositor_job->needed_side_effect_outputs = needed_side_effect_outputs;
  compositor_job->viewer_image = viewer_image;
  compositor_job->output_image = output_image;
  compositor_job->render_result = render_result;
  compositor_job->triggered_by_user = triggered_by_user;

  WM_jobs_customdata_set(job, compositor_job, compositor_job_free);
  WM_jobs_timer(job, 0.1, 0, 0);
  WM_jobs_callbacks_ex(job,
                       compositor_job_start,
                       compositor_job_init,
                       nullptr,
                       nullptr,
                       compositor_job_complete,
                       compositor_job_cancel);

  G.is_break = false;
  WM_jobs_start(window_manager, job);
}

}  // namespace blender
