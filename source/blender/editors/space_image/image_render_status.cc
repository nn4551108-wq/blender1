/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup spimage
 *
 * Status of what the Render Viewer shows: its quality, and whether it matches the current scene.
 */

#include <fmt/format.h>

#include "DNA_image_types.h"
#include "DNA_scene_types.h"
#include "DNA_space_types.h"

#include "BLT_translation.hh"

#include "BKE_context.hh"
#include "BKE_image.hh"
#include "BKE_image_render_files.hh"
#include "BKE_render_slots.hh"

#include "RE_pipeline.h"

#include "ED_image.hh"

#include "RNA_access.hh"

#include "UI_interface_c.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#include "WM_api.hh"

namespace blender {

/* Status of the render result in a render slot. */
static void slot_status_get(Scene *scene, const int slot, ImageRenderStatus &status)
{
  /* Cached slots are read from their file only while displayed. */
  const RenderSlot *render_slot = BKE_render_slot_get(scene, slot);
  if (render_slot && (render_slot->flag & RENDER_SLOT_CACHED)) {
    status.frame = render_slot->cache_frame;
    if (render_slot->flag & RENDER_SLOT_CANCELLED) {
      status.quality = ImageRenderStatus::Quality::Cancelled;
      status.progress = render_slot->cache_progress;
    }
    else {
      status.quality = ImageRenderStatus::Quality::Final;
    }
    return;
  }

  const bke::RenderSlotResult result(*scene, slot);
  const RenderResult *rr = result.get();
  if (rr == nullptr) {
    status.quality = ImageRenderStatus::Quality::NotRendered;
  }
  else {
    status.frame = rr->framenr;
    if (rr->cancelled) {
      status.quality = ImageRenderStatus::Quality::Cancelled;
      status.progress = rr->cancelled_progress;
    }
    else {
      status.quality = ImageRenderStatus::Quality::Final;
    }
  }
}

/* Test if there are render passes for viewers to be composited from. */
static bool viewer_has_passes(Scene *scene)
{
  switch (BKE_image_render_source(scene, scene->r.cfra)) {
    case ImageRenderSource::Cache:
    case ImageRenderSource::Output:
      return true;
    case ImageRenderSource::None:
      return false;
    case ImageRenderSource::Slot:
      break;
  }
  return BKE_render_slot_has_result(scene, BKE_render_slot_active_index(scene));
}

ImageRenderStatus ED_space_image_render_status(const wmWindowManager *wm, const SpaceImage *sima)
{
  ImageRenderStatus status;
  Scene *scene = sima->iuser_scene;
  if (!(sima->flag & SI_RENDER_VIEWER) || scene == nullptr) {
    return status;
  }

  const int slot_index = BKE_render_slot_active_index(scene);
  status.is_last_slot = BKE_render_slot_in_renderer(scene, slot_index);

  /* Render in progress, into the last slot. */
  if (status.is_last_slot && WM_jobs_progress_test(wm, scene, WM_JOB_TYPE_RENDER)) {
    status.quality = ImageRenderStatus::Quality::Rendering;
    status.progress = WM_jobs_progress(wm, scene);
    status.frame = scene->r.cfra;
    return status;
  }

  /* Sequencer output computed interactively, at the proxy size. */
  if (BKE_image_space_shows_sequencer_preview(sima)) {
    status.quality = ImageRenderStatus::Quality::Preview;
    status.frame = scene->r.cfra;
    if (sima->render_proxy_size_sequencer != SEQ_RENDER_SIZE_SCENE) {
      /* The 100% proxy is stored as 99 to distinguish it from the deprecated full size. */
      status.preview_percentage = (sima->render_proxy_size_sequencer ==
                                   SEQ_RENDER_SIZE_PROXY_100) ?
                                      100 :
                                      int(sima->render_proxy_size_sequencer);
    }
    return status;
  }

  /* Viewers and output composited interactively from render passes, at the preview scale. */
  if (BKE_image_space_shows_viewer(sima) || BKE_image_space_shows_compositor_preview(sima)) {
    /* Without render passes, scene effects and Render Layers nodes have no input. */
    if (!viewer_has_passes(scene)) {
      status.quality = ImageRenderStatus::Quality::NotRendered;
      return status;
    }
    status.quality = ImageRenderStatus::Quality::Preview;
    status.frame = scene->r.cfra;
    if (flag_is_set(scene->r.compositor_proxy_flags, CompositorProxyFlags::UsePreviewScale)) {
      status.preview_percentage = scene->r.compositor_proxy_preview_scale;
    }
    return status;
  }

  /* Frames of an animation render, read from files. */
  status.source = BKE_image_render_source(scene, scene->r.cfra, &sima->iuser);
  switch (status.source) {
    case ImageRenderSource::Cache:
    case ImageRenderSource::Output:
      status.quality = ImageRenderStatus::Quality::Cache;
      status.frame = BKE_image_render_file_frame(scene, scene->r.cfra);
      return status;
    case ImageRenderSource::None:
      status.quality = ImageRenderStatus::Quality::NotRendered;
      return status;
    case ImageRenderSource::Slot:
      break;
  }

  slot_status_get(scene, slot_index, status);
  return status;
}

/* -------------------------------------------------------------------- */
/** \name Template
 * \{ */

/* Description of the displayed render, for example "Final render from the cache". */
static std::string render_status_description(const ImageRenderStatus &status,
                                             const SpaceImage &sima)
{
  switch (status.quality) {
    case ImageRenderStatus::Quality::None:
      return "";
    case ImageRenderStatus::Quality::Final:
      return TIP_("Final render");
    case ImageRenderStatus::Quality::Cache:
      return (status.source == ImageRenderSource::Cache) ? TIP_("Final render from the cache") :
                                                           TIP_("Final render from output files");
    case ImageRenderStatus::Quality::Preview:
      return (BKE_image_space_render_stage(&sima) == SI_RENDER_STAGE_SEQUENCER) ?
                 TIP_("Interactive sequencer preview") :
                 TIP_("Interactive compositor preview");
    case ImageRenderStatus::Quality::Rendering:
      return TIP_("Render in progress");
    case ImageRenderStatus::Quality::Cancelled:
      return TIP_("Cancelled render");
    case ImageRenderStatus::Quality::NotRendered:
      return TIP_("Not rendered yet");
  }
  return "";
}

/* Tooltip of the popover button, computed when shown as the status may have changed. */
static std::string render_status_tooltip_func(bContext *C, void * /*arg*/, const StringRef tip)
{
  const SpaceImage *sima = CTX_wm_space_image(C);
  if (sima == nullptr) {
    return tip;
  }
  const ImageRenderStatus status = ED_space_image_render_status(CTX_wm_manager(C), sima);
  return render_status_description(status, *sima);
}

void uiTemplateRenderStatus(ui::Layout *layout, bContext *C, PointerRNA *space_ptr)
{
  const SpaceImage *sima = static_cast<const SpaceImage *>(space_ptr->data);
  Scene *scene = sima->iuser_scene;
  if (scene == nullptr) {
    return;
  }
  const wmWindowManager *wm = CTX_wm_manager(C);

  /* Popover with the name of the displayed render slot, or the preview scale when composited or
   * sequenced interactively. */
  const ImageRenderStatus status = ED_space_image_render_status(wm, sima);
  const int slot_index = BKE_render_slot_active_index(scene);
  const RenderSlot *render_slot = BKE_render_slot_get(scene, slot_index);
  const bool is_animation_slot = BKE_render_slot_is_animation(scene, slot_index);
  const bool is_snapshot = render_slot && (render_slot->flag & RENDER_SLOT_SNAPSHOT);
  std::string label;
  if (status.quality == ImageRenderStatus::Quality::Preview) {
    label = status.preview_percentage ?
                fmt::format(fmt::runtime(IFACE_("Preview {}%")), status.preview_percentage) :
                IFACE_("Preview");
  }
  else {
    label = BKE_render_slot_short_name(scene, slot_index);
  }

  const int icon = is_snapshot       ? ICON_RENDER_SNAPSHOT :
                   is_animation_slot ? ICON_RENDER_ANIMATION :
                                       ICON_RENDER_STILL;
  ui::Button *but = layout->popover(C, "IMAGE_PT_render_status", label, icon);
  if (but) {
    button_func_tooltip_set(but, render_status_tooltip_func, nullptr, nullptr);
  }
}

/** \} */

}  // namespace blender
