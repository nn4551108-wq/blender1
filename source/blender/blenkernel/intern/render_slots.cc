/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <atomic>
#include <fmt/format.h>
#include <optional>

#include "BLI_fileops.hh"
#include "BLI_listbase.hh"
#include "BLI_path_utils.hh"
#include "BLI_string.hh"
#include "BLI_string_utf8.hh"
#include "BLI_threads.hh"

#include "BLT_translation.hh"

#include "CLG_log.h"

#include "DNA_image_types.h"
#include "DNA_scene_types.h"

#include "BKE_appdir.hh"
#include "BKE_global.hh"
#include "BKE_image.hh"
#include "BKE_image_format.hh"
#include "BKE_image_save.hh"
#include "BKE_render_slots.hh"
#include "BKE_scene_runtime.hh"

#include "IMB_imbuf.hh"
#include "IMB_imbuf_types.hh"

#include "RE_pipeline.h"

namespace blender {

static CLG_LogRef LOG = {"render.slots"};

static ListBaseT<RenderSlot> &slots_list(Scene *scene)
{
  return scene->runtime->render_slots.list;
}

static const ListBaseT<RenderSlot> &slots_list(const Scene *scene)
{
  return scene->runtime->render_slots.list;
}

static int slot_index(Scene *scene, const RenderSlot *slot)
{
  return BLI_findindex(&slots_list(scene), slot);
}

static RenderSlot *slot_find_flag(Scene *scene, const int flag)
{
  for (RenderSlot &slot : slots_list(scene)) {
    if (slot.flag & flag) {
      return &slot;
    }
  }
  return nullptr;
}

/* Last render slot, always first unless missing. */
static RenderSlot *slot_last_render(Scene *scene)
{
  RenderSlot *slot = slots_list(scene).first();
  return (slot && !(slot->flag & (RENDER_SLOT_ANIMATION | RENDER_SLOT_SNAPSHOT))) ? slot : nullptr;
}

/* -------------------------------------------------------------------- */
/** \name Cache Files
 * \{ */

static void slot_cache_filepath(const RenderSlot &slot, MutableCStr r_filepath)
{
  char filename[32];
  SNPRINTF(filename, "%d.exr", slot.cache_id);
  BLI_path_join(r_filepath, BKE_tempdir_session(), "render_slots", filename);
}

/* Unique in the session, as files of scenes that were freed may remain until undo. */
static int cache_id_new()
{
  static std::atomic<int> last_cache_id = 0;
  return ++last_cache_id;
}

/* Write the render result to a new cache file of the slot. */
static void slot_cache_write(RenderSlot &slot, const RenderResult &rr)
{
  /* Nothing to write for a render cancelled before it had pixels. */
  if (rr.rectx <= 0 || rr.recty <= 0 || (!rr.passes_allocated && !rr.layers.is_empty())) {
    return;
  }

  slot.cache_id = cache_id_new();

  char filepath[FILE_MAX];
  slot_cache_filepath(slot, filepath);
  BLI_file_ensure_parent_dir_exists(filepath);

  ImageFormatData format;
  BKE_image_format_init_render_cache(&format);
  const bool ok = BKE_image_render_write_exr(nullptr, &rr, filepath, &format, false, nullptr, -1);
  BKE_image_format_free(&format);
  if (!ok) {
    CLOG_WARN(&LOG, "Failed to write render slot cache \"%s\"", filepath);
    return;
  }

  slot.flag |= RENDER_SLOT_CACHED;
  SET_FLAG_FROM_TEST(slot.flag, rr.cancelled, RENDER_SLOT_CANCELLED);
  slot.cache_frame = rr.framenr;
  slot.cache_progress = rr.cancelled_progress;
}

/* Copy the cache file of the slot to a new cache file of another slot. */
static void slot_cache_copy(const RenderSlot &src, RenderSlot &dst)
{
  char src_filepath[FILE_MAX];
  slot_cache_filepath(src, src_filepath);

  dst.cache_id = cache_id_new();
  char dst_filepath[FILE_MAX];
  slot_cache_filepath(dst, dst_filepath);

  if (BLI_copy(src_filepath, dst_filepath) != 0) {
    CLOG_WARN(&LOG, "Failed to copy render slot cache \"%s\"", src_filepath);
    return;
  }

  dst.flag |= src.flag & (RENDER_SLOT_CACHED | RENDER_SLOT_CANCELLED);
  dst.cache_frame = src.cache_frame;
  dst.cache_progress = src.cache_progress;
}

/* Read the cache file of the slot, if not in memory already. */
static void slot_cache_read(RenderSlot &slot)
{
  if (slot.render || !(slot.flag & RENDER_SLOT_CACHED)) {
    return;
  }

  char filepath[FILE_MAX];
  slot_cache_filepath(slot, filepath);
  slot.render = RE_ReadRenderResultEXR(filepath, slot.cache_frame);
  if (slot.render == nullptr) {
    CLOG_WARN(&LOG, "Failed to read render slot cache \"%s\"", filepath);
    return;
  }

  slot.render->cancelled = (slot.flag & RENDER_SLOT_CANCELLED) != 0;
  slot.render->cancelled_progress = slot.cache_progress;
}

/* Free the render result of the slot, and delete its cache file. */
static void slot_free_data(RenderSlot &slot)
{
  if (slot.render) {
    RE_FreeRenderResult(slot.render);
    slot.render = nullptr;
  }

  if (slot.flag & RENDER_SLOT_CACHED) {
    char filepath[FILE_MAX];
    slot_cache_filepath(slot, filepath);
    BLI_delete(filepath, false, false);
    slot.flag &= ~(RENDER_SLOT_CACHED | RENDER_SLOT_CANCELLED);
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Slots
 * \{ */

bke::RenderSlots::~RenderSlots()
{
  for (RenderSlot &slot : this->list) {
    slot_free_data(slot);
  }
  this->list.free_no_destruct();
}

/* Add a last render slot, making the previous one the newest previous render. */
static RenderSlot *slot_still_add(Scene *scene)
{
  RenderSlot *slot = MEM_new<RenderSlot>("Render Slot");

  bke::RenderSlots &slots = scene->runtime->render_slots;
  if (!slots.list.is_empty()) {
    slots.active++;
  }
  BLI_addhead(&slots.list, slot);
  return slot;
}

/* Make the slot a snapshot, moving it after the other snapshots. It gets a unique name like
 * "Snapshot 3" if none is given. */
static void slot_make_snapshot(Scene *scene, RenderSlot *slot, const char *name)
{
  RenderSlot *active_slot = BKE_render_slot_get(scene, BKE_render_slot_active_index(scene));

  slot->flag |= RENDER_SLOT_SNAPSHOT;
  if (name && name[0]) {
    STRNCPY_UTF8(slot->name, name);
  }
  else {
    for (int number = 1;; number++) {
      char unique_name[sizeof(slot->name)];
      SNPRINTF_UTF8(unique_name, "%s %d", DATA_("Snapshot"), number);
      if (!BLI_findstring(&slots_list(scene), unique_name, offsetof(RenderSlot, name))) {
        STRNCPY_UTF8(slot->name, unique_name);
        break;
      }
    }
  }

  BLI_remlink(&slots_list(scene), slot);
  BLI_insertlinkbefore(&slots_list(scene), slot_find_flag(scene, RENDER_SLOT_ANIMATION), slot);

  scene->runtime->render_slots.active = slot_index(scene, active_slot);
}

/* Add a snapshot slot after the other snapshots. */
static RenderSlot *slot_snapshot_add(Scene *scene, const char *name)
{
  RenderSlot *slot = MEM_new<RenderSlot>("Render Slot");
  BLI_addtail(&slots_list(scene), slot);
  slot_make_snapshot(scene, slot, name);
  return slot;
}

/* Name of a previous render slot, for example "Previous Render 2", or "Previous 2" if short.
 * Numbered only when keeping more than one. */
static std::string slot_previous_name(const Scene *scene, const int number, const bool short_name)
{
  const char *name = short_name ? DATA_("Previous") : DATA_("Previous Render");
  if (scene->render_keep_previous <= 1) {
    return name;
  }
  return fmt::format("{} {}", name, number);
}

/* Name the last and previous render slots. */
static void slots_update_names(Scene *scene)
{
  int index = 0;
  for (RenderSlot &slot : slots_list(scene)) {
    if (slot.flag & (RENDER_SLOT_ANIMATION | RENDER_SLOT_SNAPSHOT)) {
      continue;
    }

    if (index == 0) {
      STRNCPY_UTF8(slot.name, DATA_("Last Render"));
    }
    else {
      STRNCPY_UTF8(slot.name, slot_previous_name(scene, index, false).c_str());
    }
    index++;
  }
}

void BKE_render_slots_ensure(Scene *scene)
{
  if (slot_last_render(scene) == nullptr) {
    RenderSlot *slot = slot_still_add(scene);
    /* Show a render result that the renderer may have from before. */
    if (slot_find_flag(scene, RENDER_SLOT_IN_RENDERER) == nullptr) {
      slot->flag |= RENDER_SLOT_IN_RENDERER;
    }
  }

  /* The animation slot is last, after the still slots. */
  if (slot_find_flag(scene, RENDER_SLOT_ANIMATION) == nullptr) {
    RenderSlot *slot = MEM_new<RenderSlot>("Animation Render Slot");
    STRNCPY_UTF8(slot->name, DATA_("Animation Output"));
    slot->flag |= RENDER_SLOT_ANIMATION;
    BLI_addtail(&slots_list(scene), slot);
  }

  slots_update_names(scene);
}

int BKE_render_slots_num(const Scene *scene)
{
  return slots_list(scene).count();
}

RenderSlot *BKE_render_slot_get(Scene *scene, const int slot)
{
  return static_cast<RenderSlot *>(BLI_findlink(&slots_list(scene), slot));
}

int BKE_render_slot_active_index(const Scene *scene)
{
  return scene->runtime->render_slots.active;
}

void BKE_render_slot_set_active(Scene *scene, const int slot)
{
  scene->runtime->render_slots.active = slot;
  scene->render_slot_show_animation = BKE_render_slot_is_animation(scene, slot);

  /* Only the displayed cached slot is in memory. */
  for (const auto [index, render_slot] : slots_list(scene).enumerate()) {
    if (!(render_slot.flag & RENDER_SLOT_CACHED)) {
      continue;
    }
    if (index == slot) {
      slot_cache_read(render_slot);
    }
    else if (render_slot.render) {
      RE_FreeRenderResult(render_slot.render);
      render_slot.render = nullptr;
    }
  }

  /* Composited frames may have used another slot. */
  scene->runtime->compositor.cache.clear_frames();
}

void BKE_render_slot_set_active_animation(Scene *scene)
{
  BKE_render_slots_ensure(scene);
  BKE_render_slot_set_active(scene,
                             slot_index(scene, slot_find_flag(scene, RENDER_SLOT_ANIMATION)));
}

static bool slot_has_flag(const Scene *scene, const int slot, const int flag)
{
  const RenderSlot *render_slot = static_cast<const RenderSlot *>(
      BLI_findlink(&slots_list(scene), slot));
  return render_slot && (render_slot->flag & flag);
}

std::string BKE_render_slot_short_name(Scene *scene, const int slot)
{
  const RenderSlot *render_slot = BKE_render_slot_get(scene, slot);
  if (render_slot == nullptr) {
    return "";
  }
  if (render_slot->flag & RENDER_SLOT_ANIMATION) {
    return DATA_("Output");
  }

  /* Number of the previous render, counting the last render as 0. */
  int number = 0;
  for (const RenderSlot &other : slots_list(scene)) {
    if (&other == render_slot) {
      break;
    }
    if (!(other.flag & (RENDER_SLOT_ANIMATION | RENDER_SLOT_SNAPSHOT))) {
      number++;
    }
  }

  const bool is_previous = number > 0 &&
                           !(render_slot->flag & (RENDER_SLOT_ANIMATION | RENDER_SLOT_SNAPSHOT));
  return is_previous ? slot_previous_name(scene, number, true) : render_slot->name;
}

bool BKE_render_slot_is_animation(const Scene *scene, const int slot)
{
  return slot_has_flag(scene, slot, RENDER_SLOT_ANIMATION);
}

bool BKE_render_slot_in_renderer(const Scene *scene, const int slot)
{
  return slot_has_flag(scene, slot, RENDER_SLOT_IN_RENDERER);
}

bool BKE_render_slot_has_result(Scene *scene, const int slot)
{
  const RenderSlot *render_slot = BKE_render_slot_get(scene, slot);
  if (render_slot == nullptr) {
    return false;
  }
  if (render_slot->render || (render_slot->flag & (RENDER_SLOT_ANIMATION | RENDER_SLOT_CACHED))) {
    return true;
  }
  const bke::RenderSlotResult result(*scene, slot);
  return result.get() != nullptr;
}

std::optional<int> BKE_render_slot_frame(Scene *scene, const int slot)
{
  const RenderSlot *render_slot = BKE_render_slot_get(scene, slot);
  if (render_slot && (render_slot->flag & RENDER_SLOT_CACHED)) {
    return render_slot->cache_frame;
  }
  const bke::RenderSlotResult result(*scene, slot);
  return result.get() ? std::optional<int>(result.get()->framenr) : std::nullopt;
}

/* Remove a slot other than the animation slot. Its render result is removed from the renderer if
 * it is in there. */
static void slot_remove(Scene *scene, RenderSlot *slot)
{
  RenderSlot *animation_slot = slot_find_flag(scene, RENDER_SLOT_ANIMATION);
  RenderSlot *active_slot = BKE_render_slot_get(scene, BKE_render_slot_active_index(scene));

  /* The renderer then holds the frame the animation slot has in memory, if any. */
  if (slot->flag & RENDER_SLOT_IN_RENDERER) {
    Render *re = RE_GetSceneRender(scene);
    RE_ClearResult(re);
    if (animation_slot) {
      RE_SwapResult(re, &animation_slot->render);
      animation_slot->flag |= RENDER_SLOT_IN_RENDERER;
    }
  }

  /* Display the next older still slot, or else the newer one. */
  if (slot == active_slot) {
    active_slot = (slot->next && slot->next != animation_slot) ? slot->next : slot->prev;
  }

  BLI_remlink(&slots_list(scene), slot);
  slot_free_data(*slot);
  MEM_delete(slot);

  BKE_render_slots_ensure(scene);
  if (active_slot == nullptr) {
    active_slot = slot_last_render(scene);
  }
  BKE_render_slot_set_active(scene, slot_index(scene, active_slot));
}

/* Remove previous render slots beyond the number to keep. */
static void slots_prune(Scene *scene)
{
  int num_previous = -1;
  for (RenderSlot *slot = slots_list(scene).first(), *next; slot; slot = next) {
    next = slot->next;
    if (slot->flag & (RENDER_SLOT_ANIMATION | RENDER_SLOT_SNAPSHOT)) {
      continue;
    }
    if (num_previous++ < scene->render_keep_previous) {
      continue;
    }
    slot_remove(scene, slot);
  }
}

/* Slot to render a still into: an empty displayed snapshot, an empty last render slot like the one
 * of a newly loaded file, or else a new last render slot. */
static RenderSlot *slot_for_still_render(Scene *scene)
{
  const int active_index = BKE_render_slot_active_index(scene);
  RenderSlot *active = BKE_render_slot_get(scene, active_index);
  if (active && (active->flag & RENDER_SLOT_SNAPSHOT) &&
      !BKE_render_slot_has_result(scene, active_index))
  {
    return active;
  }

  RenderSlot *last_render = slot_last_render(scene);
  if (!BKE_render_slot_has_result(scene, slot_index(scene, last_render))) {
    return last_render;
  }

  return slot_still_add(scene);
}

void BKE_render_slots_begin_render(Scene *scene, const bool is_animation)
{
  BKE_render_slots_ensure(scene);

  Render *re = RE_GetSceneRender(scene);
  RenderSlot *animation_slot = slot_find_flag(scene, RENDER_SLOT_ANIMATION);
  RenderSlot *last_slot = slot_find_flag(scene, RENDER_SLOT_IN_RENDERER);

  /* A frame of a previous animation render is replaced. */
  if (animation_slot->render && (is_animation || last_slot == animation_slot)) {
    RE_FreeRenderResult(animation_slot->render);
    animation_slot->render = nullptr;
  }

  /* Move the last render out of the renderer: the animation slot keeps its frame in memory, a
   * still render is written to a cache file. The new render replaces it in the renderer.
   *
   * TODO: The file is written on the main thread, delaying the start of the render. */
  if (last_slot == animation_slot) {
    if (!is_animation) {
      RE_SwapResult(re, &animation_slot->render);
    }
  }
  else if (last_slot) {
    /* An animation render keeps the newest still render. */
    const bool keep = is_animation || (last_slot->flag & RENDER_SLOT_SNAPSHOT) ||
                      scene->render_keep_previous > 0;
    const RenderResult *rr = RE_AcquireResultRead(re);
    if (rr && keep) {
      slot_cache_write(*last_slot, *rr);
    }
    RE_ReleaseResult(re);
  }
  if (last_slot) {
    last_slot->flag &= ~RENDER_SLOT_IN_RENDERER;
  }

  /* Render into the animation slot or a still slot. */
  RenderSlot *target_slot = is_animation ? animation_slot : slot_for_still_render(scene);
  target_slot->flag |= RENDER_SLOT_IN_RENDERER;
  BKE_render_slot_set_active(scene, slot_index(scene, target_slot));

  /* The new render has the final composite. */
  scene->runtime->compositor.edited_since_render = false;

  slots_prune(scene);
  slots_update_names(scene);
}

void BKE_render_slots_keep_previous_update(Scene *scene)
{
  BKE_render_slots_ensure(scene);
  slots_prune(scene);
  slots_update_names(scene);
}

bool BKE_render_slot_can_snapshot(Scene *scene, const int slot)
{
  const RenderSlot *render_slot = BKE_render_slot_get(scene, slot);
  if (render_slot == nullptr ||
      (render_slot->flag & (RENDER_SLOT_ANIMATION | RENDER_SLOT_SNAPSHOT)))
  {
    return false;
  }

  /* Not while rendering into it. */
  if ((render_slot->flag & RENDER_SLOT_IN_RENDERER) && G.is_rendering) {
    return false;
  }

  return BKE_render_slot_has_result(scene, slot);
}

/* Copy of the composite in \a image for a view, at the size of the render result. */
static ImBuf *composite_view_copy(Image &image, const int view, const RenderResult &rr)
{
  ImageUser iuser = {};
  iuser.view = view;

  /* The compositor may be writing the image. */
  BLI_thread_lock(LOCK_DRAW_IMAGE);
  void *lock;
  ImBuf *ibuf = BKE_image_acquire_ibuf(&image, &iuser, &lock);
  ImBuf *copy = (ibuf && ibuf->float_buffer.data) ? IMB_dupImBuf(ibuf) : nullptr;
  BKE_image_release_ibuf(&image, ibuf, lock);
  BLI_thread_unlock(LOCK_DRAW_IMAGE);

  /* Composited at the preview scale. */
  if (copy && (copy->x != rr.rectx || copy->y != rr.recty)) {
    IMB_scale(copy, int2(rr.rectx, rr.recty), IMBScaleFilter::Bilinear);
  }
  return copy;
}

/* Write the render result to a new cache file of the slot, with the composite from \a composite
 * if given. */
static void slot_cache_write_with_composite(RenderSlot &slot, RenderResult &rr, Image *composite)
{
  if (composite == nullptr) {
    slot_cache_write(slot, rr);
    return;
  }

  /* Temporarily replace the composite of each view, keeping the original to restore. The render
   * may have no composite, for example when it had no compositing. */
  Vector<std::optional<ImBuf *>> original_ibufs;
  for (const auto [view, render_view] : rr.views.enumerate()) {
    ImBuf *ibuf = composite_view_copy(*composite, int(view), rr);
    if (ibuf == nullptr) {
      original_ibufs.append(std::nullopt);
      continue;
    }
    original_ibufs.append(render_view.ibuf);
    render_view.ibuf = ibuf;
  }

  /* The composite is only written when the render result has one. */
  const bool have_combined = rr.have_combined;
  rr.have_combined = true;

  slot_cache_write(slot, rr);

  rr.have_combined = have_combined;
  for (const auto [view, render_view] : rr.views.enumerate()) {
    if (!original_ibufs[view]) {
      continue;
    }
    IMB_freeImBuf(render_view.ibuf);
    render_view.ibuf = *original_ibufs[view];
  }
}

bool BKE_render_slot_snapshot(Scene *scene, const int slot, Image *composite)
{
  if (!BKE_render_slot_can_snapshot(scene, slot)) {
    return false;
  }

  /* A previous render becomes the snapshot. */
  RenderSlot &render_slot = *BKE_render_slot_get(scene, slot);
  if (&render_slot != slot_last_render(scene)) {
    slot_make_snapshot(scene, &render_slot, nullptr);
    slots_update_names(scene);
    return true;
  }

  /* The last render is always kept, so copy its render from the renderer or the cache file. */
  RenderSlot *snapshot = slot_snapshot_add(scene, nullptr);
  if (render_slot.flag & RENDER_SLOT_IN_RENDERER) {
    /* Locked for writing, as the composite may be replaced while writing the file. */
    Render *re = RE_GetSceneRender(scene);
    if (RenderResult *rr = RE_AcquireResultWrite(re)) {
      slot_cache_write_with_composite(*snapshot, *rr, composite);
    }
    RE_ReleaseResult(re);
  }
  else if (render_slot.flag & RENDER_SLOT_CACHED) {
    slot_cache_copy(render_slot, *snapshot);
  }

  if (!(snapshot->flag & RENDER_SLOT_CACHED)) {
    slot_remove(scene, snapshot);
    return false;
  }
  return true;
}

RenderSlot *BKE_render_slot_new_snapshot(Scene *scene, const char *name)
{
  BKE_render_slots_ensure(scene);
  return slot_snapshot_add(scene, name);
}

bool BKE_render_slot_remove(Scene *scene, const int slot)
{
  RenderSlot *render_slot = BKE_render_slot_get(scene, slot);
  if (render_slot == nullptr || (render_slot->flag & RENDER_SLOT_ANIMATION) ||
      render_slot == slot_last_render(scene))
  {
    return false;
  }

  /* Don't remove the slot while rendering into it. */
  if ((render_slot->flag & RENDER_SLOT_IN_RENDERER) && G.is_rendering) {
    return false;
  }

  slot_remove(scene, render_slot);
  return true;
}

bool BKE_render_slot_clear(Scene *scene, const int slot)
{
  RenderSlot *render_slot = BKE_render_slot_get(scene, slot);
  if (render_slot == nullptr) {
    return false;
  }

  if (render_slot->flag & RENDER_SLOT_IN_RENDERER) {
    if (G.is_rendering) {
      return false;
    }
    Render *re = RE_GetSceneRender(scene);
    if (!re) {
      return false;
    }
    RE_ClearResult(re);
    return true;
  }

  slot_free_data(*render_slot);
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Render Result
 * \{ */

namespace bke {

RenderSlotResult::RenderSlotResult(Scene &scene, const int slot)
{
  if (BKE_render_slot_in_renderer(&scene, slot)) {
    re_ = RE_GetSceneRender(&scene);
    rr_ = RE_AcquireResultRead(re_);
    return;
  }

  if (RenderSlot *render_slot = BKE_render_slot_get(&scene, slot)) {
    rr_ = render_slot->render;
    if (rr_) {
      RE_ReferenceRenderResult(rr_);
    }
  }
}

RenderSlotResult::~RenderSlotResult()
{
  if (re_) {
    RE_ReleaseResult(re_);
  }
  else if (rr_) {
    RE_FreeRenderResult(rr_);
  }
}

}  // namespace bke

/** \} */

}  // namespace blender
