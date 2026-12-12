/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 *
 * Render slots of a scene, shown in the Render Viewer: the last render, previous renders from new
 * to old, then snapshots from old to new. They are runtime data, see #bke::RenderSlots.
 *
 * The renderer holds the result of the last render. Other still renders are cached in files in
 * the session temporary directory, and read while displayed.
 */

#include <string>

namespace blender {

struct Image;
struct RenderResult;
struct RenderSlot;
struct Render;
struct Scene;

/** Add the last render slot if missing. */
void BKE_render_slots_ensure(Scene *scene);
int BKE_render_slots_num(const Scene *scene);

RenderSlot *BKE_render_slot_get(Scene *scene, int slot);
/** Name of \a slot for compact labels, for example "Previous 2" for "Previous Render 2". */
std::string BKE_render_slot_short_name(Scene *scene, int slot);

/** Displayed render slot. */
int BKE_render_slot_active_index(const Scene *scene);
/** Display \a slot. A cached slot is read from its file, others are freed from memory. */
void BKE_render_slot_set_active(Scene *scene, int slot);

/** Test if the renderer holds the result of \a slot, as it was rendered last. */
bool BKE_render_slot_in_renderer(const Scene *scene, int slot);
/** Test if \a slot has a render result: in the renderer, in memory or in a cache file. */
bool BKE_render_slot_has_result(Scene *scene, int slot);

/**
 * Call before rendering, to render into a new slot and display it. The last render is moved out of
 * the renderer into a cache file, unless it is not kept. This file is written on the main thread,
 * delaying the start of the render.
 */
void BKE_render_slots_begin_render(Scene *scene);

/** Remove previous render slots beyond the number to keep, after changing it. */
void BKE_render_slots_keep_previous_update(Scene *scene);

/** Test if \a slot is a last or previous render with a result, to save as snapshot. */
bool BKE_render_slot_can_snapshot(Scene *scene, int slot);
/**
 * Save the render of the last or a previous render slot as snapshot, kept regardless of the
 * number of previous renders to keep. A previous render slot becomes the snapshot, the render of
 * the last render slot is copied into a new one.
 *
 * \param composite: Image with the composite to save instead of the one in the render result,
 * for example the output of interactive compositing.
 */
bool BKE_render_slot_snapshot(Scene *scene, int slot, Image *composite = nullptr);
/**
 * Add an empty snapshot slot, for Python API compatibility. Rendering while it is displayed
 * renders into it.
 */
RenderSlot *BKE_render_slot_new_snapshot(Scene *scene, const char *name);
/** Remove a previous render or snapshot slot and its cache file. */
bool BKE_render_slot_remove(Scene *scene, int slot);
/** Clear the render result of a slot, keeping the slot. */
bool BKE_render_slot_clear(Scene *scene, int slot);

namespace bke {

/**
 * Render result of a render slot while in scope. The result of the renderer is locked for
 * reading, others are referenced.
 */
class RenderSlotResult {
  Render *re_ = nullptr;
  RenderResult *rr_ = nullptr;

 public:
  RenderSlotResult(Scene &scene, int slot);
  ~RenderSlotResult();
  RenderSlotResult(const RenderSlotResult &) = delete;
  RenderSlotResult &operator=(const RenderSlotResult &) = delete;

  const RenderResult *get() const
  {
    return rr_;
  }
};

}  // namespace bke

}  // namespace blender
