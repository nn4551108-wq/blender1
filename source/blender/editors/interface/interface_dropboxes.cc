/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edinterface
 */

#include <fmt/format.h>

#include "AS_asset_representation.hh"
#include "AS_remote_library.hh"

#include "BKE_context.hh"
#include "BKE_library.hh"

#include "BLT_translation.hh"

#include "DNA_material_types.h"
#include "DNA_space_types.h"
#include "DNA_workspace_types.h"

#include "MEM_guardedalloc.h"

#include "RNA_access.hh"
#include "RNA_prototypes.hh"

#include "WM_api.hh"

#include "UI_interface.hh"

#include "GPU_immediate.hh"
#include "GPU_state.hh"
#include "GPU_vertex_format.hh"

namespace blender::ui {

/* -------------------------------------------------------------------- */
/** \name View Drag/Drop Callbacks
 * \{ */

static bool view_drop_poll(bContext *C, wmDrag *drag, const wmEvent *event)
{
  const ARegion *region = CTX_wm_region(C);

  std::unique_ptr<DropTargetInterface> drop_target = region_views_find_drop_target_at(region,
                                                                                      event->xy);
  if (!drop_target) {
    return false;
  }

  const char *disabled_info = "";
  const bool can_drop = drop_target->can_drop(*drag, &disabled_info);

  if (disabled_info) {
    drag->drop_state.disabled_info = disabled_info;
  }
  return can_drop;
}

static std::string view_drop_tooltip(bContext *C,
                                     wmDrag *drag,
                                     const int xy[2],
                                     wmDropBox * /*drop*/)
{
  const wmWindow *win = CTX_wm_window(C);
  const ARegion *region = CTX_wm_region(C);
  std::unique_ptr<DropTargetInterface> drop_target = region_views_find_drop_target_at(region, xy);

  if (drop_target == nullptr) {
    return {};
  }

  return drop_target_tooltip(*region, *drop_target, *drag, *win->runtime->eventstate);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Name Drag/Drop Callbacks
 * \{ */

static bool drop_name_poll(bContext *C, wmDrag *drag, const wmEvent * /*event*/)
{
  return button_active_drop_name(C) && ELEM(drag->type, WM_DRAG_ID, WM_DRAG_ASSET);
}

static void drop_name_copy(bContext *C, wmDrag *drag, wmDropBox *drop)
{
  const ID *id = WM_drag_get_local_ID_or_import_from_asset(C, drag, 0);
  if (id) {
    RNA_string_set(drop->ptr, "string", id->name + 2);
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Material Drag/Drop Callbacks
 * \{ */

static bool drop_material_poll(bContext *C, wmDrag *drag, const wmEvent * /*event*/)
{
  PointerRNA mat_slot = CTX_data_pointer_get_type(C, "material_slot", RNA_MaterialSlot);
  if (!mat_slot) {
    return false;
  }
  PointerRNA ob_ptr = CTX_data_pointer_get_type(C, "object", RNA_Object);
  if (!ob_ptr) {
    return false;
  }

  Object *ob = static_cast<Object *>(ob_ptr.data);

  return WM_drag_is_ID_type(drag, ID_MA) && ID_IS_EDITABLE(&ob->id) &&
         !ID_IS_OVERRIDE_LIBRARY(&ob->id);
}

static void drop_material_copy(bContext *C, wmDrag *drag, wmDropBox *drop)
{
  const ID *id = WM_drag_get_local_ID_or_import_from_asset(C, drag, ID_MA);
  if (id) {
    RNA_int_set(drop->ptr, "session_uid", int(id->session_uid));
  }
}

static std::string drop_material_tooltip(bContext *C,
                                         wmDrag *drag,
                                         const int /*xy*/[2],
                                         wmDropBox * /*drop*/)
{
  PointerRNA rna_ptr = CTX_data_pointer_get_type(C, "object", RNA_Object);
  Object *ob = static_cast<Object *>(rna_ptr.data);
  BLI_assert(ob);

  PointerRNA mat_slot = CTX_data_pointer_get_type(C, "material_slot", RNA_MaterialSlot);
  BLI_assert(mat_slot);

  const int target_slot = RNA_int_get(&mat_slot, "slot_index") + 1;

  PointerRNA rna_prev_material = RNA_pointer_get(&mat_slot, "material");
  Material *prev_mat_in_slot = static_cast<Material *>(rna_prev_material.data);
  const std::string dragged_material_name = WM_drag_get_item_name(drag);

  if (prev_mat_in_slot) {
    return fmt::format(fmt::runtime(TIP_("Drop {} on slot {} (replacing {}) of {}")),
                       dragged_material_name,
                       target_slot,
                       prev_mat_in_slot->id.name + 2,
                       ob->id.name + 2);
  }
  if (target_slot == ob->actcol) {
    return fmt::format(fmt::runtime(TIP_("Drop {} on slot {} (active slot) of {}")),
                       dragged_material_name,
                       target_slot,
                       ob->id.name + 2);
  }
  return fmt::format(fmt::runtime(TIP_("Drop {} on slot {} of {}")),
                     dragged_material_name,
                     target_slot,
                     ob->id.name + 2);
}

/** \} */

static void workspace_draw_drop_overlay(bContext *C,
                                        wmWindow *win,
                                        wmDrag * /*drag*/,
                                        const int xy[2])
{
  ARegion *region = CTX_wm_region(C);
  if (!region) {
    return;
  }

  rcti rect;
  wmEvent *event = win->runtime->eventstate;
  if (ui::context_mouse_over_but_get_tab_ID(C, event, rect) == nullptr) {
    return;
  }

  GPUVertFormat *format = immVertexFormat();
  const uint pos_id = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32);

  const bool after = (xy[0] > (rect.xmax + rect.xmin) * 0.5f);
  const float x = after ? rect.xmax : rect.xmin;

  GPU_line_width(2.0f);

  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);

  const uchar color[4] = {255, 255, 255, 255};
  immUniformColor4ubv(color);
  immBegin(GPU_PRIM_LINES, 2);
  immVertex2f(pos_id, x, rect.ymin);
  immVertex2f(pos_id, x, rect.ymax);
  immEnd();

  immUnbindProgram();
}

static std::string workspace_drop_tooltip(bContext *C,
                                          wmDrag *drag,
                                          const int xy[2],
                                          wmDropBox * /*drop*/)
{
  rcti rect;
  wmWindow *win = CTX_wm_window(C);
  WorkSpace *drop_workspace = reinterpret_cast<WorkSpace *>(
      ui::context_mouse_over_but_get_tab_ID(C, win->runtime->eventstate, rect));
  ID *id = drag->ids.first()->id;

  const bool after = (xy[0] > (rect.xmax + rect.xmin) * 0.5);
  if (after) {
    return fmt::format(
        fmt::runtime(TIP_("Move {} after {}")), id->name + 2, drop_workspace->id.name + 2);
  }
  return fmt::format(
      fmt::runtime(TIP_("Move {} before {}")), id->name + 2, drop_workspace->id.name + 2);
}

static bool workspace_drop_poll(bContext *C, wmDrag *drag, const wmEvent * /*event*/)
{
  if (drag->ids.is_empty()) {
    return false;
  }
  ID *id = drag->ids.first()->id;
  if (GS(id->name) != ID_WS) {
    return false;
  }

  wmWindow *win = CTX_wm_window(C);
  rcti rect;
  WorkSpace *drop_workspace = reinterpret_cast<WorkSpace *>(
      ui::context_mouse_over_but_get_tab_ID(C, win->runtime->eventstate, rect));

  if (drop_workspace == nullptr) {
    return false;
  }

  ScrArea *area = CTX_wm_area(C);
  return area && area->spacetype == SPACE_TOPBAR;
}

/* -------------------------------------------------------------------- */
/** \name Add User Interface Drop Boxes
 * \{ */

void dropboxes_ui()
{
  ListBaseT<wmDropBox> *lb = WM_dropboxmap_find("User Interface", SPACE_EMPTY, RGN_TYPE_WINDOW);

  wmDropBox *dropbox = WM_dropbox_add(
      lb, "UI_OT_view_drop", view_drop_poll, nullptr, nullptr, view_drop_tooltip);
  dropbox->on_event_while_hover = region_view_scroll_at_borders;

  WM_dropbox_add(lb,
                 "UI_OT_drop_name",
                 drop_name_poll,
                 drop_name_copy,
                 WM_drag_free_imported_drag_ID,
                 nullptr);
  WM_dropbox_add(lb,
                 "UI_OT_drop_material",
                 drop_material_poll,
                 drop_material_copy,
                 WM_drag_free_imported_drag_ID,
                 drop_material_tooltip);

  dropbox = WM_dropbox_add(
      lb, "WORKSPACE_OT_drop", workspace_drop_poll, nullptr, nullptr, workspace_drop_tooltip);
  dropbox->draw_in_view = workspace_draw_drop_overlay;
}

/** \} */

}  // namespace blender::ui
