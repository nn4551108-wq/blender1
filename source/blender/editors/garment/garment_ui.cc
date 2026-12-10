/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Garment properties in the 3D View sidebar. This file does not call Python.
 */

#include "MEM_guardedalloc.h"

#include "DNA_garment_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_space_enums.h"

#include "BLI_listbase.hh"
#include "BLI_string.hh"
#include "BLI_string_utf8.hh"

#include "BLT_translation.hh"

#include "BKE_context.hh"
#include "BKE_garment.hh"
#include "BKE_garment_sew.hh"
#include "BKE_idprop.hh"
#include "BKE_main.hh"
#include "BKE_screen.hh"

#include "RNA_access.hh"

#include "UI_interface.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "ED_garment.hh"

#include "garment_intern.hh"

namespace blender {

static bool garment_panel_poll(const bContext *C, PanelType * /*pt*/)
{
  return CTX_data_scene(C) != nullptr;
}

static int garment_id_int_ui(const ID *id, const char *name)
{
  if (id == nullptr || id->properties == nullptr) {
    return 0;
  }
  IDProperty *prop = IDP_GetPropertyFromGroup(
      const_cast<IDProperty *>(static_cast<const IDProperty *>(id->properties)), name);
  if (prop == nullptr || prop->type != IDP_INT) {
    return 0;
  }
  return prop->data.val;
}

static Object *garment_form_object(const bContext *C)
{
  Main *bmain = CTX_data_main(C);
  if (bmain == nullptr) {
    return nullptr;
  }
  for (Object &object : bmain->objects) {
    if (object.type == OB_MESH && garment_id_int_ui(&object.id, "garment_preview_mesh") == 1) {
      return &object;
    }
  }
  return nullptr;
}

static double garment_id_double_ui(const ID *id, const char *name, double fallback)
{
  if (id == nullptr || id->properties == nullptr) {
    return fallback;
  }
  IDProperty *prop = IDP_GetPropertyFromGroup(
      const_cast<IDProperty *>(static_cast<const IDProperty *>(id->properties)), name);
  if (prop == nullptr || prop->type != IDP_DOUBLE) {
    return fallback;
  }
  return IDP_double_get(prop);
}

static float garment_form_slider = 1.0f;
static int garment_show_seams_ui = 1;
static int garment_board_marks_ui = 1;

static void garment_board_marks_apply(bContext &C)
{
  wmOperatorType *ot = WM_operatortype_find("GARMENT_OT_board_marks", true);
  if (ot == nullptr) {
    return;
  }
  PointerRNA ptr = WM_operator_properties_create_ptr(ot);
  RNA_boolean_set(&ptr, "show", garment_board_marks_ui != 0);
  WM_operator_name_call_ptr(&C, ot, wm::OpCallContext::ExecDefault, &ptr, nullptr);
  WM_operator_properties_free(&ptr);
}

static void garment_form_slider_apply(bContext &C)
{
  wmOperatorType *ot = WM_operatortype_find("GARMENT_OT_form_factor", true);
  if (ot == nullptr) {
    return;
  }
  PointerRNA ptr = WM_operator_properties_create_ptr(ot);
  RNA_float_set(&ptr, "t", garment_form_slider);
  WM_operator_name_call_ptr(&C, ot, wm::OpCallContext::ExecDefault, &ptr, nullptr);
  WM_operator_properties_free(&ptr);
}

static void garment_seam_toggle_apply(bContext &C)
{
  wmOperatorType *ot = WM_operatortype_find("GARMENT_OT_seam_display", true);
  if (ot == nullptr) {
    return;
  }
  PointerRNA ptr = WM_operator_properties_create_ptr(ot);
  RNA_boolean_set(&ptr, "show", garment_show_seams_ui != 0);
  WM_operator_name_call_ptr(&C, ot, wm::OpCallContext::ExecDefault, &ptr, nullptr);
  WM_operator_properties_free(&ptr);
}

static const char *garment_id_string_ui(const ID *id, const char *name)
{
  if (id == nullptr || id->properties == nullptr) {
    return nullptr;
  }
  IDProperty *prop = IDP_GetPropertyFromGroup(
      const_cast<IDProperty *>(static_cast<const IDProperty *>(id->properties)), name);
  if (prop == nullptr || prop->type != IDP_STRING) {
    return nullptr;
  }
  return IDP_string_get(prop);
}

static double garment_panel_ease(const bContext *C, bool &r_have)
{
  r_have = false;
  const Object *preview = garment_form_object(C);
  if (preview != nullptr && preview->id.properties != nullptr) {
    IDProperty *prop = IDP_GetPropertyFromGroup(
        const_cast<IDProperty *>(static_cast<const IDProperty *>(preview->id.properties)),
        "garment_pattern_ease_mm");
    if (prop != nullptr && prop->type == IDP_DOUBLE) {
      r_have = true;
      return IDP_double_get(prop);
    }
  }
  const Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    return 0.0;
  }
  double ease = 0.0;
  for (const GarmentSeam &seam : scene->garment->seams) {
    const double value = seam.designed_ease_mm < 0.0 ? -seam.designed_ease_mm :
                                                       seam.designed_ease_mm;
    if (!r_have || value > ease) {
      ease = value;
    }
    r_have = true;
  }
  return ease;
}

static int garment_scene_int(const Scene *scene, const char *name, int fallback)
{
  if (scene == nullptr || scene->id.properties == nullptr) {
    return fallback;
  }
  IDProperty *prop = IDP_GetPropertyFromGroup(scene->id.properties, name);
  if (prop == nullptr || prop->type != IDP_INT) {
    return fallback;
  }
  return prop->data.val;
}

/**
 * The sewing tools, and the seams sewn with a length difference still to settle: each lists
 * its two side lengths and offers to store the difference as ease or keep it as an error.
 */
static void garment_panel_sewing(const bContext *C, ui::Layout &col)
{
  Scene *scene = CTX_data_scene(C);
  ui::Layout &row = col.row(true);
  PointerRNA sew = row.op("GARMENT_OT_sew", IFACE_("线段缝合"), ICON_NONE);
  RNA_enum_set(&sew, "mode", 0);
  sew = row.op("GARMENT_OT_sew", IFACE_("自由缝合"), ICON_NONE);
  RNA_enum_set(&sew, "mode", 1);
  row.op("GARMENT_OT_seam_edit", IFACE_("编辑缝合"), ICON_NONE);
  if (scene == nullptr || scene->garment == nullptr) {
    return;
  }
  GarmentDocument *document = scene->garment;
  bool any = false;
  for (const GarmentSeam &seam : document->seams) {
    any |= (seam.flags & GARMENT_SEAM_PENDING) != 0;
  }
  if (!any) {
    return;
  }
  Vector<GarmentSketchHold> held;
  garment_bind_sketches(document, held);
  for (const GarmentSeam &seam : document->seams) {
    if ((seam.flags & GARMENT_SEAM_PENDING) == 0) {
      continue;
    }
    Vector<GarmentSeamSpan> sides[2];
    for (const int side : {0, 1}) {
      for (const GarmentSeamInterval &interval : side == 0 ? seam.side_a : seam.side_b) {
        GarmentSeamSpan span;
        span.piece_id = interval.piece_id;
        span.entity_uid = interval.entity_uid;
        span.interval_start = interval.interval_start;
        span.interval_end = interval.interval_end;
        span.direction = interval.direction;
        sides[side].append(span);
      }
    }
    const double a = BKE_garment_spans_length(document, sides[0]);
    const double b = BKE_garment_spans_length(document, sides[1]);
    char line[160];
    SNPRINTF(line, IFACE_("缝 %d 待定：A %.1f / B %.1f / 差 %+.1f mm"), seam.id, a, b, a - b);
    col.label(line, ICON_ERROR);
    ui::Layout &choice = col.row(true);
    PointerRNA ease = choice.op("GARMENT_OT_seam_resolve", IFACE_("设为吃势"), ICON_NONE);
    RNA_int_set(&ease, "seam_id", seam.id);
    RNA_boolean_set(&ease, "as_ease", true);
    PointerRNA keep = choice.op("GARMENT_OT_seam_resolve", IFACE_("保留为误差"), ICON_NONE);
    RNA_int_set(&keep, "seam_id", seam.id);
    RNA_boolean_set(&keep, "as_ease", false);
  }
  garment_unbind_sketches(document, held);
}

static int garment_board_zones_ui = 1;

static void garment_board_zones_apply(bContext &C)
{
  wmOperatorType *ot = WM_operatortype_find("GARMENT_OT_board_zones", true);
  if (ot == nullptr) {
    return;
  }
  PointerRNA ptr = WM_operator_properties_create_ptr(ot);
  RNA_boolean_set(&ptr, "show", garment_board_zones_ui != 0);
  WM_operator_name_call_ptr(&C, ot, wm::OpCallContext::ExecDefault, &ptr, nullptr);
  WM_operator_properties_free(&ptr);
}

/** The zones toggle, parts from zones, and each piece with its body part. */
static void garment_panel_zones(const bContext *C, ui::Layout &col)
{
  const Scene *scene = CTX_data_scene(C);
  garment_board_zones_ui = garment_scene_int(scene, GARMENT_SHOW_ZONES_PROP, 1);
  ui::Layout &row = col.row(true);
  ui::Block *block = row.block();
  ui::block_layout_set_current(block, &row);
  ui::Button *but = ui::uiDefButV(block,
                                  ui::ButtonType::Checkbox,
                                  IFACE_("人体分区"),
                                  0,
                                  0,
                                  short(UI_UNIT_X * 8),
                                  short(UI_UNIT_Y),
                                  &garment_board_zones_ui,
                                  0.0f,
                                  1.0f,
                                  IFACE_("Board zones and avatar silhouettes"));
  ui::button_flag_disable(but, ui::BUT_UNDO);
  ui::button_func_set(but, [](bContext &C) { garment_board_zones_apply(C); });
  row.op("GARMENT_OT_parts_from_zones", IFACE_("按分区定部位"), ICON_NONE);
  if (scene == nullptr || scene->garment == nullptr) {
    return;
  }
  for (const GarmentPiece &piece : scene->garment->pieces) {
    char line[128];
    SNPRINTF(line, "%s：%s", piece.name, garment_body_part_label(piece.body_part));
    col.label(line, ICON_NONE);
  }
}

static void garment_panel_draw(const bContext *C, Panel *panel)
{
  Scene *scene = CTX_data_scene(C);
  ui::Layout &col = panel->layout->column(false);
  /* Board and avatar stay visible together. These only move the view. */
  ui::Layout &frame_row = col.row(true);
  PointerRNA frame = frame_row.op("GARMENT_OT_view_frame", IFACE_("全部"), ICON_NONE);
  RNA_enum_set(&frame, "target", 0);
  frame = frame_row.op("GARMENT_OT_view_frame", IFACE_("纸样"), ICON_NONE);
  RNA_enum_set(&frame, "target", 1);
  frame = frame_row.op("GARMENT_OT_view_frame", IFACE_("人模"), ICON_NONE);
  RNA_enum_set(&frame, "target", 2);
  ui::Layout &workspace_row = col.row(true);
  workspace_row.op("GARMENT_OT_avatar_set", IFACE_("设为人模"), ICON_NONE);
  workspace_row.op("GARMENT_OT_avatar_build", IFACE_("生成人模"), ICON_NONE);
  workspace_row.op("GARMENT_OT_workspace_layout", IFACE_("排布"), ICON_NONE);
  ui::Layout &tee_row = col.row(true);
  tee_row.op("GARMENT_OT_tee_create", IFACE_("T 恤原型"), ICON_NONE);
  PointerRNA avatar_tee = tee_row.op("GARMENT_OT_tee_create", IFACE_("人模围度起版"), ICON_NONE);
  RNA_boolean_set(&avatar_tee, "use_avatar_measurements", true);
  tee_row.op("GARMENT_OT_tee_check", IFACE_("规则检查"), ICON_NONE);
  ui::Layout &solver_row = col.row(true);
  PointerRNA solver = solver_row.op("GARMENT_OT_dynamics", IFACE_("牛顿"), ICON_NONE);
  RNA_enum_set(&solver, "solver", 1);
  solver = solver_row.op("GARMENT_OT_dynamics", IFACE_("XPBD"), ICON_NONE);
  RNA_enum_set(&solver, "solver", 2);
  solver = solver_row.op("GARMENT_OT_dynamics", IFACE_("投影"), ICON_NONE);
  RNA_enum_set(&solver, "solver", 3);
  ui::Layout &level_row = col.row(true);
  PointerRNA level = level_row.op("GARMENT_OT_build_mesh", IFACE_("初始化"), ICON_NONE);
  RNA_enum_set(&level, "level", 0);
  level = level_row.op("GARMENT_OT_build_mesh", IFACE_("粗仿"), ICON_NONE);
  RNA_enum_set(&level, "level", 1);
  level = level_row.op("GARMENT_OT_build_mesh", IFACE_("细仿"), ICON_NONE);
  RNA_enum_set(&level, "level", 2);
  if (WM_jobs_progress_test(CTX_wm_manager(C), scene, WM_JOB_TYPE_GARMENT_SOLVE)) {
    col.op("GARMENT_OT_solve_stop", IFACE_("停止求解"), ICON_CANCEL);
  }
  col.op("GARMENT_OT_resew", IFACE_("重解此缝"), ICON_NONE);
  col.op("GARMENT_OT_arrangement", IFACE_("三维安排"), ICON_NONE);
  col.op("GARMENT_OT_arrangement_from_placement", IFACE_("从摆片导入安排"), ICON_NONE);
  ui::Layout &arrange_row = col.row(true);
  PointerRNA reset_board = arrange_row.op(
      "GARMENT_OT_arrangement_reset", IFACE_("重置纸样"), ICON_NONE);
  RNA_enum_set(&reset_board, "target", 0);
  PointerRNA reset_body = arrange_row.op(
      "GARMENT_OT_arrangement_reset", IFACE_("重置穿着"), ICON_NONE);
  RNA_enum_set(&reset_body, "target", 1);
  col.op("GARMENT_OT_arrange", IFACE_("拖动摆片"), ICON_NONE);
  Object *preview = garment_form_object(C);
  if (preview != nullptr && garment_id_int_ui(&preview->id, "garment_form_count") >= 2) {
    garment_form_slider = float(garment_id_double_ui(&preview->id, "garment_form_t", 1.0));
    ui::Layout &form_row = col.row(true);
    ui::Block *block = form_row.block();
    ui::block_layout_set_current(block, &form_row);
    ui::Button *but = ui::uiDefButV(block,
                                    ui::ButtonType::NumSlider,
                                    IFACE_("成形量"),
                                    0,
                                    0,
                                    short(UI_UNIT_X * 8),
                                    short(UI_UNIT_Y),
                                    &garment_form_slider,
                                    0.0f,
                                    1.0f,
                                    IFACE_("Sew progress. Selects a stored solve"));
    ui::button_flag_disable(but, ui::BUT_UNDO);
    ui::button_func_set(but, [](bContext &C) { garment_form_slider_apply(C); });
  }
  garment_show_seams_ui = garment_scene_int(scene, "garment_show_seams", 1);
  ui::Layout &seam_row = col.row(true);
  ui::Block *seam_block = seam_row.block();
  ui::block_layout_set_current(seam_block, &seam_row);
  ui::Button *seam_but = ui::uiDefButV(seam_block,
                                       ui::ButtonType::Checkbox,
                                       IFACE_("缝线"),
                                       0,
                                       0,
                                       short(UI_UNIT_X * 8),
                                       short(UI_UNIT_Y),
                                       &garment_show_seams_ui,
                                       0.0f,
                                       1.0f,
                                       IFACE_("Sewn boundary"));
  ui::button_flag_disable(seam_but, ui::BUT_UNDO);
  ui::button_func_set(seam_but, [](bContext &C) { garment_seam_toggle_apply(C); });
  garment_board_marks_ui = garment_scene_int(scene, GARMENT_BOARD_MARKS_PROP, 1);
  ui::Button *marks_but = ui::uiDefButV(
      seam_block,
      ui::ButtonType::Checkbox,
      IFACE_("板面标注"),
      0,
      0,
      short(UI_UNIT_X * 8),
      short(UI_UNIT_Y),
      &garment_board_marks_ui,
      0.0f,
      1.0f,
      IFACE_("Seams by colour and direction, notches, grain, cut lines"));
  ui::button_flag_disable(marks_but, ui::BUT_UNDO);
  ui::button_func_set(marks_but, [](bContext &C) { garment_board_marks_apply(C); });
  garment_panel_zones(C, col);
  ui::Layout &pick_row = col.row(true);
  pick_row.op("GARMENT_OT_board_pick", IFACE_("点选查看"), ICON_EYEDROPPER);
  /* Unfolds about the edge picked with 点选查看. */
  pick_row.op("GARMENT_OT_piece_unfold", IFACE_("展开对称"), ICON_MOD_MIRROR);
  /* The picked piece's linked mirror twin, sewn on the other side. */
  pick_row.op("GARMENT_OT_piece_clone", IFACE_("对称克隆"), ICON_DUPLICATE);
  /* The picked edge in detail is in the 检查 sub-panel. */
  ui::Layout &draw_row = col.row(true);
  draw_row.op("GARMENT_OT_board_draw", IFACE_("服装绘制"), ICON_GREASEPENCIL);
  draw_row.op("GARMENT_OT_notch_tool", IFACE_("刀口"), ICON_NONE);
  draw_row.op("GARMENT_OT_allowance_tool", IFACE_("缝份"), ICON_NONE);
  draw_row.op("GARMENT_OT_dart_tool", IFACE_("省"), ICON_NONE);
  draw_row.op("GARMENT_OT_grain_tool", IFACE_("布纹"), ICON_NONE);
  ui::Layout &dxf_row = col.row(true);
  dxf_row.op("GARMENT_OT_import_dxf", IFACE_("导入 DXF"), ICON_IMPORT);
  dxf_row.op("GARMENT_OT_export_dxf", IFACE_("导出 DXF"), ICON_EXPORT);
  garment_panel_sewing(C, col);
  const char *stored = (preview != nullptr) ?
                           garment_id_string_ui(&preview->id, "garment_preview_label") :
                           nullptr;
  col.label((stored != nullptr && stored[0] != '\0') ? stored : "未校准预览", ICON_NONE);
  bool have_ease = false;
  const double ease = garment_panel_ease(C, have_ease);
  if (have_ease) {
    char line[160];
    SNPRINTF(line, IFACE_("吃势 %.3f mm"), ease);
    col.label(line, ICON_NONE);
  }
}

void ED_garment_panels_register()
{
  SpaceType *st = BKE_spacetype_from_id(SPACE_VIEW3D);
  if (st == nullptr) {
    return;
  }
  ARegionType *art = BKE_regiontype_from_id(st, RGN_TYPE_UI);
  if (art == nullptr) {
    return;
  }

  PanelType *pt = MEM_new_zeroed<PanelType>("garment view3d panel");
  STRNCPY_UTF8(pt->idname, "VIEW3D_PT_garment");
  STRNCPY_UTF8(pt->label, N_("Garment"));
  STRNCPY_UTF8(pt->category, "Item");
  STRNCPY_UTF8(pt->translation_context, BLT_I18NCONTEXT_DEFAULT_BPYRNA);
  pt->draw = garment_panel_draw;
  pt->poll = garment_panel_poll;
  BLI_addtail(&art->paneltypes, pt);
  garment_inspect_panel_register(art, pt);

  garment_zones_draw_register();
  garment_arrangement_draw_register();
  garment_draw_tool_register();
  garment_piece_edit_register();
  garment_board_draw_register();
  garment_seam_draw_register();
}

}  // namespace blender
