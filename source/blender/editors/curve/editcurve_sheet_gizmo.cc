/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * A face push point and the ready point for the shared Sheet Fillet/Chamfer session.
 */

#include "DNA_curve_types.h"
#include "DNA_layer_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_view3d_types.h"
#include "DNA_windowmanager_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_rect.hh"

#include "BKE_context.hh"
#include "BKE_layer.hh"
#include "BKE_unit.hh"
#include "BKE_wm_runtime.hh"

#include "GEO_sheet_query.hh"

#include "BLF_api.hh"
#include "ED_blf_legacy.hh"
#include "BLT_translation.hh"

#include "GPU_immediate.hh"
#include "GPU_immediate_util.hh"
#include "GPU_matrix.hh"
#include "GPU_state.hh"

#include "RNA_access.hh"

#include "UI_resources.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "ED_curve.hh"
#include "ED_gizmo_library.hh"
#include "ED_screen.hh"
#include "ED_view3d.hh"

#include "curve_intern.hh"

namespace blender {

/* -------------------------------------------------------------------- */
/** \name Sheet element handles
 * \{ */

struct SheetHandleGroup {
  /** Out of the selected face: Pull Sheet Face. */
  wmGizmo *pull = nullptr;
  /** One point for all selected physical edges. */
  wmGizmo *fillet = nullptr;
};

/** The active sheet in object mode, or null. */
static Object *sheet_handle_object(const bContext *C)
{
  if (CTX_data_edit_object(C) != nullptr) {
    return nullptr;
  }
  Object *ob = CTX_data_active_object(C);
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr || !ed_sheet_is_body(ob)) {
    return nullptr;
  }
  /* The base, not `Object.base_flag`: that copy is only kept up to date on evaluated objects. */
  const Base *base = CTX_data_active_base(C);
  if (base == nullptr || (base->flag & BASE_SELECTED) == 0) {
    return nullptr;
  }
  if (ID_IS_LINKED(ob) || ID_IS_LINKED(ob->data) || !BLI_listbase_is_empty(&ob->modifiers)) {
    return nullptr;
  }
  if (!ED_curve_sheet_selection_owner_matches(*CTX_data_scene(C), *CTX_data_view_layer(C), *ob)) {
    return nullptr;
  }
  return ob;
}

/** The one selected element in the active domain, or 0 when not exactly one. */
static void sheet_handle_selection(const Curve *cu, const int mode, int &r_face, int &r_edge)
{
  r_face = 0;
  r_edge = 0;
  if (mode == CU_SHEET_SEL_FACE) {
    int faces = 0;
    for (const CurveSheetFace &face : cu->sheet_faces) {
      if (face.flag & CU_SHEET_FACE_SELECT) {
        r_face = face.face_id;
        faces++;
      }
    }
    if (faces != 1) {
      r_face = 0;
    }
  }
  else if (mode == CU_SHEET_SEL_EDGE) {
    ed_sheet_selected_physical_edge_count(cu, &r_edge);
  }
}

static bool sheet_handle_poll(const bContext *C, wmGizmoGroupType * /*gzgt*/)
{
  View3D *v3d = CTX_wm_view3d(C);
  if (v3d == nullptr || (v3d->gizmo_flag & (V3D_GIZMO_HIDE | V3D_GIZMO_HIDE_CONTEXT))) {
    return false;
  }
  Object *ob = sheet_handle_object(C);
  if (ob == nullptr) {
    return false;
  }
  if (ED_curve_sheet_tool_session_active(ob)) {
    return false;
  }
  int face = 0, edge = 0;
  const ToolSettings *tool_settings = CTX_data_tool_settings(C);
  const int mode = tool_settings != nullptr ? tool_settings->sheet_select_mode : CU_SHEET_SEL_FACE;
  sheet_handle_selection(id_cast<const Curve *>(ob->data), mode, face, edge);
  return face != 0 || edge != 0;
}

void ed_sheet_fillet_handle_draw(const bContext * /*C*/,
                                 ARegion *region,
                                 const float co[3],
                                 const float axis[3],
                                 const float distance,
                                 const bool active,
                                 const char *label)
{
  const float3 tip = float3(co) + float3(axis) * distance;
  float2 screen, base;
  if (ED_view3d_project_float_global(region, tip, screen, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK ||
      ED_view3d_project_float_global(region, co, base, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK)
  {
    return;
  }
  const auto old_blend = GPU_blend_get();
  const auto old_depth = GPU_depth_test_get();
  GPU_depth_test(GPU_DEPTH_NONE);
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_matrix_push();
  GPU_matrix_push_projection();
  GPU_matrix_identity_set();
  GPU_matrix_ortho_set(0, region->winx, 0, region->winy, -1, 1);
  const uint pos = GPU_vertformat_attr_add(
      immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  immUniformColor4f(1.0f, 0.78f, 0.08f, 0.7f);
  if (math::distance_squared(base, screen) > 1.0f) {
    immBegin(GPU_PRIM_LINES, 2);
    immVertex2fv(pos, base);
    immVertex2fv(pos, screen);
    immEnd();
  }
  if (active) {
    imm_draw_circle_wire_2d(pos, screen.x, screen.y, 9.0f * UI_SCALE_FAC, 40);
  }
  immUniformColor4f(1.0f, 0.78f, 0.08f, 1.0f);
  imm_draw_circle_fill_2d(pos, screen.x, screen.y, 5.0f * UI_SCALE_FAC, 40);
  immUnbindProgram();
  const int font = BLF_default();
  BLF_size(font, 11.0f * UI_SCALE_FAC);
  BLF_color4f(font, 1.0f, 0.9f, 0.55f, 1.0f);
  BLF_position(font, screen.x + 13.0f * UI_SCALE_FAC, screen.y + 7.0f * UI_SCALE_FAC, 0);
  const char *text = label ? label : IFACE_("Fillet / Chamfer: 0");
  BLF_draw(font, text, strlen(text));
  GPU_matrix_pop_projection();
  GPU_matrix_pop();
  GPU_blend(old_blend);
  GPU_depth_test(old_depth);
}

static void sheet_fillet_point_draw(const bContext *C, wmGizmo *gz)
{
  ed_sheet_fillet_handle_draw(
      C,
      CTX_wm_region(C),
      gz->matrix_basis[3],
      gz->matrix_basis[2],
      0.0f,
      (gz->state & WM_GIZMO_STATE_HIGHLIGHT) != 0,
      STREQ(gz->type->idname, "GIZMO_GT_sheet_face_point") ? IFACE_("Push Face: 0") : nullptr);
}

static int sheet_fillet_point_test_select(bContext *C, wmGizmo *gz, const int mval[2])
{
  float2 screen;
  const float radius = 11.0f * UI_SCALE_FAC;
  return ED_view3d_project_float_global(
             CTX_wm_region(C), gz->matrix_basis[3], screen, V3D_PROJ_TEST_NOP) ==
                     V3D_PROJ_RET_OK &&
                 math::distance_squared(float2(mval[0], mval[1]), screen) <= radius * radius ?
             0 :
             -1;
}

static void GIZMO_GT_sheet_fillet_point(wmGizmoType *gzt)
{
  gzt->idname = "GIZMO_GT_sheet_fillet_point";
  gzt->struct_size = sizeof(wmGizmo);
  gzt->draw = sheet_fillet_point_draw;
  gzt->test_select = sheet_fillet_point_test_select;
}

static void GIZMO_GT_sheet_face_point(wmGizmoType *gzt)
{
  GIZMO_GT_sheet_fillet_point(gzt);
  gzt->idname = "GIZMO_GT_sheet_face_point";
}

static void sheet_handle_setup(const bContext * /*C*/, wmGizmoGroup *gzgroup)
{
  SheetHandleGroup *group = MEM_new<SheetHandleGroup>(__func__);
  group->pull = WM_gizmo_new("GIZMO_GT_sheet_face_point", gzgroup, nullptr);
  group->fillet = WM_gizmo_new("GIZMO_GT_sheet_fillet_point", gzgroup, nullptr);
  gzgroup->customdata = group;
  gzgroup->customdata_free = [](void *data) { MEM_delete(static_cast<SheetHandleGroup *>(data)); };
}

/** Put `gz` at `co` pointing along `dir`, or hide it. */
static void sheet_handle_place(wmGizmo *gz,
                               const bool shown,
                               const float co[3],
                               const float dir[3])
{
  WM_gizmo_set_flag(gz, WM_GIZMO_HIDDEN, !shown);
  if (!shown) {
    return;
  }
  WM_gizmo_set_matrix_location(gz, co);
  WM_gizmo_set_matrix_rotation_from_z_axis(gz, dir);
}

static void sheet_handle_draw_prepare(const bContext *C, wmGizmoGroup *gzgroup)
{
  SheetHandleGroup *group = static_cast<SheetHandleGroup *>(gzgroup->customdata);
  Object *ob = sheet_handle_object(C);
  int face = 0, edge = 0;
  if (ob != nullptr) {
    const ToolSettings *tool_settings = CTX_data_tool_settings(C);
    const int mode = tool_settings != nullptr ? tool_settings->sheet_select_mode :
                                                CU_SHEET_SEL_FACE;
    sheet_handle_selection(id_cast<const Curve *>(ob->data), mode, face, edge);
  }
  float co[3], dir[3];
  std::string capability_error;
  const bool face_shown = face != 0 &&
                          sheet_query::face_edit_supported(
                              *id_cast<const Curve *>(ob->data), face, false, capability_error) &&
                          ed_sheet_face_frame(ob, face, co, dir);
  sheet_handle_place(group->pull, face_shown, co, dir);
  if (face_shown) {
    if (wmOperatorType *ot = WM_operatortype_find("SURFACE_OT_sheet_pull_face", true)) {
      PointerRNA *ptr = WM_gizmo_operator_set(group->pull, 0, ot, nullptr);
      RNA_int_set(ptr, "face_id", face);
      RNA_boolean_set(ptr, "from_handle", true);
    }
  }
  /* Only the active selection domain can expose an element handle. */
  const bool edge_shown = !face_shown && edge != 0 &&
                          ed_sheet_fillet_selection_frame(C, ob, edge, co, dir);
  sheet_handle_place(group->fillet, edge_shown, co, dir);
  if (edge_shown) {
    if (wmOperatorType *ot = WM_operatortype_find("SURFACE_OT_sheet_edge_fillet", true)) {
      PointerRNA *ptr = WM_gizmo_operator_set(group->fillet, 0, ot, nullptr);
      /* All selected edges, including the active one, enter the same session. */
      RNA_int_set(ptr, "edge_id", 0);
      RNA_boolean_set(ptr, "from_handle", true);
    }
  }
}

static void SURFACE_GGT_sheet_handles(wmGizmoGroupType *gzgt)
{
  gzgt->name = "Sheet Element Handles";
  gzgt->idname = "SURFACE_GGT_sheet_handles";
  gzgt->flag |= WM_GIZMOGROUPTYPE_PERSISTENT | WM_GIZMOGROUPTYPE_3D;
  gzgt->poll = sheet_handle_poll;
  gzgt->setup = sheet_handle_setup;
  gzgt->draw_prepare = sheet_handle_draw_prepare;
}

/** The region owns this gizmo; candidates are queried afresh and never retain IDs or pointers. */
static void sheet_hover_gizmo_draw(const bContext *C, wmGizmo * /*gz*/)
{
  wmWindow *window = CTX_wm_window(C);
  ARegion *region = CTX_wm_region(C);
  if (!window || !window->runtime->eventstate || !region ||
      !BLI_rcti_isect_pt_v(&region->winrct, window->runtime->eventstate->xy))
  {
    return;
  }
  const int mval[2] = {window->runtime->eventstate->xy[0] - region->winrct.xmin,
                       window->runtime->eventstate->xy[1] - region->winrct.ymin};
  ed_sheet_hover_draw(C, mval);
}

static int sheet_hover_gizmo_test(bContext *C, wmGizmo * /*gz*/, const int /*mval*/[2])
{
  ED_region_tag_redraw(CTX_wm_region(C));
  return -1;
}

static void GIZMO_GT_sheet_hover(wmGizmoType *gzt)
{
  gzt->idname = "GIZMO_GT_sheet_hover";
  gzt->struct_size = sizeof(wmGizmo);
  gzt->draw = sheet_hover_gizmo_draw;
  gzt->test_select = sheet_hover_gizmo_test;
}

static bool sheet_hover_poll(const bContext *C, wmGizmoGroupType * /*gzgt*/)
{
  return CTX_wm_region_view3d(C) && !CTX_data_edit_object(C);
}

static void sheet_hover_setup(const bContext * /*C*/, wmGizmoGroup *group)
{
  WM_gizmo_new("GIZMO_GT_sheet_hover", group, nullptr);
}

static void SURFACE_GGT_sheet_hover(wmGizmoGroupType *gzgt)
{
  gzgt->name = "Sheet Preselection";
  gzgt->idname = "SURFACE_GGT_sheet_hover";
  gzgt->flag = WM_GIZMOGROUPTYPE_PERSISTENT | WM_GIZMOGROUPTYPE_3D;
  gzgt->poll = sheet_hover_poll;
  gzgt->setup = sheet_hover_setup;
}

void ED_curve_sheet_handles_register(wmGizmoMapType *gzmap_type)
{
  WM_gizmotype_append(GIZMO_GT_sheet_fillet_point);
  WM_gizmotype_append(GIZMO_GT_sheet_face_point);
  WM_gizmotype_append(GIZMO_GT_sheet_hover);
  WM_gizmogrouptype_append_and_link(gzmap_type, SURFACE_GGT_sheet_hover);
  WM_gizmogrouptype_append_and_link(gzmap_type, SURFACE_GGT_sheet_handles);
}

/** \} */

}  // namespace blender
