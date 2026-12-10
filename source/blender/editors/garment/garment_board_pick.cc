/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Inspect a piece edge on the pattern board. While GARMENT_OT_board_pick runs,
 * the edge under the cursor is highlighted; a click keeps that edge as the
 * pick and reports its shape, length, role, seams, and notches, and the panel
 * shows the same line. Esc or a right click ends it. With a location the
 * operator picks once, for scripts and tests. The cursor goes onto each
 * visible piece's plane and #BKE_garment_board_pick finds the edge there in
 * pattern millimetres. This file does not call Python.
 */

#include <cstdio>
#include <string>

#include "DNA_garment_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_view3d_types.h"

#include "BLI_math_geom_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BLT_translation.hh"

#include "BKE_context.hh"
#include "BKE_garment.hh"
#include "BKE_garment_board.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"

#include "ED_screen.hh"
#include "ED_view3d.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

/** How far from an edge, in pixels, the cursor still picks it. */
constexpr float PICK_RADIUS_PX = 12.0f;

static int pick_hover_piece = 0;
static int pick_hover_uid = 0;

void garment_board_hover_get(int &r_piece_id, int &r_entity_uid)
{
  r_piece_id = pick_hover_piece;
  r_entity_uid = pick_hover_uid;
}

bool garment_board_cursor(const bContext *C,
                          const GarmentBoardPiece &piece,
                          const float2 &mval,
                          double2 &r_point_mm,
                          float &r_mm_per_px)
{
  const ARegion *region = CTX_wm_region(C);
  const RegionView3D *rv3d = CTX_wm_region_view3d(C);
  if (region == nullptr || rv3d == nullptr) {
    return false;
  }
  const float3 origin = piece.to_world.location();
  const float3 normal = math::normalize(piece.to_world.z_axis());
  float plane[4];
  plane_from_point_normal_v3(plane, origin, normal);
  float3 hit;
  if (!ED_view3d_win_to_3d_on_plane(region, plane, mval, false, hit)) {
    return false;
  }
  /* World units per pixel at the hit, then per pattern millimetre on this piece. */
  const float world_per_px = ED_view3d_pixel_size(rv3d, hit);
  const float world_per_mm = math::length(piece.to_world.x_axis());
  if (!(world_per_px > 0.0f) || !(world_per_mm > 0.0f)) {
    return false;
  }
  r_mm_per_px = world_per_px / world_per_mm;
  const float3 local = math::transform_point(math::invert(piece.to_world), hit);
  r_point_mm = double2(local.x, local.y);
  return true;
}

bool garment_board_pick_bound(const bContext *C,
                              const Span<GarmentBoardPiece> pieces,
                              const float2 &mval,
                              const int only_piece,
                              GarmentBoardPick &r_pick,
                              float &r_mm_per_px)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    return false;
  }
  bool found = false;
  float best_px = PICK_RADIUS_PX;
  for (const GarmentBoardPiece &piece : pieces) {
    if (only_piece != 0 && piece.piece_id != only_piece) {
      continue;
    }
    double2 point;
    float mm_per_px = 0.0f;
    if (!garment_board_cursor(C, piece, mval, point, mm_per_px)) {
      continue;
    }
    GarmentBoardPick pick;
    if (!BKE_garment_board_pick(
            scene->garment, piece.piece_id, point, double(best_px * mm_per_px), pick))
    {
      continue;
    }
    const float px = float(pick.distance_mm) / mm_per_px;
    if (px <= best_px) {
      best_px = px;
      r_pick = pick;
      r_mm_per_px = mm_per_px;
      found = true;
    }
  }
  return found;
}

/** Nearest edge to \a mval (region pixels) over every visible piece, by screen distance. */
static bool pick_at(const bContext *C, const float2 &mval, GarmentBoardPick &r_pick)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    return false;
  }
  Vector<GarmentBoardPiece> pieces;
  garment_board_pieces(C, pieces);
  float mm_per_px = 0.0f;
  const bool found = garment_board_pick_bound(C, pieces, mval, 0, r_pick, mm_per_px);
  garment_board_pieces_release(scene->garment, pieces);
  return found;
}

bool garment_view_region_set(bContext *C)
{
  ScrArea *area = CTX_wm_area(C);
  if (area == nullptr || area->spacetype != SPACE_VIEW3D) {
    return false;
  }
  ARegion *region = BKE_area_find_region_type(area, RGN_TYPE_WINDOW);
  if (region == nullptr) {
    return false;
  }
  /* From a sidebar button the context region is the sidebar; the tool works in the view. */
  CTX_wm_region_set(C, region);
  return true;
}

const char *garment_shape_label(const int shape)
{
  switch (shape) {
    case GARMENT_SHAPE_LINE:
      return IFACE_("直线");
    case GARMENT_SHAPE_ARC:
      return IFACE_("圆弧");
    case GARMENT_SHAPE_CIRCLE:
      return IFACE_("圆");
    case GARMENT_SHAPE_ELLIPSE:
      return IFACE_("椭圆");
    case GARMENT_SHAPE_SPLINE:
      return IFACE_("样条");
    default:
      return IFACE_("曲线");
  }
}

const char *garment_role_label(const int role)
{
  switch (role) {
    case GARMENT_REF_OUTER:
      return IFACE_("外轮廓");
    case GARMENT_REF_HOLE:
      return IFACE_("孔");
    case GARMENT_REF_INTERNAL:
      return IFACE_("内部线");
    case GARMENT_REF_GRAIN:
      return IFACE_("布纹");
    case GARMENT_REF_SYMMETRY:
      return IFACE_("对称线");
    case GARMENT_REF_CUT:
      return IFACE_("裁切线");
    default:
      return IFACE_("曲线");
  }
}

/** Fill \a r_text for one edge; the piece's sketch must be bound. */
static bool pick_describe(const GarmentDocument *document,
                          const int piece_id,
                          const int entity_uid,
                          char *r_text,
                          const size_t text_len)
{
  GarmentEntityInfo info;
  if (!BKE_garment_entity_info(document, piece_id, entity_uid, info)) {
    return false;
  }
  std::string text = garment_piece_label(document, piece_id);
  char part[96];
  SNPRINTF(part,
           " · %s · %.1f mm · %s",
           garment_shape_label(info.shape),
           info.length_mm,
           garment_role_label(info.role));
  text += part;
  if (info.seams.is_empty()) {
    text += IFACE_(" · 未缝合");
  }
  for (const GarmentEntitySeam &seam : info.seams) {
    const bool whole = seam.interval_start <= 1.0e-9 && seam.interval_end >= 1.0 - 1.0e-9;
    SNPRINTF(part,
             IFACE_(" · 缝 %d%c%s"),
             seam.seam_id,
             seam.side == 0 ? 'A' : 'B',
             seam.direction == GARMENT_CURVE_DIRECTION_REVERSE ? IFACE_(" 反向") : "");
    text += part;
    if (!whole) {
      SNPRINTF(part, " (%.2f–%.2f)", seam.interval_start, seam.interval_end);
      text += part;
    }
  }
  if (info.notches > 0) {
    SNPRINTF(part, IFACE_(" · 刀口 %d"), info.notches);
    text += part;
  }
  BLI_strncpy(r_text, text.c_str(), text_len);
  return true;
}

bool garment_board_pick_text(const bContext *C, char *r_text, const size_t text_len)
{
  r_text[0] = '\0';
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    return false;
  }
  const int piece_id = garment_id_int(&scene->id, GARMENT_PICK_PIECE_PROP, 0);
  const int uid = garment_id_int(&scene->id, GARMENT_PICK_ENTITY_PROP, 0);
  if (piece_id <= 0 || uid <= 0 || CTX_wm_view3d(C) == nullptr) {
    return false;
  }
  Vector<GarmentBoardPiece> pieces;
  garment_board_pieces(C, pieces);
  const bool ok = pick_describe(scene->garment, piece_id, uid, r_text, text_len);
  garment_board_pieces_release(scene->garment, pieces);
  return ok;
}

static void pick_store(bContext *C, const GarmentBoardPick &pick, ReportList *reports)
{
  Scene *scene = CTX_data_scene(C);
  garment_id_int_set(&scene->id, GARMENT_PICK_PIECE_PROP, pick.piece_id);
  garment_id_int_set(&scene->id, GARMENT_PICK_ENTITY_PROP, pick.entity_uid);
  garment_id_double_set(&scene->id, GARMENT_PICK_T_PROP, pick.t);
  char text[256];
  if (garment_board_pick_text(C, text, sizeof(text))) {
    BKE_report(reports, RPT_INFO, text);
  }
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
}

static void pick_redraw(bContext *C)
{
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
}

static void pick_hover_set(bContext *C, const int piece_id, const int uid)
{
  if (piece_id != pick_hover_piece || uid != pick_hover_uid) {
    pick_hover_piece = piece_id;
    pick_hover_uid = uid;
    pick_redraw(C);
  }
}

static void pick_end(bContext *C)
{
  pick_hover_set(C, 0, 0);
  ED_workspace_status_text(C, nullptr);
}

/** Pick edge \a entity_uid of \a piece_id by its ids, as the inspection list does. */
static bool pick_by_id(bContext *C, const int piece_id, const int entity_uid)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    return false;
  }
  Vector<GarmentSketchHold> held;
  garment_bind_sketches(scene->garment, held);
  GarmentEntityInfo info;
  const bool found = BKE_garment_entity_info(scene->garment, piece_id, entity_uid, info);
  garment_unbind_sketches(scene->garment, held);
  return found;
}

static wmOperatorStatus garment_board_pick_exec(bContext *C, wmOperator *op)
{
  const int piece_id = RNA_int_get(op->ptr, "piece_id");
  const int entity_uid = RNA_int_get(op->ptr, "entity_uid");
  if (piece_id > 0 || entity_uid > 0) {
    if (!pick_by_id(C, piece_id, entity_uid)) {
      BKE_report(op->reports, RPT_WARNING, "No such pattern edge");
      return OPERATOR_CANCELLED;
    }
    GarmentBoardPick pick;
    pick.piece_id = piece_id;
    pick.entity_uid = entity_uid;
    pick.t = 0.5;
    pick_store(C, pick, op->reports);
    pick_redraw(C);
    return OPERATOR_FINISHED;
  }
  int location[2];
  RNA_int_get_array(op->ptr, "location", location);
  GarmentBoardPick pick;
  if (!pick_at(C, float2(location[0], location[1]), pick)) {
    BKE_report(op->reports, RPT_WARNING, "No pattern edge there");
    return OPERATOR_CANCELLED;
  }
  pick_store(C, pick, op->reports);
  pick_redraw(C);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus garment_board_pick_invoke(bContext *C,
                                                  wmOperator *op,
                                                  const wmEvent *event)
{
  if (RNA_struct_property_is_set(op->ptr, "location") ||
      RNA_struct_property_is_set(op->ptr, "piece_id"))
  {
    return garment_board_pick_exec(C, op);
  }
  if (!garment_view_region_set(C) || CTX_wm_region_view3d(C) == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Pick on the pattern board in a 3D View");
    return OPERATOR_CANCELLED;
  }
  ED_workspace_status_text(C, IFACE_("点选查看：单击纸样上的一段查看它；Esc 或右键退出"));
  GarmentBoardPick pick;
  if (pick_at(C, float2(event->mval[0], event->mval[1]), pick)) {
    pick_hover_set(C, pick.piece_id, pick.entity_uid);
  }
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus garment_board_pick_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  switch (event->type) {
    case MOUSEMOVE: {
      GarmentBoardPick pick;
      if (pick_at(C, float2(event->mval[0], event->mval[1]), pick)) {
        pick_hover_set(C, pick.piece_id, pick.entity_uid);
      }
      else {
        pick_hover_set(C, 0, 0);
      }
      return OPERATOR_RUNNING_MODAL;
    }
    case LEFTMOUSE: {
      if (event->val != KM_PRESS) {
        return OPERATOR_RUNNING_MODAL;
      }
      GarmentBoardPick pick;
      if (pick_at(C, float2(event->mval[0], event->mval[1]), pick)) {
        pick_store(C, pick, op->reports);
        pick_redraw(C);
      }
      return OPERATOR_RUNNING_MODAL;
    }
    case EVT_ESCKEY:
    case RIGHTMOUSE:
      if (event->val == KM_PRESS) {
        pick_end(C);
        return OPERATOR_FINISHED;
      }
      return OPERATOR_RUNNING_MODAL;
    default:
      /* Let the view be navigated while picking. */
      return OPERATOR_PASS_THROUGH;
  }
}

static void garment_board_pick_cancel(bContext *C, wmOperator * /*op*/)
{
  pick_end(C);
}

void GARMENT_OT_board_pick(wmOperatorType *ot)
{
  ot->name = "Inspect Board Edge";
  ot->idname = "GARMENT_OT_board_pick";
  ot->description =
      "Click a pattern edge on the board to see its shape, length, role, seams, and notches. "
      "Esc or right click ends";
  ot->invoke = garment_board_pick_invoke;
  ot->modal = garment_board_pick_modal;
  ot->exec = garment_board_pick_exec;
  ot->cancel = garment_board_pick_cancel;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER;
  PropertyRNA *prop = RNA_def_int_vector(ot->srna,
                                         "location",
                                         2,
                                         nullptr,
                                         -100000,
                                         100000,
                                         "Location",
                                         "Region pixel to pick at, for one pick without the modal",
                                         -10000,
                                         10000);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_int(ot->srna,
                     "piece_id",
                     0,
                     0,
                     INT_MAX,
                     "Piece",
                     "Pick an edge of this piece by its ids instead of a location",
                     0,
                     1000);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_int(
      ot->srna, "entity_uid", 0, 0, INT_MAX, "Edge", "Sketch entity UID to pick", 0, 100000);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
}

}  // namespace blender
