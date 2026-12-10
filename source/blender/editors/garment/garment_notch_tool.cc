/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * The notch tool on the pattern board (GARMENT_OT_notch_tool): hover
 * an outline edge to see where a notch would go and how far it is from the
 * nearer end of the edge; click to place it there. Type a number to place it
 * that many millimetres from the nearer end instead, Enter to place. Hover a
 * notch and drag it along its edge, or press Delete or X to remove it. A notch
 * is stored by distance from the end it was measured from, so lengthening the
 * other end of the edge leaves it in place. Each placement, move or delete is
 * one undo step. Esc or a right click ends the tool.
 * This file does not call Python.
 */

#include <cmath>
#include <cstdio>
#include <string>

#include "DNA_garment_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_userdef_types.h"
#include "DNA_windowmanager_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BLT_translation.hh"

#include "BKE_context.hh"
#include "BKE_garment.hh"
#include "BKE_garment_board.hh"
#include "BKE_idprop.hh"
#include "BKE_report.hh"
#include "BKE_unit.hh"

#include "ED_numinput.hh"
#include "ED_screen.hh"
#include "ED_undo.hh"
#include "ED_view3d.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

/** Pixels within which the cursor takes a notch. */
constexpr float NOTCH_GRAB_PX = 10.0f;
/** Half length of the preview mark across the edge, in millimetres. */
constexpr double NOTCH_MARK_MM = 6.0;
static const float4 NOTCH_PREVIEW_COLOR(1.0f, 0.85f, 0.2f, 1.0f);
static const float4 NOTCH_HOT_COLOR(1.0f, 1.0f, 1.0f, 1.0f);

struct NotchTool {
  bool active = false;
  /** The edge under the cursor and the place a click would put a notch. */
  bool on_edge = false;
  int piece_id = 0;
  int entity_uid = 0;
  /** Entity fraction under the cursor, and the place a notch would go. */
  double t = 0.0;
  double2 point = double2(0.0);
  double2 across = double2(0.0);
  /** Measured from the entity's end (true) or its start. */
  bool from_end = false;
  double distance_mm = 0.0;
  double edge_mm = 0.0;
  /** The notch under the cursor, 0 for none, and whether it is being dragged. */
  int hot_notch = 0;
  bool dragging = false;
  NumInput num;
  bool typing = false;
  int placed = 0;
  int moved = 0;
  int deleted = 0;
  float2 mval = float2(0.0f);
};

static NotchTool notch_tool;

static void notch_num_reset()
{
  initNumInput(&notch_tool.num);
  notch_tool.num.idx_max = 0;
  notch_tool.num.unit_sys = USER_UNIT_NONE;
  notch_tool.num.unit_type[0] = B_UNIT_NONE;
  notch_tool.typing = false;
}

static const Sketch *notch_sketch(const Span<GarmentBoardPiece> pieces, const int piece_id)
{
  for (const GarmentBoardPiece &piece : pieces) {
    if (piece.piece_id == piece_id) {
      return piece.sketch;
    }
  }
  return nullptr;
}

static double notch_length(const Sketch *sketch, const int uid, const double a, const double b)
{
  double length = 0.0;
  return BKE_garment_entity_length(sketch, uid, std::min(a, b), std::max(a, b), &length) ? length :
                                                                                           0.0;
}

/** Where the cursor is: the notch under it, else the edge and the place a notch would go. */
static void notch_hover(const bContext *C,
                        const GarmentDocument *document,
                        const Span<GarmentBoardPiece> pieces)
{
  NotchTool &tool = notch_tool;
  tool.on_edge = false;
  if (!tool.dragging) {
    tool.hot_notch = 0;
  }
  GarmentBoardPick pick;
  float mm_per_px = 0.0f;
  const int only = tool.dragging ? tool.piece_id : 0;
  if (!garment_board_pick_bound(C, pieces, tool.mval, only, pick, mm_per_px) ||
      pick.role != GARMENT_REF_OUTER || (tool.dragging && pick.entity_uid != tool.entity_uid))
  {
    return;
  }
  /* A notch near the cursor is taken before the edge. */
  if (!tool.dragging) {
    double best = NOTCH_GRAB_PX * mm_per_px;
    for (const GarmentNotch &notch : document->notches) {
      GarmentNotchPlace place;
      if (notch.piece_id != pick.piece_id || !BKE_garment_notch_locate(document, &notch, place) ||
          !place.ok)
      {
        continue;
      }
      const double d = math::distance(double2(place.x, place.y), pick.point);
      if (d < best) {
        best = d;
        tool.hot_notch = notch.id;
      }
    }
  }
  const Sketch *sketch = notch_sketch(pieces, pick.piece_id);
  tool.on_edge = true;
  tool.piece_id = pick.piece_id;
  tool.entity_uid = pick.entity_uid;
  tool.t = pick.t;
  tool.edge_mm = notch_length(sketch, pick.entity_uid, 0.0, 1.0);
  const double from_start = notch_length(sketch, pick.entity_uid, 0.0, pick.t);
  tool.from_end = from_start > 0.5 * tool.edge_mm;
  tool.distance_mm = tool.from_end ? tool.edge_mm - from_start : from_start;
  if (tool.typing && hasNumInput(&tool.num)) {
    float typed = float(tool.distance_mm);
    applyNumInput(&tool.num, &typed);
    tool.distance_mm = std::clamp(double(std::abs(typed)), 0.0, tool.edge_mm);
  }
  double fraction = 0.0;
  BKE_garment_entity_fraction_at_length(sketch,
                                        pick.entity_uid,
                                        tool.from_end ? 1.0 : 0.0,
                                        tool.from_end ? 0.0 : 1.0,
                                        tool.distance_mm,
                                        &fraction);
  double2 p;
  double2 q;
  BKE_garment_net_point(sketch, pick.entity_uid, fraction, &tool.point.x, &tool.point.y);
  BKE_garment_net_point(sketch, pick.entity_uid, std::max(0.0, fraction - 1.0e-3), &p.x, &p.y);
  BKE_garment_net_point(sketch, pick.entity_uid, std::min(1.0, fraction + 1.0e-3), &q.x, &q.y);
  const double2 along = math::normalize(q - p);
  tool.across = double2(-along.y, along.x);
}

static GarmentNotchSpec notch_spec()
{
  GarmentNotchSpec spec;
  spec.piece_id = notch_tool.piece_id;
  spec.entity_uid = notch_tool.entity_uid;
  spec.anchor = GARMENT_ANCHOR_DISTANCE;
  spec.direction = notch_tool.from_end ? GARMENT_CURVE_DIRECTION_REVERSE :
                                         GARMENT_CURVE_DIRECTION_FORWARD;
  spec.distance_mm = notch_tool.distance_mm;
  return spec;
}

/* -------------------------------------------------------------------- */
/** \name Overlay and state
 * \{ */

bool garment_notch_tool_overlay(const GarmentDocument * /*document*/,
                                GarmentToolOverlay &r_overlay)
{
  const NotchTool &tool = notch_tool;
  if (!tool.active) {
    return false;
  }
  if (tool.on_edge && (tool.hot_notch == 0 || tool.dragging)) {
    GarmentToolLine mark;
    mark.piece_id = tool.piece_id;
    mark.points = {tool.point - tool.across * NOTCH_MARK_MM,
                   tool.point + tool.across * NOTCH_MARK_MM};
    mark.color = NOTCH_PREVIEW_COLOR;
    r_overlay.lines.append(std::move(mark));
    char text[96];
    SNPRINTF(
        text, "%s %.1f mm", tool.from_end ? IFACE_("距终点") : IFACE_("距起点"), tool.distance_mm);
    r_overlay.text = text;
    if (tool.typing) {
      char typed[NUM_STR_REP_LEN];
      UnitSettings unit = {};
      outputNumInput(const_cast<NumInput *>(&tool.num), typed, unit);
      r_overlay.text += std::string(IFACE_("  输入 ")) + typed;
    }
  }
  else if (tool.hot_notch != 0) {
    GarmentToolDot dot;
    dot.piece_id = tool.piece_id;
    dot.point = tool.point;
    dot.color = NOTCH_HOT_COLOR;
    r_overlay.dots.append(dot);
    r_overlay.text = IFACE_("拖动移动 · Delete 删除");
  }
  r_overlay.cursor = tool.mval;
  return true;
}

/** Window manager ID property for tests: [running, on edge, hot notch, placed, moved, deleted,
 * typing], and the place as [x, y, distance, from end]. */
static void notch_publish(bContext *C)
{
  wmWindowManager *wm = CTX_wm_manager(C);
  if (wm == nullptr) {
    return;
  }
  const NotchTool &tool = notch_tool;
  const int state[7] = {tool.active ? 1 : 0,
                        tool.on_edge ? 1 : 0,
                        tool.hot_notch,
                        tool.placed,
                        tool.moved,
                        tool.deleted,
                        tool.typing ? 1 : 0};
  const double place[4] = {
      tool.point.x, tool.point.y, tool.distance_mm, tool.from_end ? 1.0 : 0.0};
  IDProperty *group = IDP_EnsureProperties(&wm->id);
  IDP_ReplaceInGroup(group,
                     bke::idprop::create("garment_notch_state", Span<int>(state, 7)).release());
  IDP_ReplaceInGroup(group,
                     bke::idprop::create("garment_notch_place", Span<double>(place, 4)).release());
}

static void notch_status(bContext *C)
{
  ED_workspace_status_text(C,
                           IFACE_("刀口：单击轮廓放置（距较近的一端）· 输入数字定距离，回车放置 · "
                                  "拖动刀口移动 · Delete/X 删除 · Esc 退出"));
}

static void notch_redraw(bContext *C)
{
  if (ARegion *region = CTX_wm_region(C)) {
    ED_region_tag_redraw(region);
  }
}

static void notch_end(bContext *C)
{
  notch_tool.active = false;
  notch_tool.dragging = false;
  ED_workspace_status_text(C, nullptr);
  notch_publish(C);
  notch_redraw(C);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Operator
 * \{ */

static void notch_done(bContext *C, Scene *scene, const char *undo_name)
{
  ED_undo_push(C, undo_name);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
}

static wmOperatorStatus garment_notch_tool_invoke(bContext *C,
                                                  wmOperator *op,
                                                  const wmEvent * /*event*/)
{
  if (!garment_view_region_set(C) || CTX_wm_region_view3d(C) == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Place notches on the pattern board in a 3D View");
    return OPERATOR_CANCELLED;
  }
  notch_tool = NotchTool();
  notch_tool.active = true;
  notch_num_reset();
  WM_event_add_modal_handler(C, op);
  notch_status(C);
  notch_publish(C);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus garment_notch_tool_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    notch_end(C);
    return OPERATOR_CANCELLED;
  }
  GarmentDocument *document = scene->garment;
  NotchTool &tool = notch_tool;
  Vector<GarmentBoardPiece> pieces;
  garment_board_pieces(C, pieces);
  if (ISMOUSE(event->type) || ISMOUSE_BUTTON(event->type)) {
    tool.mval = float2(event->mval[0], event->mval[1]);
  }
  wmOperatorStatus status = OPERATOR_RUNNING_MODAL;
  bool ended = false;
  char message[256] = {};

  if (event->val == KM_PRESS && !tool.dragging && tool.hot_notch == 0 &&
      !ELEM(event->type, EVT_ESCKEY, EVT_RETKEY, EVT_PADENTER, EVT_DELKEY, EVT_XKEY) &&
      handleNumInput(C, &tool.num, event))
  {
    tool.typing = hasNumInput(&tool.num);
    notch_hover(C, document, pieces);
  }
  else {
    switch (event->type) {
      case MOUSEMOVE:
        notch_hover(C, document, pieces);
        break;
      case LEFTMOUSE:
        notch_hover(C, document, pieces);
        if (event->val == KM_PRESS) {
          if (tool.hot_notch != 0) {
            tool.dragging = true;
          }
          else if (tool.on_edge) {
            if (BKE_garment_notch_create(document, notch_spec(), message, sizeof(message)) != 0) {
              tool.placed++;
              notch_num_reset();
              notch_done(C, scene, "Place Notch");
            }
            else {
              BKE_report(op->reports, RPT_ERROR, message);
            }
          }
        }
        else if (event->val == KM_RELEASE && tool.dragging) {
          tool.dragging = false;
          if (tool.on_edge &&
              BKE_garment_notch_move(
                  document, tool.hot_notch, notch_spec(), message, sizeof(message)))
          {
            tool.moved++;
            notch_done(C, scene, "Move Notch");
          }
          else if (message[0] != '\0') {
            BKE_report(op->reports, RPT_ERROR, message);
          }
          notch_hover(C, document, pieces);
        }
        break;
      case EVT_RETKEY:
      case EVT_PADENTER:
        if (event->val == KM_PRESS && tool.typing && tool.on_edge) {
          if (BKE_garment_notch_create(document, notch_spec(), message, sizeof(message)) != 0) {
            tool.placed++;
            notch_done(C, scene, "Place Notch");
          }
          else {
            BKE_report(op->reports, RPT_ERROR, message);
          }
          notch_num_reset();
          notch_hover(C, document, pieces);
        }
        break;
      case EVT_DELKEY:
      case EVT_XKEY:
        if (event->val == KM_PRESS && tool.hot_notch != 0 && !tool.dragging) {
          if (BKE_garment_notch_delete(document, tool.hot_notch, message, sizeof(message))) {
            tool.deleted++;
            tool.hot_notch = 0;
            notch_done(C, scene, "Delete Notch");
          }
          else {
            BKE_report(op->reports, RPT_ERROR, message);
          }
          notch_hover(C, document, pieces);
        }
        break;
      case EVT_ESCKEY:
      case RIGHTMOUSE:
        if (event->val == KM_PRESS) {
          if (tool.dragging) {
            tool.dragging = false;
          }
          else if (tool.typing) {
            notch_num_reset();
          }
          else {
            ended = true;
          }
        }
        break;
      default:
        status = OPERATOR_PASS_THROUGH;
        break;
    }
  }
  /* The hovered notch's place, for the overlay's dot. */
  if (tool.hot_notch != 0 && !tool.dragging) {
    for (const GarmentNotch &notch : document->notches) {
      GarmentNotchPlace place;
      if (notch.id == tool.hot_notch && BKE_garment_notch_locate(document, &notch, place)) {
        tool.point = double2(place.x, place.y);
        tool.piece_id = notch.piece_id;
        tool.entity_uid = notch.entity_uid;
      }
    }
  }
  garment_board_pieces_release(document, pieces);
  if (ended) {
    notch_end(C);
    return tool.placed + tool.moved + tool.deleted > 0 ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  notch_publish(C);
  notch_redraw(C);
  return status;
}

static void garment_notch_tool_cancel(bContext *C, wmOperator * /*op*/)
{
  notch_end(C);
}

void GARMENT_OT_notch_tool(wmOperatorType *ot)
{
  ot->name = "Notch Tool";
  ot->idname = "GARMENT_OT_notch_tool";
  ot->description =
      "Place notches on the pattern board: click an outline edge, or type the distance from "
      "its nearer end; drag a notch to move it, Delete to remove it";
  ot->invoke = garment_notch_tool_invoke;
  ot->modal = garment_notch_tool_modal;
  ot->cancel = garment_notch_tool_cancel;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_BLOCKING;
}

/** \} */

}  // namespace blender
