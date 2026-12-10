/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * The grain handle on the pattern board (GARMENT_OT_grain_tool, W in the draw mode). Each
 * piece's grain arrow gets a handle at both heads; drag one around the arrow's middle to turn
 * the warp, Shift snaps to 15 degrees, typing sets the angle from the pattern X axis and Enter
 * applies it to the piece under the cursor. A symmetric clone turns with its piece. Each change
 * is one undo step. Esc or a right click ends the tool. This file does not call Python.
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
#include "BLI_math_constants.hh"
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

/** Pixels within which the cursor takes a grain handle. */
constexpr float GRAIN_GRAB_PX = 12.0f;
constexpr double GRAIN_SNAP_DEG = 15.0;
static const float4 GRAIN_HANDLE_COLOR(0.10f, 0.75f, 0.30f, 1.0f);
static const float4 GRAIN_HOT_COLOR(1.0f, 1.0f, 1.0f, 1.0f);

struct GrainTool {
  bool active = false;
  /** The handle under the cursor or being dragged: its piece, and the arrow's middle. */
  int piece_id = 0;
  double2 middle = double2(0.0);
  double half_mm = 0.0;
  bool dragging = false;
  /** The angle shown while dragging or typing, in degrees from pattern X. */
  double angle_deg = 0.0;
  double start_deg = 0.0;
  NumInput num;
  bool typing = false;
  int changed = 0;
  float2 mval = float2(0.0f);
};

static GrainTool grain_tool;

static void grain_num_reset()
{
  initNumInput(&grain_tool.num);
  grain_tool.num.idx_max = 0;
  grain_tool.num.unit_sys = USER_UNIT_NONE;
  grain_tool.num.unit_type[0] = B_UNIT_NONE;
  grain_tool.typing = false;
}

static double grain_of(const GarmentDocument *document, const int piece_id)
{
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.id == piece_id) {
      return piece.grain_angle_deg;
    }
  }
  return 0.0;
}

/** The piece under the cursor and the cursor on its plane; a handle near it, when there is one. */
static bool grain_hover(const bContext *C,
                        const GarmentDocument *document,
                        const Span<GarmentBoardPiece> pieces,
                        const bool keep_piece,
                        double2 &r_cursor_mm)
{
  GrainTool &tool = grain_tool;
  GarmentBoardMarks marks;
  BKE_garment_board_marks(document, marks);
  bool found = false;
  float best_px = GRAIN_GRAB_PX;
  for (const GarmentBoardGrain &grain : marks.grains) {
    if (keep_piece && grain.piece_id != tool.piece_id) {
      continue;
    }
    const GarmentBoardPiece *piece = nullptr;
    for (const GarmentBoardPiece &iter : pieces) {
      piece = iter.piece_id == grain.piece_id ? &iter : piece;
    }
    double2 cursor;
    float mm_per_px = 0.0f;
    if (piece == nullptr || !garment_board_cursor(C, *piece, tool.mval, cursor, mm_per_px)) {
      continue;
    }
    if (keep_piece) {
      r_cursor_mm = cursor;
      return true;
    }
    for (const double2 &head : {grain.from, grain.to}) {
      const float px = float(math::distance(cursor, head)) / mm_per_px;
      if (px <= best_px) {
        best_px = px;
        tool.piece_id = grain.piece_id;
        tool.middle = (grain.from + grain.to) * 0.5;
        tool.half_mm = 0.5 * math::distance(grain.from, grain.to);
        r_cursor_mm = cursor;
        found = true;
      }
    }
  }
  if (!found && !keep_piece) {
    tool.piece_id = 0;
  }
  return found;
}

/** Degrees from pattern X of the line from the arrow's middle to \a cursor_mm. */
static double grain_angle_to(const double2 &cursor_mm, const bool snap)
{
  const double2 d = cursor_mm - grain_tool.middle;
  double angle = RAD2DEG(std::atan2(d.y, d.x));
  if (snap) {
    angle = GRAIN_SNAP_DEG * std::round(angle / GRAIN_SNAP_DEG);
  }
  return angle;
}

static double grain_typed()
{
  GrainTool &tool = grain_tool;
  float typed = float(tool.angle_deg);
  applyNumInput(&tool.num, &typed);
  return double(typed);
}

bool garment_grain_tool_overlay(const GarmentDocument * /*document*/,
                                GarmentToolOverlay &r_overlay)
{
  const GrainTool &tool = grain_tool;
  if (!tool.active) {
    return false;
  }
  if (tool.piece_id != 0) {
    const double angle = DEG2RAD(tool.typing ? grain_typed() : tool.angle_deg);
    const double2 dir(std::cos(angle), std::sin(angle));
    GarmentToolLine line;
    line.piece_id = tool.piece_id;
    line.points = {tool.middle - dir * tool.half_mm, tool.middle + dir * tool.half_mm};
    line.color = tool.dragging || tool.typing ? GRAIN_HOT_COLOR : GRAIN_HANDLE_COLOR;
    r_overlay.lines.append(std::move(line));
    for (const double s : {-1.0, 1.0}) {
      GarmentToolDot dot;
      dot.piece_id = tool.piece_id;
      dot.point = tool.middle + dir * (s * tool.half_mm);
      dot.color = GRAIN_HOT_COLOR;
      r_overlay.dots.append(dot);
    }
    char text[96];
    SNPRINTF(text, IFACE_("布纹 %.1f°"), tool.typing ? grain_typed() : tool.angle_deg);
    r_overlay.text = text;
    if (tool.typing) {
      char typed[NUM_STR_REP_LEN];
      UnitSettings unit = {};
      outputNumInput(const_cast<NumInput *>(&tool.num), typed, unit);
      r_overlay.text += std::string(IFACE_("  输入 ")) + typed;
    }
  }
  else {
    r_overlay.text = IFACE_("拖动布纹箭头的一端转动");
  }
  r_overlay.cursor = tool.mval;
  return true;
}

/** Window manager ID property for tests: [running, piece, dragging, changed, typing], and the
 * angle shown. */
static void grain_publish(bContext *C)
{
  wmWindowManager *wm = CTX_wm_manager(C);
  if (wm == nullptr) {
    return;
  }
  const GrainTool &tool = grain_tool;
  const int state[5] = {tool.active ? 1 : 0,
                        tool.piece_id,
                        tool.dragging ? 1 : 0,
                        tool.changed,
                        tool.typing ? 1 : 0};
  IDProperty *group = IDP_EnsureProperties(&wm->id);
  IDP_ReplaceInGroup(group,
                     bke::idprop::create("garment_grain_state", Span<int>(state, 5)).release());
  IDP_ReplaceInGroup(
      group,
      bke::idprop::create("garment_grain_angle", tool.typing ? grain_typed() : tool.angle_deg)
          .release());
}

static void grain_status(bContext *C)
{
  ED_workspace_status_text(C,
                           IFACE_("布纹：拖动箭头一端转动 · Shift 按 15° · 悬停时输入角度，回车 · "
                                  "Esc 退出"));
}

static void grain_redraw(bContext *C)
{
  if (ARegion *region = CTX_wm_region(C)) {
    ED_region_tag_redraw(region);
  }
}

static void grain_end(bContext *C)
{
  grain_tool.active = false;
  ED_workspace_status_text(C, nullptr);
  grain_publish(C);
  grain_redraw(C);
}

static bool grain_apply(bContext *C, wmOperator *op, GarmentDocument *document, const double angle)
{
  char message[256] = {};
  if (!BKE_garment_grain_set(document, grain_tool.piece_id, angle, message, sizeof(message))) {
    BKE_report(op->reports, RPT_ERROR, message);
    return false;
  }
  grain_tool.changed++;
  ED_undo_push(C, "Turn Grain");
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, CTX_data_scene(C));
  return true;
}

static wmOperatorStatus garment_grain_tool_invoke(bContext *C,
                                                  wmOperator *op,
                                                  const wmEvent * /*event*/)
{
  if (!garment_view_region_set(C) || CTX_wm_region_view3d(C) == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Turn the grain on the pattern board in a 3D View");
    return OPERATOR_CANCELLED;
  }
  grain_tool = GrainTool();
  grain_tool.active = true;
  grain_num_reset();
  WM_event_add_modal_handler(C, op);
  grain_status(C);
  grain_publish(C);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus garment_grain_tool_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    grain_end(C);
    return OPERATOR_CANCELLED;
  }
  GarmentDocument *document = scene->garment;
  GrainTool &tool = grain_tool;
  if (ISMOUSE(event->type) || ISMOUSE_BUTTON(event->type)) {
    tool.mval = float2(event->mval[0], event->mval[1]);
  }
  Vector<GarmentBoardPiece> pieces;
  garment_board_pieces(C, pieces);
  wmOperatorStatus status = OPERATOR_RUNNING_MODAL;
  bool ended = false;
  double2 cursor;
  const bool snap = (event->modifier & KM_SHIFT) != 0;

  if (event->val == KM_PRESS && !tool.dragging && tool.piece_id != 0 &&
      !ELEM(event->type, EVT_ESCKEY, EVT_RETKEY, EVT_PADENTER) &&
      handleNumInput(C, &tool.num, event))
  {
    tool.typing = hasNumInput(&tool.num);
  }
  else {
    switch (event->type) {
      case MOUSEMOVE:
        if (tool.dragging) {
          if (grain_hover(C, document, pieces, true, cursor)) {
            tool.angle_deg = grain_angle_to(cursor, snap);
          }
        }
        else if (!tool.typing && grain_hover(C, document, pieces, false, cursor)) {
          tool.angle_deg = grain_of(document, tool.piece_id);
        }
        break;
      case LEFTMOUSE:
        if (event->val == KM_PRESS && !tool.typing &&
            grain_hover(C, document, pieces, false, cursor))
        {
          tool.dragging = true;
          tool.start_deg = grain_of(document, tool.piece_id);
          tool.angle_deg = grain_angle_to(cursor, snap);
        }
        else if (event->val == KM_RELEASE && tool.dragging) {
          tool.dragging = false;
          if (grain_hover(C, document, pieces, true, cursor)) {
            tool.angle_deg = grain_angle_to(cursor, snap);
          }
          grain_apply(C, op, document, tool.angle_deg);
          tool.angle_deg = grain_of(document, tool.piece_id);
        }
        break;
      case EVT_RETKEY:
      case EVT_PADENTER:
        if (event->val == KM_PRESS && tool.typing && tool.piece_id != 0) {
          grain_apply(C, op, document, grain_typed());
          grain_num_reset();
          tool.angle_deg = grain_of(document, tool.piece_id);
        }
        break;
      case EVT_ESCKEY:
      case RIGHTMOUSE:
        if (event->val == KM_PRESS) {
          if (tool.dragging) {
            tool.dragging = false;
            tool.angle_deg = tool.start_deg;
          }
          else if (tool.typing) {
            grain_num_reset();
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
  garment_board_pieces_release(document, pieces);
  if (ended) {
    grain_end(C);
    return tool.changed > 0 ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  grain_publish(C);
  grain_redraw(C);
  return status;
}

static void garment_grain_tool_cancel(bContext *C, wmOperator * /*op*/)
{
  grain_end(C);
}

void GARMENT_OT_grain_tool(wmOperatorType *ot)
{
  ot->name = "Grain Tool";
  ot->idname = "GARMENT_OT_grain_tool";
  ot->description =
      "Turn a piece's grain on the pattern board: drag an end of its grain arrow, Shift snaps to "
      "15 degrees; or hover it, type the angle and press Enter";
  ot->invoke = garment_grain_tool_invoke;
  ot->modal = garment_grain_tool_modal;
  ot->cancel = garment_grain_tool_cancel;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_BLOCKING;
}

}  // namespace blender
