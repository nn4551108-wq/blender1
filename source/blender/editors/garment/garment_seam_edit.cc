/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Editing seams on the pattern board.
 *
 * GARMENT_OT_seam_edit: click a sewn edge to select its seam; the overlay marks the selected
 * seam and the four ends of its sides. Drag an end along its edge to change that side's
 * interval. Ctrl+B walks side B the other way, Delete removes the seam, Esc ends the tool.
 *
 * GARMENT_OT_seam_resolve, GARMENT_OT_seam_reverse, and GARMENT_OT_seam_delete do the same
 * edits by seam id, for the panel and for scripts. The sewing tools' modal keymap is made
 * here. This file does not call Python.
 */

#include <cmath>

#include "DNA_garment_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_windowmanager_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_vector.hh"

#include "BLT_translation.hh"

#include "BKE_context.hh"
#include "BKE_garment.hh"
#include "BKE_garment_board.hh"
#include "BKE_garment_sew.hh"
#include "BKE_report.hh"

#include "ED_screen.hh"
#include "ED_undo.hh"
#include "ED_view3d.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "WM_api.hh"
#include "WM_keymap.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

/** Pixels within which the cursor takes an end of the selected seam. */
constexpr float SEAM_HANDLE_PX = 10.0f;

struct SeamEdit {
  bool active = false;
  /** The end under the cursor: side (0 = A, 1 = B) and end (0 = start, 1 = end), or -1. */
  int handle_side = -1;
  int handle_end = -1;
  bool dragging = false;
  /** The dragged side as it would be. */
  Vector<GarmentSeamSpan> drag_spans;
  float2 mval = float2(0.0f);
};

static SeamEdit edit;

static int seam_selected(const Scene *scene)
{
  return garment_id_int(&scene->id, GARMENT_SEAM_SELECTED_PROP, 0);
}

static const GarmentSeam *seam_find(const GarmentDocument *document, const int seam_id)
{
  for (const GarmentSeam &seam : document->seams) {
    if (seam.id == seam_id) {
      return &seam;
    }
  }
  return nullptr;
}

static Vector<GarmentSeamSpan> seam_side_spans(const GarmentSeam &seam, const int side)
{
  Vector<GarmentSeamSpan> spans;
  for (const GarmentSeamInterval &interval : side == 0 ? seam.side_a : seam.side_b) {
    GarmentSeamSpan span;
    span.piece_id = interval.piece_id;
    span.entity_uid = interval.entity_uid;
    span.interval_start = interval.interval_start;
    span.interval_end = interval.interval_end;
    span.direction = interval.direction;
    spans.append(span);
  }
  return spans;
}

/** The seam whose side runs over the picked edge at the picked fraction, or 0. */
static int seam_at_pick(const GarmentDocument *document, const GarmentBoardPick &pick)
{
  for (const GarmentSeam &seam : document->seams) {
    for (const int side : {0, 1}) {
      for (const GarmentSeamInterval &interval : side == 0 ? seam.side_a : seam.side_b) {
        if (interval.piece_id == pick.piece_id && interval.entity_uid == pick.entity_uid &&
            pick.t >= std::min(interval.interval_start, interval.interval_end) - 1.0e-6 &&
            pick.t <= std::max(interval.interval_start, interval.interval_end) + 1.0e-6)
        {
          return seam.id;
        }
      }
    }
  }
  return 0;
}

/** Find the end of the selected seam under the cursor. */
static void edit_hover_handle(const bContext *C,
                              const GarmentDocument *document,
                              const Span<GarmentBoardPiece> pieces,
                              const int seam_id)
{
  edit.handle_side = -1;
  edit.handle_end = -1;
  const GarmentSeam *seam = seam_find(document, seam_id);
  if (seam == nullptr) {
    return;
  }
  float best = SEAM_HANDLE_PX;
  for (const int side : {0, 1}) {
    const Vector<GarmentSeamSpan> spans = seam_side_spans(*seam, side);
    if (spans.is_empty()) {
      continue;
    }
    for (const int end : {0, 1}) {
      const GarmentSeamSpan &span = end == 0 ? spans.first() : spans.last();
      for (const GarmentBoardPiece &piece : pieces) {
        if (piece.piece_id != span.piece_id) {
          continue;
        }
        double2 cursor;
        float mm_per_px = 0.0f;
        if (!garment_board_cursor(C, piece, edit.mval, cursor, mm_per_px)) {
          continue;
        }
        const double2 point = BKE_garment_span_point(document, span, double(end));
        const float px = float(math::distance(point, cursor)) / mm_per_px;
        if (px < best) {
          best = px;
          edit.handle_side = side;
          edit.handle_end = end;
        }
      }
    }
  }
}

/** Move the dragged end to the cursor's place on its own edge. */
static void edit_drag(const bContext *C, const Span<GarmentBoardPiece> pieces)
{
  if (edit.drag_spans.is_empty()) {
    return;
  }
  GarmentSeamSpan &span = edit.handle_end == 0 ? edit.drag_spans.first() : edit.drag_spans.last();
  GarmentBoardPick pick;
  float mm_per_px = 0.0f;
  if (!garment_board_pick_bound(C, pieces, edit.mval, span.piece_id, pick, mm_per_px) ||
      pick.entity_uid != span.entity_uid)
  {
    return;
  }
  /* The walk's first end is interval_start going forward, interval_end going back. */
  const bool forward = span.direction == GARMENT_CURVE_DIRECTION_FORWARD;
  const bool moves_start = (edit.handle_end == 0) == forward;
  constexpr double min_extent = 0.01;
  if (moves_start) {
    span.interval_start = std::clamp(pick.t, 0.0, span.interval_end - min_extent);
  }
  else {
    span.interval_end = std::clamp(pick.t, span.interval_start + min_extent, 1.0);
  }
}

/** Ends of the selected seam's sides, the one under the cursor highlighted, and the drag. */
static void edit_overlay_handles(const GarmentDocument *document,
                                 const int seam_id,
                                 GarmentToolOverlay &r_overlay)
{
  const GarmentSeam *seam = seam_find(document, seam_id);
  if (seam == nullptr) {
    return;
  }
  const float3 rgb = BKE_garment_seam_color(seam_id);
  for (const int side : {0, 1}) {
    const Vector<GarmentSeamSpan> spans = (edit.dragging && side == edit.handle_side) ?
                                              edit.drag_spans :
                                              seam_side_spans(*seam, side);
    if (spans.is_empty()) {
      continue;
    }
    if (edit.dragging && side == edit.handle_side) {
      for (const GarmentSeamSpan &span : spans) {
        GarmentToolLine line;
        line.piece_id = span.piece_id;
        line.points = BKE_garment_span_polyline(document, span);
        line.color = float4(1.0f, 1.0f, 1.0f, 0.9f);
        r_overlay.lines.append(std::move(line));
      }
    }
    for (const int end : {0, 1}) {
      const GarmentSeamSpan &span = end == 0 ? spans.first() : spans.last();
      GarmentToolDot dot;
      dot.piece_id = span.piece_id;
      dot.point = BKE_garment_span_point(document, span, double(end));
      const bool hot = side == edit.handle_side && end == edit.handle_end;
      dot.color = hot ? float4(1.0f, 0.85f, 0.2f, 1.0f) : float4(rgb.x, rgb.y, rgb.z, 1.0f);
      r_overlay.dots.append(dot);
    }
  }
}

/** The selected seam as the modal last saw it; the overlay has no scene. */
static int edit_overlay_seam = 0;

bool garment_seam_edit_overlay(const GarmentDocument *document, GarmentToolOverlay &r_overlay)
{
  if (!edit.active || document == nullptr) {
    return false;
  }
  if (edit_overlay_seam != 0) {
    edit_overlay_handles(document, edit_overlay_seam, r_overlay);
  }
  return true;
}

static void edit_status(bContext *C)
{
  ED_workspace_status_text(
      C,
      IFACE_(
          "编辑缝合：单击缝线选中 · 拖动端点改区间 · Ctrl+B 翻转 B 侧 · Delete 删除 · Esc 退出"));
}

static void edit_end(bContext *C)
{
  edit = SeamEdit();
  edit_overlay_seam = 0;
  ED_workspace_status_text(C, nullptr);
  if (ARegion *region = CTX_wm_region(C)) {
    ED_region_tag_redraw(region);
  }
}

static void edit_notify(bContext *C, Scene *scene)
{
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  if (ARegion *region = CTX_wm_region(C)) {
    ED_region_tag_redraw(region);
  }
}

static wmOperatorStatus garment_seam_edit_invoke(bContext *C,
                                                 wmOperator *op,
                                                 const wmEvent * /*event*/)
{
  if (!garment_view_region_set(C) || CTX_wm_region_view3d(C) == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Edit seams on the pattern board in a 3D View");
    return OPERATOR_CANCELLED;
  }
  edit = SeamEdit();
  edit.active = true;
  edit_overlay_seam = seam_selected(CTX_data_scene(C));
  WM_event_add_modal_handler(C, op);
  edit_status(C);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus garment_seam_edit_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    edit_end(C);
    return OPERATOR_CANCELLED;
  }
  GarmentDocument *document = scene->garment;
  Vector<GarmentBoardPiece> pieces;
  garment_board_pieces(C, pieces);
  if (ISMOUSE(event->type) || ISMOUSE_BUTTON(event->type)) {
    edit.mval = float2(event->mval[0], event->mval[1]);
  }
  const int selected = seam_selected(scene);
  wmOperatorStatus status = OPERATOR_RUNNING_MODAL;
  bool ended = false;
  char message[256] = {};

  if (event->type == EVT_MODAL_MAP) {
    switch (event->val) {
      case GARMENT_SEW_KM_CANCEL:
        if (edit.dragging) {
          edit.dragging = false;
        }
        else {
          ended = true;
        }
        break;
      case GARMENT_SEW_KM_FLIP:
        if (selected != 0) {
          if (BKE_garment_seam_reverse(document, selected, 1, message, sizeof(message))) {
            ED_undo_push(C, "Reverse Seam Side");
            edit_notify(C, scene);
          }
          else {
            BKE_report(op->reports, RPT_ERROR, message);
          }
        }
        break;
      case GARMENT_SEW_KM_DELETE:
        if (selected != 0) {
          if (BKE_garment_seam_delete(document, selected, message, sizeof(message))) {
            garment_id_int_set(&scene->id, GARMENT_SEAM_SELECTED_PROP, 0);
            ED_undo_push(C, "Delete Seam");
            edit_notify(C, scene);
          }
          else {
            BKE_report(op->reports, RPT_ERROR, message);
          }
        }
        break;
      default:
        break;
    }
  }
  else {
    switch (event->type) {
      case MOUSEMOVE:
        if (edit.dragging) {
          edit_drag(C, pieces);
        }
        else {
          edit_hover_handle(C, document, pieces, selected);
        }
        break;
      case LEFTMOUSE:
        if (event->val == KM_PRESS) {
          edit_hover_handle(C, document, pieces, selected);
          if (edit.handle_side >= 0) {
            const GarmentSeam *seam = seam_find(document, selected);
            edit.drag_spans = seam_side_spans(*seam, edit.handle_side);
            edit.dragging = true;
          }
          else {
            GarmentBoardPick pick;
            float mm_per_px = 0.0f;
            const int seam_id = garment_board_pick_bound(
                                    C, pieces, edit.mval, 0, pick, mm_per_px) ?
                                    seam_at_pick(document, pick) :
                                    0;
            garment_id_int_set(&scene->id, GARMENT_SEAM_SELECTED_PROP, seam_id);
            edit_notify(C, scene);
          }
        }
        else if (event->val == KM_RELEASE && edit.dragging) {
          edit.dragging = false;
          if (BKE_garment_seam_side_set(
                  document, selected, edit.handle_side, edit.drag_spans, message, sizeof(message)))
          {
            ED_undo_push(C, "Move Seam End");
            edit_notify(C, scene);
          }
          else {
            BKE_report(op->reports, RPT_ERROR, message);
          }
        }
        break;
      case RIGHTMOUSE:
        if (event->val == KM_PRESS) {
          ended = !edit.dragging;
          edit.dragging = false;
        }
        break;
      default:
        status = OPERATOR_PASS_THROUGH;
        break;
    }
  }
  edit_overlay_seam = seam_selected(scene);
  garment_board_pieces_release(document, pieces);
  if (ended) {
    edit_end(C);
    return OPERATOR_FINISHED;
  }
  if (ARegion *region = CTX_wm_region(C)) {
    ED_region_tag_redraw(region);
  }
  return status;
}

static void garment_seam_edit_cancel(bContext *C, wmOperator * /*op*/)
{
  edit_end(C);
}

void GARMENT_OT_seam_edit(wmOperatorType *ot)
{
  ot->name = "Edit Seams";
  ot->idname = "GARMENT_OT_seam_edit";
  ot->description =
      "Select a seam on the pattern board, drag the ends of its sides, flip side B with Ctrl+B, "
      "or delete it";
  ot->invoke = garment_seam_edit_invoke;
  ot->modal = garment_seam_edit_modal;
  ot->cancel = garment_seam_edit_cancel;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_BLOCKING;
}

/* -------------------------------------------------------------------- */
/** \name Seam edits by id
 * \{ */

using SeamEditFn = bool (*)(GarmentDocument *document, wmOperator *op, char *message, size_t len);

static wmOperatorStatus seam_edit_exec(bContext *C, wmOperator *op, const SeamEditFn fn)
{
  Scene *scene = CTX_data_scene(C);
  GarmentDocument *document = scene->garment;
  Vector<GarmentSketchHold> held;
  garment_bind_sketches(document, held);
  char message[256] = {};
  const bool ok = fn(document, op, message, sizeof(message));
  garment_unbind_sketches(document, held);
  if (!ok) {
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus garment_seam_resolve_exec(bContext *C, wmOperator *op)
{
  return seam_edit_exec(
      C, op, [](GarmentDocument *document, wmOperator *op, char *message, size_t len) {
        return BKE_garment_seam_resolve(document,
                                        RNA_int_get(op->ptr, "seam_id"),
                                        RNA_boolean_get(op->ptr, "as_ease"),
                                        message,
                                        len);
      });
}

void GARMENT_OT_seam_resolve(wmOperatorType *ot)
{
  ot->name = "Settle Seam Length Difference";
  ot->idname = "GARMENT_OT_seam_resolve";
  ot->description =
      "Settle a seam sewn with a length difference: store it as designed ease, or keep the "
      "ease at 0 and report the difference as an error";
  ot->exec = garment_seam_resolve_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "seam_id", 0, 0, INT_MAX, "Seam ID", "Stable seam id", 0, 1000);
  RNA_def_boolean(ot->srna,
                  "as_ease",
                  true,
                  "As Ease",
                  "Store the length difference as designed ease; off keeps it as an error");
}

static wmOperatorStatus garment_seam_reverse_exec(bContext *C, wmOperator *op)
{
  return seam_edit_exec(
      C, op, [](GarmentDocument *document, wmOperator *op, char *message, size_t len) {
        return BKE_garment_seam_reverse(document,
                                        RNA_int_get(op->ptr, "seam_id"),
                                        RNA_enum_get(op->ptr, "side"),
                                        message,
                                        len);
      });
}

void GARMENT_OT_seam_reverse(wmOperatorType *ot)
{
  static const EnumPropertyItem side_items[] = {
      {0, "A", 0, "A", ""},
      {1, "B", 0, "B", ""},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Reverse Seam Side";
  ot->idname = "GARMENT_OT_seam_reverse";
  ot->description = "Walk one side of a seam the other way";
  ot->exec = garment_seam_reverse_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "seam_id", 0, 0, INT_MAX, "Seam ID", "Stable seam id", 0, 1000);
  RNA_def_enum(ot->srna, "side", side_items, 1, "Side", "");
}

static wmOperatorStatus garment_seam_delete_exec(bContext *C, wmOperator *op)
{
  return seam_edit_exec(
      C, op, [](GarmentDocument *document, wmOperator *op, char *message, size_t len) {
        return BKE_garment_seam_delete(document, RNA_int_get(op->ptr, "seam_id"), message, len);
      });
}

void GARMENT_OT_seam_delete(wmOperatorType *ot)
{
  ot->name = "Delete Seam";
  ot->idname = "GARMENT_OT_seam_delete";
  ot->description = "Remove a seam; its edges stay";
  ot->exec = garment_seam_delete_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "seam_id", 0, 0, INT_MAX, "Seam ID", "Stable seam id", 0, 1000);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Keymap
 * \{ */

/**
 * The default items live in `blender_default.py` (km_garment_sew_modal_map): loading the
 * Python key configuration clears the items of every default keymap. The ones added here
 * only serve a session without it, such as a background run.
 */
void garment_sew_modal_keymap(wmKeyConfig *keyconf)
{
  static const EnumPropertyItem modal_items[] = {
      {GARMENT_SEW_KM_CANCEL, "CANCEL", 0, "Cancel", "Drop what is being placed, or end the tool"},
      {GARMENT_SEW_KM_CONFIRM, "CONFIRM", 0, "Confirm", "Close the side being built"},
      {GARMENT_SEW_KM_FLIP, "FLIP", 0, "Flip", "Walk the side the other way"},
      {GARMENT_SEW_KM_STEP_BACK, "STEP_BACK", 0, "Step Back", "Drop the last span or seam"},
      {GARMENT_SEW_KM_DELETE, "DELETE", 0, "Delete", "Delete the selected seam"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  wmKeyMap *keymap = WM_modalkeymap_find(keyconf, "Garment Sew Modal Map");
  if (keymap && keymap->modal_items) {
    return;
  }
  keymap = WM_modalkeymap_ensure(keyconf, "Garment Sew Modal Map", modal_items);
  struct Item {
    int16_t type;
    int16_t modifier;
    int value;
  };
  const Item items[] = {
      {EVT_ESCKEY, KM_NOTHING, GARMENT_SEW_KM_CANCEL},
      {EVT_RETKEY, KM_NOTHING, GARMENT_SEW_KM_CONFIRM},
      {EVT_PADENTER, KM_NOTHING, GARMENT_SEW_KM_CONFIRM},
      {EVT_BKEY, KM_CTRL, GARMENT_SEW_KM_FLIP},
      {EVT_ZKEY, KM_CTRL, GARMENT_SEW_KM_STEP_BACK},
      {EVT_DELKEY, KM_NOTHING, GARMENT_SEW_KM_DELETE},
      {EVT_XKEY, KM_NOTHING, GARMENT_SEW_KM_DELETE},
  };
  for (const Item &item : items) {
    KeyMapItem_Params params{};
    params.type = item.type;
    params.value = KM_PRESS;
    params.modifier = item.modifier;
    params.direction = KM_ANY;
    WM_modalkeymap_add_item(keymap, &params, item.value);
  }
  WM_modalkeymap_assign(keymap, "GARMENT_OT_sew");
  WM_modalkeymap_assign(keymap, "GARMENT_OT_seam_edit");
}

/** \} */

}  // namespace blender
