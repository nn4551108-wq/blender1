/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Editing a piece's sketch from the garment draw mode, and keeping the
 * document on its edges.
 *
 * Tab over a piece in the draw mode (GARMENT_OT_piece_edit) opens that piece's
 * sketch in the sketch editor with its select tool: drag points and segments,
 * bend curves, split and trim with the sketch's own tools. Esc there closes
 * the sketch and goes back to the draw mode.
 *
 * Whenever a sketch session on a piece's sketch ends, the steps it kept are
 * followed edge by edge (#BKE_garment_edges_follow_steps) and the piece's
 * references, seams and notches are carried onto the new edges
 * (#BKE_garment_piece_remap), in the same undo step as the sketch edit. What
 * lands nowhere is marked invalid and reported, never moved onto a guess.
 * This file does not call Python.
 */

#include "DNA_garment_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_sketch_types.h"

#include "BLI_listbase.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_garment.hh"
#include "BKE_garment_remap.hh"
#include "BKE_idprop.hh"
#include "BKE_layer.hh"
#include "BKE_main.hh"
#include "BKE_report.hh"
#include "BKE_sketch.hh"

#include "ED_curve.hh"
#include "ED_object.hh"
#include "ED_screen.hh"
#include "ED_undo.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

/** Scene ID property: the board draw tool to go back to after a piece's sketch, -1 for none. */
constexpr char GARMENT_EDIT_RETURN_PROP[] = "garment_edit_return_tool";

/** Window manager ID property for tests: [remaps done, edges moved, edges gone, spans moved,
 * spans lost, notches moved, notches lost, outer edges added]. */
constexpr char GARMENT_REMAP_REPORT_PROP[] = "garment_remap_report";

static void piece_edit_publish(bContext *C, const GarmentRemapReport &report, const int remaps)
{
  wmWindowManager *wm = CTX_wm_manager(C);
  if (wm == nullptr) {
    return;
  }
  const int values[8] = {remaps,
                         report.moved_edges,
                         report.gone_edges,
                         report.spans_moved,
                         report.spans_lost,
                         report.notches_moved,
                         report.notches_lost,
                         report.refs_added};
  IDP_ReplaceInGroup(
      IDP_EnsureProperties(&wm->id),
      bke::idprop::create(GARMENT_REMAP_REPORT_PROP, Span<int>(values, 8)).release());
}

/** The pieces drawn on \a ob's sketch: the piece and its clone, which share the curve. */
static Vector<int> piece_edit_pieces(const GarmentDocument *document, const Object *ob)
{
  Vector<int> ids;
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.sketch_object != nullptr && ob != nullptr &&
        (piece.sketch_object == ob || piece.sketch_object->data == ob->data))
    {
      ids.append(piece.id);
    }
  }
  return ids;
}

/** Follow the sketch session's steps on \a ob and carry the document with them. */
static void piece_edit_follow(bContext *C,
                              Scene *scene,
                              GarmentDocument *document,
                              Object *ob,
                              const Span<const IDProperty *> states)
{
  const Vector<int> ids = piece_edit_pieces(document, ob);
  if (ids.is_empty() || states.size() < 2) {
    return;
  }
  Vector<Sketch *> sketches;
  for (const IDProperty *state : states) {
    Sketch *sketch = BKE_sketch_read_group(state, nullptr);
    if (sketch == nullptr) {
      for (Sketch *s : sketches) {
        BKE_sketch_free(s);
      }
      return;
    }
    sketches.append(sketch);
  }
  Vector<const Sketch *> steps;
  for (const Sketch *sketch : sketches) {
    steps.append(sketch);
  }
  const Sketch *before = sketches.first();
  const Sketch *after = sketches.last();

  /* Every edge the pieces reference; a clone shares them, so the first piece decides. */
  const int piece_id = ids[0];
  Vector<int> uids;
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.id != piece_id) {
      continue;
    }
    for (const GarmentGeometryRef &ref : piece.refs) {
      if (!uids.contains(ref.entity_uid)) {
        uids.append(ref.entity_uid);
      }
    }
  }
  Vector<GarmentEdgeMap> maps;
  BKE_garment_edges_follow_steps(steps, uids, maps);

  /* The remap measures on the new sketch. */
  Vector<GarmentSketchHold> held;
  garment_bind_sketches(document, held);
  GarmentRemapReport report;
  char message[256] = {};
  const bool ok = BKE_garment_piece_remap(
      document, piece_id, maps, before, after, report, message, sizeof(message));
  garment_unbind_sketches(document, held);
  for (Sketch *sketch : sketches) {
    BKE_sketch_free(sketch);
  }
  const int remaps = report.moved_edges + report.gone_edges > 0 ? 1 : 0;
  piece_edit_publish(C, report, remaps);
  if (!ok) {
    WM_global_reportf(RPT_ERROR, "The pattern did not follow the edit: %s", message);
    return;
  }
  if (remaps == 0) {
    return;
  }
  /* No undo push here: the sketch operator ending now pushes one step holding both the sketch
   * and the document, so one Ctrl+Z takes back the edit and what followed it. */
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  const int lost = report.spans_lost + report.notches_lost + report.gone_edges;
  WM_global_reportf(
      lost > 0 ? RPT_WARNING : RPT_INFO,
      "%s: %d edges changed, %d gone; seams %d carried, %d lost; notches %d carried, %d "
      "lost%s",
      garment_piece_label(document, piece_id),
      report.moved_edges,
      report.gone_edges,
      report.spans_moved,
      report.spans_lost,
      report.notches_moved,
      report.notches_lost,
      lost > 0 ? ". What was lost is marked in the diagnostics" : "");
}

static void piece_edit_session_end(bContext *C, Object *ob, const Span<const IDProperty *> states)
{
  Scene *scene = CTX_data_scene(C);
  GarmentDocument *document = scene != nullptr ? scene->garment : nullptr;
  if (document == nullptr) {
    return;
  }
  piece_edit_follow(C, scene, document, ob, states);

  /* Back to the draw mode the edit was opened from, changed or not. */
  const int tool = garment_id_int(&scene->id, GARMENT_EDIT_RETURN_PROP, -1);
  if (tool >= 0) {
    garment_id_int_set(&scene->id, GARMENT_EDIT_RETURN_PROP, -1);
    wmOperatorType *ot = WM_operatortype_find("GARMENT_OT_board_draw", true);
    if (ot != nullptr) {
      PointerRNA ptr = WM_operator_properties_create_ptr(ot);
      RNA_enum_set(&ptr, "tool", tool);
      WM_operator_name_call_ptr(C, ot, wm::OpCallContext::InvokeDefault, &ptr, nullptr);
      WM_operator_properties_free(&ptr);
    }
  }
}

void garment_piece_edit_register()
{
  ED_curve_sketch_session_end_listen(piece_edit_session_end);
}

void garment_piece_edit_return(Scene *scene, const int tool)
{
  garment_id_int_set(&scene->id, GARMENT_EDIT_RETURN_PROP, tool);
}

static wmOperatorStatus garment_piece_edit_invoke(bContext *C,
                                                  wmOperator *op,
                                                  const wmEvent *event)
{
  Scene *scene = CTX_data_scene(C);
  GarmentDocument *document = scene->garment;
  int piece_id = RNA_int_get(op->ptr, "piece_id");
  if (piece_id == 0) {
    piece_id = garment_id_int(&scene->id, GARMENT_PICK_PIECE_PROP, 0);
  }
  const GarmentPiece *piece = nullptr;
  for (const GarmentPiece &iter : document->pieces) {
    piece = iter.id == piece_id ? &iter : piece;
  }
  if (piece == nullptr || piece->sketch_object == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Point at a piece to edit its sketch");
    return OPERATOR_CANCELLED;
  }
  Object *ob = piece->sketch_object;
  /* A clone's object shows the mirror image; edit the shared sketch on the original. */
  if (piece->mirror_piece_id != 0) {
    for (const GarmentPiece &twin : document->pieces) {
      if (twin.id == piece->mirror_piece_id && twin.sketch_object != nullptr &&
          twin.sketch_object->scale[0] > 0.0f)
      {
        ob = twin.sketch_object;
      }
    }
  }
  ViewLayer *view_layer = CTX_data_view_layer(C);
  BKE_view_layer_synced_ensure(*CTX_data_main(C), scene, view_layer);
  ed::object::base_deselect_all(
      *CTX_data_main(C), scene, view_layer, nullptr, ed::object::BA_DESELECT);
  if (Base *base = BKE_view_layer_base_find(view_layer, ob)) {
    ed::object::base_select(base, ed::object::BA_SELECT);
    ed::object::base_activate(C, base);
  }
  wmOperatorType *ot = WM_operatortype_find("CURVE_OT_sketch_enter", true);
  if (ot == nullptr) {
    return OPERATOR_CANCELLED;
  }
  PointerRNA ptr = WM_operator_properties_create_ptr(ot);
  const wmOperatorStatus status = WM_operator_name_call_ptr(
      C, ot, wm::OpCallContext::InvokeRegionWin, &ptr, event);
  WM_operator_properties_free(&ptr);
  if ((status & OPERATOR_FINISHED) == 0) {
    BKE_report(op->reports, RPT_ERROR, "Could not open the piece's sketch");
    return OPERATOR_CANCELLED;
  }
  const int back_to = RNA_int_get(op->ptr, "return_tool");
  garment_piece_edit_return(scene, back_to);
  return OPERATOR_FINISHED;
}

void GARMENT_OT_piece_edit(wmOperatorType *ot)
{
  ot->name = "Edit Piece Sketch";
  ot->idname = "GARMENT_OT_piece_edit";
  ot->description =
      "Open a piece's sketch to move points and segments, bend curves, or split edges; its seams "
      "and notches follow when the sketch is closed";
  ot->invoke = garment_piece_edit_invoke;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER;
  RNA_def_int(ot->srna,
              "piece_id",
              0,
              0,
              INT_MAX,
              "Piece ID",
              "Stable piece id; 0 takes the piece picked on the board",
              0,
              1000);
  PropertyRNA *prop = RNA_def_int(ot->srna,
                                  "return_tool",
                                  -1,
                                  -1,
                                  2,
                                  "Return Tool",
                                  "Draw tool to go back to when the sketch closes; -1 for none",
                                  -1,
                                  2);
  RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
}

}  // namespace blender
