/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * GARMENT_OT_piece_clone: the linked symmetric clone of a piece (the left sleeve of the right
 * sleeve), a linked duplicate of its object flipped on the board into the other side's zone,
 * sewn where the piece is sewn, on the mirrored side (#BKE_garment_piece_clone).
 *
 * GARMENT_OT_piece_unfold: unfold a half piece about its centre line. The
 * centre line is the edge last picked on the board (点选查看), or one given by
 * piece id and entity uid. The piece's sketch gets the mirrored half with
 * symmetric constraints (#BKE_garment_sketch_unfold), then the document records
 * it and mirrors what it can (#BKE_garment_piece_unfold); if the document edit
 * fails, the sketch is put back. One undo step. This file does not call Python.
 */

#include <cfloat>

#include "DNA_garment_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_sketch_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BKE_collection.hh"
#include "BKE_context.hh"
#include "BKE_garment.hh"
#include "BKE_garment_mirror.hh"
#include "BKE_garment_sew.hh"
#include "BKE_garment_zones.hh"
#include "BKE_lib_id.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BKE_sketch.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"

#include "ED_object.hh"
#include "ED_screen.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

/** Board gap between a piece and a clone put beside it, when there are no zones. */
constexpr float GARMENT_CLONE_GAP_MM = 100.0f;

static wmOperatorStatus garment_piece_unfold_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  GarmentDocument *document = scene->garment;
  int piece_id = RNA_int_get(op->ptr, "piece_id");
  int axis_uid = RNA_int_get(op->ptr, "axis_uid");
  if (piece_id == 0 && axis_uid == 0) {
    piece_id = garment_id_int(&scene->id, GARMENT_PICK_PIECE_PROP, 0);
    axis_uid = garment_id_int(&scene->id, GARMENT_PICK_ENTITY_PROP, 0);
  }
  if (piece_id == 0 || axis_uid == 0) {
    BKE_report(op->reports, RPT_ERROR, "Pick the centre line on the board first");
    return OPERATOR_CANCELLED;
  }
  const GarmentPiece *piece = nullptr;
  for (const GarmentPiece &iter : document->pieces) {
    if (iter.id == piece_id) {
      piece = &iter;
    }
  }
  Object *object = piece != nullptr ? piece->sketch_object : nullptr;
  if (object == nullptr || object->data == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "The piece has no sketch");
    return OPERATOR_CANCELLED;
  }
  Vector<int> uids;
  for (const GarmentGeometryRef &ref : piece->refs) {
    if (ELEM(ref.role, GARMENT_REF_OUTER, GARMENT_REF_INTERNAL, GARMENT_REF_HOLE) &&
        ref.entity_uid != axis_uid)
    {
      uids.append(ref.entity_uid);
    }
  }
  const char *piece_name = piece->name;
  char name[64];
  STRNCPY(name, piece_name);

  ID *data = static_cast<ID *>(object->data);
  const char *err = nullptr;
  Sketch *original = BKE_sketch_read_id(data, &err);
  Sketch *sketch = BKE_sketch_read_id(data, &err);
  Vector<std::pair<int, int>> pairs;
  bool ok = original != nullptr && sketch != nullptr &&
            BKE_garment_sketch_unfold(sketch, axis_uid, uids, pairs, &err) &&
            BKE_sketch_solve(sketch, nullptr, &err) && garment_sketch_write(object, sketch, &err);
  char message[256] = {};
  int seams = 0;
  int notches = 0;
  if (!ok) {
    STRNCPY(message, err != nullptr ? err : "Could not unfold the sketch");
  }
  else {
    /* Bound from the objects again, so the piece's sketch is the unfolded one. */
    Vector<GarmentSketchHold> held;
    garment_bind_sketches(document, held);
    ok = BKE_garment_piece_unfold(
        document, piece_id, axis_uid, &seams, &notches, message, sizeof(message));
    garment_unbind_sketches(document, held);
    if (!ok) {
      garment_sketch_write(object, original, &err);
    }
  }
  BKE_sketch_free(sketch);
  BKE_sketch_free(original);
  if (!ok) {
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  BKE_reportf(op->reports,
              RPT_INFO,
              "Unfolded %s: %d edges mirrored, %d seams and %d notches mirrored",
              name,
              int(pairs.size()),
              seams,
              notches);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, object);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

void GARMENT_OT_piece_unfold(wmOperatorType *ot)
{
  ot->name = "Unfold Symmetric Piece";
  ot->idname = "GARMENT_OT_piece_unfold";
  ot->description =
      "Unfold a half piece about its centre line: the other half is drawn mirrored and held "
      "symmetric, and the seams and notches whose pieces are all unfolded are mirrored too";
  ot->exec = garment_piece_unfold_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna,
              "piece_id",
              0,
              0,
              INT_MAX,
              "Piece ID",
              "Stable piece id; 0 with axis 0 takes the edge picked on the board",
              0,
              1000);
  RNA_def_int(ot->srna,
              "axis_uid",
              0,
              0,
              INT_MAX,
              "Centre Line",
              "Entity uid of the straight centre line",
              0,
              1000);
}

/** Lower-left and upper-right of a piece's outline on the board. The sketch must be bound. */
static bool clone_board_bounds(const GarmentDocument *document,
                               const GarmentPiece &piece,
                               const Sketch *sketch,
                               float2 &r_lo,
                               float2 &r_hi)
{
  float4x4 to_board;
  GarmentOutline outline;
  if (!garment_piece_to_board(document->board_object, piece.sketch_object, sketch, to_board) ||
      !BKE_garment_outline(document, piece.id, outline))
  {
    return false;
  }
  r_lo = float2(FLT_MAX);
  r_hi = float2(-FLT_MAX);
  for (const GarmentOutline::Sample &sample : outline.samples) {
    const float3 p = math::transform_point(
        to_board, float3(float(sample.point.x), float(sample.point.y), 0.0f));
    r_lo = math::min(r_lo, p.xy());
    r_hi = math::max(r_hi, p.xy());
  }
  return true;
}

/** The board x the clone's middle goes to: mirrored into the other side's zone, or beside. */
static float clone_target_x(const GarmentDocument *document,
                            const int part,
                            const float2 &lo,
                            const float2 &hi)
{
  const float middle = 0.5f * (lo.x + hi.x);
  GarmentBoardZones zones;
  if (garment_board_zones_get(document->board_object, zones)) {
    const GarmentBoardZone *from = nullptr;
    const GarmentBoardZone *to = nullptr;
    for (const GarmentBoardZone &zone : zones.zones) {
      from = (from == nullptr && zone.part == part) ? &zone : from;
      to = (to == nullptr && zone.part == BKE_garment_mirror_part(part)) ? &zone : to;
    }
    if (from != nullptr && to != nullptr && from != to) {
      /* As far from the other column's middle, on the other side of it. */
      const float from_mid = 0.5f * (from->min.x + from->max.x);
      const float to_mid = 0.5f * (to->min.x + to->max.x);
      return to_mid - (middle - from_mid);
    }
  }
  return hi.x + GARMENT_CLONE_GAP_MM + 0.5f * (hi.x - lo.x);
}

static wmOperatorStatus garment_piece_clone_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  GarmentDocument *document = scene->garment;
  int piece_id = RNA_int_get(op->ptr, "piece_id");
  if (piece_id == 0) {
    piece_id = garment_id_int(&scene->id, GARMENT_PICK_PIECE_PROP, 0);
  }
  if (piece_id == 0) {
    const GarmentPiece *active = garment_piece_for_object(document, CTX_data_active_object(C));
    piece_id = active != nullptr ? active->id : 0;
  }
  const GarmentPiece *piece = nullptr;
  for (const GarmentPiece &iter : document->pieces) {
    if (iter.id == piece_id) {
      piece = &iter;
    }
  }
  Object *source = piece != nullptr ? piece->sketch_object : nullptr;
  if (source == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Pick a piece on the board, or make one active");
    return OPERATOR_CANCELLED;
  }
  if (piece->mirror_piece_id != 0) {
    BKE_report(op->reports, RPT_ERROR, "The piece already has a symmetric clone");
    return OPERATOR_CANCELLED;
  }
  const int part = piece->body_part;
  const bool with_seams = RNA_boolean_get(op->ptr, "with_seams");

  Vector<GarmentSketchHold> held;
  garment_bind_sketches(document, held);
  float2 lo;
  float2 hi;
  const bool have_bounds = clone_board_bounds(
      document, *piece, garment_held_sketch(held, piece_id), lo, hi);

  /* A linked copy: the clone shares the piece's curve, so editing one edits both. */
  Object *clone = BKE_object_duplicate(bmain, source, eDupli_ID_Flags(0), 0);
  if (clone == nullptr) {
    garment_unbind_sketches(document, held);
    BKE_report(op->reports, RPT_ERROR, "Could not copy the piece");
    return OPERATOR_CANCELLED;
  }
  const int clone_part = BKE_garment_mirror_part(part);
  char name[MAX_ID_NAME - 2];
  SNPRINTF(name,
           "%s%s",
           source->id.name + 2,
           ELEM(clone_part, GARMENT_PART_SLEEVE_LEFT, GARMENT_PART_CUFF_LEFT)   ? ".L" :
           ELEM(clone_part, GARMENT_PART_SLEEVE_RIGHT, GARMENT_PART_CUFF_RIGHT) ? ".R" :
                                                                                  ".Mirror");
  BKE_id_rename(*bmain, clone->id, name);
  BKE_collection_object_add_from(bmain, scene, source, clone);
  /* The mirror image on the board: flipped across its own x. */
  clone->scale[0] = -source->scale[0];
  clone->rot[2] = -source->rot[2];
  if (have_bounds) {
    const float target = clone_target_x(document, part, lo, hi);
    clone->loc[0] = target + (0.5f * (lo.x + hi.x) - source->loc[0]);
  }

  char message[256] = {};
  int seams = 0;
  int notches = 0;
  const int clone_id = BKE_garment_piece_clone(document,
                                               piece_id,
                                               clone,
                                               clone->id.name + 2,
                                               with_seams,
                                               &seams,
                                               &notches,
                                               message,
                                               sizeof(message));
  garment_unbind_sketches(document, held);
  if (clone_id == 0) {
    ed::object::base_free_and_unlink(bmain, scene, clone);
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  DEG_id_tag_update(&clone->id, ID_RECALC_TRANSFORM);
  DEG_relations_tag_update(bmain);
  BKE_reportf(op->reports,
              RPT_INFO,
              "Cloned %s as %s: %d seams and %d notches mirrored",
              source->id.name + 2,
              clone->id.name + 2,
              seams,
              notches);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, clone);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

void GARMENT_OT_piece_clone(wmOperatorType *ot)
{
  ot->name = "Clone Symmetric Piece";
  ot->idname = "GARMENT_OT_piece_clone";
  ot->description =
      "Add the mirror twin of a piece, such as the left sleeve of a right sleeve: it shares the "
      "piece's sketch, so editing one edits both, and with seams it is sewn where the piece is, "
      "on the mirrored side";
  ot->exec = garment_piece_clone_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna,
              "piece_id",
              0,
              0,
              INT_MAX,
              "Piece ID",
              "Stable piece id; 0 takes the piece picked on the board, then the active one",
              0,
              1000);
  RNA_def_boolean(ot->srna,
                  "with_seams",
                  true,
                  "With Seams",
                  "Mirror the seams and notches of the piece onto the clone");
}

}  // namespace blender
