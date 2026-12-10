/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Seam, notch, and role edits as operators. Each one calls a single BKE edit,
 * which is one transaction and one undo step. The board tools build the same
 * calls from clicks, and scripts call these operators, so both make the same
 * document. This file does not call Python.
 */

#include <climits>

#include "DNA_garment_types.h"
#include "DNA_scene_types.h"

#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_garment.hh"
#include "BKE_report.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"
#include "RNA_prototypes.hh"

#include "DEG_depsgraph.hh"

#include "ED_screen.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

static const EnumPropertyItem garment_role_items[] = {
    {GARMENT_REF_CURVE, "CURVE", 0, "Curve", ""},
    {GARMENT_REF_OUTER, "OUTER", 0, "Outer", "Outline that bounds the cloth"},
    {GARMENT_REF_HOLE, "HOLE", 0, "Hole", "Closed loop cut out of the piece"},
    {GARMENT_REF_INTERNAL, "INTERNAL", 0, "Internal", "Line or shape inside the piece"},
    {GARMENT_REF_GRAIN, "GRAIN", 0, "Grain", ""},
    {GARMENT_REF_SYMMETRY, "SYMMETRY", 0, "Symmetry", "Centre line the piece unfolds about"},
    {GARMENT_REF_CUT, "CUT", 0, "Cut", ""},
    {0, nullptr, 0, nullptr, nullptr},
};

static const EnumPropertyItem garment_notch_type_items[] = {
    {GARMENT_NOTCH_SLIT, "SLIT", 0, "Slit", ""},
    {GARMENT_NOTCH_T, "T", 0, "T", ""},
    {0, nullptr, 0, nullptr, nullptr},
};

static const EnumPropertyItem garment_notch_anchor_items[] = {
    {GARMENT_ANCHOR_DISTANCE, "DISTANCE", 0, "Distance", "Millimetres from the start"},
    {GARMENT_ANCHOR_RATIO, "RATIO", 0, "Ratio", "Fraction of the arc length"},
    {GARMENT_ANCHOR_FEATURE, "FEATURE", 0, "Feature", "A sketch feature point"},
    {0, nullptr, 0, nullptr, nullptr},
};

/** Redraws and re-evaluates after a committed edit. */
static void garment_edit_notify(bContext *C, Scene *scene)
{
  DEG_id_tag_update(&scene->id, ID_RECALC_SYNC_TO_EVAL);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
}

static Vector<GarmentSeamSpan> garment_spans_get(wmOperator *op, const char *name)
{
  Vector<GarmentSeamSpan> spans;
  RNA_BEGIN (op->ptr, itemptr, name) {
    GarmentSeamSpan span;
    span.piece_id = RNA_int_get(&itemptr, "piece_id");
    span.entity_uid = RNA_int_get(&itemptr, "entity_uid");
    span.interval_start = RNA_float_get(&itemptr, "start");
    span.interval_end = RNA_float_get(&itemptr, "end");
    span.direction = RNA_int_get(&itemptr, "direction");
    spans.append(span);
  }
  RNA_END;
  return spans;
}

static wmOperatorStatus garment_seam_add_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  const Vector<GarmentSeamSpan> side_a = garment_spans_get(op, "side_a");
  const Vector<GarmentSeamSpan> side_b = garment_spans_get(op, "side_b");
  char message[256] = {};
  const int seam_id = BKE_garment_seam_create(
      scene->garment, side_a, side_b, RNA_float_get(op->ptr, "ease"), message, sizeof(message));
  if (seam_id == 0) {
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  garment_edit_notify(C, scene);
  return OPERATOR_FINISHED;
}

void GARMENT_OT_seam_add(wmOperatorType *ot)
{
  ot->name = "Add Seam";
  ot->idname = "GARMENT_OT_seam_add";
  ot->description =
      "Sew side A to side B. Each side is a chain of directed spans; the two starts meet, "
      "the two ends meet, and arc length is matched in between";
  ot->exec = garment_seam_add_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  PropertyRNA *prop = RNA_def_collection_runtime(
      ot->srna, "side_a", RNA_GarmentSeamSpanItem, "Side A", "Spans of side A, in walk order");
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
  prop = RNA_def_collection_runtime(
      ot->srna, "side_b", RNA_GarmentSeamSpanItem, "Side B", "Spans of side B, in walk order");
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
  RNA_def_float(ot->srna,
                "ease",
                0.0f,
                -1000.0f,
                1000.0f,
                "Designed Ease",
                "Prescribed length difference in millimetres",
                -100.0f,
                100.0f);
}

static wmOperatorStatus garment_notch_add_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  GarmentNotchSpec spec;
  spec.piece_id = RNA_int_get(op->ptr, "piece_id");
  spec.entity_uid = RNA_int_get(op->ptr, "entity_uid");
  spec.type = RNA_enum_get(op->ptr, "type");
  spec.anchor = RNA_enum_get(op->ptr, "anchor");
  spec.direction = RNA_boolean_get(op->ptr, "from_end") ? GARMENT_CURVE_DIRECTION_REVERSE :
                                                          GARMENT_CURVE_DIRECTION_FORWARD;
  spec.distance_mm = RNA_float_get(op->ptr, "distance");
  spec.ratio = RNA_float_get(op->ptr, "ratio");
  spec.feature_uid = RNA_int_get(op->ptr, "feature_uid");
  spec.pair_id = RNA_int_get(op->ptr, "pair_id");
  char message[256] = {};
  if (BKE_garment_notch_create(scene->garment, spec, message, sizeof(message)) == 0) {
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  garment_edit_notify(C, scene);
  return OPERATOR_FINISHED;
}

void GARMENT_OT_notch_add(wmOperatorType *ot)
{
  ot->name = "Add Notch";
  ot->idname = "GARMENT_OT_notch_add";
  ot->description = "Add a notch on a piece edge, anchored by distance, ratio, or feature point";
  ot->exec = garment_notch_add_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "piece_id", 0, 0, INT_MAX, "Piece ID", "Stable piece id", 0, 1000);
  RNA_def_int(ot->srna,
              "entity_uid",
              0,
              0,
              INT_MAX,
              "Entity UID",
              "Sketch entity the piece references",
              0,
              100000);
  RNA_def_enum(ot->srna, "type", garment_notch_type_items, GARMENT_NOTCH_SLIT, "Type", "");
  RNA_def_enum(ot->srna,
               "anchor",
               garment_notch_anchor_items,
               GARMENT_ANCHOR_RATIO,
               "Anchor",
               "What keeps the notch in place when the edge changes");
  RNA_def_boolean(ot->srna,
                  "from_end",
                  false,
                  "From End",
                  "Measure the distance or ratio from the end of the entity");
  RNA_def_float(ot->srna,
                "distance",
                0.0f,
                0.0f,
                100000.0f,
                "Distance",
                "Millimetres along the edge, for a distance anchor",
                0.0f,
                1000.0f);
  RNA_def_float_factor(ot->srna,
                       "ratio",
                       0.0f,
                       0.0f,
                       1.0f,
                       "Ratio",
                       "Arc-length fraction, for a ratio anchor",
                       0.0f,
                       1.0f);
  RNA_def_int(ot->srna,
              "feature_uid",
              0,
              0,
              INT_MAX,
              "Feature UID",
              "Feature point, for a feature anchor",
              0,
              100000);
  RNA_def_int(ot->srna,
              "pair_id",
              0,
              0,
              INT_MAX,
              "Pair ID",
              "Notches with the same nonzero pair id match across a seam",
              0,
              100);
}

static wmOperatorStatus garment_ref_role_set_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  char message[256] = {};
  if (!BKE_garment_ref_role_set(scene->garment,
                                RNA_int_get(op->ptr, "piece_id"),
                                RNA_int_get(op->ptr, "entity_uid"),
                                RNA_enum_get(op->ptr, "role"),
                                message,
                                sizeof(message)))
  {
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  garment_edit_notify(C, scene);
  return OPERATOR_FINISHED;
}

void GARMENT_OT_ref_role_set(wmOperatorType *ot)
{
  ot->name = "Set Edge Role";
  ot->idname = "GARMENT_OT_ref_role_set";
  ot->description = "Set what a piece's sketch entity is: outline, hole, internal line, or other";
  ot->exec = garment_ref_role_set_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "piece_id", 0, 0, INT_MAX, "Piece ID", "Stable piece id", 0, 1000);
  RNA_def_int(ot->srna,
              "entity_uid",
              0,
              0,
              INT_MAX,
              "Entity UID",
              "Sketch entity the piece references",
              0,
              100000);
  RNA_def_enum(ot->srna, "role", garment_role_items, GARMENT_REF_OUTER, "Role", "");
}

}  // namespace blender
