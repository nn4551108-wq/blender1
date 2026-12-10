/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The planar sheet (GN10a of memo/geometry_nodes_port_plan.md): the picked regions of a sketch,
 * each a flat face of a new open sheet,
 * region. The kernel builds it (#sheet_op::planar); this is the operator and the replay of its
 * step. Included after editcurve_sketch_feature.inc, whose sketch and pick helpers it uses.
 */

wmOperatorStatus ed_sheet_planar_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *sheet = step->out_surf;
  const CurveHistInput *in = step->inputs.first();
  Object *sketch_ob = (in != nullptr) ? in->ob : nullptr;
  if (sheet == nullptr || sheet->type != OB_SURF || sheet->data == nullptr ||
      !feature_is_sketch(sketch_ob))
  {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: the sketch or the sheet is gone", step->step_id);
    return OPERATOR_CANCELLED;
  }
  PlanarMade made;
  sheet_op::Body body = sheet_op::body_of(sheet);
  const sheet_op::Result r = sheet_op::planar(
      body, sketch_ob, feature_step_regions(*step), sheet_op::replay_context(*step), &made);
  ed_sketch_note_region_count(sketch_ob, made.region_count);
  if (!r.ok) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  DEG_id_tag_update(static_cast<ID *>(sheet->data), ID_RECALC_GEOMETRY);
  (void)C;
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sketch_planar_exec(bContext *C, wmOperator *op)
{
  Object *sketch_ob = feature_sketch_object(C);
  if (sketch_ob == nullptr) {
    Vector<EdSurfPick> curves, surfaces;
    ed_surface_collect(C, curves, surfaces);
    EdCurveHistParams params{};
    params.keep_original = 1;
    return ed_surface_construct(C, op, CU_HIST_PLANAR_CURVES, curves, params, "Planar") ?
               OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  Main *bmain = CTX_data_main(C);
  Object *sheet = BKE_object_add(
      bmain, CTX_data_scene(C), CTX_data_view_layer(C), OB_SURF, "Planar");
  /* At the origin, as an extrude puts its body: the faces are made in the world. */
  sheet_op::Body body;
  body.cu = id_cast<Curve *>(sheet->data);
  body.to_world = float4x4::identity();
  body.owner = sheet;
  PlanarMade made;
  const sheet_op::Result r = sheet_op::planar(body, sketch_ob, {}, sheet_op::Context(), &made);
  ed_sketch_note_region_count(sketch_ob, made.region_count);
  if (!r.ok) {
    BKE_id_delete(bmain, sheet);
    BKE_report(op->reports, RPT_ERROR, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  if (!ed_curve_history_append_sheet_planar(C, sheet, sketch_ob, made.sources)) {
    BKE_report(op->reports, RPT_WARNING, "The planar sheet was made but not recorded");
  }
  ed_sketch_feature_target_tag(C, sheet);
  /* The picked regions went into the sheet; their overlay would hide it. */
  if (!RNA_boolean_get(op->ptr, "keep_picks")) {
    feature_clear_picks(sketch_ob);
    if (ARegion *region = CTX_wm_region(C)) {
      ED_region_tag_redraw(region);
    }
  }
  BKE_reportf(op->reports,
              RPT_INFO,
              "Made a planar sheet of %d face%s",
              made.faces,
              made.faces == 1 ? "" : "s");
  return OPERATOR_FINISHED;
}

static bool planar_sheet_poll(bContext *C)
{
  if (feature_sketch_poll(C)) {
    return true;
  }
  if (!ed_surface_object_mode(C)) {
    return false;
  }
  Vector<EdSurfPick> curves, surfaces;
  ed_surface_collect(C, curves, surfaces);
  return !curves.is_empty();
}

void CURVE_OT_sketch_planar(wmOperatorType *ot)
{
  ot->name = "Planar Sheet";
  ot->idname = "CURVE_OT_sketch_planar";
  ot->description =
      "Make each picked closed region of the sketch a flat face of a new open sheet, bounded by "
      "the exact curves of the sketch, holes and all";
  ot->exec = sketch_planar_exec;
  ot->poll = planar_sheet_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_boolean(ot->srna,
                  "keep_picks",
                  false,
                  "Keep Picks",
                  "Leave the regions picked after the sheet is made");
}
