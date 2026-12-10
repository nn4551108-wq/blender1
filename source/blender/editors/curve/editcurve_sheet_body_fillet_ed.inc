/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_body_fillet.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

static FilletOpts fillet_opts_get(PointerRNA *ptr)
{
  FilletOpts o;
  o.radius = RNA_float_get(ptr, "radius");
  if (RNA_struct_find_property(ptr, "distance_b") != nullptr) {
    o.distance_b = RNA_float_get(ptr, "distance_b");
  }
  o.chamfer = RNA_enum_get(ptr, "profile") == 1;
  if (RNA_struct_find_property(ptr, "distance") != nullptr &&
      RNA_struct_property_is_set(ptr, "distance"))
  {
    const float distance = RNA_float_get(ptr, "distance");
    o.radius = std::abs(distance);
    o.chamfer = distance < 0.0f;
  }
  /* Distance-angle chamfer: angle is from the first face to the chamfer face, so the
   * other face is cut at radius * tan(angle). */
  if (o.chamfer && o.distance_b <= 0.0f && RNA_struct_find_property(ptr, "angle") != nullptr) {
    const float angle = RNA_float_get(ptr, "angle");
    if (angle > 1.0e-4f && angle < 1.56f) {
      o.distance_b = o.radius * tanf(angle);
    }
  }
  o.tangent_chain = RNA_boolean_get(ptr, "tangent_chain");
  o.numeric = RNA_enum_get(ptr, "solver") == 1;
  if (RNA_struct_find_property(ptr, "setback") != nullptr) {
    o.setback = RNA_float_get(ptr, "setback");
  }
  return o;
}

static void fillet_report(wmOperator *op, const FilletResult &res)
{
  if (res.made == 0) {
    BKE_report(op->reports, RPT_ERROR, res.why);
  }
  else if (res.skipped > 0) {
    BKE_reportf(op->reports,
                RPT_WARNING,
                "Fillet on %d edges, skipped %d: %s",
                res.made,
                res.skipped,
                res.why);
  }
  else if (!res.degraded_verts.is_empty()) {
    /* The fillets are in and the corners between them are open: the count is a warning,
     * not an error, and says how many corners stand there. */
    BKE_reportf(op->reports,
                RPT_WARNING,
                "Fillet on %d edges, %d corners left open: %s",
                res.made,
                int(res.degraded_verts.size()),
                res.why);
  }
  else {
    BKE_reportf(op->reports, RPT_INFO, "Fillet on %d edges", res.made);
  }
}

#include "editcurve_sheet_blends.inc"

/** Keep preprocessing, all selected edges and history in one transaction. */
static void sheet_fillet_commit(
    bContext *C, Object *ob, Curve *original, const Span<int> todo, const FilletOpts &opts)
{
  Vector<CurveHistRef> refs;
  sheet_refs_of_edges(original, todo, refs);
  Curve *result = sheet_snapshot(ob);
  sheet_restore(ob, original);
  ed_curve_history_base_capture(C, ob);
  sheet_restore(ob, result);
  BKE_id_free(nullptr, result);
  sheet_history_record_fillet(
      C, ob, refs, opts.radius, opts.chamfer, opts.tangent_chain, opts.numeric);
  if (!refs.is_empty()) {
    sheet_history_note_fillet_opts(ob, opts);
  }
}

/** The edges' fillet made at once, as one set of Make Fillets (A4 of memo/local_ops_api_plan.md).
 */
static wmOperatorStatus sheet_fillet_exec(bContext *C, wmOperator *op)
{
  const FilletOpts opts = fillet_opts_get(op->ptr);
  if (opts.radius <= 1.0e-8f) {
    return OPERATOR_CANCELLED;
  }
  /* The graph command adapter also reads the legacy radius/profile properties. */
  if (RNA_struct_property_is_set(op->ptr, "distance")) {
    RNA_float_set(op->ptr, "radius", opts.radius);
    RNA_enum_set(op->ptr, "profile", opts.chamfer ? 1 : 0);
  }
  if (const auto status = sheet_node_command(C, op)) {
    return *status;
  }
  const char *err = "Edge fillet failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err, false) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const int want = RNA_int_get(op->ptr, "edge_id");
  const Vector<int> todo = fillet_todo(cu, want);
  if (todo.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "The sheet has no shared edge to fillet");
    return OPERATOR_CANCELLED;
  }
  /* fillet_todo filters open edges. Refuse a mixed selection instead of silently dropping it. */
  if (want == 0 && ed_sheet_selected_physical_edge_count(cu, nullptr) > todo.size()) {
    BKE_report(op->reports, RPT_ERROR, "Every selected edge must have two adjacent faces");
    return OPERATOR_CANCELLED;
  }
  /* A fillet stops at least its radius short of a corner; a setback asked for below that is a
   * mistake in the input, not a corner that did not fit. */
  if (const char *why = sheet_blend_check(opts)) {
    BKE_report(op->reports, RPT_ERROR, why);
    return OPERATOR_CANCELLED;
  }
  Curve *original = sheet_snapshot(ob);
  sheet_sew(ob);
  const FilletResult res = sheet_fillet_apply(ob, todo, opts);
  const bool complete = res.made > 0 && res.skipped == 0 && res.degraded_verts.is_empty();
  if (complete) {
    sheet_fillet_commit(C, ob, original, todo, opts);
  }
  else {
    sheet_restore(ob, original);
    BKE_reportf(op->reports, RPT_ERROR, "Cannot commit Fillet/Chamfer: %s", res.why);
  }
  BKE_id_free(nullptr, original);
  sheet_tag(C, ob);
  if (complete) {
    fillet_report(op, res);
  }
  return complete ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
}

static wmOperatorStatus sheet_extend_exec(bContext *C, wmOperator *op)
{
  if (const auto status = sheet_node_command(C, op)) {
    return *status;
  }
  const char *err = "Extend failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const int want = RNA_int_get(op->ptr, "edge_id");
  const float distance = RNA_float_get(op->ptr, "distance");
  CurveSheetEdge *edge = nullptr;
  for (CurveSheetEdge &it : cu->sheet_edges) {
    if ((it.flag & CU_SHEET_EDGE_LAMINAR) == 0 || it.side < 0) {
      continue;
    }
    if (want != 0 && it.edge_id != want) {
      continue;
    }
    edge = &it;
    break;
  }
  if (edge == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "The sheet has no laminar edge to extend");
    return OPERATOR_CANCELLED;
  }
  if (nurb_at(cu, edge->nu_index) == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "The edge has no face");
    return OPERATOR_CANCELLED;
  }
  const int side = edge->side;
  const int edge_id = edge->edge_id;
  const int recorded = sheet_extend_side(ob, edge, distance);
  Vector<int> extended = {recorded};
  sheet_history_record_faces(C, ob, CU_HIST_SHEET_EXTEND, extended, distance, 0.0f, 0);
  if (CurveHistStep *step = id_cast<Curve *>(ob->data)->hist_steps.last()) {
    if (step->type == CU_HIST_SHEET_EXTEND) {
      /* The side of the face, so a rebuilt sheet can find this laminar edge again. */
      step->sheet_extend_side = side + 1;
    }
  }
  sheet_tag(C, ob);
  BKE_reportf(op->reports, RPT_INFO, "Extended edge %d by %.4f", edge_id, distance);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_thicken_exec(bContext *C, wmOperator *op)
{
  if (const auto status = sheet_node_command(C, op)) {
    return *status;
  }
  const char *err = "Thicken failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  const float thickness = RNA_float_get(op->ptr, "thickness");
  int faces_made = 0;
  const char *why = "Thicken failed";
  if (!sheet_thicken_body(ob, thickness, false, &faces_made, &why)) {
    sheet_tag(C, ob);
    BKE_report(op->reports, RPT_ERROR, why);
    return OPERATOR_CANCELLED;
  }
  sheet_validate(ob, "thicken.commit");
  Vector<int> any;
  for (CurveSheetFace &face : id_cast<Curve *>(ob->data)->sheet_faces) {
    any.append(face.face_id);
    break;
  }
  if (!any.is_empty()) {
    sheet_history_record_faces(C, ob, CU_HIST_SHEET_THICKEN, any, thickness, 0.0f, 0);
  }
  sheet_tag(C, ob);
  BKE_reportf(op->reports, RPT_INFO, "Thickened sheet with %d new faces", faces_made);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_hollow_exec(bContext *C, wmOperator *op)
{
  if (const auto status = sheet_node_command(C, op)) {
    return *status;
  }
  const char *err = "Hollow failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  const float thickness = RNA_float_get(op->ptr, "thickness");
  int faces = 0;
  const char *why = "Hollow failed";
  if (!sheet_thicken_body(ob, thickness, true, &faces, &why)) {
    sheet_tag(C, ob);
    BKE_report(op->reports, RPT_ERROR, why);
    return OPERATOR_CANCELLED;
  }
  sheet_validate(ob, "hollow.commit");
  Vector<int> any;
  for (CurveSheetFace &face : id_cast<Curve *>(ob->data)->sheet_faces) {
    any.append(face.face_id);
    break;
  }
  if (!any.is_empty()) {
    sheet_history_record_faces(C, ob, CU_HIST_SHEET_THICKEN, any, thickness, 0.0f, 2);
  }
  sheet_tag(C, ob);
  BKE_reportf(op->reports, RPT_INFO, "Hollowed sheet with %d new faces", faces);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_edge_set_exec(bContext *C, wmOperator *op)
{
  const char *err = "Could not set the edge";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const int edge_id = RNA_int_get(op->ptr, "edge_id");
  CurveSheetEdge *edge = edge_by_id(cu, edge_id);
  if (edge == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "That sheet edge does not exist");
    return OPERATOR_CANCELLED;
  }
  const int level = RNA_enum_get(op->ptr, "level");
  edge->flag = short(edge->flag & ~(CU_SHEET_EDGE_NON_G1 | CU_SHEET_EDGE_NON_G2));
  if (level == 0) {
    edge->flag = short(edge->flag | CU_SHEET_EDGE_NON_G1);
    edge->continuity = 0;
  }
  else if (level == 1) {
    edge->flag = short(edge->flag | CU_SHEET_EDGE_NON_G2);
    edge->continuity = 1;
  }
  else {
    edge->continuity = 2;
  }
  sheet_tag(C, ob);
  return OPERATOR_FINISHED;
}
