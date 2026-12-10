/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The offset operator: one face and its tangent chain, then the history step.
 * Part of sheet_offset.inc; included there in the order the code runs.
 */

static wmOperatorStatus sheet_offset_exec(bContext *C, wmOperator *op)
{
  if (const auto status = sheet_node_command(C, op)) {
    return *status;
  }
  KProfile profile("offset_face");
  const char *err = "Offset face failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  sheet_rebuild(ob);
  int face_id = RNA_int_get(op->ptr, "face_id");
  if (face_by_id(cu, face_id) == nullptr) {
    for (CurveSheetFace &face : cu->sheet_faces) {
      if (face.flag & CU_SHEET_FACE_SELECT) {
        face_id = face.face_id;
        break;
      }
    }
  }
  if (face_by_id(cu, face_id) == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Offset needs one face");
    return OPERATOR_CANCELLED;
  }
  const float distance = RNA_float_get(op->ptr, "distance");
  const bool with_tangent = RNA_boolean_get(op->ptr, "tangent");
  Curve *snapshot = sheet_snapshot(ob);
  if (snapshot == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Could not save the sheet before the offset");
    return OPERATOR_CANCELLED;
  }
  Vector<int> seeds = {face_id};
  Vector<int> moved;
  k_gather_offset_faces(cu, seeds, with_tangent, std::max(sheet_tol_of(cu), sheet_sample_tol(cu)), moved);
  profile.stage("prepare");
  const char *why = "Offset face failed";
  const bool ok = sheet_offset_faces(ob, seeds, distance, with_tangent, &why);
  profile.stage("offset");
  if (!ok) {
    sheet_restore(ob, snapshot);
    BKE_id_free(nullptr, snapshot);
    sheet_tag(C, ob);
    BKE_report(op->reports, RPT_ERROR, why);
    return OPERATOR_CANCELLED;
  }
  /* Name the faces from before the cut. A topology-changing offset gives them new ids, so the
   * result no longer carries the face the step has to find on the next replay. */
  Vector<CurveHistRef> refs;
  for (const int id : moved) {
    CurveHistRef ref;
    sheet_ref_make(snapshot, id, CU_SHEET_TAG_FACE, ref);
    refs.append(ref);
  }
  BKE_id_free(nullptr, snapshot);
  /* The offset faces that keep their ids sit on a moved carrier: modified, as a pull records
   * them. A cut with the moved face (K1b) gave them new ids, and the Boolean named those. */
  for (const int id : moved) {
    if (face_by_id(id_cast<Curve *>(ob->data), id) != nullptr) {
      sheet_delta_link(id_cast<Curve *>(ob->data), id, id, SREL_MODIFIED);
    }
  }
  sheet_validate(ob, "offset.commit");
  profile.stage("audit");
  ed_curve_history_append_sheet_faces(
      C, ob, CU_HIST_SHEET_OFFSET_FACE, refs, distance, 0.0f, with_tangent ? 1 : 0);
  sheet_tag(C, ob);
  BKE_reportf(op->reports, RPT_INFO, "Offset %d face(s) by %.4f", int(moved.size()), distance);
  profile.ok = true;
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_offset_face(wmOperatorType *ot)
{
  sheet_node_command_rna(ot);
  ot->name = "Offset Sheet Face";
  ot->idname = "SURFACE_OT_sheet_offset_face";
  ot->description =
      "Offset a face along its outward normal and meet the faces around it again. "
      "Faces tangent to it are taken with it. The sheet is left unchanged when the offset "
      "would remove a face or land on another one";
  ot->exec = sheet_offset_exec;
  ot->poll = sheet_node_command_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "face_id", 0, 0, 1000000, "Face", "Face to offset. Zero uses the selection", 0, 1000);
  RNA_def_float(ot->srna, "distance", 0.1f, -1000.0f, 1000.0f, "Distance", "Along the outward normal. Negative sinks the face", -10.0f, 10.0f);
  RNA_def_boolean(ot->srna, "tangent", true, "Tangent Chain", "Offset faces tangent to this one along with it");
}
