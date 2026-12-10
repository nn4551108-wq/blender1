/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_shell_pull_face.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

/** Point at normalized UV, as #CurveOnSurf stores it. */
static void face_point_at_uv(Nurb *nu, float s, float t, float p[3])
{
  if (face_exact_ok(nu) && face_eval(nu, s, t, p, nullptr, nullptr)) {
    return;
  }
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
  float du[3], dv[3], duu[3], duv[3], dvv[3];
  BKE_nurb_eval_surface(
      nu, umin + (umax - umin) * s, vmin + (vmax - vmin) * t, p, du, dv, duu, duv, dvv);
}

static bool pcurve_is_cyclic(const CurveOnSurf &cos)
{
  for (const Nurb &cnu : cos.nurb_list) {
    if (cnu.flagu & CU_NURB_CYCLIC) {
      return true;
    }
  }
  return false;
}

static wmOperatorStatus sheet_pull_exec(bContext *C, wmOperator *op)
{
  if (const auto status = sheet_node_command(C, op)) {
    return *status;
  }
  const float distance = RNA_float_get(op->ptr, "distance");
  if (fabsf(distance) <= 1.0e-8f) {
    return OPERATOR_CANCELLED;
  }
  const char *err = "Pull face failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (!sheet_owner_writable(ob) || BLI_listbase_is_empty(&cu->sheet_faces)) {
    BKE_report(op->reports, RPT_ERROR, "Select a writable Sheet with initialized topology");
    return OPERATOR_CANCELLED;
  }
  int face_id = RNA_int_get(op->ptr, "face_id");
  CurveSheetFace *face = face_by_id(cu, face_id);
  if (face_id != 0 && face == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "The named face is no longer on the sheet");
    return OPERATOR_CANCELLED;
  }
  if (face == nullptr) {
    /* The one selected face. Several, or none, is an error: quietly taking the first face of
     * the sheet pulled a face the user never pointed at. */
    int selected = 0;
    for (CurveSheetFace &it : cu->sheet_faces) {
      if (it.flag & CU_SHEET_FACE_SELECT) {
        face = &it;
        selected++;
      }
    }
    if (selected > 1) {
      BKE_report(op->reports, RPT_ERROR, "Select one face to pull, or point at one");
      return OPERATOR_CANCELLED;
    }
  }
  if (face == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "The sheet has no face");
    return OPERATOR_CANCELLED;
  }
  const bool moving = RNA_boolean_get(op->ptr, "move");
  const int resolved_face_id = face->face_id;
  float3 move_dir(0.0f);
  if (moving) {
    /* A move without a drag needs the direction: the property, or the face's own first axis. */
    const float flat = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
    float3 n;
    if (face_plane(cu, face, flat, n)) {
      float dir[3] = {0.0f, 0.0f, 0.0f};
      if (RNA_struct_property_is_set(op->ptr, "direction")) {
        RNA_float_get_array(op->ptr, "direction", dir);
      }
      move_dir = float3(dir[0], dir[1], dir[2]);
      if (math::length_squared(move_dir) < 1.0e-12f) {
        /* No direction given: across the face, which is the first axis of its plane. */
        const float3 ref = (fabsf(n.z) > 0.9f) ? float3(1.0f, 0.0f, 0.0f) :
                                                 float3(0.0f, 0.0f, 1.0f);
        move_dir = math::cross(ref, n);
      }
    }
  }
  Curve *snapshot = sheet_snapshot(ob);
  if (snapshot == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Could not save the sheet before pulling the face");
    return OPERATOR_CANCELLED;
  }
  Vector<CurveHistRef> pulled_refs;
  sheet_refs_of_faces(snapshot, {resolved_face_id}, pulled_refs);
  const char *why = moving ? "Move face failed" : "Pull face failed";
  const bool pulled = moving ? sheet_move_apply(ob, resolved_face_id, move_dir, distance, &why) :
                               sheet_pull_apply(ob, resolved_face_id, distance, &why);
  if (!pulled) {
    sheet_restore(ob, snapshot);
  }
  BKE_id_free(nullptr, snapshot);
  sheet_tag(C, ob);
  if (!pulled) {
    BKE_report(op->reports, RPT_ERROR, why);
    return OPERATOR_CANCELLED;
  }
  /* The sketches drawn on this face follow it: the same refresh Refresh Links runs, so a face
   * edit does not leave them behind. */
  ed_sketch_follow_sheet(C, ob);
  Curve *pulled_cu = id_cast<Curve *>(ob->data);
  sheet_delta_link(pulled_cu, resolved_face_id, resolved_face_id, SREL_MODIFIED);
  if (!ed_curve_history_replaying()) {
    ed_curve_history_append_sheet_faces(
        C, ob, CU_HIST_SHEET_PULL, pulled_refs, distance, 0.0f, moving ? 1 : 0);
  }
  if (moving && !ed_curve_history_replaying()) {
    /* A move goes the way it went: the replay reads the direction back. */
    if (CurveHistStep *step = pulled_cu->hist_steps.last()) {
      if (step->type == CU_HIST_SHEET_PULL) {
        copy_v3_v3(step->extrude_dir, move_dir);
      }
    }
  }
  if (moving) {
    BKE_reportf(op->reports, RPT_INFO, "Moved face %d by %.4f", resolved_face_id, distance);
  }
  else {
    BKE_reportf(op->reports, RPT_INFO, "Pulled face %d by %.4f", resolved_face_id, distance);
  }
  return OPERATOR_FINISHED;
}

void ed_sheet_set_boundary_continuity(Object *ob, int level)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    return;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (BLI_listbase_is_empty(&cu->sheet_faces)) {
    sheet_rebuild(ob);
  }
  level = clamp_i(level, 0, 2);
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.partner_edge_id != 0) {
      continue;
    }
    edge.continuity = char(level);
    edge.flag = short(edge.flag & ~(CU_SHEET_EDGE_NON_G1 | CU_SHEET_EDGE_NON_G2));
    if (level == 0) {
      edge.flag = short(edge.flag | CU_SHEET_EDGE_NON_G1);
    }
    else if (level == 1) {
      edge.flag = short(edge.flag | CU_SHEET_EDGE_NON_G2);
    }
  }
}

void SURFACE_OT_sheet_pull_face(wmOperatorType *ot)
{
  sheet_node_command_rna(ot);
  ot->name = "Pull Sheet Face";
  ot->idname = "SURFACE_OT_sheet_pull_face";
  ot->description =
      "Push or pull one face along its normal. On a solid the faces around it follow and "
      "the solid stays closed; on an open sheet the face moves on its own";
  ot->invoke = sheet_pull_invoke;
  ot->modal = sheet_pull_modal;
  ot->cancel = sheet_pull_cancel;
  ot->exec = sheet_pull_exec;
  ot->poll = sheet_node_command_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  PropertyRNA *from_handle = RNA_def_boolean(
      ot->srna, "from_handle", false, "From Handle", "Begin a grab with the ready point press");
  RNA_def_property_flag(from_handle, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
  /* Not remembered: the next pull starts on the face it is pointed at, not the last one. */
  PropertyRNA *prop = RNA_def_int(ot->srna,
                                  "face_id",
                                  0,
                                  0,
                                  1000000,
                                  "Face",
                                  "Face id. Zero uses the face under the cursor, or the selection",
                                  0,
                                  1000);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_float(ot->srna,
                       "distance",
                       0.1f,
                       -1000.0f,
                       1000.0f,
                       "Distance",
                       "Offset along the face normal, outward on a solid",
                       -10.0f,
                       10.0f);
  /* A drag starts at zero, not at the distance of the last pull. */
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_boolean(ot->srna,
                         "move",
                         false,
                         "Move In Plane",
                         "Slide the face within its own plane instead of along its normal");
  RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
}

void SURFACE_OT_sheet_move_face(wmOperatorType *ot)
{
  sheet_node_command_rna(ot);
  ot->name = "Move Sheet Face";
  ot->idname = "SURFACE_OT_sheet_move_face";
  ot->description =
      "Slide one face within its own plane. The faces around it follow its boundary, and the "
      "solid stays closed where they can take the slide";
  ot->invoke = sheet_pull_invoke;
  ot->modal = sheet_pull_modal;
  ot->cancel = sheet_pull_cancel;
  ot->exec = sheet_pull_exec;
  ot->poll = sheet_node_command_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  PropertyRNA *from_handle = RNA_def_boolean(
      ot->srna, "from_handle", false, "From Handle", "Begin a grab with the ready point press");
  RNA_def_property_flag(from_handle, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
  PropertyRNA *prop = RNA_def_int(ot->srna,
                                  "face_id",
                                  0,
                                  0,
                                  1000000,
                                  "Face",
                                  "Face id. Zero uses the face under the cursor, or the selection",
                                  0,
                                  1000);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_float(ot->srna,
                       "distance",
                       0.0f,
                       -1000.0f,
                       1000.0f,
                       "Distance",
                       "How far the face slides",
                       -10.0f,
                       10.0f);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  /* The shared modal reads this to know a move from a pull. */
  prop = RNA_def_boolean(ot->srna,
                         "move",
                         true,
                         "Move In Plane",
                         "Slide the face within its own plane instead of along its normal");
  RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
  prop = RNA_def_float_vector_xyz(
      ot->srna,
      "direction",
      3,
      nullptr,
      -FLT_MAX,
      FLT_MAX,
      "Direction",
      "Which way the face slides, within its plane. Unset: across the face",
      -1.0f,
      1.0f);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
}
