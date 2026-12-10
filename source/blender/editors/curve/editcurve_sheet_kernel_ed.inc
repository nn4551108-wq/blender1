/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_kernel.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

/**
 * Whether `step` made the face `face_id`. A Boolean stamps its step on the faces its tools
 * bring. A fillet face takes the rows of the edge it rounds, one level down, so it was made by
 * the fillet step whose reference names that edge.
 */
static bool k_step_made_face(const Curve *cu, const CurveHistStep &step, const int face_id)
{
  for (const CurveSheetTag &row : cu->sheet_tags) {
    if (row.elem_id != face_id || row.elem_kind != CU_SHEET_TAG_FACE) {
      continue;
    }
    if (step.type == CU_HIST_SHEET_BOOLEAN) {
      if (row.source_kind == CU_SHEET_SRC_TOOL && row.step_id == step.step_id) {
        return true;
      }
      continue;
    }
    for (const CurveHistRef &ref : listbase_typed<CurveHistRef>(step.refs)) {
      for (int s = 0; s < 2; s++) {
        if (!sheet_ref_has_source(ref, s) || row.source_kind != ref.source_kind[s] ||
            row.source_key != ref.source_key[s] || row.step_id != ref.step_id[s] ||
            row.sub_depth <= ref.sub_depth[s])
        {
          continue;
        }
        bool prefix = true;
        for (int d = 0; d < std::min<int>(ref.sub_depth[s], 4); d++) {
          prefix &= row.sub_path[d] == ref.sub_path[s][d];
        }
        if (prefix) {
          return true;
        }
      }
    }
  }
  return false;
}

/**
 * The one live step of `type` that made the faces `face_ids`. A corner patch goes with the
 * fillets around it and is not asked. None when no step made them all, or when two did: the
 * delete then does not guess which feature to take away.
 */
static CurveHistStep *k_feature_step(Curve *cu, const int type, const Span<int> face_ids)
{
  CurveHistStep *found = nullptr;
  for (CurveHistStep &step : cu->hist_steps) {
    if (step.type != type || (step.flag & CU_HIST_SUPPRESSED) != 0) {
      continue;
    }
    bool made = true;
    bool asked = false;
    for (const int face_id : face_ids) {
      if (k_face_has_role(cu, face_id, {CU_SHEET_ROLE_CORNER})) {
        continue;
      }
      asked = true;
      made &= k_step_made_face(cu, step, face_id);
    }
    if (!asked || !made) {
      continue;
    }
    if (found != nullptr) {
      return nullptr;
    }
    found = &step;
  }
  return found;
}

#include "editcurve_sheet_faces_change_ed.inc"

static bool sheet_delete_heal(bContext *C,
                              wmOperator *op,
                              Object *ob,
                              const Span<int> face_ids,
                              const bool geometric,
                              const char **r_err)
{
  if (geometric) {
    /* The faces by their tags, while they are there: a replay heals the same ones. */
    Vector<CurveHistRef> refs;
    if (!ed_curve_history_replaying()) {
      for (const int id : face_ids) {
        CurveHistRef ref;
        sheet_ref_make(id_cast<Curve *>(ob->data), id, CU_SHEET_TAG_FACE, ref);
        refs.append(ref);
      }
    }
    if (!sheet_heal_faces(ob, face_ids, r_err)) {
      return false;
    }
    /* A delete step that names no feature (#CurveHistStep.param_count zero): replayed, it heals
     * these faces again. Without it a replay brings them back. */
    if (!refs.is_empty()) {
      ed_curve_history_append_sheet_faces(C, ob, CU_HIST_SHEET_DELETE_FACE, refs, 0.0f, 0.0f, 0);
    }
    return true;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  bool fillet = !face_ids.is_empty();
  bool hole = !face_ids.is_empty();
  for (const int id : face_ids) {
    bool has_fillet = false;
    bool has_tool = false;
    for (const CurveSheetTag &tag : cu->sheet_tags) {
      if (tag.elem_id != id) {
        continue;
      }
      has_fillet |= ELEM(
          tag.role, CU_SHEET_ROLE_FILLET, CU_SHEET_ROLE_CHAMFER, CU_SHEET_ROLE_CORNER);
      has_tool |= tag.source_kind == CU_SHEET_SRC_TOOL;
    }
    fillet &= has_fillet;
    hole &= has_tool;
  }
  CurveHistStep *feature = fillet ? k_feature_step(cu, CU_HIST_SHEET_FILLET, face_ids) :
                           hole   ? k_feature_step(cu, CU_HIST_SHEET_BOOLEAN, face_ids) :
                                    nullptr;
  if (feature == nullptr) {
    return sheet_delete_heal(C, op, ob, face_ids, true, r_err);
  }
  sheet_history_record_faces(
      C, ob, CU_HIST_SHEET_DELETE_FACE, face_ids, 0.0f, 0.0f, feature->step_id);
  const wmOperatorStatus status = ed_curve_history_replay(C, op);
  if (status != OPERATOR_FINISHED) {
    *r_err = "Replaying without the deleted faces failed";
    return false;
  }
  return true;
}

#include "editcurve_sheet_kernel_shell_ed.inc"

static wmOperatorStatus sheet_draft_exec(bContext *C, wmOperator *op)
{
  if (const auto status = sheet_node_command(C, op)) {
    return *status;
  }
  KProfile profile("draft");
  const char *err = "Draft failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  sheet_rebuild(ob);
  const int neutral = RNA_int_get(op->ptr, "neutral_id");
  const float angle = RNA_float_get(op->ptr, "angle");
  Vector<int> faces;
  const int one = RNA_int_get(op->ptr, "face_id");
  if (one != 0) {
    faces.append(one);
  }
  else {
    for (CurveSheetFace &face : cu->sheet_faces) {
      if ((face.flag & CU_SHEET_FACE_SELECT) && face.face_id != neutral) {
        faces.append(face.face_id);
      }
    }
  }
  Curve *snapshot = sheet_snapshot(ob);
  const char *why = "Draft failed";
  Vector<int> rounds;
  const bool ok = snapshot != nullptr &&
                  sheet_draft_faces(ob, faces, neutral, angle, &why, &rounds);
  profile.stage("draft");
  if (!ok) {
    if (snapshot != nullptr) {
      sheet_restore(ob, snapshot);
      BKE_id_free(nullptr, snapshot);
    }
    sheet_tag(C, ob);
    BKE_report(op->reports, RPT_ERROR, why);
    return OPERATOR_CANCELLED;
  }
  /* The drafted faces keep their ids on a new carrier: modified, as a pull records them. */
  for (const int id : faces) {
    if (face_by_id(id_cast<Curve *>(ob->data), id) != nullptr) {
      sheet_delta_link(id_cast<Curve *>(ob->data), id, id, SREL_MODIFIED, SROLE_DRAFT);
    }
  }
  sheet_validate(ob, "draft.commit");
  profile.stage("audit");
  /* The step names the faces as they were before it: the commit gave the drafted ones the DRAFT
   * role, which a replay does not find on the faces the upstream steps build again. A round that
   * was made again is a new face, named as it is now, so a replay finds it. */
  cu = id_cast<Curve *>(ob->data);
  Vector<CurveHistRef> refs;
  CurveHistRef ref;
  sheet_ref_make(snapshot, neutral, CU_SHEET_TAG_FACE, ref);
  refs.append(ref);
  for (const int id : faces) {
    if (face_by_id(cu, id) != nullptr) {
      sheet_ref_make(snapshot, id, CU_SHEET_TAG_FACE, ref);
      refs.append(ref);
    }
  }
  for (const int id : rounds) {
    sheet_ref_make(cu, id, CU_SHEET_TAG_FACE, ref);
    refs.append(ref);
  }
  BKE_id_free(nullptr, snapshot);
  ed_curve_history_append_sheet_faces(C, ob, CU_HIST_SHEET_DRAFT, refs, 0.0f, angle, 0);
  sheet_tag(C, ob);
  profile.ok = true;
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_delete_face_exec(bContext *C, wmOperator *op)
{
  if (const auto status = sheet_node_command(C, op)) {
    return *status;
  }
  KProfile profile("delete_face");
  const char *err = "Delete face failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  Vector<int> faces;
  const int one = RNA_int_get(op->ptr, "face_id");
  if (one != 0) {
    faces.append(one);
  }
  else {
    for (CurveSheetFace &face : cu->sheet_faces) {
      if (face.flag & CU_SHEET_FACE_SELECT) {
        faces.append(face.face_id);
      }
    }
  }
  const char *why = "Delete face failed";
  if (!sheet_delete_heal(C, op, ob, faces, RNA_boolean_get(op->ptr, "geometric"), &why)) {
    BKE_report(op->reports, RPT_ERROR, why);
    return OPERATOR_CANCELLED;
  }
  profile.stage("heal");
  sheet_validate(ob, "delete-face.commit");
  profile.stage("audit");
  sheet_tag(C, ob);
  profile.ok = true;
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_shell_exec(bContext *C, wmOperator *op)
{
  if (const auto status = sheet_node_command(C, op)) {
    return *status;
  }
  KProfile profile("shell");
  const char *err = "Shell failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *snapshot = sheet_snapshot(ob);
  const char *why = "Shell failed";
  const bool ok = snapshot != nullptr && sheet_shell_body(ob,
                                                          RNA_int_get(op->ptr, "opening_id"),
                                                          RNA_float_get(op->ptr, "thickness"),
                                                          &why);
  if (!ok) {
    if (snapshot != nullptr) {
      sheet_restore(ob, snapshot);
      BKE_id_free(nullptr, snapshot);
    }
    sheet_tag(C, ob);
    BKE_report(op->reports, RPT_ERROR, why);
    return OPERATOR_CANCELLED;
  }
  /* The opening face is gone from the result. Name it from the snapshot, where its tags
   * still say which cap it was, so a later replay finds that cap on the rebuilt body.
   * A closed shell has no opening: operation 3 tells the replay to hollow the whole body. */
  const int opening_id = RNA_int_get(op->ptr, "opening_id");
  Vector<CurveHistRef> refs;
  if (opening_id != 0) {
    CurveHistRef ref;
    sheet_ref_make(snapshot, opening_id, CU_SHEET_TAG_FACE, ref);
    refs.append(ref);
  }
  BKE_id_free(nullptr, snapshot);
  profile.stage("shell");
  sheet_validate(ob, "shell.commit");
  profile.stage("audit");
  ed_curve_history_append_sheet_faces(C,
                                      ob,
                                      CU_HIST_SHEET_THICKEN,
                                      refs,
                                      RNA_float_get(op->ptr, "thickness"),
                                      0.0f,
                                      opening_id == 0 ? 3 : 1);
  sheet_tag(C, ob);
  profile.ok = true;
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_mirror_execute(bContext *C, wmOperator *op);
static wmOperatorStatus sheet_mirror_invoke(bContext *C, wmOperator *op, const wmEvent *event);
static wmOperatorStatus sheet_mirror_modal(bContext *C, wmOperator *op, const wmEvent *event);
static wmOperatorStatus sheet_mirror_confirm_invoke(bContext *C,
                                                    wmOperator *op,
                                                    const wmEvent *event);
static void sheet_mirror_cancel(bContext *C, wmOperator *op);
static void sheet_mirror_ui(bContext *C, wmOperator *op);
static float4x4 sheet_mirror_local_reflection_matrix(const Object *ob,
                                                     const float3 &world_origin,
                                                     const float3 &world_normal);
static void sheet_mirror_world_plane_to_local(const Object *ob,
                                              const float3 &world_origin,
                                              const float3 &world_normal,
                                              float3 &r_origin,
                                              float3 &r_normal);
static wmOperatorStatus sheet_mirror_instance_history(bContext *C,
                                                      wmOperator *op,
                                                      CurveHistStep *step,
                                                      Object *result,
                                                      Object *source,
                                                      const sheet_op::MirrorParams &params);

static wmOperatorStatus sheet_mirror_exec(bContext *C, wmOperator *op)
{
  return sheet_mirror_execute(C, op);
}

static void sheet_mirror_properties(wmOperatorType *ot)
{
  sheet_node_command_rna(ot);
  RNA_def_float_vector(ot->srna,
                       "origin",
                       3,
                       nullptr,
                       -1000.0f,
                       1000.0f,
                       "Origin",
                       "A point on the mirror plane",
                       -10.0f,
                       10.0f);
  RNA_def_float_vector(ot->srna,
                       "normal",
                       3,
                       nullptr,
                       -1.0f,
                       1.0f,
                       "Normal",
                       "Normal of the mirror plane",
                       -1.0f,
                       1.0f);
  RNA_def_boolean(ot->srna,
                  "world_space",
                  false,
                  "World Space Plane",
                  "Interpret the stored plane as a world-space plane");
  RNA_def_boolean(ot->srna, "union", false, "Union", "Sew the reflection to the original body");
  RNA_def_boolean(ot->srna,
                  "cut_down",
                  false,
                  "Cut down mirror plane",
                  "Cut away the side opposite the mirror before reflecting");
  RNA_def_boolean(ot->srna,
                  "make_instances",
                  false,
                  "Make Instances",
                  "Create a linked object instance with a reflected transform");
}

static Object *sheet_split_inside_new(bContext *C, Object *host);
static bool sheet_world_bounds(Object *ob, float3 &r_min, float3 &r_max);

/** Split outputs and generated cutters own private Curve data. Remove both on refusal. */
static void sheet_split_temporary_delete(Main *bmain, Object *object)
{
  Curve *data = id_cast<Curve *>(object->data);
  BKE_id_delete(bmain, object);
  BKE_id_delete(bmain, data);
}

static wmOperatorStatus sheet_split_by_plane(bContext *C,
                                             Object *ob,
                                             const float3 &origin,
                                             float3 normal,
                                             const float extent,
                                             const char **r_msg)
{
  if (math::length_squared(normal) < 1.0e-12f) {
    *r_msg = "Split needs a plane normal";
    return OPERATOR_CANCELLED;
  }
  normal = math::normalize(normal);
  float3 mn, mx;
  if (!sheet_world_bounds(ob, mn, mx)) {
    *r_msg = "Slice needs a nonempty solid";
    return OPERATOR_CANCELLED;
  }
  const float3 center = (mn + mx) * 0.5f;
  const float3 cut_center = center - normal * math::dot(center - origin, normal);
  const float reach = std::max(extent, math::distance(mn, mx) * 2.0f);
  Curve *snapshot = sheet_snapshot(ob);
  if (snapshot == nullptr) {
    *r_msg = "Could not save the body before slicing";
    return OPERATOR_CANCELLED;
  }
  BLI_SCOPED_DEFER([&]() { BKE_id_free(nullptr, snapshot); });
  const float3 ref = (fabsf(normal.z) < 0.9f) ? float3(0.0f, 0.0f, 1.0f) :
                                                float3(1.0f, 0.0f, 0.0f);
  const float3 x = math::normalize(math::cross(ref, normal));
  const float3 y = math::cross(normal, x);
  auto corner = [&](const float sx, const float sy, const float sz) {
    return cut_center + x * (sx * reach) + y * (sy * reach) + normal * (sz * reach);
  };
  /* A block on the negative side of the plane, so Split's "inside" is that half. */
  const float3 c000 = corner(-1, -1, -1);
  const float3 c100 = corner(1, -1, -1);
  const float3 c010 = corner(-1, 1, -1);
  const float3 c110 = corner(1, 1, -1);
  const float3 c001 = corner(-1, -1, 0);
  const float3 c101 = corner(1, -1, 0);
  const float3 c011 = corner(-1, 1, 0);
  const float3 c111 = corner(1, 1, 0);
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  Object *tool = BKE_object_add_only_object(bmain, OB_SURF, "CutBlock");
  Curve *tool_cu = BKE_curve_add(bmain, "CutBlock", OB_SURF);
  tool->data = &tool_cu->id;
  BKE_collection_object_add_from(bmain, scene, ob, tool);
  /* Each quad is (u0v0, u1v0, u0v1, u1v1) with du x dv pointing out of the block. */
  const float3 quads[6][4] = {
      {c010, c110, c000, c100},
      {c001, c101, c011, c111},
      {c000, c100, c001, c101},
      {c110, c010, c111, c011},
      {c001, c011, c000, c010},
      {c100, c110, c101, c111},
  };
  for (const auto &quad : quads) {
    if (Nurb *nu = k_quad_nurb(quad[0], quad[1], quad[2], quad[3])) {
      BLI_addtail(&tool_cu->nurb, nu);
    }
  }
  sheet_rebuild(tool);
  sheet_sew(tool);
  Object *inner = BKE_object_add_only_object(bmain, OB_SURF, ob->id.name + 2);
  Curve *inner_cu = id_cast<Curve *>(BKE_id_copy(bmain, static_cast<ID *>(ob->data)));
  inner->data = &inner_cu->id;
  copy_v3_v3(inner->loc, ob->loc);
  copy_v3_v3(inner->rot, ob->rot);
  copy_v3_v3(inner->scale, ob->scale);
  inner->rotmode = ob->rotmode;
  BKE_object_apply_mat4(inner, ob->object_to_world().ptr(), false, false);
  BKE_object_where_is_calc(CTX_data_ensure_evaluated_depsgraph(C), scene, inner);
  BKE_collection_object_add_from(bmain, scene, ob, inner);
  const char *msg = "Split failed";
  if (ed_sheet_boolean_tool(inner, tool, 2, &msg) < 0 ||
      ed_sheet_boolean_tool(ob, tool, 1, &msg) < 0)
  {
    /* A Boolean that refuses leaves `ob` as it was. A body bounded by planes may still split as
     * polygons, through edges or along one of its faces (K6). */
    sheet_restore(ob, snapshot);
    sheet_split_temporary_delete(bmain, inner);
    inner = sheet_split_inside_new(C, ob);
    const char *why = msg;
    const float4x4 to_local = math::invert(ob->object_to_world());
    const float3 local_origin = math::transform_point(to_local, origin);
    const float3 local_normal = math::normalize(
        math::transform_direction(math::transpose(ob->object_to_world()), normal));
    const int planar = sheet_split_planar(ob, inner, local_origin, local_normal, &why);
    if (planar <= 0) {
      if (snapshot != nullptr) {
        sheet_restore(ob, snapshot);
      }
      *r_msg = (planar < 0) ? why : msg;
      sheet_split_temporary_delete(bmain, inner);
      sheet_split_temporary_delete(bmain, tool);
      return OPERATOR_CANCELLED;
    }
    inner_cu = id_cast<Curve *>(inner->data);
  }
  if (!sheet_split_verify(ob, inner, snapshot, r_msg)) {
    sheet_restore(ob, snapshot);
    sheet_split_temporary_delete(bmain, inner);
    sheet_split_temporary_delete(bmain, tool);
    sheet_tag(C, ob);
    return OPERATOR_CANCELLED;
  }
  tool->visibility_flag |= OB_HIDE_VIEWPORT;
  sheet_hist_clear(inner_cu);
  sheet_validate(ob, "split.commit");
  sheet_validate(inner, "split.commit");
  Vector<Object *> split_tools = {tool};
  ed_curve_history_base_capture(C, ob, snapshot);
  sheet_history_record_boolean(C, ob, split_tools, 3, inner, false);
  sheet_tag(C, ob);
  sheet_tag(C, inner);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_split_plane_exec(bContext *C, wmOperator *op)
{
  KProfile profile("split_plane");
  const char *err = "Split failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err, false) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  float origin_v[3], normal_v[3];
  RNA_float_get_array(op->ptr, "origin", origin_v);
  RNA_float_get_array(op->ptr, "normal", normal_v);
  const char *why = "Split failed";
  const wmOperatorStatus st = sheet_split_by_plane(
      C, ob, float3(origin_v), float3(normal_v), RNA_float_get(op->ptr, "extent"), &why);
  if (st != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, why);
  }
  profile.ok = st == OPERATOR_FINISHED;
  return st;
}

static wmOperatorStatus sheet_split_face_exec(bContext *C, wmOperator *op)
{
  KProfile profile("split_face");
  const char *err = "Split failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err, false) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  int face_id = RNA_int_get(op->ptr, "face_id");
  if (face_id == 0) {
    int picked = 0;
    for (const CurveSheetFace &face : cu->sheet_faces) {
      if (face.flag & CU_SHEET_FACE_SELECT) {
        face_id = face.face_id;
        picked++;
      }
    }
    if (picked != 1) {
      BKE_report(
          op->reports, RPT_ERROR, picked == 0 ? "Select a planar face" : "Select one planar face");
      return OPERATOR_CANCELLED;
    }
  }
  CurveSheetFace *face = face_by_id(cu, face_id);
  KPlane plane;
  if (face == nullptr || !k_read_plane(face_carrier(cu, face), plane) || plane.cylinder) {
    BKE_report(op->reports, RPT_ERROR, "Split by face needs a planar face");
    return OPERATOR_CANCELLED;
  }
  /* The plane of a face of a convex part bounds the body: every corner is on one side. */
  const float tol = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  bool below = false, above = false;
  for (const CurveSheetVertex &vert : cu->sheet_verts) {
    const float side = math::dot(plane.n, float3(vert.co) - plane.o);
    below |= side < -tol;
    above |= side > tol;
  }
  if (!below || !above) {
    BKE_report(op->reports, RPT_ERROR, "The plane of this face does not cut through the body");
    return OPERATOR_CANCELLED;
  }
  const char *why = "The face plane did not split the body";
  const float4x4 &mat = ob->object_to_world();
  const float3 world_origin = math::transform_point(mat, plane.o);
  const float3 world_normal = math::normalize(
      math::transform_direction(math::transpose(math::invert(mat)), plane.n));
  const wmOperatorStatus st = sheet_split_by_plane(
      C, ob, world_origin, world_normal, RNA_float_get(op->ptr, "extent"), &why);
  if (st != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, why);
  }
  profile.ok = st == OPERATOR_FINISHED;
  return st;
}

/** A straight edge rounded with a radius going linearly from one end to the other (K5). */
static wmOperatorStatus sheet_radius_law_exec(bContext *C, wmOperator *op)
{
  const char *err = "Variable fillet failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  sheet_sew(ob);
  const int edge_id = RNA_int_get(op->ptr, "edge_id");
  const float r0 = RNA_float_get(op->ptr, "radius");
  const float r1 = RNA_float_get(op->ptr, "radius_end");
  Vector<CurveHistRef> refs;
  sheet_refs_of_edges(cu, Span<int>(&edge_id, 1), refs);
  float3 along(0.0f);
  const char *why = "Variable fillet failed";
  if (!sheet_fillet_variable(ob, edge_id, r0, r1, nullptr, &along, &why)) {
    sheet_tag(C, ob);
    BKE_report(op->reports, RPT_ERROR, why);
    return OPERATOR_CANCELLED;
  }
  sheet_validate(ob, "fillet.commit");
  /* A fillet step: the end radius and the way the law runs, so a replay lays it the same way on
   * a body built again. */
  sheet_history_record_fillet(C, ob, refs, r0, false, false, false);
  if (CurveHistStep *step = id_cast<Curve *>(ob->data)->hist_steps.last()) {
    if (step->type == CU_HIST_SHEET_FILLET) {
      step->sheet_radius_end = r1;
      copy_v3_v3(step->sheet_law_dir, along);
    }
  }
  sheet_tag(C, ob);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_draft_face(wmOperatorType *ot)
{
  sheet_node_command_rna(ot);
  ot->name = "Draft Sheet Face";
  ot->idname = "SURFACE_OT_sheet_draft_face";
  ot->description =
      "Tilt planar faces about where they meet a neutral face. The sheet is unchanged when they "
      "do not meet";
  ot->exec = sheet_draft_exec;
  ot->poll = sheet_node_command_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna,
              "neutral_id",
              0,
              0,
              1000000,
              "Neutral Face",
              "The face the draft hinges on",
              0,
              1000);
  RNA_def_int(ot->srna,
              "face_id",
              0,
              0,
              1000000,
              "Face",
              "One face to draft. Zero uses the selection",
              0,
              1000);
  RNA_def_float(ot->srna,
                "angle",
                0.0f,
                -1.2f,
                1.2f,
                "Angle",
                "Draft angle in radians. Positive tapers away from the neutral face",
                -0.5f,
                0.5f);
}

void SURFACE_OT_sheet_delete_face(wmOperatorType *ot)
{
  sheet_node_command_rna(ot);
  ot->name = "Delete Sheet Face";
  ot->idname = "SURFACE_OT_sheet_delete_face";
  ot->description =
      "Remove a fillet or a boolean feature and heal the body by replaying without it. Anything "
      "else is refused";
  ot->exec = sheet_delete_face_exec;
  ot->poll = sheet_node_command_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna,
              "face_id",
              0,
              0,
              1000000,
              "Face",
              "A face of the feature. Zero uses the selection",
              0,
              1000);
  RNA_def_boolean(ot->srna,
                  "geometric",
                  false,
                  "Geometric",
                  "Heal from the faces around the opening, without replaying history");
}

void SURFACE_OT_sheet_shell(wmOperatorType *ot)
{
  sheet_node_command_rna(ot);
  ot->name = "Shell Sheet";
  ot->idname = "SURFACE_OT_sheet_shell";
  ot->description =
      "Hollow a planar body, leaving the opening face off and a wall of the given thickness";
  ot->exec = sheet_shell_exec;
  ot->poll = sheet_node_command_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(
      ot->srna, "opening_id", 0, 0, 1000000, "Opening", "Face removed to open the shell", 0, 1000);
  RNA_def_float(
      ot->srna, "thickness", 0.1f, 1.0e-4f, 1000.0f, "Thickness", "Wall thickness", 0.01f, 1.0f);
}

void SURFACE_OT_sheet_mirror(wmOperatorType *ot)
{
  sheet_mirror_properties(ot);
  ot->name = "Mirror Solid";
  ot->idname = "SURFACE_OT_sheet_mirror";
  ot->description =
      "Place a mirror plane in the view, then reflect the selected Sheet. F makes a free plane, "
      "X/Y/Z align it to a world axis, C toggles Cut down, Q toggles Union, I toggles Instances. "
      "Enter or right-click opens the confirmation dialog; Esc cancels";
  ot->invoke = sheet_mirror_invoke;
  ot->modal = sheet_mirror_modal;
  ot->cancel = sheet_mirror_cancel;
  ot->exec = sheet_mirror_exec;
  ot->ui = sheet_mirror_ui;
  ot->poll = sheet_node_command_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

void SURFACE_OT_sheet_mirror_confirm(wmOperatorType *ot)
{
  sheet_mirror_properties(ot);
  ot->name = "Mirror Solid";
  ot->idname = "SURFACE_OT_sheet_mirror_confirm";
  ot->description = "Review the mirror options and confirm the operation";
  ot->invoke = sheet_mirror_confirm_invoke;
  ot->exec = sheet_mirror_exec;
  ot->ui = sheet_mirror_ui;
  ot->poll = sheet_node_command_poll;
  ot->flag = OPTYPE_INTERNAL | OPTYPE_REGISTER | OPTYPE_UNDO;
}

void SURFACE_OT_sheet_split_face(wmOperatorType *ot)
{
  ot->name = "Split Sheet By Face";
  ot->idname = "SURFACE_OT_sheet_split_face";
  ot->description =
      "Extend one planar face and cut the body with that plane. The pieces stay separate objects";
  ot->exec = sheet_split_face_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna,
              "face_id",
              0,
              0,
              1000000,
              "Face",
              "The face whose plane cuts the body. Zero uses the one selected face",
              0,
              1000);
  RNA_def_float(ot->srna,
                "extent",
                10.0f,
                0.1f,
                1000.0f,
                "Extent",
                "How far the cutter reaches",
                1.0f,
                100.0f);
}

void SURFACE_OT_sheet_split_plane(wmOperatorType *ot)
{
  ot->name = "Split Sheet By Plane";
  ot->idname = "SURFACE_OT_sheet_split_plane";
  ot->description =
      "Cut the body with a plane. The two pieces are separate objects and their volumes add up to "
      "the original";
  ot->exec = sheet_split_plane_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float_vector(ot->srna,
                       "origin",
                       3,
                       nullptr,
                       -1000.0f,
                       1000.0f,
                       "Origin",
                       "A point on the plane",
                       -10.0f,
                       10.0f);
  RNA_def_float_vector(ot->srna,
                       "normal",
                       3,
                       nullptr,
                       -1.0f,
                       1.0f,
                       "Normal",
                       "Which side is inside the cutter",
                       -1.0f,
                       1.0f);
  RNA_def_float(ot->srna,
                "extent",
                10.0f,
                0.1f,
                1000.0f,
                "Extent",
                "How far the cutter reaches",
                1.0f,
                100.0f);
}

struct SheetCutLaw {
  bool plane = false;
  bool cylinder = false;
  bool cone = false;
  float3 origin = float3(0.0f);
  float3 normal = float3(0.0f, 0.0f, 1.0f);
  float3 axis = float3(0.0f, 0.0f, 1.0f);
  float radius = 0.0f;
  float slope = 0.0f;
};

static bool sheet_world_bounds(Object *ob, float3 &r_min, float3 &r_max)
{
  Curve *cu = (ob != nullptr && ob->data != nullptr) ? id_cast<Curve *>(ob->data) : nullptr;
  if (cu == nullptr || BLI_listbase_is_empty(&cu->sheet_verts)) {
    return false;
  }
  const float4x4 &mat = ob->object_to_world();
  r_min = float3(1.0e30f);
  r_max = float3(-1.0e30f);
  for (const CurveSheetVertex &vert : cu->sheet_verts) {
    const float3 w = math::transform_point(mat, float3(vert.co));
    r_min = math::min(r_min, w);
    r_max = math::max(r_max, w);
  }
  /* Positive rational patches lie in their control hull. This also covers curved
   * extrema between the seam vertices of circles and periodic faces. */
  for (const Nurb &nu : cu->nurb) {
    for (int i = 0; nu.bp != nullptr && i < nu.pntsu * nu.pntsv; i++) {
      const float3 w = math::transform_point(mat, float3(nu.bp[i].vec));
      r_min = math::min(r_min, w);
      r_max = math::max(r_max, w);
    }
  }
  return true;
}

static float sheet_cut_extent(Object *ob)
{
  float3 mn, mx;
  if (!sheet_world_bounds(ob, mn, mx)) {
    return 10.0f;
  }
  return std::max(math::distance(mn, mx) * 2.0f, 1.0f);
}

static bool sheet_plane_cuts_world(Object *ob,
                                   const float3 &origin,
                                   const float3 &normal,
                                   const float tol)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float4x4 &mat = ob->object_to_world();
  bool below = false;
  bool above = false;
  for (const CurveSheetVertex &vert : cu->sheet_verts) {
    const float side = math::dot(normal, math::transform_point(mat, float3(vert.co)) - origin);
    below |= side < -tol;
    above |= side > tol;
  }
  /* A curved face may have all seam vertices on one side. Its control hull is a
   * conservative extent; the closed-volume checks decide whether it really cuts. */
  for (const Nurb &nu : cu->nurb) {
    for (int i = 0; nu.bp != nullptr && i < nu.pntsu * nu.pntsv; i++) {
      const float side = math::dot(normal,
                                   math::transform_point(mat, float3(nu.bp[i].vec)) - origin);
      below |= side < -tol;
      above |= side > tol;
    }
  }
  return below && above;
}

static bool sheet_face_cut_law(Object *ob,
                               const CurveSheetFace &face,
                               SheetCutLaw &law,
                               const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  CurveSheetCarrier *carrier = face_carrier(cu, &face);
  KPlane plane;
  if (carrier == nullptr || !k_read_law(carrier, plane)) {
    *r_err = "A freeform sheet has no inside, so it cannot split the body yet";
    return false;
  }
  const float4x4 &mat = ob->object_to_world();
  if (plane.cylinder) {
    law.cylinder = true;
    law.origin = math::transform_point(mat, plane.o);
    law.axis = math::normalize(math::transform_point(mat, plane.o + plane.axis) - law.origin);
    float3 local_side = math::cross(plane.axis, float3(1.0f, 0.0f, 0.0f));
    if (math::length_squared(local_side) < 1.0e-8f) {
      local_side = math::cross(plane.axis, float3(0.0f, 1.0f, 0.0f));
    }
    local_side = math::normalize(local_side);
    const float3 local_b = math::cross(plane.axis, local_side);
    const float3 tu = math::transform_direction(mat, local_side);
    const float3 tv = math::transform_direction(mat, local_b);
    const float3 ta = math::transform_direction(mat, plane.axis);
    const float sr = math::length(tu), sv = math::length(tv), sa = math::length(ta);
    if (sa < 1.0e-8f || sr < 1.0e-8f || fabsf(sr - sv) > sr * 1.0e-5f ||
        fabsf(math::dot(tu, tv)) > sr * sv * 1.0e-5f ||
        fabsf(math::dot(tu, ta)) > sr * sa * 1.0e-5f ||
        fabsf(math::dot(tv, ta)) > sv * sa * 1.0e-5f)
    {
      *r_err = "The transformed axial cutter is not circular; use its finite sheet";
      return false;
    }
    const float3 on = math::transform_point(mat, plane.o + local_side * plane.radius);
    law.radius = math::distance(on, law.origin);
    law.cone = plane.slope != 0.0f;
    law.slope = plane.slope * sr / sa;
    law.normal = law.axis;
    if (!(law.radius > 1.0e-8f) || math::length_squared(law.axis) < 1.0e-12f) {
      *r_err = "The cylindrical face has no radius";
      return false;
    }
    return true;
  }
  law.plane = true;
  law.origin = math::transform_point(mat, plane.o);
  law.normal = math::normalize(math::transpose(math::invert(float3x3(mat))) * plane.n);
  if (math::length_squared(law.normal) < 1.0e-12f) {
    *r_err = "Split needs a plane normal";
    return false;
  }
  return true;
}

static bool sheet_laws_match(const SheetCutLaw &a, const SheetCutLaw &b, const float tol)
{
  if (a.plane != b.plane || a.cylinder != b.cylinder || a.cone != b.cone) {
    return false;
  }
  if (a.plane) {
    if (fabsf(math::dot(a.normal, b.normal)) < 0.999f) {
      return false;
    }
    return fabsf(math::dot(a.normal, b.origin - a.origin)) <= std::max(tol, 1.0e-4f);
  }
  const float orientation = math::dot(a.axis, b.axis) < 0.0f ? -1.0f : 1.0f;
  const float3 rel = b.origin - a.origin;
  if (fabsf(math::dot(a.axis, b.axis)) < 0.999f ||
      fabsf(a.slope - b.slope * orientation) > 1.0e-5f ||
      fabsf(a.radius + a.slope * math::dot(rel, a.axis) - b.radius) > std::max(tol, 1.0e-4f))
  {
    return false;
  }
  const float off = math::length(rel - a.axis * math::dot(rel, a.axis));
  return off <= std::max(tol, 1.0e-4f);
}

static const char *sheet_object_cut_law(Object *ob, SheetCutLaw &law)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    return "The cutter is not a sheet";
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (BLI_listbase_is_empty(&cu->sheet_faces) && !BLI_listbase_is_empty(&cu->nurb)) {
    sheet_rebuild(ob);
  }
  sheet_note_ruled_carriers(ob);
  sheet_assign_kind(cu);
  if (BLI_listbase_is_empty(&cu->sheet_faces)) {
    return "The cutter has no faces";
  }
  const float tol = std::max(sheet_tol_of(cu), 1.0e-4f);
  bool any = false;
  const char *err = "A freeform sheet has no inside, so it cannot split the body yet";
  for (const CurveSheetFace &face : cu->sheet_faces) {
    SheetCutLaw one;
    if (!sheet_face_cut_law(ob, face, one, &err)) {
      return err;
    }
    if (!any) {
      law = one;
      any = true;
    }
    else if (!sheet_laws_match(law, one, tol)) {
      return "A freeform sheet has no inside, so it cannot split the body yet";
    }
  }
  return nullptr;
}

static wmOperatorStatus sheet_split_with_solid_tool(bContext *C,
                                                    Object *ob,
                                                    Object *tool,
                                                    const char **r_msg)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  Curve *snapshot = sheet_snapshot(ob);
  Object *inner = BKE_object_add_only_object(bmain, OB_SURF, ob->id.name + 2);
  Curve *inner_cu = id_cast<Curve *>(BKE_id_copy(bmain, static_cast<ID *>(ob->data)));
  inner->data = &inner_cu->id;
  copy_v3_v3(inner->loc, ob->loc);
  copy_v3_v3(inner->rot, ob->rot);
  copy_v3_v3(inner->scale, ob->scale);
  inner->rotmode = ob->rotmode;
  BKE_collection_object_add_from(bmain, scene, ob, inner);
  BKE_object_apply_mat4(inner, ob->object_to_world().ptr(), false, false);
  BKE_object_where_is_calc(CTX_data_ensure_evaluated_depsgraph(C), scene, inner);
  const char *msg = "Split failed";
  const bool ok = snapshot != nullptr && ed_sheet_boolean_tool(inner, tool, 2, &msg) >= 0 &&
                  ed_sheet_boolean_tool(ob, tool, 1, &msg) >= 0;
  const bool split = ok && sheet_split_verify(ob, inner, snapshot, &msg);
  if (!ok || !split) {
    if (snapshot != nullptr) {
      sheet_restore(ob, snapshot);
    }
    sheet_split_temporary_delete(bmain, inner);
    if (snapshot != nullptr) {
      BKE_id_free(nullptr, snapshot);
    }
    *r_msg = msg;
    return OPERATOR_CANCELLED;
  }
  if (snapshot != nullptr) {
    ed_curve_history_base_capture(C, ob, snapshot);
    BKE_id_free(nullptr, snapshot);
  }
  tool->visibility_flag |= OB_HIDE_VIEWPORT;
  sheet_hist_clear(inner_cu);
  sheet_validate(ob, "split.commit");
  sheet_validate(inner, "split.commit");
  Vector<Object *> tools = {tool};
  sheet_history_record_boolean(C, ob, tools, 3, inner, false);
  sheet_tag(C, ob);
  sheet_tag(C, inner);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_slice_by_law(bContext *C,
                                           Object *ob,
                                           const SheetCutLaw &law,
                                           const char **r_msg)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = std::max(sheet_tol_of(cu), 1.0e-4f);
  if (law.plane) {
    if (!sheet_plane_cuts_world(ob, law.origin, law.normal, tol)) {
      *r_msg = "The plane of this face does not cut through the body";
      return OPERATOR_CANCELLED;
    }
    return sheet_split_by_plane(C, ob, law.origin, law.normal, sheet_cut_extent(ob), r_msg);
  }
  if (!law.cylinder) {
    *r_msg = law.cone ? "A cone has no half-space cutter yet" :
                        "A freeform sheet has no inside, so it cannot split the body yet";
    return OPERATOR_CANCELLED;
  }
  float h0 = 1.0e30f;
  float h1 = -1.0e30f;
  float3 mn, mx;
  sheet_world_bounds(ob, mn, mx);
  for (int i = 0; i < 8; i++) {
    const float3 p((i & 1) ? mx.x : mn.x, (i & 2) ? mx.y : mn.y, (i & 4) ? mx.z : mn.z);
    const float h = math::dot(p - law.origin, law.axis);
    h0 = std::min(h0, h);
    h1 = std::max(h1, h);
  }
  const float pad = std::max(law.radius, std::max((h1 - h0) * 0.25f, 0.1f));
  h0 -= pad;
  h1 += pad;
  if (law.cone) {
    const float apex = -law.radius / law.slope;
    const float margin = tol * 2.0f / fabsf(law.slope);
    const float target_h0 = h0 + pad, target_h1 = h1 - pad;
    if ((law.slope > 0.0f && target_h0 <= apex + margin) ||
        (law.slope < 0.0f && target_h1 >= apex - margin))
    {
      *r_msg = "The target reaches the cone apex; use a finite cone sheet to define the cut";
      return OPERATOR_CANCELLED;
    }
    /* The cap stays outside the target. A target straddling the apex needs the
     * finite carrier route rather than a negative-radius continuation. */
    if (law.slope > 0.0f) {
      h0 = std::max(h0, apex + margin);
    }
    else {
      h1 = std::min(h1, apex - margin);
    }
  }
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  Object *tool = BKE_object_add_only_object(bmain, OB_SURF, "CutCylinder");
  Curve *tool_cu = BKE_curve_add(bmain, "CutCylinder", OB_SURF);
  tool->data = &tool_cu->id;
  BKE_collection_object_add_from(bmain, scene, ob, tool);
  const bool built = law.cone ?
                         sheet_build_cone_solid(
                             tool, law.origin, law.axis, law.radius, law.slope, h0, h1, r_msg) :
                         sheet_build_cylinder_solid(
                             tool, law.origin, law.axis, law.radius, h0, h1, r_msg);
  if (!built) {
    sheet_split_temporary_delete(bmain, tool);
    return OPERATOR_CANCELLED;
  }
  const wmOperatorStatus st = sheet_split_with_solid_tool(C, ob, tool, r_msg);
  if (st != OPERATOR_FINISHED) {
    sheet_split_temporary_delete(bmain, tool);
  }
  return st;
}

static int sheet_one_selected_face(Curve *cu, const char **r_err)
{
  int face_id = 0;
  int picked = 0;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.flag & CU_SHEET_FACE_SELECT) {
      face_id = face.face_id;
      picked++;
    }
  }
  if (picked > 1) {
    *r_err = "Select one face to cut with";
    return -1;
  }
  return face_id;
}

static wmOperatorStatus sheet_slice_finite_exec(bContext *C,
                                                Object *host,
                                                Object *tool,
                                                const char **r_error)
{
  Curve *snapshot = sheet_snapshot(host);
  if (snapshot == nullptr) {
    *r_error = "Could not save the solid before slicing";
    return OPERATOR_CANCELLED;
  }
  BLI_SCOPED_DEFER([&]() { BKE_id_free(nullptr, snapshot); });
  Object *inside = sheet_split_inside_new(C, host);
  BKE_object_apply_mat4(inside, host->object_to_world().ptr(), false, false);
  BKE_object_where_is_calc(CTX_data_ensure_evaluated_depsgraph(C), CTX_data_scene(C), inside);
  if (!sheet_slice_finite(host, tool, inside, r_error)) {
    sheet_split_temporary_delete(CTX_data_main(C), inside);
    sheet_tag(C, host);
    return OPERATOR_CANCELLED;
  }
  const Vector<Object *> tools = {tool};
  ed_curve_history_base_capture(C, host, snapshot);
  sheet_history_record_boolean(C, host, tools, 4, inside, false);
  tool->visibility_flag |= OB_HIDE_VIEWPORT;
  sheet_tag(C, host);
  sheet_tag(C, inside);
  return OPERATOR_FINISHED;
}

/** Keep either validated side in the original object, and store the same choice for replay. */
static void sheet_slice_keep_side(bContext *C, Object *host, const int side)
{
  if (side == 0) {
    return;
  }
  Curve *cu = id_cast<Curve *>(host->data);
  CurveHistStep *step = cu->hist_steps.last();
  if (step == nullptr || step->type != CU_HIST_SHEET_BOOLEAN || !ELEM(step->param_operation, 3, 4))
  {
    return;
  }
  step->param_profile = side;
  for (CurveHistInput &input : step->inputs) {
    if (input.role != ED_HIST_ROLE_SHEET_INSIDE || input.ob == nullptr) {
      continue;
    }
    Object *inside = input.ob;
    if (side == 2) {
      sheet_restore(host, id_cast<Curve *>(inside->data));
    }
    input.ob = nullptr;
    sheet_split_temporary_delete(CTX_data_main(C), inside);
    break;
  }
  sheet_tag(C, host);
}

static wmOperatorStatus sheet_slice_exec(bContext *C, wmOperator *op)
{
  const char *err = "Slice failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err, false) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (BLI_listbase_is_empty(&cu->sheet_faces)) {
    sheet_rebuild(ob);
  }
  const int keep_side = RNA_enum_get(op->ptr, "keep_side");
  const bool finite = RNA_boolean_get(op->ptr, "finite");
  auto finish = [&](const wmOperatorStatus status) {
    if (status == OPERATOR_FINISHED) {
      sheet_slice_keep_side(C, ob, keep_side);
    }
    return status;
  };
  const char *why = "Slice failed";
  const int face_id = sheet_one_selected_face(cu, &why);
  if (face_id < 0) {
    BKE_report(op->reports, RPT_ERROR, why);
    return OPERATOR_CANCELLED;
  }
  Vector<Object *> others;
  Vector<PointerRNA> selected;
  CTX_data_selected_objects(C, &selected);
  for (const PointerRNA &ptr : selected) {
    Object *other = static_cast<Object *>(ptr.data);
    if (other != nullptr && other != ob && other->type == OB_SURF && other->data != nullptr) {
      others.append(other);
    }
  }
  if (face_id > 0 && !others.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "Slice takes one cutter");
    return OPERATOR_CANCELLED;
  }
  if (face_id > 0) {
    CurveSheetFace *face = face_by_id(cu, face_id);
    sheet_note_ruled_carriers(ob);
    SheetCutLaw law;
    if (face == nullptr || !sheet_face_cut_law(ob, *face, law, &why)) {
      BKE_report(op->reports, RPT_ERROR, why);
      return OPERATOR_CANCELLED;
    }
    const wmOperatorStatus st = sheet_slice_by_law(C, ob, law, &why);
    if (st != OPERATOR_FINISHED) {
      BKE_report(op->reports, RPT_ERROR, why);
    }
    return finish(st);
  }
  if (others.size() > 1) {
    BKE_report(op->reports, RPT_ERROR, "Slice takes one cutter");
    return OPERATOR_CANCELLED;
  }
  if (others.is_empty()) {
    BKE_report(op->reports,
               RPT_ERROR,
               "Select a face of the body, a sheet, or another solid to cut with");
    return OPERATOR_CANCELLED;
  }
  Object *tool = others[0];
  Curve *tool_cu = id_cast<Curve *>(tool->data);
  if (BLI_listbase_is_empty(&tool_cu->sheet_faces) && !BLI_listbase_is_empty(&tool_cu->nurb)) {
    sheet_rebuild(tool);
  }
  sheet_note_ruled_carriers(tool);
  sheet_assign_kind(tool_cu);
  if (tool_cu->sheet_kind == CU_SHEET_KIND_SOLID) {
    const wmOperatorStatus st = sheet_split_with_solid_tool(C, ob, tool, &why);
    if (st != OPERATOR_FINISHED) {
      BKE_report(op->reports, RPT_ERROR, why);
    }
    return finish(st);
  }
  SheetCutLaw law;
  const char *law_err = sheet_object_cut_law(tool, law);
  const wmOperatorStatus st = finite || law_err != nullptr ?
                                  sheet_slice_finite_exec(C, ob, tool, &why) :
                                  sheet_slice_by_law(C, ob, law, &why);
  if (st != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, why);
  }
  return finish(st);
}

static void imprint_sample_nurb(const Nurb *nu,
                                const float mat[4][4],
                                Vector<float3> &r_pts,
                                bool &r_closed)
{
  r_pts.clear();
  r_closed = (nu->flagu & CU_NURB_CYCLIC) != 0;
  if (nu->bp == nullptr || nu->pntsu < 2) {
    return;
  }
  if (nu->orderu <= 2) {
    const int spans = r_closed ? nu->pntsu : nu->pntsu - 1;
    for (int i = 0; i < spans; i++) {
      float3 a(nu->bp[i].vec), b(nu->bp[(i + 1) % nu->pntsu].vec);
      mul_m4_v3(mat, a);
      mul_m4_v3(mat, b);
      /* A straight source can project to a curved path or cross several faces. */
      for (int j = 0; j < 16; j++) {
        const float3 p = math::interpolate(a, b, float(j) / 16.0f);
        if (r_pts.is_empty() || math::distance(r_pts.last(), p) > 1.0e-6f) {
          r_pts.append(p);
        }
      }
    }
    if (!r_closed) {
      float3 last(nu->bp[nu->pntsu - 1].vec);
      mul_m4_v3(mat, last);
      r_pts.append(last);
    }
  }
  else {
    const auto prepared = sheet_query::prepare_curve(*nu, float4x4(mat));
    double error;
    std::string why;
    sheet_query::curve_polyline(prepared, 2.5e-4, 16, 8192, r_pts, error, why);
  }
  if (r_closed && r_pts.size() >= 2 && math::distance(r_pts.first(), r_pts.last()) <= 1.0e-5f) {
    r_pts.remove_last();
  }
}

static bool imprint_on_face(Object *ob,
                            const int face_id,
                            const float3 &world,
                            const float tol,
                            float3 &r_proj,
                            float &r_dist)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const auto nearest = sheet_query::closest_point(
      *cu, ob->object_to_world(), double3(world), std::min(double(tol) * 0.01, 1.0e-6), face_id);
  r_dist = nearest.valid ? float(nearest.distance) : 1.0e20f;
  if (!nearest.valid) {
    return false;
  }
  r_proj = float3(nearest.surface.position);
  return true;
}

/** All equally nearest retained faces, so a point on an edge can belong to either run. */
static void imprint_faces_at(Object *ob, const float3 &world, Vector<int> &r_faces, float &r_miss)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = std::max(sheet_tol_of(cu), 1.0e-4f);
  r_faces.clear();
  r_miss = 1.0e20f;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    float3 proj;
    float dist = 0.0f;
    if (!imprint_on_face(ob, face.face_id, world, tol, proj, dist)) {
      r_miss = std::min(r_miss, fabsf(dist));
      continue;
    }
    const float tie = 1.0e-5f;
    if (dist < r_miss - tie) {
      r_faces.clear();
      r_miss = dist;
    }
    if (dist <= r_miss + tie) {
      r_faces.append(face.face_id);
      r_miss = std::min(r_miss, dist);
    }
  }
}

static bool imprint_project(Object *ob,
                            const float3 &world,
                            const float3 &dir,
                            const int prefer_face,
                            int &r_face,
                            float3 &r_co,
                            float &r_miss)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = std::max(sheet_tol_of(cu), 1.0e-4f);
  r_miss = 1.0e20f;
  r_face = 0;
  if (math::length_squared(dir) > 1.0e-12f) {
    const float3 unit = math::normalize(dir);
    SheetFaceHit hit;
    bool found = false;
    float best_t = 1.0e30f;
    if (ed_sheet_ray_face(ob, world, unit, &hit) && hit.t >= -tol && fabsf(hit.t) < best_t) {
      best_t = fabsf(hit.t);
      r_face = hit.face_id;
      r_co = float3(hit.co);
      found = true;
    }
    if (ed_sheet_ray_face(ob, world, -unit, &hit) && hit.t >= -tol && fabsf(hit.t) < best_t) {
      r_face = hit.face_id;
      r_co = float3(hit.co);
      found = true;
    }
    if (!found) {
      r_miss = 1.0e20f;
    }
    return found;
  }
  int best_face = 0;
  float best = 1.0e30f;
  float3 best_co(0.0f);
  for (const CurveSheetFace &face : cu->sheet_faces) {
    float3 proj;
    float dist = 0.0f;
    if (!imprint_on_face(ob, face.face_id, world, tol, proj, dist)) {
      r_miss = std::min(r_miss, fabsf(dist));
      continue;
    }
    const float score = fabsf(dist);
    const bool same = face.face_id == prefer_face;
    if (score < best - tol || (same && score <= best + tol)) {
      best = score;
      best_face = face.face_id;
      best_co = proj;
    }
  }
  if (best_face == 0) {
    return false;
  }
  r_face = best_face;
  r_co = best_co;
  r_miss = best;
  return true;
}

static bool imprint_faces_cross(Object *ob,
                                const int face_a,
                                const int face_b,
                                const float3 &a,
                                const float3 &b,
                                const float3 &source_a,
                                const float3 &source_b,
                                const float3 &direction,
                                float3 &r_at)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  /* Refine the change of retained face on the source interval, then bind it to the
   * existing rational boundary. A discontinuous projection is not a shared vertex. */
  float3 lo = source_a, hi = source_b, transition = (a + b) * 0.5f;
  const float tol = std::max(sheet_tol_of(cu) * 0.01f, 1.0e-5f);
  const bool directional = math::length_squared(direction) > 1.0e-12f;
  for (int i = 0; i < 32; i++) {
    const float3 mid = (lo + hi) * 0.5f;
    bool first;
    if (directional) {
      int face = 0;
      float miss = 0.0f;
      if (!imprint_project(ob, mid, direction, face_a, face, transition, miss) ||
          !ELEM(face, face_a, face_b))
      {
        return false;
      }
      first = face == face_a;
    }
    else {
      float3 ca, cb;
      float da, db;
      if (!imprint_on_face(ob, face_a, mid, tol, ca, da) ||
          !imprint_on_face(ob, face_b, mid, tol, cb, db))
      {
        return false;
      }
      transition = (ca + cb) * 0.5f;
      first = da <= db;
    }
    if (first) {
      lo = mid;
    }
    else {
      hi = mid;
    }
    if (math::distance(lo, hi) <= tol * 0.1f) {
      break;
    }
  }
  float best = 1.0e30f;
  const float4x4 &mat = ob->object_to_world();
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    if (edge.face_id != face_a || partner == nullptr || partner->face_id != face_b) {
      continue;
    }
    int kind;
    bool sampled;
    Nurb *curve = sheet_query::edge_curve(*cu, edge.edge_id, kind, sampled);
    if (curve == nullptr) {
      continue;
    }
    const auto prepared = sheet_query::prepare_curve(*curve, mat);
    const auto at = sheet_query::curve_closest_point(
        prepared, double3(transition), tol * 0.1, 8192);
    BKE_nurb_free(curve);
    if (at.valid && at.value < best) {
      best = float(at.value);
      r_at = float3(at.position);
    }
  }
  return best <= tol * 2.0f;
}

static const char *imprint_one_curve(Object *ob,
                                     const Vector<float3> &pts,
                                     const bool closed,
                                     const float3 &dir,
                                     const Nurb *source)
{
  if (pts.size() < (closed ? 3 : 2)) {
    return "A curve to press in needs two points, or three when it is closed";
  }
  Vector<int> faces;
  Vector<float3> on;
  if (math::length_squared(dir) > 1.0e-12f) {
    int prefer = 0;
    for (const float3 &p : pts) {
      int face = 0;
      float3 co;
      float gap = 0.0f;
      if (!imprint_project(ob, p, dir, prefer, face, co, gap)) {
        return "The curve has no surface hit along the projection direction";
      }
      prefer = face;
      faces.append(face);
      on.append(co);
    }
  }
  else {
    Vector<Vector<int>> at(pts.size());
    for (int i = 0; i < pts.size(); i++) {
      float miss = 0.0f;
      imprint_faces_at(ob, pts[i], at[i], miss);
      if (at[i].is_empty()) {
        return "No retained face has a valid nearest projection of the curve";
      }
    }
    Vector<int> common = at.first();
    for (const Vector<int> &candidates : at) {
      common.remove_if([&](const int face) { return !candidates.contains(face); });
    }
    for (int i = 0; i < pts.size(); i++) {
      int chosen = common.is_empty() ? at[i][0] : common[0];
      /* Boundary ties must not create a zero-length run on a neighboring face. */
      if (common.is_empty() && i > 0 && at[i].contains(faces[i - 1])) {
        chosen = faces[i - 1];
      }
      else if (common.is_empty() && i + 1 < pts.size()) {
        for (const int face : at[i]) {
          if (at[i + 1].contains(face)) {
            chosen = face;
            break;
          }
        }
      }
      float3 co;
      float dist = 0.0f;
      const float tol = std::max(sheet_tol_of(id_cast<Curve *>(ob->data)), 1.0e-4f);
      if (!imprint_on_face(ob, chosen, pts[i], tol, co, dist)) {
        return "The curve misses the body";
      }
      faces.append(chosen);
      on.append(co);
    }
  }
  struct Run {
    int face = 0;
    Vector<float3> pts;
  };
  Vector<Run> runs;
  for (int i = 0; i < on.size(); i++) {
    if (!runs.is_empty() && runs.last().face == faces[i]) {
      runs.last().pts.append(on[i]);
      continue;
    }
    float3 start = on[i];
    if (!runs.is_empty()) {
      float3 cross(0.0f);
      if (!imprint_faces_cross(
              ob, runs.last().face, faces[i], on[i - 1], on[i], pts[i - 1], pts[i], dir, cross))
      {
        return "The curve leaves a face without meeting an edge";
      }
      runs.last().pts.append(cross);
      start = cross;
    }
    Run run;
    run.face = faces[i];
    run.pts.append(start);
    if (!runs.is_empty() && math::distance(start, on[i]) > 1.0e-6f) {
      run.pts.append(on[i]);
    }
    runs.append(std::move(run));
  }
  if (runs.is_empty()) {
    return "The curve does not meet the body";
  }
  if (closed && runs.size() > 1) {
    if (runs.first().face == runs.last().face) {
      Run joined = std::move(runs.last());
      joined.pts.extend(runs.first().pts);
      runs.remove_last();
      runs.first() = std::move(joined);
    }
    else {
      float3 cross;
      if (!imprint_faces_cross(ob,
                               runs.last().face,
                               runs.first().face,
                               on.last(),
                               on.first(),
                               pts.last(),
                               pts.first(),
                               dir,
                               cross))
      {
        return "The closed curve does not return across a shared edge";
      }
      runs.last().pts.append(cross);
      runs.first().pts.prepend(cross);
    }
  }
  const bool one_face = runs.size() == 1;
  Curve *snapshot = sheet_snapshot(ob);
  if (snapshot == nullptr) {
    return "Could not save the sheet before imprinting";
  }
  const char *err = nullptr;
  const int first_curve_id = id_cast<Curve *>(ob->data)->sheet_next_id;
  bool ok = true;
  if (one_face && closed) {
    Vector<float> flat;
    for (const float3 &p : runs[0].pts) {
      flat.extend({p.x, p.y, p.z});
    }
    ok = ed_sheet_imprint_polyline(
             ob, runs[0].face, flat.data(), int(runs[0].pts.size()), true, &err) >= 1;
  }
  else {
    for (Run &run : runs) {
      if (run.pts.size() < 2) {
        err = "The curve leaves a face without meeting an edge";
        ok = false;
        break;
      }
      Vector<float> flat;
      for (const float3 &p : run.pts) {
        flat.extend({p.x, p.y, p.z});
      }
      if (ed_sheet_imprint_polyline(ob, run.face, flat.data(), int(run.pts.size()), false, &err) <
          1)
      {
        ok = false;
        break;
      }
    }
  }
  if (!ok) {
    sheet_restore(ob, snapshot);
    BKE_id_free(nullptr, snapshot);
    return (err != nullptr) ? err : "The curve could not be pressed into the face";
  }
  for (const Run &run : runs) {
    if (!sheet_imprint_source_geometry(ob, run.face, source, dir, first_curve_id, &err)) {
      sheet_restore(ob, snapshot);
      BKE_id_free(nullptr, snapshot);
      return err;
    }
  }
  BKE_id_free(nullptr, snapshot);
  return nullptr;
}

static wmOperatorStatus sheet_imprint_curve_run(
    bContext *C, wmOperator *op, Object *body, Object *curve, const float3 &dir)
{
  if (body == nullptr || curve == nullptr || body->data == nullptr || curve->data == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "The imprint body or source curve is gone");
    return OPERATOR_CANCELLED;
  }
  Vector<Vector<float3>> chains;
  Vector<bool> closed;
  Vector<Nurb *> sources;
  BLI_SCOPED_DEFER([&]() {
    for (Nurb *source : sources) {
      BKE_nurb_free(source);
    }
  });
  auto take = [&](const Nurb *nu, const float mat[4][4]) {
    Vector<float3> pts;
    bool is_closed = false;
    imprint_sample_nurb(nu, mat, pts, is_closed);
    if (pts.size() >= 2) {
      chains.append(std::move(pts));
      closed.append(is_closed);
      Nurb *source = BKE_nurb_duplicate(nu);
      for (int i = 0; i < source->pntsu; i++) {
        mul_m4_v3(mat, source->bp[i].vec);
      }
      sources.append(source);
    }
  };
  if (BKE_sketch_id_has(static_cast<const ID *>(curve->data))) {
    Sketch *sk = BKE_sketch_read_id(static_cast<const ID *>(curve->data), nullptr);
    if (sk == nullptr) {
      BKE_report(op->reports, RPT_ERROR, "Select a curve to press in");
      return OPERATOR_CANCELLED;
    }
    float basis[4][4];
    copy_m4_m4(basis, sk->basis);
    if (len_v3(basis[0]) < 1.0e-8f) {
      unit_m4(basis);
    }
    float to_world[4][4];
    mul_m4_m4m4(to_world, curve->object_to_world().ptr(), basis);
    ListBaseT<Nurb> built = {nullptr, nullptr};
    const Curve *cu = id_cast<const Curve *>(curve->data);
    Vector<SketchChain> sketch_chains;
    BKE_sketch_chains(sk, sketch_chains, &built, std::max<short>(cu->resolu, 1));
    for (Nurb &nu : listbase_typed<Nurb>(built)) {
      take(&nu, to_world);
    }
    BKE_nurbList_free(&built);
    BKE_sketch_free(sk);
  }
  else {
    const Curve *cu = id_cast<const Curve *>(curve->data);
    const ListBase *nurbs = (cu->editnurb != nullptr) ? &cu->editnurb->nurbs : &cu->nurb;
    float mat[4][4];
    copy_m4_m4(mat, curve->object_to_world().ptr());
    for (const Nurb &nu : listbase_typed<Nurb>(*nurbs)) {
      if (nu.pntsv <= 1) {
        take(&nu, mat);
      }
    }
  }
  if (chains.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "The curve has no span to press in");
    return OPERATOR_CANCELLED;
  }
  Curve *snapshot = sheet_snapshot(body);
  if (snapshot == nullptr) {
    return OPERATOR_CANCELLED;
  }
  BLI_SCOPED_DEFER([&]() { BKE_id_free(nullptr, snapshot); });
  for (int i = 0; i < chains.size(); i++) {
    const char *err = imprint_one_curve(body, chains[i], closed[i], dir, sources[i]);
    if (err != nullptr) {
      sheet_restore(body, snapshot);
      sheet_tag(C, body);
      BKE_report(op->reports, RPT_ERROR, err);
      return OPERATOR_CANCELLED;
    }
  }
  SheetLocalCheck check;
  check.solid = snapshot->sheet_kind == CU_SHEET_KIND_SOLID;
  check.has_volume = check.solid;
  SheetMass before_mass;
  sheet_mass_compute(snapshot, before_mass);
  check.volume = before_mass.volume;
  check.volume_rel = 1.0e-5;
  check.validate_stage = "imprint.commit";
  check.why = "The projected curve did not leave a valid body";
  if (!sheet_local_verify(body, check, snapshot).ok()) {
    sheet_restore(body, snapshot);
    sheet_tag(C, body);
    BKE_report(op->reports, RPT_ERROR, check.why);
    return OPERATOR_CANCELLED;
  }
  if (!ed_curve_history_replaying()) {
    ed_curve_history_base_capture(C, body, snapshot);
    ed_curve_history_append_sheet_imprint_curve(C, body, curve, dir);
  }
  sheet_tag(C, body);
  return OPERATOR_FINISHED;
}

wmOperatorStatus ed_sheet_imprint_curve_history_exec(bContext *C,
                                                     wmOperator *op,
                                                     CurveHistStep *step)
{
  const CurveHistInput *in = step->inputs.first();
  return sheet_imprint_curve_run(
      C, op, step->out_surf, in != nullptr ? in->ob : nullptr, float3(step->extrude_dir));
}

static wmOperatorStatus sheet_imprint_curve_exec(bContext *C, wmOperator *op)
{
  Object *active = CTX_data_active_object(C);
  Vector<PointerRNA> selected;
  CTX_data_selected_objects(C, &selected);
  Object *body = nullptr;
  Object *curve = nullptr;
  auto consider = [&](Object *ob) {
    if (ob == nullptr || ob->data == nullptr) {
      return;
    }
    if (ob->type == OB_SURF) {
      Curve *cu = id_cast<Curve *>(ob->data);
      if (!BLI_listbase_is_empty(&cu->sheet_faces) || !BLI_listbase_is_empty(&cu->nurb)) {
        if (body == nullptr) {
          body = ob;
        }
      }
    }
    if ((ob->type == OB_CURVES_LEGACY || BKE_sketch_id_has(static_cast<const ID *>(ob->data))) &&
        curve == nullptr && ob->type != OB_SURF)
    {
      curve = ob;
    }
  };
  consider(active);
  for (const PointerRNA &ptr : selected) {
    Object *ob = static_cast<Object *>(ptr.data);
    if (ob != active) {
      consider(ob);
    }
  }
  if (body != nullptr && body->type == OB_SURF) {
    Curve *cu = id_cast<Curve *>(body->data);
    if (BLI_listbase_is_empty(&cu->sheet_faces)) {
      sheet_rebuild(body);
    }
  }
  if (body == nullptr || curve == nullptr || body == curve) {
    BKE_report(op->reports, RPT_ERROR, "Select a sheet body and a curve to press into it");
    return OPERATOR_CANCELLED;
  }
  float dir_v[3];
  RNA_float_get_array(op->ptr, "direction", dir_v);
  return sheet_imprint_curve_run(C, op, body, curve, float3(dir_v));
}

void SURFACE_OT_sheet_slice(wmOperatorType *ot)
{
  ot->name = "Slice Sheet";
  ot->idname = "SURFACE_OT_sheet_slice";
  ot->description =
      "Cut a solid with another solid or an oriented sheet; keep both closed parts or one side";
  ot->exec = sheet_slice_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  static const EnumPropertyItem sides[] = {
      {0, "BOTH", 0, "Both", "Keep both closed parts"},
      {1,
       "POSITIVE",
       0,
       "Positive / Outside",
       "Keep the positive side of a sheet or outside a solid"},
      {2,
       "NEGATIVE",
       0,
       "Negative / Inside",
       "Keep the negative side of a sheet or inside a solid"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(
      ot->srna, "keep_side", sides, 0, "Keep Side", "Side to retain after validating both parts");
  RNA_def_boolean(ot->srna,
                  "finite",
                  false,
                  "Finite Sheet",
                  "Use the cutter's retained boundary; otherwise extend analytic carriers");
}

void SURFACE_OT_sheet_trim(wmOperatorType *ot)
{
  SURFACE_OT_sheet_slice(ot);
  ot->name = "Trim Solid with Sheet";
  ot->idname = "SURFACE_OT_sheet_trim";
  ot->description = "Slice a solid and retain the selected side in the original object";
  RNA_def_property_enum_default(RNA_struct_type_find_property(ot->srna, "keep_side"), 1);
}

void SURFACE_OT_sheet_imprint_curve(wmOperatorType *ot)
{
  ot->name = "Imprint Curve on Sheet";
  ot->idname = "SURFACE_OT_sheet_imprint_curve";
  ot->description =
      "Project a curve onto the active sheet and split the faces it lands on. A closed curve on "
      "one face becomes a region. An open curve must end on existing edges. The body stays one";
  ot->exec = sheet_imprint_curve_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float_vector(ot->srna,
                       "direction",
                       3,
                       nullptr,
                       -1.0e6f,
                       1.0e6f,
                       "Direction",
                       "Project along this direction. Zero uses the nearest face",
                       -10.0f,
                       10.0f);
}

void SURFACE_OT_sheet_radius_law(wmOperatorType *ot)
{
  ot->name = "Variable Radius Fillet";
  ot->idname = "SURFACE_OT_sheet_radius_law";
  ot->description =
      "Round a straight edge between two planes with a radius that changes linearly from its "
      "start to its end. The edge has to end on planes square to it";
  ot->exec = sheet_radius_law_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "edge_id", 0, 0, 1000000, "Edge", "Shared edge", 0, 1000);
  RNA_def_float(ot->srna,
                "radius",
                0.1f,
                1.0e-5f,
                1000.0f,
                "Radius",
                "Radius at the start of the edge",
                0.0f,
                1.0f);
  RNA_def_float(ot->srna,
                "radius_end",
                0.2f,
                1.0e-5f,
                1000.0f,
                "End Radius",
                "Radius at the end of the edge",
                0.0f,
                1.0f);
}
