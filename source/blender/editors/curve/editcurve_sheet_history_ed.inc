/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_history.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

static void sheet_history_record_boolean(bContext *C,
                                         Object *ob,
                                         const Span<Object *> tools,
                                         const int op_type,
                                         Object *inside,
                                         const bool keep)
{
  if (tools.is_empty()) {
    return;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  ed_curve_history_append_sheet_boolean(C, ob, tools, op_type, sheet_tol_of(cu), inside, keep);
}

static void sheet_history_record_fillet(bContext *C,
                                        Object *ob,
                                        const Span<CurveHistRef> refs,
                                        const float radius,
                                        const bool chamfer,
                                        const bool tangent_chain,
                                        const bool numeric)
{
  if (refs.is_empty()) {
    return;
  }
  ed_curve_history_append_sheet_fillet(C, ob, refs, radius, chamfer, tangent_chain, numeric);
}

static Object *sheet_split_inside_new(bContext *C, Object *host)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  Object *inner = BKE_object_add_only_object(bmain, OB_SURF, host->id.name + 2);
  Curve *inner_cu = id_cast<Curve *>(BKE_id_copy(bmain, static_cast<ID *>(host->data)));
  inner->data = &inner_cu->id;
  copy_v3_v3(inner->loc, host->loc);
  copy_v3_v3(inner->rot, host->rot);
  copy_v3_v3(inner->scale, host->scale);
  inner->rotmode = host->rotmode;
  BKE_collection_object_add_from(bmain, scene, host, inner);
  sheet_hist_clear(inner_cu);
  return inner;
}

/** The tools of a step as an operation reads them. */
static Vector<sheet_op::Tool> sheet_history_tools(const Span<Object *> tools)
{
  Vector<sheet_op::Tool> out;
  for (const Object *tool : tools) {
    out.append(sheet_op::tool_of(tool));
  }
  return out;
}

/** A Boolean's tools after it ran: hidden, unless the step keeps them in sight. */
static void sheet_history_hide_tools(const Span<Object *> tools, const bool keep)
{
  for (Object *tool : tools) {
    if (keep) {
      tool->visibility_flag &= ~OB_HIDE_VIEWPORT;
    }
    else {
      tool->visibility_flag |= OB_HIDE_VIEWPORT;
    }
    DEG_id_tag_update(&tool->id, ID_RECALC_SYNC_TO_EVAL);
  }
}

/** Split replay: the outside stays in `host`, the inside is the stored object. */
static wmOperatorStatus sheet_split_history_exec(bContext *C,
                                                 wmOperator *op,
                                                 CurveHistStep *step,
                                                 Object *host,
                                                 const Span<Object *> tools,
                                                 CurveHistInput *inside_in)
{
  if (tools.is_empty()) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: the splitting body is gone", step->step_id);
    return OPERATOR_CANCELLED;
  }
  Object *inner = (inside_in != nullptr) ? inside_in->ob : nullptr;
  const bool created = inner == nullptr || inner->type != OB_SURF || inner->data == nullptr;
  if (created) {
    inner = sheet_split_inside_new(C, host);
    if (inside_in == nullptr) {
      inside_in = MEM_callocN<CurveHistInput>("CurveHistInput");
      inside_in->role = ED_HIST_ROLE_SHEET_INSIDE;
      BLI_addtail(&step->inputs, inside_in);
    }
    inside_in->ob = inner;
  }
  BKE_object_apply_mat4(inner, host->object_to_world().ptr(), false, false);
  BKE_object_where_is_calc(CTX_data_ensure_evaluated_depsgraph(C), CTX_data_scene(C), inner);
  sheet_op::Body body = sheet_op::body_of(host);
  sheet_op::Result r;
  if (step->param_operation == 4) {
    const char *error = "Finite sheet Slice failed";
    r.ok = tools.size() == 1 && sheet_slice_finite(host, tools[0], inner, &error);
    r.why = error;
  }
  else {
    r = sheet_op::split(body, sheet_history_tools(tools), inner, sheet_op::replay_context(*step));
  }
  if (!r.ok) {
    if (created) {
      Curve *inner_cu = id_cast<Curve *>(inner->data);
      BKE_id_delete(CTX_data_main(C), inner);
      BKE_id_delete(CTX_data_main(C), inner_cu);
      inside_in->ob = nullptr;
    }
    sheet_tag(C, host);
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  /* The inside goes to its object, and the object's epoch starts at it. */
  Curve *inner_cu = id_cast<Curve *>(inner->data);
  if (!r.extra.is_empty()) {
    BKE_curve_sheet_swap(inner_cu, r.extra[0]);
    BKE_id_free(nullptr, r.extra[0]);
  }
  if (step->param_profile != 0) {
    if (step->param_profile == 2) {
      sheet_restore(host, inner_cu);
    }
    inside_in->ob = nullptr;
    BKE_id_delete(CTX_data_main(C), inner);
    BKE_id_delete(CTX_data_main(C), inner_cu);
    sheet_history_hide_tools(tools, false);
    sheet_tag(C, host);
    return OPERATOR_FINISHED;
  }
  sheet_delta_begin(inner_cu);
  sheet_history_hide_tools(tools, false);
  sheet_tag(C, host);
  sheet_tag(C, inner);
  return OPERATOR_FINISHED;
}

/** Whether a later Delete Face step, not suppressed, deletes the feature of `step`. */
static bool sheet_history_deleted(const Curve *cu, const CurveHistStep *step)
{
  for (const CurveHistStep &later : cu->hist_steps) {
    if (later.type == CU_HIST_SHEET_DELETE_FACE && later.param_count == step->step_id &&
        (later.flag & CU_HIST_SUPPRESSED) == 0)
    {
      return true;
    }
  }
  return false;
}

wmOperatorStatus ed_sheet_boolean_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *host = step->out_surf;
  if (host == nullptr || host->type != OB_SURF || host->data == nullptr ||
      ID_IS_LINKED(host->data))
  {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: the body it works on is gone", step->step_id);
    return OPERATOR_CANCELLED;
  }
  Vector<Object *> tools;
  CurveHistInput *inside_in = nullptr;
  for (CurveHistInput &in : listbase_typed<CurveHistInput>(step->inputs).items_mutable()) {
    if (in.role == ED_HIST_ROLE_SHEET_INSIDE) {
      inside_in = &in;
      continue;
    }
    if (in.ob == nullptr || in.ob == host || in.ob->type != OB_SURF || in.ob->data == nullptr) {
      BKE_reportf(
          op->reports, RPT_WARNING, "Step %d: a tool body of the Boolean is gone", step->step_id);
      return OPERATOR_CANCELLED;
    }
    tools.append(in.ob);
  }
  if (ELEM(step->param_operation, 3, 4)) {
    return sheet_split_history_exec(C, op, step, host, tools, inside_in);
  }
  if (sheet_history_deleted(id_cast<Curve *>(host->data), step)) {
    return OPERATOR_FINISHED;
  }
  sheet_op::Body body = sheet_op::body_of(host);
  const sheet_op::Result r = sheet_op::boolean(body,
                                               sheet_history_tools(tools),
                                               sheet_op::boolean_params_from_step(*step),
                                               sheet_op::replay_context(*step));
  if (!r.ok) {
    sheet_tag(C, host);
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  /* Keep Tools leaves them in sight. */
  sheet_history_hide_tools(tools, step->param_keep_original != 0);
  sheet_tag(C, host);
  return OPERATOR_FINISHED;
}

wmOperatorStatus ed_sheet_fillet_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *host = step->out_surf;
  if (host == nullptr || host->type != OB_SURF || host->data == nullptr ||
      ID_IS_LINKED(host->data))
  {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: the body it works on is gone", step->step_id);
    return OPERATOR_CANCELLED;
  }
  if (sheet_history_deleted(id_cast<Curve *>(host->data), step)) {
    return OPERATOR_FINISHED;
  }
  Vector<CurveHistRef> refs;
  for (const CurveHistRef &ref : listbase_typed<CurveHistRef>(step->refs)) {
    refs.append(ref);
  }
  const float radius = ed_curve_history_radius(
      CTX_data_main(C), step, float(CTX_data_scene(C)->r.cfra));
  sheet_op::Body body = sheet_op::body_of(host);
  const sheet_op::Result r = sheet_op::fillet(body,
                                              refs,
                                              {},
                                              sheet_op::fillet_params_from_step(*step, radius),
                                              sheet_op::replay_context(*step));
  for (const sheet_op::SkippedFillet &skip : r.skipped_fillets) {
    BKE_reportf(op->reports,
                RPT_WARNING,
                "Step %d: fillet chain between vertices %d and %d could not be rebuilt: %s",
                step->step_id,
                skip.start_vertex,
                skip.end_vertex,
                skip.why.c_str());
  }
  if (!r.ok && (r.lost_refs > 0 || refs.is_empty())) {
    BKE_reportf(op->reports,
                RPT_WARNING,
                "Step %d: %d of its edges can no longer be found, so it was not run",
                step->step_id,
                std::max(r.lost_refs, 1));
    return OPERATOR_CANCELLED;
  }
  sheet_tag(C, host);
  if (!r.ok) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}

static void sheet_history_record_faces(bContext *C,
                                       Object *ob,
                                       const int type,
                                       const Span<int> face_ids,
                                       const float distance,
                                       const float angle,
                                       const int operation)
{
  if (ed_curve_history_replaying() || ob == nullptr || face_ids.is_empty()) {
    return;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const short kind = (type == CU_HIST_SHEET_EXTEND) ? CU_SHEET_TAG_EDGE : CU_SHEET_TAG_FACE;
  Vector<CurveHistRef> refs;
  for (const int id : face_ids) {
    CurveHistRef ref;
    sheet_ref_make(cu, id, kind, ref);
    refs.append(ref);
  }
  ed_curve_history_append_sheet_faces(C, ob, type, refs, distance, angle, operation);
}

/** The frame of the scene a replay evaluates the expressions of its steps at. */
static float sheet_history_frame(bContext *C)
{
  return float(CTX_data_scene(C)->r.cfra);
}

/** The end of a replayed step: tagged when it stood, reported when it did not. */
static wmOperatorStatus sheet_history_done(bContext *C,
                                           wmOperator *op,
                                           const CurveHistStep *step,
                                           Object *host,
                                           const sheet_op::Result &r)
{
  if (!r.ok) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  sheet_tag(C, host);
  return OPERATOR_FINISHED;
}

wmOperatorStatus ed_sheet_offset_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *host = step->out_surf;
  if (host == nullptr || host->data == nullptr) {
    return OPERATOR_CANCELLED;
  }
  const float distance = ed_curve_history_radius(CTX_data_main(C), step, sheet_history_frame(C));
  sheet_op::Body body = sheet_op::body_of(host);
  const sheet_op::Result r = sheet_op::offset(body,
                                              sheet_op::step_refs(*step),
                                              sheet_op::offset_params_from_step(*step, distance),
                                              sheet_op::replay_context(*step));
  return sheet_history_done(C, op, step, host, r);
}

wmOperatorStatus ed_sheet_pull_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *host = step->out_surf;
  if (host == nullptr || host->data == nullptr) {
    return OPERATOR_CANCELLED;
  }
  const float distance = ed_curve_history_radius(CTX_data_main(C), step, sheet_history_frame(C));
  const Vector<CurveHistRef> refs = sheet_op::step_refs(*step);
  sheet_op::Body body = sheet_op::body_of(host);
  sheet_op::Result r;
  if (refs.is_empty()) {
    r.why = "the pulled face is gone";
  }
  else {
    r = sheet_op::pull(body,
                       refs,
                       0,
                       sheet_op::pull_params_from_step(*step, distance),
                       sheet_op::replay_context(*step));
  }
  return sheet_history_done(C, op, step, host, r);
}

wmOperatorStatus ed_sheet_transform_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *host = step->out_surf;
  if (!host || host->type != OB_SURF || !host->data || ID_IS_LINKED(host->data)) {
    return OPERATOR_CANCELLED;
  }
  sheet_op::Body body = sheet_op::body_of(host);
  int lost = 0;
  const Vector<int> ids = sheet_query::resolve_refs(*body.cu, sheet_op::step_refs(*step), lost);
  sheet_op::Result r;
  Vector<Vector<int>> components;
  if (lost || !sheet_op::transform_components(body, ids, components, r.why)) {
    if (lost) {
      r.why = "A transformed component can no longer be found";
    }
    return sheet_history_done(C, op, step, host, r);
  }
  r = sheet_op::transform(
      body, ids, float4x4(step->sheet_transform), sheet_op::replay_context(*step));
  return sheet_history_done(C, op, step, host, r);
}

wmOperatorStatus ed_sheet_draft_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *host = step->out_surf;
  if (host == nullptr || host->data == nullptr) {
    return OPERATOR_CANCELLED;
  }
  const float angle = ed_curve_history_angle(step, sheet_history_frame(C));
  sheet_op::Body body = sheet_op::body_of(host);
  const sheet_op::Result r = sheet_op::draft(
      body, sheet_op::step_refs(*step), angle, sheet_op::replay_context(*step));
  return sheet_history_done(C, op, step, host, r);
}

wmOperatorStatus ed_sheet_delete_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  /* The fillet or boolean this names skips itself. By the time this step runs, that is done. */
  if (step->param_count != 0) {
    return OPERATOR_FINISHED;
  }
  /* It names no feature: the faces were healed from the faces around them, and are again. */
  Object *host = step->out_surf;
  if (host == nullptr || host->type != OB_SURF || host->data == nullptr) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: the body it works on is gone", step->step_id);
    return OPERATOR_CANCELLED;
  }
  sheet_op::Body body = sheet_op::body_of(host);
  const sheet_op::Result r = sheet_op::heal(
      body, sheet_op::step_refs(*step), sheet_op::replay_context(*step));
  return sheet_history_done(C, op, step, host, r);
}

wmOperatorStatus ed_sheet_thicken_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *host = step->out_surf;
  if (host == nullptr || host->data == nullptr) {
    return OPERATOR_CANCELLED;
  }
  sheet_op::ShellParams p;
  p.mode = step->param_operation;
  p.thickness = ed_curve_history_depth(step, sheet_history_frame(C));
  sheet_op::Body body = sheet_op::body_of(host);
  const sheet_op::Result r = sheet_op::shell(
      body, sheet_op::step_refs(*step), p, sheet_op::replay_context(*step));
  return sheet_history_done(C, op, step, host, r);
}

wmOperatorStatus ed_sheet_extend_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *host = step->out_surf;
  if (host == nullptr || host->data == nullptr) {
    return OPERATOR_CANCELLED;
  }
  const float distance = ed_curve_history_radius(CTX_data_main(C), step, sheet_history_frame(C));
  sheet_op::Body body = sheet_op::body_of(host);
  const sheet_op::Result r = sheet_op::extend(body,
                                              sheet_op::step_refs(*step),
                                              sheet_op::extend_params_from_step(*step, distance),
                                              sheet_op::replay_context(*step));
  return sheet_history_done(C, op, step, host, r);
}

wmOperatorStatus ed_sheet_topology_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *host = step->out_surf;
  if (host == nullptr || host->type != OB_SURF || host->data == nullptr) {
    return OPERATOR_CANCELLED;
  }
  sheet_op::TopologyParams p;
  p.operation = step->param_operation;
  p.distance = ed_curve_history_radius(CTX_data_main(C), step, sheet_history_frame(C));
  p.fraction = step->param_angle;
  sheet_op::Body body = sheet_op::body_of(host);
  const sheet_op::Result r = sheet_op::topology(
      body, sheet_op::step_refs(*step), p, sheet_op::replay_context(*step));
  return sheet_history_done(C, op, step, host, r);
}

wmOperatorStatus ed_sheet_feature_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *host = step->out_surf;
  if (host == nullptr || host->type != OB_SURF || host->data == nullptr ||
      ID_IS_LINKED(host->data))
  {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: the body it works on is gone", step->step_id);
    return OPERATOR_CANCELLED;
  }
  Object *sketch = nullptr;
  Object *face_ob = nullptr;
  int input_i = 0;
  for (const CurveHistInput &in : listbase_typed<CurveHistInput>(step->inputs)) {
    if (input_i == 0) {
      sketch = in.ob;
    }
    else {
      face_ob = in.ob;
    }
    input_i++;
  }
  if (sketch == nullptr || sketch->data == nullptr) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: the sketch is gone", step->step_id);
    return OPERATOR_CANCELLED;
  }
  const float frame = float(CTX_data_scene(C)->r.cfra);
  const float depth = ed_curve_history_depth(step, frame);
  SketchFeatureParams params;
  mul_v3_v3fl(params.dir, step->extrude_dir, depth);
  if (len_v3(params.dir) < 1.0e-8f && step->param_profile != 0) {
    copy_v3_v3(params.dir, step->extrude_dir);
  }
  params.start = step->param_radius;
  params.operation = step->param_operation;
  params.through_all = step->param_profile != 0;
  params.symmetric = step->param_reverse != 0;
  params.draft = ed_curve_history_angle(step, frame);
  params.face_id = step->edge_id;
  params.face_from = step->patch_tol_g0;
  params.face_to = step->patch_tol_g1;
  params.section = step->param_clamp_end;
  if (params.section == 3) {
    params.pillow = ed_curve_history_relief_read(step);
  }
  if (params.face_id != 0) {
    params.face_ob = (face_ob != nullptr) ? face_ob : host;
    /* The face by its tags: the id it had is gone once the body was built again. Older steps
     * have only the id. */
    if (const CurveHistRef *ref = step->refs.first()) {
      params.face_id = ed_sheet_ref_face_resolve(params.face_ob, *ref);
      if (params.face_id == 0) {
        BKE_reportf(op->reports,
                    RPT_WARNING,
                    "Step %d: the face the sketch stands on is gone",
                    step->step_id);
        return OPERATOR_CANCELLED;
      }
    }
  }
  /* The regions it was built from, by their curves; older steps go by the picks. */
  Vector<CurveHistRegion> regions;
  for (const CurveHistRegion &key : listbase_typed<CurveHistRegion>(step->regions)) {
    regions.append(key);
  }
  params.regions = regions;
  if (step->param_operation == 0) {
    /* A body recorded its own regions, which merge into its one face. */
    params.only_region = regions.is_empty() ? step->param_count : 0;
    params.reuse = host;
  }
  SketchFeatureRunInfo info;
  sheet_op::Body body = sheet_op::body_of(host);
  const sheet_op::Result r = sheet_op::feature(
      body, sketch, params, sheet_op::replay_context(*step), &info);
  ed_sketch_note_region_count(sketch, info.region_count);
  if (info.raised) {
    ed_sheet_relief_report_store(C, info.relief);
  }
  if (step->param_operation != 0 && info.ran) {
    ed_sketch_feature_target_tag(C, host);
  }
  sheet_tag(C, host);
  if (!r.ok) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}

wmOperatorStatus ed_sheet_mirror_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *result = step->out_surf;
  const CurveHistInput *in = nullptr;
  for (const CurveHistInput &item : listbase_typed<CurveHistInput>(step->inputs)) {
    in = &item;
    break;
  }
  Object *source = (in != nullptr) ? in->ob : nullptr;
  if (result == nullptr || result->type != OB_SURF || result->data == nullptr ||
      source == nullptr || source->type != OB_SURF || source->data == nullptr)
  {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: the body to mirror is gone", step->step_id);
    return OPERATOR_CANCELLED;
  }
  const sheet_op::MirrorParams params = sheet_op::mirror_params_from_step(*step);
  if (params.make_instances) {
    return sheet_mirror_instance_history(C, op, step, result, source, params);
  }
  sheet_op::MirrorParams replay_params = params;
  if (params.world_space) {
    float3 local_origin, local_normal;
    sheet_mirror_world_plane_to_local(
        source, params.origin, params.normal, local_origin, local_normal);
    replay_params.origin = local_origin;
    replay_params.normal = local_normal;
    replay_params.use_data_transform = true;
    replay_params.data_transform = sheet_mirror_local_reflection_matrix(
        source, params.origin, params.normal);
  }
  sheet_op::Body body = sheet_op::body_of(result);
  const sheet_op::Result r = sheet_op::mirror(
      body, sheet_op::tool_of(source), replay_params, sheet_op::replay_context(*step));
  return sheet_history_done(C, op, step, result, r);
}

wmOperatorStatus ed_sheet_patch_history_exec(bContext *C, wmOperator *op)
{
  CurveHistStep *step = ed_curve_history_replay_step();
  Object *sheet = step ? step->out_surf : nullptr;
  if (step == nullptr || !ed_sheet_is_body(sheet)) {
    return OPERATOR_CANCELLED;
  }
  sheet_op::Body body = sheet_op::body_of(sheet);
  sheet_op::PatchMade made;
  const sheet_op::Result r = sheet_op::patch(
      body, sheet_op::patch_params_from_step(*step), sheet_op::replay_context(*step), made);
  if (r.lost_refs > 0) {
    step->flag |= CU_HIST_FAILED;
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, r.why.c_str());
    return OPERATOR_FINISHED;
  }
  step->flag &= ~CU_HIST_FAILED;
  if (made.stood) {
    return OPERATOR_FINISHED;
  }
  step->flag &= ~CU_HIST_RERUN;
  if (!r.ok) {
    BKE_report(op->reports, RPT_ERROR, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  if (!made.info.empty()) {
    BKE_report(op->reports, RPT_INFO, made.info.c_str());
  }
  sheet_tag(C, sheet);
  /* The new faces and the hole as found now, for the next time. */
  for (CurveHistInput &in : listbase_typed<CurveHistInput>(step->inputs).items_mutable()) {
    BLI_remlink(&step->inputs, &in);
    MEM_freeN(&in);
  }
  for (int i = 0; i < made.hole_ids.size(); i++) {
    CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
    in->ob = sheet;
    in->nu_index = made.hole_ids[i];
    in->continuity = char(made.hole_levels[i]);
    in->role = ED_HIST_ROLE_SHEET_EDGE;
    BLI_addtail(&step->inputs, in);
  }
  for (const int face_id : made.faces) {
    CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
    in->ob = sheet;
    in->nu_index = face_id;
    in->role = ED_HIST_ROLE_SHEET_FACE;
    BLI_addtail(&step->inputs, in);
  }
  sheet_patch_refs_store(id_cast<Curve *>(sheet->data), step, made.hole_ids, made.faces);
  return OPERATOR_FINISHED;
}

Curve *ed_sheet_snapshot_copy(Object *ob)
{
  return sheet_snapshot(ob);
}

void ed_sheet_snapshot_restore(Object *ob, const Curve *snap)
{
  if (ob != nullptr && snap != nullptr) {
    sheet_restore(ob, snap);
  }
}

bool ed_sheet_replay_valid(Object *ob)
{
  return sheet_validate_forced(ob, "replay.check");
}
