/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor operator and replay path for UVN sheet deformation. The geometric map and its fit
 * stay in sheet_relief.inc alongside Flow; this operator only resolves input faces and records
 * the user's mapping choices.
 */

struct SheetDeformSurface {
  Object *ob = nullptr;
  Curve *cu = nullptr;
  Nurb *nu = nullptr;
  int nu_index = -1;
  int face_id = 0;
  double out = 1.0;
  bool line = false;
};

static const EnumPropertyItem *sheet_deform_object_items(bContext *C,
                                                         PointerRNA * /*ptr*/,
                                                         PropertyRNA * /*prop*/,
                                                         bool *r_free)
{
  static const EnumPropertyItem no_items[] = {{0, "NONE", 0, "None", ""},
                                              {0, nullptr, 0, nullptr, nullptr}};
  if (C == nullptr) {
    return no_items;
  }
  EnumPropertyItem *items = nullptr;
  int total = 0;
  const Object *body = CTX_data_active_object(C);
  for (Object &ob : CTX_data_main(C)->objects) {
    if (&ob == body || !ELEM(ob.type, OB_SURF, OB_CURVES_LEGACY)) {
      continue;
    }
    const std::string identifier = fmt::format("OBJECT_{}", ob.id.session_uid);
    const std::string name = ob.id.name + 2;
    EnumPropertyItem item{int(ob.id.session_uid),
                          BLI_strdup(identifier.c_str()),
                          0,
                          BLI_strdup(name.c_str()),
                          BLI_strdup("Surface object")};
    RNA_enum_item_add(&items, &total, &item);
  }
  RNA_enum_item_end(&items, &total);
  *r_free = true;
  return items;
}

static Object *sheet_deform_object_from_enum(bContext *C, const int session_uid)
{
  if (session_uid == 0 || C == nullptr) {
    return nullptr;
  }
  for (Object &ob : CTX_data_main(C)->objects) {
    if (ELEM(ob.type, OB_SURF, OB_CURVES_LEGACY) && int(ob.id.session_uid) == session_uid) {
      return &ob;
    }
  }
  return nullptr;
}

static Object *sheet_deform_object_from_name(bContext *C, const char *name)
{
  if (C == nullptr || name == nullptr || name[0] == '\0') {
    return nullptr;
  }
  for (Object &ob : CTX_data_main(C)->objects) {
    if (ELEM(ob.type, OB_SURF, OB_CURVES_LEGACY) && STREQ(ob.id.name + 2, name)) {
      return &ob;
    }
  }
  return nullptr;
}

/** Resolve one selected Sheet face, or the only raw NURBS face in an Unwrap result. */
static bool sheet_deform_surface_resolve(Object *ob, SheetDeformSurface &r, const char **r_error)
{
  if (ob == nullptr || !ELEM(ob->type, OB_SURF, OB_CURVES_LEGACY) || ob->data == nullptr) {
    *r_error = "Reference and target must be NURBS curve or surface objects";
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  r.ob = ob;
  r.cu = cu;
  if (!BLI_listbase_is_empty(&cu->sheet_faces)) {
    const CurveSheetFace *selected = nullptr;
    for (const CurveSheetFace &face : cu->sheet_faces) {
      if ((face.flag & CU_SHEET_FACE_SELECT) == 0) {
        continue;
      }
      if (selected != nullptr) {
        *r_error = "Select exactly one face on each Sheet input";
        return false;
      }
      selected = &face;
    }
    if (selected == nullptr) {
      *r_error = "Select one face on each Sheet input";
      return false;
    }
    r.face_id = selected->face_id;
    r.nu_index = selected->nu_index;
    r.nu = nurb_at(cu, selected->nu_index);
    const double face_sense = (selected->sense == 0) ? 1.0 : double(selected->sense);
    const double hand = math::determinant(float3x3(ob->object_to_world())) < 0.0f ? -1.0 : 1.0;
    r.out = face_sense * hand;
  }
  else {
    Nurb *only = nullptr;
    int index = 0, only_index = -1;
    for (Nurb &nu : cu->nurb) {
      if (is_face_nurb(&nu) || (nu.type == CU_NURBS && nu.pntsv <= 1)) {
        if (only != nullptr) {
          *r_error = "Use a single-line or single-face object, or select one face of a Sheet";
          return false;
        }
        only = &nu;
        only_index = index;
      }
      index++;
    }
    if (only == nullptr) {
      *r_error = "The input has no NURBS line or face";
      return false;
    }
    r.nu = only;
    r.nu_index = only_index;
  }
  if (r.nu == nullptr || r.nu->type != CU_NURBS || r.nu->bp == nullptr) {
    *r_error = "The selected input is not a valid NURBS line or face";
    return false;
  }
  r.line = r.nu->pntsv <= 1;
  if (r.line && (r.nu->pntsu < 2 || r.nu->orderu < 2 || r.nu->knotsu == nullptr ||
                 (r.nu->flagu & CU_NURB_CYCLIC) != 0))
  {
    *r_error = "Deform needs an open, non-periodic NURBS line";
    return false;
  }
  if (!r.line && (r.nu->pntsv < 2 || r.nu->orderu < 2 || r.nu->orderv < 2 ||
                  r.nu->knotsu == nullptr || r.nu->knotsv == nullptr))
  {
    *r_error = "The selected input is not a valid NURBS face";
    return false;
  }
  if (!r.line && ((r.nu->flagu & CU_NURB_CYCLIC) != 0 || (r.nu->flagv & CU_NURB_CYCLIC) != 0)) {
    *r_error = "Split periodic or closed faces before using Deform";
    return false;
  }
  return true;
}

static bool sheet_deform_surface_from_history(Object *ob,
                                              const int nu_index,
                                              const CurveHistRef *face_ref,
                                              SheetDeformSurface &r,
                                              const char **r_error)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    *r_error = "A reference or target object is gone";
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (face_ref != nullptr) {
    const int face_id = ed_sheet_ref_face_resolve(ob, *face_ref);
    const CurveSheetFace *face = face_by_id(cu, face_id);
    if (face == nullptr) {
      *r_error = "A referenced face is gone";
      return false;
    }
    r.ob = ob;
    r.cu = cu;
    r.nu = nurb_at(cu, face->nu_index);
    r.nu_index = face->nu_index;
    r.face_id = face->face_id;
    const double face_sense = (face->sense == 0) ? 1.0 : double(face->sense);
    const double hand = math::determinant(float3x3(ob->object_to_world())) < 0.0f ? -1.0 : 1.0;
    r.out = face_sense * hand;
  }
  else {
    r.ob = ob;
    r.cu = cu;
    r.nu = nurb_at(cu, nu_index);
    r.nu_index = nu_index;
  }
  r.line = r.nu != nullptr && r.nu->type == CU_NURBS && r.nu->pntsv <= 1;
  if (r.nu == nullptr || (!is_face_nurb(r.nu) && !r.line) || (r.nu->flagu & CU_NURB_CYCLIC) != 0 ||
      (!r.line && (r.nu->flagv & CU_NURB_CYCLIC) != 0))
  {
    *r_error = "A referenced input is no longer an open NURBS line or face";
    return false;
  }
  return true;
}

static ReliefDeformParams sheet_deform_params_read(wmOperator *op, const float unit_scale)
{
  ReliefDeformParams params;
  RNA_float_get_array(op->ptr, "scale", params.scale);
  auto mm = [&](const float value) {
    return (unit_scale > 0.0f) ?
               float(bke::nurbs_seam::mm_to_units(double(value), double(unit_scale))) :
               value;
  };
  params.offset[0] = mm(RNA_float_get(op->ptr, "offset_u"));
  params.offset[1] = mm(RNA_float_get(op->ptr, "offset_v"));
  params.offset[2] = mm(RNA_float_get(op->ptr, "offset_n"));
  params.mirror_u = RNA_boolean_get(op->ptr, "mirror_u");
  params.swap_uv = RNA_boolean_get(op->ptr, "swap_uv");
  params.flip_n = RNA_boolean_get(op->ptr, "flip_n");
  return params;
}

static void sheet_deform_params_read(const CurveHistStep &step, ReliefDeformParams &r)
{
  copy_v3_v3(r.scale, step.sheet_deform_scale);
  copy_v3_v3(r.offset, step.sheet_deform_offset);
  r.mirror_u = (step.sheet_deform_flag & CU_HIST_DEFORM_MIRROR_U) != 0;
  r.swap_uv = (step.sheet_deform_flag & CU_HIST_DEFORM_SWAP_UV) != 0;
  r.flip_n = (step.sheet_deform_flag & CU_HIST_DEFORM_FLIP_N) != 0;
}

/** Preserve the source object while making the deformed result its own editable sheet. */
static Object *sheet_deform_copy_body(bContext *C, Object *source)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  Object *copy = BKE_object_add_only_object(bmain, OB_SURF, source->id.name + 2);
  copy->data = BKE_id_copy(bmain, static_cast<ID *>(source->data));
  if (copy->data == nullptr) {
    BKE_id_delete(bmain, copy);
    return nullptr;
  }
  BKE_object_apply_mat4(copy, source->object_to_world().ptr(), false, false);
  BKE_collection_object_add_from(bmain, scene, source, copy);
  sheet_hist_clear(id_cast<Curve *>(copy->data));
  DEG_id_tag_update(&copy->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
  DEG_relations_tag_update(bmain);
  return copy;
}

static int sheet_deform_run(Object *body,
                            const SheetDeformSurface &reference,
                            const SheetDeformSurface &target,
                            ReliefDeformParams params,
                            const char **r_error)
{
  Curve *body_cu = id_cast<Curve *>(body->data);
  Nurb *reference_copy = BKE_nurb_duplicate(reference.nu);
  Nurb *target_copy = BKE_nurb_duplicate(target.nu);
  if (reference_copy == nullptr || target_copy == nullptr) {
    BKE_nurb_free(reference_copy);
    BKE_nurb_free(target_copy);
    *r_error = "Could not snapshot the reference and target faces";
    return -1;
  }
  params.reference_out = reference.out;
  params.target_out = target.out;
  const float fit_tol = std::min(relief_fit_tol(body_cu, reference.cu),
                                 relief_fit_tol(body_cu, target.cu));
  if (reference.line != target.line) {
    BKE_nurb_free(reference_copy);
    BKE_nurb_free(target_copy);
    *r_error = "Choose either two faces or two lines for Deform";
    return -1;
  }
  const int result = reference.line ? sheet_deform_curve_apply(body,
                                                               reference_copy,
                                                               reference.ob->object_to_world(),
                                                               target_copy,
                                                               target.ob->object_to_world(),
                                                               params,
                                                               fit_tol,
                                                               r_error) :
                                      sheet_deform_apply(body,
                                                         reference_copy,
                                                         reference.ob->object_to_world(),
                                                         target_copy,
                                                         target.ob->object_to_world(),
                                                         params,
                                                         fit_tol,
                                                         r_error);
  BKE_nurb_free(reference_copy);
  BKE_nurb_free(target_copy);
  return result;
}

/** The history data needed to put one recorded fillet back after deformation. */
struct SheetDeformFillet {
  CurveHistStep *source = nullptr;
  Vector<CurveHistRef> refs;
  int flag = 0;
  int dim_flag = 0;
  int param_profile = 0;
  int param_operation = 0;
  int param_count = 0;
  float param_radius = 0.0f;
  float param_depth = 0.0f;
  float param_angle = 0.0f;
  float dim_radius = 0.0f;
  float sheet_radius_end = 0.0f;
  float sheet_setback = 0.0f;
  float sheet_distance_b = 0.0f;
  float extrude_dir[3] = {};
  float sheet_law_dir[3] = {};
  char name_radius[64] = {};
  char expr_radius[128] = {};
  int source_flag = 0;
};

static void sheet_deform_fillet_capture(CurveHistStep &step, SheetDeformFillet &r)
{
  r.source = &step;
  r.flag = step.flag;
  r.source_flag = step.flag;
  r.dim_flag = step.dim_flag;
  r.param_profile = step.param_profile;
  r.param_operation = step.param_operation;
  r.param_count = step.param_count;
  r.param_radius = step.param_radius;
  r.param_depth = step.param_depth;
  r.param_angle = step.param_angle;
  r.dim_radius = step.dim_radius;
  r.sheet_radius_end = step.sheet_radius_end;
  r.sheet_setback = step.sheet_setback;
  r.sheet_distance_b = step.sheet_distance_b;
  copy_v3_v3(r.extrude_dir, step.extrude_dir);
  copy_v3_v3(r.sheet_law_dir, step.sheet_law_dir);
  BLI_strncpy(r.name_radius, step.name_radius, sizeof(r.name_radius));
  BLI_strncpy(r.expr_radius, step.expr_radius, sizeof(r.expr_radius));
  for (const CurveHistRef &ref : step.refs) {
    CurveHistRef copy = ref;
    copy.next = copy.prev = nullptr;
    r.refs.append(copy);
  }
}

/** Only a trailing sequence of live fillet features can be moved after Deform. */
static bool sheet_deform_fillet_history(Object *body,
                                        Vector<SheetDeformFillet> &r_features,
                                        const char **r_error)
{
  bool found = false;
  Curve *cu = id_cast<Curve *>(body->data);
  for (CurveHistStep &step : cu->hist_steps) {
    if (step.flag & CU_HIST_SUPPRESSED) {
      continue;
    }
    if (step.type == CU_HIST_SHEET_FILLET) {
      if (BLI_listbase_is_empty(&step.refs)) {
        *r_error = "A recorded fillet has no edge references to rebuild";
        return false;
      }
      found = true;
      SheetDeformFillet feature;
      sheet_deform_fillet_capture(step, feature);
      r_features.append(std::move(feature));
      continue;
    }
    if (found) {
      *r_error =
          "Rebuild Fillets is supported when the recorded fillets are the last active history "
          "steps";
      return false;
    }
  }
  if (!found) {
    *r_error =
        "Rebuild Fillets needs recorded fillet history; imported fillets have no saved radius";
    return false;
  }
  return true;
}

static CurveHistStep *sheet_deform_fillet_append(bContext *C,
                                                 Object *body,
                                                 const SheetDeformFillet &feature)
{
  if (!ed_curve_history_append_sheet_fillet(C,
                                            body,
                                            feature.refs,
                                            feature.param_radius,
                                            feature.param_profile == 1,
                                            feature.param_operation != 0,
                                            feature.param_count != 0))
  {
    return nullptr;
  }
  CurveHistStep *step = id_cast<Curve *>(body->data)->hist_steps.last();
  if (step == nullptr || step->type != CU_HIST_SHEET_FILLET) {
    return nullptr;
  }
  step->param_profile = feature.param_profile;
  step->param_operation = feature.param_operation;
  step->param_count = feature.param_count;
  step->param_depth = feature.param_depth;
  step->param_angle = feature.param_angle;
  step->dim_radius = feature.dim_radius;
  step->dim_flag = feature.dim_flag;
  SET_FLAG_FROM_TEST(step->flag, feature.flag & CU_HIST_DIM_RADIUS, CU_HIST_DIM_RADIUS);
  BLI_strncpy(step->name_radius, feature.name_radius, sizeof(step->name_radius));
  BLI_strncpy(step->expr_radius, feature.expr_radius, sizeof(step->expr_radius));
  step->sheet_radius_end = feature.sheet_radius_end;
  step->sheet_setback = feature.sheet_setback;
  step->sheet_distance_b = feature.sheet_distance_b;
  copy_v3_v3(step->extrude_dir, feature.extrude_dir);
  copy_v3_v3(step->sheet_law_dir, feature.sheet_law_dir);
  return step;
}

static void sheet_deform_history_step_remove(Object *body, CurveHistStep *step)
{
  if (step == nullptr) {
    return;
  }
  BLI_remlink(&id_cast<Curve *>(body->data)->hist_steps, step);
  BKE_curve_hist_step_free(step);
}

static void sheet_deform_snapshot_free(Curve *snapshot)
{
  if (snapshot != nullptr) {
    ed_sheet_delta_snapshot_drop(snapshot);
    BKE_id_free(nullptr, snapshot);
  }
}

static void sheet_deform_copy_remove(bContext *C, Object *copy)
{
  if (copy == nullptr) {
    return;
  }
  Main *bmain = CTX_data_main(C);
  Curve *cu = copy->data != nullptr ? id_cast<Curve *>(copy->data) : nullptr;
  copy->data = nullptr;
  BKE_id_delete(bmain, copy);
  if (cu != nullptr) {
    BKE_id_delete(bmain, cu);
  }
}

/** Rebuild fillets one history feature at a time so one failure leaves the rest in place. */
static int sheet_deform_rebuild_fillets(bContext *C,
                                        wmOperator *op,
                                        Object *body,
                                        const Span<SheetDeformFillet> features,
                                        int &r_rebuilt)
{
  int failed = 0;
  r_rebuilt = 0;
  for (const SheetDeformFillet &feature : features) {
    CurveHistStep *step = sheet_deform_fillet_append(C, body, feature);
    if (step == nullptr) {
      failed++;
      BKE_report(op->reports,
                 RPT_WARNING,
                 "A recorded fillet could not be added to the deformed body's history");
      continue;
    }
    if (ed_sheet_fillet_history_exec(C, op, step) == OPERATOR_FINISHED) {
      r_rebuilt++;
    }
    else {
      sheet_deform_history_step_remove(body, step);
      failed++;
    }
  }
  return failed;
}

static wmOperatorStatus sheet_deform_exec(bContext *C, wmOperator *op)
{
  Object *body = CTX_data_active_object(C);
  Object *reference_ob = sheet_deform_object_from_enum(C, RNA_enum_get(op->ptr, "reference"));
  Object *target_ob = sheet_deform_object_from_enum(C, RNA_enum_get(op->ptr, "target"));
  if (reference_ob == nullptr) {
    char name[sizeof(((ID *)nullptr)->name) - 2] = {};
    RNA_string_get(op->ptr, "reference_name", name);
    reference_ob = sheet_deform_object_from_name(C, name);
  }
  if (target_ob == nullptr) {
    char name[sizeof(((ID *)nullptr)->name) - 2] = {};
    RNA_string_get(op->ptr, "target_name", name);
    target_ob = sheet_deform_object_from_name(C, name);
  }
  if (body == nullptr || body->type != OB_SURF || body->data == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Make the sheet body to deform active");
    return OPERATOR_CANCELLED;
  }
  if (!BLI_listbase_is_empty(&body->modifiers)) {
    BKE_report(op->reports,
               RPT_ERROR,
               "Deform maps the stored Sheet body, not modifier output; build the array as Sheet "
               "geometry before deforming it");
    return OPERATOR_CANCELLED;
  }
  if (reference_ob == nullptr || target_ob == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Choose a reference face and a target face");
    return OPERATOR_CANCELLED;
  }
  if (reference_ob == body || target_ob == body) {
    BKE_report(op->reports,
               RPT_ERROR,
               "The body being deformed cannot also be its reference or target object");
    return OPERATOR_CANCELLED;
  }
  SheetDeformSurface reference, target;
  const char *error = "Deform failed";
  if (!sheet_deform_surface_resolve(reference_ob, reference, &error) ||
      !sheet_deform_surface_resolve(target_ob, target, &error))
  {
    BKE_report(op->reports, RPT_ERROR, error);
    return OPERATOR_CANCELLED;
  }
  if (reference.line != target.line) {
    BKE_report(op->reports, RPT_ERROR, "Choose either two faces or two lines for Deform");
    return OPERATOR_CANCELLED;
  }
  const bool reblend = RNA_boolean_get(op->ptr, "reblend");
  const bool keep_tool = RNA_boolean_get(op->ptr, "keep_tool");
  Object *source_body = body;
  Curve *original_snapshot = nullptr;
  Curve *sharp_snapshot = nullptr;
  Vector<SheetDeformFillet> fillets;
  struct SavedHistoryFlag {
    CurveHistStep *step;
    int flag;
  };
  Vector<SavedHistoryFlag> saved_flags;
  if (reblend) {
    if (!sheet_deform_fillet_history(body, fillets, &error)) {
      BKE_report(op->reports, RPT_ERROR, error);
      return OPERATOR_CANCELLED;
    }
    for (CurveHistStep &step : id_cast<Curve *>(body->data)->hist_steps) {
      saved_flags.append({&step, step.flag});
    }
    original_snapshot = sheet_snapshot(body);
    if (original_snapshot == nullptr) {
      BKE_report(op->reports, RPT_ERROR, "Could not snapshot the filleted source body");
      return OPERATOR_CANCELLED;
    }
    for (const SheetDeformFillet &feature : fillets) {
      feature.source->flag = (feature.source->flag | CU_HIST_SUPPRESSED) & ~CU_HIST_FAILED;
    }
    if (ed_curve_history_replay_owner(C, op, source_body) != OPERATOR_FINISHED) {
      sheet_restore(source_body, original_snapshot);
      for (const SavedHistoryFlag &saved : saved_flags) {
        saved.step->flag = saved.flag;
      }
      sheet_deform_snapshot_free(original_snapshot);
      BKE_report(op->reports,
                 RPT_ERROR,
                 "Could not restore the sharp source body by replaying construction history");
      return OPERATOR_CANCELLED;
    }
    sharp_snapshot = sheet_snapshot(source_body);
    if (sharp_snapshot == nullptr) {
      sheet_restore(source_body, original_snapshot);
      for (const SavedHistoryFlag &saved : saved_flags) {
        saved.step->flag = saved.flag;
      }
      sheet_deform_snapshot_free(original_snapshot);
      BKE_report(op->reports, RPT_ERROR, "Could not snapshot the sharp source body");
      return OPERATOR_CANCELLED;
    }
    if (keep_tool) {
      body = sheet_deform_copy_body(C, source_body);
      if (body == nullptr) {
        sheet_restore(source_body, original_snapshot);
        for (const SavedHistoryFlag &saved : saved_flags) {
          saved.step->flag = saved.flag;
        }
        sheet_deform_snapshot_free(sharp_snapshot);
        sheet_deform_snapshot_free(original_snapshot);
        BKE_report(op->reports, RPT_ERROR, "Could not copy the sharp source body");
        return OPERATOR_CANCELLED;
      }
      ed_curve_history_base_capture(C, body, sharp_snapshot);
    }
  }
  else if (keep_tool) {
    body = sheet_deform_copy_body(C, body);
    if (body == nullptr) {
      BKE_report(op->reports, RPT_ERROR, "Could not copy the sheet body");
      return OPERATOR_CANCELLED;
    }
    ed_curve_history_base_capture(C, body, id_cast<Curve *>(source_body->data));
  }
  const bool had_history = !BLI_listbase_is_empty(&id_cast<Curve *>(body->data)->hist_steps);
  ReliefDeformParams params = sheet_deform_params_read(op, relief_unit_scale(CTX_data_scene(C)));
  const int result = sheet_deform_run(body, reference, target, params, &error);
  if (result < 0) {
    if (reblend) {
      sheet_restore(source_body, original_snapshot);
      for (const SavedHistoryFlag &saved : saved_flags) {
        saved.step->flag = saved.flag;
      }
      if (keep_tool) {
        sheet_deform_copy_remove(C, body);
      }
      sheet_deform_snapshot_free(sharp_snapshot);
      sheet_deform_snapshot_free(original_snapshot);
    }
    BKE_report(op->reports, RPT_ERROR, error);
    return OPERATOR_CANCELLED;
  }

  CurveHistRef reference_ref, target_ref;
  const CurveHistRef *reference_ref_ptr = nullptr, *target_ref_ptr = nullptr;
  if (reference.face_id != 0) {
    ed_sheet_ref_face_make(reference.ob, reference.face_id, reference_ref);
    reference_ref_ptr = &reference_ref;
  }
  if (target.face_id != 0) {
    ed_sheet_ref_face_make(target.ob, target.face_id, target_ref);
    target_ref_ptr = &target_ref;
  }
  const bool recorded = !ed_curve_history_replaying() &&
                        ed_curve_history_append_sheet_deform(C,
                                                             body,
                                                             reference.ob,
                                                             reference.nu_index,
                                                             reference_ref_ptr,
                                                             target.ob,
                                                             target.nu_index,
                                                             target_ref_ptr,
                                                             params.scale,
                                                             params.offset,
                                                             params.mirror_u,
                                                             params.swap_uv,
                                                             params.flip_n,
                                                             reblend,
                                                             keep_tool);
  if (reblend && !recorded) {
    sheet_restore(source_body, original_snapshot);
    for (const SavedHistoryFlag &saved : saved_flags) {
      saved.step->flag = saved.flag;
    }
    if (keep_tool) {
      sheet_deform_copy_remove(C, body);
    }
    sheet_deform_snapshot_free(sharp_snapshot);
    sheet_deform_snapshot_free(original_snapshot);
    BKE_report(
        op->reports, RPT_ERROR, "Could not record Deform before the rebuilt fillet features");
    return OPERATOR_CANCELLED;
  }
  int fillets_rebuilt = 0;
  int fillets_failed = 0;
  if (reblend) {
    fillets_failed = sheet_deform_rebuild_fillets(C, op, body, fillets, fillets_rebuilt);
    if (keep_tool) {
      sheet_restore(source_body, original_snapshot);
      for (const SavedHistoryFlag &saved : saved_flags) {
        saved.step->flag = saved.flag;
      }
    }
    sheet_deform_snapshot_free(sharp_snapshot);
    sheet_deform_snapshot_free(original_snapshot);
  }
  sheet_tag(C, body);
  if (reblend && fillets_failed > 0) {
    BKE_reportf(op->reports,
                RPT_WARNING,
                "Deformed the sheet%s; rebuilt %d fillet features, %d could not be rebuilt",
                keep_tool ? " as a copy" : "",
                fillets_rebuilt,
                fillets_failed);
  }
  else if (reblend) {
    BKE_reportf(op->reports,
                RPT_INFO,
                "Deformed the sheet%s and rebuilt %d fillet features",
                keep_tool ? " as a copy" : "",
                fillets_rebuilt);
  }
  else {
    BKE_reportf(op->reports,
                RPT_INFO,
                "Deformed the sheet%s%s",
                keep_tool ? " as a copy" : "",
                (recorded || ed_curve_history_replaying() || !had_history) ?
                    "" :
                    "; this body has no construction history to replay");
  }
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_deform(wmOperatorType *ot)
{
  ot->name = "Deform";
  ot->idname = "SURFACE_OT_sheet_deform";
  ot->description =
      "Map a Sheet body from a reference face to a target face, or along a reference line to a "
      "target line";
  ot->exec = sheet_deform_exec;
  ot->invoke = WM_operator_props_popup;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  static const EnumPropertyItem object_none[] = {{0, "NONE", 0, "None", ""},
                                                 {0, nullptr, 0, nullptr, nullptr}};
  PropertyRNA *prop = RNA_def_enum(ot->srna,
                                   "reference",
                                   object_none,
                                   0,
                                   "Reference",
                                   "Open face or line the body's points are measured from");
  RNA_def_enum_funcs(prop, sheet_deform_object_items);
  RNA_def_property_flag(prop, PROP_ENUM_NO_TRANSLATE);
  prop = RNA_def_string(ot->srna,
                        "reference_name",
                        nullptr,
                        MAX_ID_NAME - 2,
                        "Reference Object Name",
                        "Object name for scripts when no enum item is selected");
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
  prop = RNA_def_enum(
      ot->srna, "target", object_none, 0, "Target", "Open face or line the body is mapped onto");
  RNA_def_enum_funcs(prop, sheet_deform_object_items);
  RNA_def_property_flag(prop, PROP_ENUM_NO_TRANSLATE);
  prop = RNA_def_string(ot->srna,
                        "target_name",
                        nullptr,
                        MAX_ID_NAME - 2,
                        "Target Object Name",
                        "Object name for scripts when no enum item is selected");
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
  static const float default_scale[3] = {1.0f, 1.0f, 1.0f};
  RNA_def_float_vector(
      ot->srna,
      "scale",
      3,
      default_scale,
      -1000.0f,
      1000.0f,
      "Scale UVN",
      "Scale U, V, and the signed normal distance, or the along-line and frame axes",
      -10.0f,
      10.0f);
  RNA_def_float(ot->srna,
                "offset_u",
                0.0f,
                -1.0e6f,
                1.0e6f,
                "Offset U (mm)",
                "Length along the reference face's U parameter line, in millimetres",
                -100.0f,
                100.0f);
  RNA_def_float(ot->srna,
                "offset_v",
                0.0f,
                -1.0e6f,
                1.0e6f,
                "Offset V (mm)",
                "Length along the reference face's V parameter line, in millimetres",
                -100.0f,
                100.0f);
  RNA_def_float(ot->srna,
                "offset_n",
                0.0f,
                -1.0e6f,
                1.0e6f,
                "Offset N (mm)",
                "Length along the target face normal, in millimetres",
                -100.0f,
                100.0f);
  RNA_def_boolean(
      ot->srna, "mirror_u", false, "Mirror U", "Reflect U around the parameter center");
  RNA_def_boolean(ot->srna, "swap_uv", false, "Swap UV", "Exchange the two parameter directions");
  RNA_def_boolean(ot->srna, "flip_n", false, "Flip Normal", "Reverse the signed normal distance");
  RNA_def_boolean(ot->srna,
                  "reblend",
                  false,
                  "Rebuild Fillets",
                  "Remove recorded fillets before deformation and rebuild them afterward");
  RNA_def_boolean(ot->srna,
                  "keep_tool",
                  false,
                  "Keep Original",
                  "Leave the input body unchanged and create a deformed copy");
}

wmOperatorStatus ed_sheet_deform_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *body = step->out_surf;
  CurveHistInput *reference_input = nullptr, *target_input = nullptr;
  for (CurveHistInput &input : step->inputs) {
    if (input.role == ED_HIST_ROLE_DEFORM_REFERENCE) {
      reference_input = &input;
    }
    else if (input.role == ED_HIST_ROLE_DEFORM_TARGET) {
      target_input = &input;
    }
  }
  if (body == nullptr || body->type != OB_SURF || body->data == nullptr ||
      reference_input == nullptr || target_input == nullptr)
  {
    BKE_reportf(op->reports,
                RPT_WARNING,
                "Step %d: Deform needs its body, reference, and target",
                step->step_id);
    return OPERATOR_CANCELLED;
  }
  const CurveHistRef *ref_it = step->refs.first();
  const CurveHistRef *reference_ref = reference_input->continuity ? ref_it : nullptr;
  if (reference_ref != nullptr) {
    ref_it = ref_it->next;
  }
  const CurveHistRef *target_ref = target_input->continuity ? ref_it : nullptr;
  SheetDeformSurface reference, target;
  const char *error = "Deform replay failed";
  if (!sheet_deform_surface_from_history(
          reference_input->ob, reference_input->nu_index, reference_ref, reference, &error) ||
      !sheet_deform_surface_from_history(
          target_input->ob, target_input->nu_index, target_ref, target, &error))
  {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, error);
    return OPERATOR_CANCELLED;
  }
  ReliefDeformParams params;
  sheet_deform_params_read(*step, params);
  if (sheet_deform_run(body, reference, target, params, &error) < 0) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, error);
    return OPERATOR_CANCELLED;
  }
  sheet_tag(C, body);
  return OPERATOR_FINISHED;
}
