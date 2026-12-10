/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_body_ops.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

static wmOperatorStatus sheet_active(bContext *C,
                                     Object **r_ob,
                                     const char **r_err,
                                     const bool capture_base = true)
{
  Object *ob = CTX_data_active_object(C);
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    Vector<PointerRNA> selected;
    CTX_data_selected_objects(C, &selected);
    for (const PointerRNA &ptr : selected) {
      Object *sel = static_cast<Object *>(ptr.data);
      if (sel != nullptr && sel->type == OB_SURF && sel->data != nullptr) {
        ob = sel;
        break;
      }
    }
  }
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr || ID_IS_LINKED(ob) ||
      ID_IS_LINKED(ob->data))
  {
    *r_err = "Select a surface to use as the sheet";
    return OPERATOR_CANCELLED;
  }
  if (ed_sheet_node_driven(ob)) {
    *r_err = "The body is made by the object's node tree: change its nodes instead";
    return OPERATOR_CANCELLED;
  }
  if (!ed_sheet_is_body(ob)) {
    sheet_rebuild(ob);
  }
  if (capture_base) {
    ed_curve_history_base_capture(C, ob);
  }
  *r_ob = ob;
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_sew_exec(bContext *C, wmOperator *op)
{
  const char *err = "Sew failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  const float tol = RNA_float_get(op->ptr, "tolerance");
  Curve *cu = id_cast<Curve *>(ob->data);
  if (tol > 0.0f) {
    cu->sheet_tol = tol;
  }
  const IDProperty *props = IDP_GetProperties(&cu->id);
  const IDProperty *imported = (props != nullptr) ?
                                   IDP_GetPropertyFromGroup(props, "sheet_imported") :
                                   nullptr;
  const bool marked = imported != nullptr &&
                      !ELEM(imported->type, IDP_GROUP, IDP_ARRAY, IDP_IDPARRAY, IDP_STRING);
  if (marked && BLI_listbase_is_empty(&cu->sheet_tags)) {
    /* sheet_active already built the faces. Close that epoch, then name any face it left bare. */
    sheet_delta_stage(ob, "import.sheet");
    cu = id_cast<Curve *>(ob->data);
    if (BLI_listbase_is_empty(&cu->sheet_tags)) {
      for (const CurveSheetFace &face : cu->sheet_faces) {
        CurveSheetTag *row = MEM_callocN<CurveSheetTag>("ImportedSheet");
        row->elem_id = face.face_id;
        row->elem_kind = CU_SHEET_TAG_FACE;
        row->role = CU_SHEET_ROLE_IMPORTED;
        row->source_kind = CU_SHEET_SRC_IMPORT;
        row->source_key = 1;
        BLI_addtail(&cu->sheet_tags, row);
      }
    }
  }
  const int absorbed = absorb_objects(C, ob);
  /* The faces built from the surfaces, the sheet's own and those it took in, are their own epoch:
   * their corners are found as the faces are, at its close. What the sew joins is the next. The
   * sew closes its epochs without validating: what it is handed need not be a solid yet. */
  sheet_delta_stage(ob, "sew.faces");
  cu = id_cast<Curve *>(ob->data);
  const int joined = sheet_sew(ob);
  if (cu->sheet_kind == 0) {
    cu->sheet_kind = CU_SHEET_KIND_SHEET;
  }
  /* Rebuild display trims from the sewn topology, including saved periodic bands. */
  sheet_sync_trims(ob, cu);
  /* The sew's merges and splits are its own epoch (N3), not the next operator's. */
  sheet_delta_stage(ob, "sew.commit");
  sheet_tag(C, ob);
  BKE_reportf(op->reports, RPT_INFO, "Sewed %d edges, absorbed %d faces", joined, absorbed);
  return OPERATOR_FINISHED;
}

/**
 * Split: `ob` is cut by the other selected bodies into the part outside them, which stays in
 * `ob`, and the part inside them, a new object next to it. Both are the booleans of the same
 * bodies, the copy taken before either is changed. Nothing changes when either part fails.
 */
static wmOperatorStatus sheet_split_exec(bContext *C, wmOperator *op, Object *ob)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  Vector<Object *> tools;
  {
    Vector<PointerRNA> selected;
    CTX_data_selected_objects(C, &selected);
    for (const PointerRNA &ptr : selected) {
      Object *other = static_cast<Object *>(ptr.data);
      if (other != nullptr && other != ob && other->type == OB_SURF && other->data != nullptr) {
        tools.append(other);
      }
    }
  }
  if (tools.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "Split needs a second selected body to cut with");
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (BLI_listbase_is_empty(&cu->sheet_faces)) {
    sheet_rebuild(ob);
  }
  /* The inside part: a copy of the object and its data, in the collections `ob` is in. */
  Object *inner = BKE_object_add_only_object(bmain, OB_SURF, ob->id.name + 2);
  Curve *inner_cu = id_cast<Curve *>(BKE_id_copy(bmain, &cu->id));
  inner->data = &inner_cu->id;
  copy_v3_v3(inner->loc, ob->loc);
  copy_v3_v3(inner->rot, ob->rot);
  copy_v3_v3(inner->scale, ob->scale);
  inner->rotmode = ob->rotmode;
  BKE_object_apply_mat4(inner, ob->object_to_world().ptr(), false, false);
  BKE_object_where_is_calc(CTX_data_ensure_evaluated_depsgraph(C), scene, inner);
  BKE_collection_object_add_from(bmain, scene, ob, inner);
  const char *msg = "Split failed";
  int status = 0;
  for (Object *tool : tools) {
    status = ed_sheet_boolean_tool(inner, tool, 2, &msg);
    if (status < 0) {
      break;
    }
  }
  Curve *snap = nullptr;
  if (status >= 0) {
    snap = id_cast<Curve *>(BKE_id_copy_ex(nullptr, &cu->id, nullptr, LIB_ID_COPY_LOCALIZE));
    sheet_delta_snapshot_mark(snap, cu);
    for (Object *tool : tools) {
      status = ed_sheet_boolean_tool(ob, tool, 1, &msg);
      if (status < 0) {
        break;
      }
    }
  }
  if (status < 0) {
    if (snap != nullptr) {
      BKE_curve_sheet_swap(cu, snap);
      sheet_delta_snapshot_rewind(snap, cu);
    }
    BKE_id_delete(bmain, inner);
    BKE_id_delete(bmain, inner_cu);
    if (snap != nullptr) {
      BKE_id_free(nullptr, snap);
    }
    sheet_tag(C, ob);
    BKE_report(op->reports, RPT_ERROR, msg);
    return OPERATOR_CANCELLED;
  }
  if (snap != nullptr) {
    BKE_id_free(nullptr, snap);
  }
  sheet_hist_clear(inner_cu);
  sheet_validate(ob, "boolean-split.commit");
  sheet_validate(inner, "boolean-split.commit");
  sheet_history_record_boolean(C, ob, tools, 3, inner, false);
  /* The tools went into the two parts. */
  for (Object *tool : tools) {
    tool->visibility_flag |= OB_HIDE_VIEWPORT;
    DEG_id_tag_update(&tool->id, ID_RECALC_SYNC_TO_EVAL);
  }
  sheet_tag(C, ob);
  sheet_tag(C, inner);
  DEG_id_tag_update(&inner->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
  DEG_relations_tag_update(bmain);
  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  if (Base *base = BKE_view_layer_base_find(view_layer, inner)) {
    BKE_view_layer_base_select_and_set_active(view_layer, base);
  }
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  BKE_reportf(op->reports, RPT_INFO, "Split into %s and %s", ob->id.name + 2, inner->id.name + 2);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_boolean_exec(bContext *C, wmOperator *op)
{
  if (const auto status = sheet_node_command(C, op)) {
    return *status;
  }
  const char *err = "Sheet boolean failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = RNA_float_get(op->ptr, "tolerance");
  const int op_type = RNA_enum_get(op->ptr, "operation");
  Curve *snapshot = sheet_snapshot(ob);
  if (snapshot == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Could not save the sheet before the boolean");
    return OPERATOR_CANCELLED;
  }
  if (tol > 0.0f) {
    cu->sheet_tol = tol;
  }
  Vector<std::pair<Object *, eObject_VisibilityFlag>> tool_visibility;
  Vector<PointerRNA> selected;
  CTX_data_selected_objects(C, &selected);
  for (const PointerRNA &ptr : selected) {
    Object *tool = static_cast<Object *>(ptr.data);
    if (tool != nullptr && tool != ob && tool->type == OB_SURF) {
      tool_visibility.append({tool, tool->visibility_flag});
    }
  }
  if (op_type == 3) {
    const wmOperatorStatus status = sheet_split_exec(C, op, ob);
    if (status != OPERATOR_FINISHED) {
      sheet_restore(ob, snapshot);
      sheet_validate(ob, "boolean-split.rollback");
      sheet_tag(C, ob);
    }
    BKE_id_free(nullptr, snapshot);
    return status;
  }
  const char *msg = "Sheet boolean failed";
  Vector<Object *> used_tools;
  const bool keep_tools = RNA_boolean_get(op->ptr, "keep_tools");
  const int status = sheet_boolean_scene(C, ob, op_type, &msg, &used_tools);
  if (status < 0) {
    sheet_restore(ob, snapshot);
    for (const auto &[tool, visibility_flag] : tool_visibility) {
      tool->visibility_flag = visibility_flag;
      DEG_id_tag_update(&tool->id, ID_RECALC_SYNC_TO_EVAL);
    }
    sheet_validate(ob, "boolean.rollback");
  }
  else {
    if (keep_tools) {
      for (const auto &[tool, visibility_flag] : tool_visibility) {
        tool->visibility_flag = visibility_flag;
        DEG_id_tag_update(&tool->id, ID_RECALC_SYNC_TO_EVAL);
      }
    }
    sheet_history_record_boolean(C, ob, used_tools, op_type, nullptr, keep_tools);
    sheet_validate(ob, "boolean.commit");
  }
  BKE_id_free(nullptr, snapshot);
  sheet_tag(C, ob);
  if (status < 0) {
    BKE_report(op->reports, RPT_ERROR, msg);
    return OPERATOR_CANCELLED;
  }
  BKE_report(op->reports, RPT_INFO, msg);
  return OPERATOR_FINISHED;
}
