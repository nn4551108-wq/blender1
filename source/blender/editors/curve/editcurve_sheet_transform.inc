/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

struct SheetTransformOwner {
  Object *ob = nullptr;
  Curve *original = nullptr;
  float4x4 to_world, to_local;
};

struct SheetTransformComponent {
  int owner_index;
  Vector<int> faces;
  Vector<CurveHistRef> refs;
  float4x4 frame_inverse;
  float4x4 matrix = float4x4::identity();
};

struct SheetElementTransform {
  Vector<SheetTransformOwner> owners;
  Vector<SheetTransformComponent> components;
  Vector<SheetTransformGroup> groups;
  std::string error;
  bool valid = true;
  bool ended = false;
};

static Vector<SheetElementTransform *> sheet_element_transforms;

bool ED_curve_sheet_transform_active(const Object *ob)
{
  for (const SheetElementTransform *session : sheet_element_transforms) {
    for (const SheetTransformOwner &owner : session->owners) {
      if (owner.ob == ob) {
        return true;
      }
    }
  }
  return false;
}

static float4x4 sheet_transform_frame(const SheetTransformGroup &group)
{
  float4x4 frame = float4x4::identity();
  for (int axis = 0; axis < 3; axis++) {
    frame[axis].xyz() = group.positions[axis + 1] - group.positions[0];
  }
  frame.location() = group.positions[0];
  return frame;
}

static void sheet_transform_restore(bContext *C, SheetElementTransform &session)
{
  for (const SheetTransformOwner &owner : session.owners) {
    sheet_restore(owner.ob, owner.original);
    sheet_tag(C, owner.ob);
  }
}

/* Geometry edits on a shared Curve would also move unselected occurrences. Keep the operation
 * atomic and explicit; whole-owner BODY transforms can still use the native Object path. */
static bool sheet_transform_geometry_owner(const Object *ob, std::string &error)
{
  if (ID_REAL_USERS(id_cast<const Curve *>(ob->data)) > 1) {
    error = "In-place Sheet transforms need single-user surface data; make it single-user first";
    return false;
  }
  if (id_cast<const Curve *>(ob->data)->key) {
    error = "In-place Sheet transforms do not support surface shape keys";
    return false;
  }
  return true;
}

SheetElementTransform *ED_curve_sheet_transform_begin(bContext *C, ReportList *reports)
{
  const int mode = sheet_selection_mode(C);
  if (!ELEM(mode, CU_SHEET_SEL_FACE, CU_SHEET_SEL_BODY) || CTX_data_edit_object(C) ||
      sheet_readonly_selection_visible(C))
  {
    BKE_report(reports, RPT_WARNING, "Select writable complete Sheet surfaces or bodies");
    return nullptr;
  }
  auto session = std::make_unique<SheetElementTransform>();
  Scene &scene = *CTX_data_scene(C);
  ViewLayer &view_layer = *CTX_data_view_layer(C);
  for (Base &base : *BKE_view_layer_object_bases_get(&view_layer)) {
    Object *ob = base.object;
    if (ob->type != OB_SURF || !ob->data || !BKE_base_is_visible(CTX_wm_view3d(C), &base) ||
        !ED_curve_sheet_selection_owner_matches(scene, view_layer, *ob) ||
        !sheet_any_selected(id_cast<Curve *>(ob->data), mode))
    {
      continue;
    }
    if (!sheet_owner_writable(ob) || !(base.flag & BASE_SELECTABLE) ||
        ED_curve_sheet_tool_session_active(ob) ||
        !sheet_transform_geometry_owner(ob, session->error))
    {
      if (session->error.empty()) {
        session->error = "Finish the current tool and select writable Sheet elements";
      }
      break;
    }
    Curve *cu = id_cast<Curve *>(ob->data);
    Vector<int> selected;
    for (const CurveSheetFace &face : cu->sheet_faces) {
      if (face.flag & CU_SHEET_FACE_SELECT) {
        selected.append(face.face_id);
      }
    }
    Vector<Vector<int>> components;
    if (!sheet_op::transform_components(
            sheet_op::body_of(ob), selected, components, session->error))
    {
      break;
    }
    SheetTransformOwner owner;
    owner.ob = ob;
    owner.to_world = ob->object_to_world();
    if (!invert_m4_m4(owner.to_local.ptr(), owner.to_world.ptr())) {
      session->error = "The Sheet owner has a singular object transform";
      break;
    }
    const int owner_index = int(session->owners.size());
    session->owners.append(owner);
    for (const Vector<int> &ids : components) {
      SheetTransformComponent component;
      component.owner_index = owner_index;
      component.faces = ids;
      float3 lower(FLT_MAX), upper(-FLT_MAX);
      for (const CurveSheetFace &face : cu->sheet_faces) {
        if (!ids.contains(face.face_id)) {
          continue;
        }
        CurveHistRef ref;
        sheet_ref_make(cu, face.face_id, CU_SHEET_TAG_FACE, ref);
        component.refs.append(ref);
        const Nurb *nu = nurb_at(cu, face.nu_index);
        for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
          const float3 p = math::transform_point(owner.to_world, float3(nu->bp[i].vec));
          math::min_max(p, lower, upper);
        }
      }
      SheetTransformGroup group;
      group.owner = ob;
      group.center = (lower + upper) * 0.5f;
      group.bounds_min = lower;
      group.bounds_max = upper;
      const float radius = std::max(math::length(upper - lower) * 0.5f, 1e-3f);
      for (int i = 0; i < 4; i++) {
        group.positions[i] = group.center;
        if (i) {
          group.positions[i][i - 1] += radius;
        }
      }
      if (!invert_m4_m4(component.frame_inverse.ptr(), sheet_transform_frame(group).ptr())) {
        session->error = "The Sheet selection exceeds transform precision";
        break;
      }
      session->components.append(std::move(component));
      session->groups.append(group);
    }
    if (!session->error.empty()) {
      break;
    }
  }
  if (!session->error.empty() || session->owners.is_empty()) {
    BKE_report(reports,
               RPT_WARNING,
               session->error.empty() ? "Select complete Sheet surfaces or bodies" :
                                        session->error.c_str());
    return nullptr;
  }
  /* All owners have passed capability checks before a snapshot or preview is opened. */
  for (SheetTransformOwner &owner : session->owners) {
    owner.original = sheet_snapshot(owner.ob);
  }
  sheet_element_transforms.append(session.get());
  return session.release();
}

MutableSpan<SheetTransformGroup> ED_curve_sheet_transform_groups(SheetElementTransform *session)
{
  return session->groups;
}

static bool sheet_transform_identity(const float4x4 &matrix)
{
  for (int col = 0; col < 4; col++) {
    for (int row = 0; row < 4; row++) {
      if (fabsf(matrix[col][row] - (col == row ? 1.0f : 0.0f)) > 1e-6f) {
        return false;
      }
    }
  }
  return true;
}

bool ED_curve_sheet_transform_update(bContext *C, SheetElementTransform *session)
{
  if (session->ended) {
    return false;
  }
  session->valid = true;
  session->error.clear();
  sheet_transform_restore(nullptr, *session);
  for (const int i : session->components.index_range()) {
    SheetTransformComponent &component = session->components[i];
    const SheetTransformOwner &owner = session->owners[component.owner_index];
    component.matrix = owner.to_local * sheet_transform_frame(session->groups[i]) *
                       component.frame_inverse * owner.to_world;
    /* Roundoff in affine multiplication must not introduce a projective row. */
    component.matrix[0][3] = component.matrix[1][3] = component.matrix[2][3] = 0;
    component.matrix[3][3] = 1;
    if (sheet_transform_identity(component.matrix)) {
      component.matrix = float4x4::identity();
      continue;
    }
    sheet_op::Body body = sheet_op::body_of(owner.ob);
    const sheet_op::Result result = sheet_op::transform(
        body, component.faces, component.matrix, {});
    if (!result.ok) {
      session->valid = false;
      session->error = result.why;
      sheet_transform_restore(C, *session);
      return false;
    }
  }
  for (const SheetTransformOwner &owner : session->owners) {
    sheet_tag(C, owner.ob);
  }
  return true;
}

bool ED_curve_sheet_transform_end(bContext *C,
                                  SheetElementTransform *session,
                                  const bool cancel,
                                  ReportList *reports)
{
  if (session->ended) {
    return false;
  }
  bool changed = false;
  for (const SheetTransformComponent &component : session->components) {
    changed |= !sheet_transform_identity(component.matrix);
  }
  const bool accept = !cancel && session->valid && changed;
  if (!accept) {
    sheet_transform_restore(C, *session);
    if (!cancel && !session->error.empty()) {
      BKE_report(reports, RPT_WARNING, session->error.c_str());
    }
  }
  else {
    /* A primitive/imported surface may have no constructor step. Capture its untransformed
     * input only when committing, so cancelled tools leave no persistent base behind. */
    for (const int i : session->owners.index_range()) {
      bool owner_changed = false;
      for (const SheetTransformComponent &component : session->components) {
        owner_changed |= component.owner_index == i && !sheet_transform_identity(component.matrix);
      }
      if (owner_changed) {
        const SheetTransformOwner &owner = session->owners[i];
        Curve *result = sheet_snapshot(owner.ob);
        sheet_restore(owner.ob, owner.original);
        ed_curve_history_base_capture(C, owner.ob);
        sheet_restore(owner.ob, result);
        ed_sheet_delta_snapshot_drop(result);
        BKE_id_free(nullptr, result);
      }
    }
    for (const SheetTransformComponent &component : session->components) {
      if (sheet_transform_identity(component.matrix)) {
        continue;
      }
      Object *ob = session->owners[component.owner_index].ob;
      if (ed_curve_history_append_sheet_faces(
              C, ob, CU_HIST_SHEET_TRANSFORM, component.refs, 0, 0, 0))
      {
        CurveHistStep *step = id_cast<Curve *>(ob->data)->hist_steps.last();
        copy_m4_m4(step->sheet_transform, component.matrix.ptr());
      }
      sheet_tag(C, ob);
    }
  }
  session->ended = true;
  sheet_element_transforms.remove_first_occurrence_and_reorder(session);
  return accept;
}

void ED_curve_sheet_transform_free(SheetElementTransform *session)
{
  if (!session) {
    return;
  }
  if (!session->ended) {
    sheet_transform_restore(nullptr, *session);
    sheet_element_transforms.remove_first_occurrence_and_reorder(session);
  }
  for (const SheetTransformOwner &owner : session->owners) {
    ed_sheet_delta_snapshot_drop(owner.original);
    BKE_id_free(nullptr, owner.original);
  }
  delete session;
}

/** Claim G/R/S only for a real Sheet selection. Highlighting the owner, with no element
 * selected, leaves those keys on the native Object transform. */
static bool sheet_transform_poll(bContext *C)
{
  if (CTX_data_edit_object(C) || !CTX_data_scene(C) || !CTX_data_view_layer(C)) {
    return false;
  }
  if (sheet_readonly_selection_visible(C)) {
    return true;
  }
  const Scene &scene = *CTX_data_scene(C);
  for (const Base &base : *BKE_view_layer_object_bases_get(CTX_data_view_layer(C))) {
    const Object *ob = base.object;
    if (ob->type == OB_SURF && ob->data && BKE_base_is_visible(CTX_wm_view3d(C), &base) &&
        ED_curve_sheet_selection_owner_matches(scene, *CTX_data_view_layer(C), *ob) &&
        sheet_any_selected(id_cast<const Curve *>(ob->data), sheet_selection_mode(C)))
    {
      return true;
    }
  }
  return false;
}

static wmOperatorStatus sheet_transform_run(bContext *C, wmOperator *op, const wmEvent *event)
{
  Scene &scene = *CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  const int mode = sheet_selection_mode(C);
  const int action = RNA_enum_get(op->ptr, "operation");
  Vector<Object *> owners;
  bool partial_body = false;
  int face_count = 0, face_id = 0;
  Object *face_owner = nullptr;
  if (sheet_readonly_selection_visible(C)) {
    BKE_report(op->reports,
               RPT_WARNING,
               "Evaluated Sheet bodies are read-only; edit their source or realize them first");
    return OPERATOR_CANCELLED;
  }
  for (Base &base : *BKE_view_layer_object_bases_get(view_layer)) {
    Object *ob = base.object;
    if (ob->type != OB_SURF || !ob->data || !BKE_base_is_visible(CTX_wm_view3d(C), &base) ||
        !ED_curve_sheet_selection_owner_matches(scene, *view_layer, *ob))
    {
      continue;
    }
    Curve *cu = id_cast<Curve *>(ob->data);
    if (!sheet_any_selected(cu, mode)) {
      continue;
    }
    if (!sheet_owner_writable(ob) || !(base.flag & BASE_SELECTABLE) ||
        ED_curve_sheet_tool_session_active(ob))
    {
      BKE_report(
          op->reports, RPT_WARNING, "Finish the current tool and select writable Sheet elements");
      return OPERATOR_CANCELLED;
    }
    int selected = 0;
    for (const CurveSheetFace &face : cu->sheet_faces) {
      if (face.flag & CU_SHEET_FACE_SELECT) {
        face_count++;
        selected++;
        face_id = face.face_id;
        face_owner = ob;
      }
    }
    if (mode == CU_SHEET_SEL_BODY && selected != BLI_listbase_count(&cu->sheet_faces)) {
      partial_body = true;
    }
    owners.append(ob);
  }
  if (owners.is_empty()) {
    BKE_report(op->reports, RPT_WARNING, "Select Sheet elements before transforming");
    return OPERATOR_CANCELLED;
  }
  const char *command = nullptr;
  bool geometry = partial_body || mode == CU_SHEET_SEL_FACE;
  std::string why;
  if (geometry) {
    for (Object *ob : owners) {
      Vector<int> ids;
      for (const CurveSheetFace &face : id_cast<Curve *>(ob->data)->sheet_faces) {
        if (face.flag & CU_SHEET_FACE_SELECT) {
          ids.append(face.face_id);
        }
      }
      Vector<Vector<int>> components;
      if (!sheet_op::transform_components(sheet_op::body_of(ob), ids, components, why)) {
        geometry = false;
        break;
      }
      if (!sheet_transform_geometry_owner(ob, why)) {
        BKE_report(op->reports, RPT_WARNING, why.c_str());
        return OPERATOR_CANCELLED;
      }
    }
  }
  const bool face_move = !geometry && mode == CU_SHEET_SEL_FACE && action == 0 && face_count == 1;
  if (face_move) {
    if (!sheet_transform_geometry_owner(face_owner, why)) {
      BKE_report(op->reports, RPT_WARNING, why.c_str());
      return OPERATOR_CANCELLED;
    }
    if (!event) {
      float3 delta;
      RNA_float_get_array(op->ptr, "value", delta);
      if (math::length_squared(delta) <= 1e-16f) {
        return OPERATOR_CANCELLED;
      }
    }
    command = "SURFACE_OT_sheet_move_face";
  }
  else if (geometry || (mode == CU_SHEET_SEL_BODY && !partial_body)) {
    command = action == 0 ? "TRANSFORM_OT_translate" :
              action == 1 ? "TRANSFORM_OT_rotate" :
                            "TRANSFORM_OT_resize";
  }
  else {
    BKE_report(op->reports,
               RPT_WARNING,
               !why.empty() ?
                   why.c_str() :
               mode == CU_SHEET_SEL_FACE ?
                   "Select complete independent surfaces for Rotate or Scale" :
                   "Topology vertices and edges do not support free transforms; use their "
                   "modeling tools");
    return OPERATOR_CANCELLED;
  }
  wmOperatorType *target = WM_operatortype_find(command, true);
  if (!target) {
    return OPERATOR_CANCELLED;
  }
  if (geometry && !event) {
    float3 value;
    RNA_float_get_array(op->ptr, action == 2 ? "factor" : "value", value);
    if ((action == 0 && math::length_squared(value) <= 1e-16f) ||
        (action == 1 && RNA_float_get(op->ptr, "angle") == 0) ||
        (action == 2 && value == float3(1)))
    {
      return OPERATOR_CANCELLED;
    }
  }
  /* Isolate owners for native Object transforms; the Sheet converter reads explicit element
   * selection and does not need to change unrelated object selections. */
  if (!geometry && mode == CU_SHEET_SEL_BODY) {
    for (Base &base : *BKE_view_layer_object_bases_get(view_layer)) {
      ed::object::base_select(
          &base, owners.contains(base.object) ? ed::object::BA_SELECT : ed::object::BA_DESELECT);
    }
    sheet_pick_activate(C, owners.last());
    DEG_id_tag_update(&scene.id, ID_RECALC_SELECT);
    WM_event_add_notifier(C, NC_SCENE | ND_OB_SELECT, &scene);
  }
  else if (face_move) {
    sheet_pick_activate(C, face_owner);
  }
  PointerRNA props = WM_operator_properties_create_ptr(target);
  if (face_move) {
    RNA_int_set(&props, "face_id", face_id);
    if (!event) {
      float3 delta;
      RNA_float_get_array(op->ptr, "value", delta);
      RNA_float_set(&props, "distance", math::length(delta));
      RNA_float_set_array(&props, "direction", math::normalize(delta));
    }
  }
  else {
    RNA_boolean_set(&props, "use_proportional_edit", false);
    RNA_boolean_set(&props, "use_sheet_elements", geometry);
    if (!event) {
      if (action == 1) {
        RNA_float_set(&props, "value", RNA_float_get(op->ptr, "angle"));
        RNA_enum_set(&props, "orient_axis", RNA_enum_get(op->ptr, "axis"));
      }
      else {
        float value[3];
        RNA_float_get_array(op->ptr, action == 0 ? "value" : "factor", value);
        RNA_float_set_array(&props, "value", value);
      }
    }
  }
  const wmOperatorStatus result = WM_operator_name_call_ptr(
      C,
      target,
      event ? wm::OpCallContext::InvokeDefault : wm::OpCallContext::ExecDefault,
      &props,
      event);
  WM_operator_properties_free(&props);
  /* The target owns its modal handler and undo. The router has no transaction of its own. */
  return (result & (OPERATOR_FINISHED | OPERATOR_RUNNING_MODAL)) ? OPERATOR_FINISHED :
                                                                   OPERATOR_CANCELLED;
}

void SURFACE_OT_sheet_transform(wmOperatorType *ot)
{
  ot->name = "Transform Sheet Elements";
  ot->idname = "SURFACE_OT_sheet_transform";
  ot->description = "Transform complete Sheet surfaces or bodies, or move one supported face";
  ot->poll = sheet_transform_poll;
  ot->invoke = [](bContext *C, wmOperator *op, const wmEvent *event) {
    return sheet_transform_run(C, op, event);
  };
  ot->exec = [](bContext *C, wmOperator *op) { return sheet_transform_run(C, op, nullptr); };
  static const EnumPropertyItem operations[] = {
      {0, "MOVE", 0, "Move", "Move complete components or one supported connected face"},
      {1, "ROTATE", 0, "Rotate", "Rotate complete surfaces or bodies"},
      {2, "SCALE", 0, "Scale", "Scale complete surfaces or bodies"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  static const EnumPropertyItem axes[] = {
      {0, "X", 0, "X", ""},
      {1, "Y", 0, "Y", ""},
      {2, "Z", 0, "Z", ""},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "operation", operations, 0, "Operation", "");
  RNA_def_float_vector(ot->srna,
                       "value",
                       3,
                       nullptr,
                       -FLT_MAX,
                       FLT_MAX,
                       "Translation",
                       "World translation for components; local direction for connected face Move",
                       -10,
                       10);
  const float ones[3] = {1, 1, 1};
  RNA_def_float_vector(
      ot->srna, "factor", 3, ones, -FLT_MAX, FLT_MAX, "Scale", "Component scale", -10, 10);
  RNA_def_float(
      ot->srna, "angle", 0, -FLT_MAX, FLT_MAX, "Angle", "Component rotation in radians", -M_PI, M_PI);
  RNA_def_enum(ot->srna, "axis", axes, 2, "Axis", "Component rotation axis");
}
