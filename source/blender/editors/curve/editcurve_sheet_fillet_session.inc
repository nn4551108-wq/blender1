/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * One persistent, signed-distance interaction for the ready point and explicit Fillet command.
 * Included by editcurve_sheet_modal.inc after the optional geometric outline helpers.
 */

static Vector<SheetFilletSession *> sheet_fillet_sessions;

bool ED_curve_sheet_fillet_session_active(const Object *ob)
{
  for (const SheetFilletSession *session : sheet_fillet_sessions) {
    if (session->ob == ob) {
      return true;
    }
  }
  return false;
}

static void fillet_session_distance_set(wmOperator *op, const float distance)
{
  const float value = std::abs(distance) <= 1.0e-8f ? 0.0f : distance;
  RNA_float_set(op->ptr, "distance", value);
  RNA_float_set(op->ptr, "radius", std::abs(value));
  RNA_enum_set(op->ptr, "profile", value < 0.0f ? 1 : 0);
}

static std::string fillet_session_label(const bContext *C, const wmOperator *op)
{
  const SheetFilletSession &fm = *static_cast<const SheetFilletSession *>(op->customdata);
  char value[NUM_STR_REP_LEN];
  if (hasNumInput(&fm.num)) {
    NumInput display = fm.num;
    outputNumInput(&display, value, CTX_data_scene(C)->unit);
  }
  else {
    BKE_unit_value_as_string_scaled({value, sizeof(value)},
                                    double(fm.distance),
                                    -4,
                                    B_UNIT_LENGTH,
                                    CTX_data_scene(C)->unit,
                                    true,
                                    true);
  }
  const char *name = fm.distance < 0.0f ? IFACE_("Chamfer") : IFACE_("Fillet");
  std::string text = fmt::format("{}: {}", name, value);
  if (!isNumInputValid(&fm.num)) {
    text += fmt::format(" ({})", IFACE_("Invalid input"));
  }
  else if (fm.dirty) {
    text += fmt::format(" ({})", IFACE_("Previewing"));
  }
  else if (fm.distance != 0.0f && !fm.has_applied) {
    text += fmt::format(" — {}", fm.result.why);
  }
  return text;
}

static void fillet_modal_draw_pixel(const bContext *C, ARegion *region, void *arg)
{
  const SheetFilletSession &fm = *static_cast<const SheetFilletSession *>(arg);
  if (region != fm.region || CTX_wm_window(C) != fm.window) {
    return;
  }
  const std::string label = fillet_session_label(C, fm.op);
  ed_sheet_fillet_handle_draw(
      C, region, fm.anchor, fm.axis, fm.distance, fm.dragging || fm.hover, label.c_str());
}

static void fillet_session_dump(const SheetFilletSession &fm, const FilletOpts &opts)
{
  /* Optional behavioral evidence for event tests; no production state is read back from disk. */
  const char *path = getenv("FILLET_OUTLINE_DUMP");
  if (path == nullptr) {
    return;
  }
  if (FILE *fp = fopen(path, "w")) {
    fprintf(
        fp, "radius %.9g chamfer %d chain %d\n", opts.radius, opts.chamfer, opts.tangent_chain);
    fprintf(fp, "distance %.9g\n", fm.distance);
    fprintf(fp,
            "sources selected_segments %d tangent_segments %d tangent_edges %d\n",
            int(fm.cache.selected_edges.size() / 2),
            int(fm.cache.propagated_edges.size() / 2),
            fm.cache.propagated_count);
    fprintf(fp,
            "session dragging %d dirty %d valid %d requested %d solved %d edges %d active %d\n",
            fm.dragging,
            fm.dirty,
            fm.has_applied,
            fm.revision,
            fm.solved_revision,
            int(fm.todo.size()),
            fm.active_edge);
    fprintf(fp, "axis %.9g %.9g %.9g\n", fm.axis.x, fm.axis.y, fm.axis.z);
    const float3 tip = fm.anchor + fm.axis * fm.distance;
    fprintf(fp,
            "H %.9g %.9g %.9g %.9g %.9g %.9g\n",
            fm.anchor.x,
            fm.anchor.y,
            fm.anchor.z,
            tip.x,
            tip.y,
            tip.z);
    for (const float3 &p : fm.outline.lines) {
      fprintf(fp, "L %.9g %.9g %.9g\n", p.x, p.y, p.z);
    }
    for (const float3 &p : fm.outline.setback) {
      fprintf(fp, "S %.9g %.9g %.9g\n", p.x, p.y, p.z);
    }
    fclose(fp);
  }
}

static void fillet_modal_status(bContext *C, wmOperator *op)
{
  SheetFilletSession &fm = *static_cast<SheetFilletSession *>(op->customdata);
  std::string text = fillet_session_label(C, op);
  text += fmt::format("   {} {}   {}: {} ({})",
                      int(fm.todo.size()),
                      IFACE_("selected edges"),
                      IFACE_("Tangent Chain"),
                      RNA_boolean_get(op->ptr, "tangent_chain") ? IFACE_("On") : IFACE_("Off"),
                      fm.cache.propagated_count);
  ED_area_status_text(CTX_wm_area(C), text.c_str());
  WorkspaceStatus status(C);
  status.item(IFACE_("Grab Point"), ICON_MOUSE_LMB);
  status.item(IFACE_("Navigate View"), ICON_MOUSE_MMB);
  status.item(IFACE_("Confirm"), ICON_EVENT_RETURN, ICON_MOUSE_RMB);
  status.item(IFACE_("Cancel"), ICON_EVENT_ESC);
  status.item_bool(IFACE_("Precision"), fm.precision, ICON_EVENT_SHIFT);
  status.item(IFACE_("Toggle Edge"), ICON_EVENT_CTRL, ICON_MOUSE_LMB);
  status.item(IFACE_("Fillet"), ICON_EVENT_D);
  status.item(IFACE_("Chamfer"), ICON_EVENT_C);
  status.item_bool(
      IFACE_("Tangent Chain"), RNA_boolean_get(op->ptr, "tangent_chain"), ICON_EVENT_T);
  if (hasNumInput(&fm.num)) {
    status.item(IFACE_("Finish Input"), ICON_EVENT_TAB);
  }
  fillet_session_dump(fm, fillet_opts_get(op->ptr));
}

static void fillet_modal_end(bContext *C, wmOperator *op)
{
  SheetFilletSession *fm = static_cast<SheetFilletSession *>(op->customdata);
  if (fm == nullptr) {
    return;
  }
  sheet_fillet_sessions.remove_first_occurrence_and_reorder(fm);
  ED_view3d_navigation_free(
      C, fm->navigation, CTX_wm_region(C) == fm->region && CTX_wm_region_view3d(C) == fm->rv3d);
  ED_region_draw_cb_exit(fm->region_type, fm->draw_handle);
  ED_region_draw_cb_exit(fm->region_type, fm->draw_pixel_handle);
  WM_event_timer_remove(CTX_wm_manager(C), fm->window, fm->timer);
  BKE_id_free(nullptr, fm->orig);
  ED_area_status_text(CTX_wm_area(C), nullptr);
  ED_workspace_status_text(C, nullptr);
  if (ARegion *region = CTX_wm_region(C)) {
    ED_region_tag_redraw(region);
  }
  MEM_delete(fm);
  op->customdata = nullptr;
}

static void fillet_session_selection_sync(SheetFilletSession &fm)
{
  Curve *cu = id_cast<Curve *>(fm.ob->data);
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    edge.flag &= ~CU_SHEET_EDGE_SELECT;
    if (fm.todo.contains(edge.edge_id) || fm.todo.contains(edge.partner_edge_id)) {
      edge.flag |= CU_SHEET_EDGE_SELECT;
    }
  }
}

/** Solve the latest parameter on the original body; a partial result never becomes a commit. */
static void fillet_modal_apply(bContext *C, wmOperator *op)
{
  SheetFilletSession &fm = *static_cast<SheetFilletSession *>(op->customdata);
  const FilletOpts opts = fillet_opts_get(op->ptr);
  sheet_restore(fm.ob, fm.orig);
  fm.model_changed = true;
  fillet_session_selection_sync(fm);
  /* Even sewing is part of the transaction, after the original snapshot. Ready never sews. */
  sheet_sew(fm.ob);
  fm.result = {};
  if (fm.todo.is_empty()) {
    fm.result.why = "Select at least one edge";
  }
  else if (const char *why = sheet_blend_check(opts)) {
    fm.result.why = why;
  }
  else {
    fm.result = sheet_fillet_apply(fm.ob, fm.todo, opts);
  }
  fm.applied = opts;
  fm.has_applied = fm.result.made > 0 && fm.result.skipped == 0 &&
                   fm.result.degraded_verts.is_empty();
  if (!fm.has_applied) {
    sheet_restore(fm.ob, fm.orig);
    fillet_session_selection_sync(fm);
  }
  fm.dirty = false;
  fm.solved_revision = fm.revision;
  fm.last_solve = BLI_time_now_seconds();
  fm.outline.skipped.clear();
  for (const FilletSkip &skip : fm.result.skipped_edges) {
    fm.outline.skipped.extend(skip.pairs);
  }
  if (fm.has_applied) {
    fm.outline.lines.clear();
    fm.outline.edges.clear();
  }
  sheet_tag(C, fm.ob);
  fillet_modal_status(C, op);
}

/** Coalesce input while keeping the last real preview visible until the next bounded solve. */
static void fillet_modal_changed(bContext *C, wmOperator *op)
{
  SheetFilletSession &fm = *static_cast<SheetFilletSession *>(op->customdata);
  fillet_session_distance_set(op, RNA_float_get(op->ptr, "distance"));
  fm.distance = RNA_float_get(op->ptr, "distance");
  fm.revision++;
  fm.dirty = fm.distance != 0.0f;
  if (!fm.dirty) {
    if (fm.model_changed) {
      sheet_restore(fm.ob, fm.orig);
      fillet_session_selection_sync(fm);
      sheet_tag(C, fm.ob);
    }
    fm.has_applied = false;
    fm.solved_revision = fm.revision;
  }
  fm.outline.skipped.clear();
  fillet_outline_build(fm, fillet_opts_get(op->ptr));
  ED_region_tag_redraw(fm.region);
  fillet_modal_status(C, op);
}

static bool fillet_session_hit(const SheetFilletSession &fm, const float2 &mval)
{
  float2 screen;
  const float3 tip = fm.anchor + fm.axis * fm.distance;
  const float radius = 11.0f * UI_SCALE_FAC;
  return ED_view3d_project_float_global(fm.region, tip, screen, V3D_PROJ_TEST_NOP) ==
             V3D_PROJ_RET_OK &&
         math::distance_squared(mval, screen) <= radius * radius;
}

static float fillet_session_coordinate(const SheetFilletSession &fm, const float2 &mval)
{
  float origin[3], direction[3];
  ED_view3d_win_to_ray(fm.region, mval, origin, direction);
  const float divisor = math::dot(float3(direction), fm.drag_plane);
  if (std::abs(divisor) < 1.0e-6f) {
    return fm.coordinate_start;
  }
  const float t = math::dot(fm.anchor - float3(origin), fm.drag_plane) / divisor;
  const float3 point = float3(origin) + t * float3(direction);
  return math::dot(point - fm.anchor, fm.axis) / math::length_squared(fm.axis);
}

/** Capture a fixed plane containing the operation axis, and start from the value already shown. */
static void fillet_modal_rebase(SheetFilletSession &fm, const float2 &mval)
{
  const RegionView3D *rv3d = static_cast<const RegionView3D *>(fm.region->regiondata);
  const float3 axis = math::normalize(fm.axis);
  const float3 view = float3(rv3d->viewinv[2]);
  fm.drag_plane = view - axis * math::dot(view, axis);
  fm.screen_fallback = math::length_squared(fm.drag_plane) < 0.01f;
  fm.drag_plane = math::normalize(fm.drag_plane);
  fm.mouse_start = mval;
  fm.distance_start = fm.distance;
  fm.coordinate_start = fillet_session_coordinate(fm, mval);
  fm.pixel = ED_view3d_pixel_size(rv3d, fm.anchor) / math::length(fm.axis);
}

static float fillet_modal_distance(const SheetFilletSession &fm, const float2 &mval)
{
  const float delta = fm.screen_fallback ?
                          (mval.y - fm.mouse_start.y) * fm.pixel :
                          fillet_session_coordinate(fm, mval) - fm.coordinate_start;
  return fm.distance_start + delta * (fm.precision ? 0.1f : 1.0f);
}

static void fillet_session_num_init(const bContext *C, SheetFilletSession &fm)
{
  initNumInput(&fm.num, true);
  fm.num.idx_max = 0;
  fm.num.unit_sys = CTX_data_scene(C)->unit.system;
  fm.num.unit_type[0] = B_UNIT_LENGTH;
}

static wmOperatorStatus sheet_fillet_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  if (const auto status = sheet_node_command_pick(C, op, event, true)) {
    return *status;
  }
  ARegion *region = CTX_wm_region(C);
  RegionView3D *rv3d = CTX_wm_region_view3d(C);
  if (event == nullptr || region == nullptr || rv3d == nullptr) {
    return sheet_fillet_exec(C, op);
  }
  const char *err = "Edge fillet failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err, false) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (ED_curve_sheet_tool_session_active(ob)) {
    BKE_report(op->reports, RPT_WARNING, "Finish or cancel the current Sheet Fillet first");
    return OPERATOR_CANCELLED;
  }
  Vector<PointerRNA> owners;
  CTX_data_selected_objects(C, &owners);
  for (const PointerRNA &owner : owners) {
    const Object *other = static_cast<const Object *>(owner.data);
    if (other != ob && other->type == OB_SURF && other->data &&
        ed_sheet_selected_physical_edge_count(id_cast<const Curve *>(other->data), nullptr) > 0)
    {
      BKE_report(op->reports, RPT_ERROR, "Fillet supports one Sheet owner per session");
      return OPERATOR_CANCELLED;
    }
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const float2 mval(float(event->mval[0]), float(event->mval[1]));
  int want = RNA_int_get(op->ptr, "edge_id");
  if (want == 0 && ed_sheet_selected_physical_edge_count(cu, nullptr) == 0) {
    ED_view3d_init_mats_rv3d(ob, rv3d);
    want = sheet_pick_edge(region, cu, mval, 24.0f * UI_SCALE_FAC);
    if (want == 0) {
      BKE_report(op->reports, RPT_ERROR, "Select an edge or point at one to fillet");
      return OPERATOR_CANCELLED;
    }
    RNA_int_set(op->ptr, "edge_id", want);
  }
  Vector<int> todo = fillet_todo(cu, want);
  float3 anchor, axis;
  int active = want;
  if (todo.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "The sheet has no shared edge to fillet");
    return OPERATOR_CANCELLED;
  }
  if (want == 0 && ed_sheet_selected_physical_edge_count(cu, nullptr) > todo.size()) {
    BKE_report(op->reports, RPT_ERROR, "Every selected edge must have two adjacent faces");
    return OPERATOR_CANCELLED;
  }
  for (const int id : todo) {
    if (!ed_sheet_edge_frame(ob, id, anchor, axis)) {
      BKE_report(op->reports, RPT_ERROR, "Fillet needs two distinct, non-coplanar adjacent faces");
      return OPERATOR_CANCELLED;
    }
  }
  if (want == 0) {
    if (!ed_sheet_fillet_selection_frame(C, ob, active, anchor, axis)) {
      return OPERATOR_CANCELLED;
    }
  }
  else if (!ed_sheet_edge_frame(ob, todo.first(), anchor, axis)) {
    return OPERATOR_CANCELLED;
  }
  SheetFilletSession *fm = MEM_new<SheetFilletSession>(__func__);
  fm->op = op;
  fm->ob = ob;
  fm->orig = sheet_snapshot(ob);
  fm->region = region;
  fm->rv3d = rv3d;
  fm->navigation = ED_view3d_navigation_init(C, nullptr);
  fm->region_type = region->runtime->type;
  fm->window = CTX_wm_window(C);
  fm->todo = std::move(todo);
  fm->active_edge = active;
  fm->anchor = anchor;
  fm->axis = axis;
  fm->selection_before = CTX_data_scene(C)->runtime->sheet_active_edge;
  fm->parameter_before = CTX_data_scene(C)->runtime->sheet_active_edge_parameter;
  op->customdata = fm;
  float initial = 0.0f;
  if (RNA_struct_property_is_set(op->ptr, "distance")) {
    initial = RNA_float_get(op->ptr, "distance");
  }
  else if (RNA_struct_property_is_set(op->ptr, "radius")) {
    initial = RNA_float_get(op->ptr, "radius") * (RNA_enum_get(op->ptr, "profile") == 1 ? -1 : 1);
  }
  fillet_session_distance_set(op, initial);
  fm->distance = RNA_float_get(op->ptr, "distance");
  fm->dragging = RNA_boolean_get(op->ptr, "from_handle") && event->type == LEFTMOUSE &&
                 event->val == KM_PRESS;
  RNA_boolean_set(op->ptr, "from_handle", false);
  fillet_modal_rebase(*fm, mval);
  fillet_session_num_init(C, *fm);
  fm->draw_handle = ED_region_draw_cb_activate(
      fm->region_type, fillet_modal_draw, fm, REGION_DRAW_POST_VIEW);
  fm->draw_pixel_handle = ED_region_draw_cb_activate(
      fm->region_type, fillet_modal_draw_pixel, fm, REGION_DRAW_POST_PIXEL);
  fm->timer = WM_event_timer_add(CTX_wm_manager(C), fm->window, TIMER, 0.025);
  sheet_fillet_sessions.append(fm);
  fillet_modal_changed(C, op);
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static void sheet_fillet_cancel(bContext *C, wmOperator *op)
{
  SheetFilletSession *fm = static_cast<SheetFilletSession *>(op->customdata);
  if (fm != nullptr) {
    if (fm->model_changed) {
      sheet_restore(fm->ob, fm->orig);
      sheet_tag(C, fm->ob);
    }
    auto &active = *CTX_data_scene(C)->runtime;
    active.sheet_active_edge = fm->selection_before;
    active.sheet_active_edge_parameter = fm->parameter_before;
  }
  fillet_modal_end(C, op);
}

static void fillet_session_toggle(bContext *C, wmOperator *op, const float2 &mval)
{
  SheetFilletSession &fm = *static_cast<SheetFilletSession *>(op->customdata);
  ED_view3d_init_mats_rv3d(fm.ob, static_cast<RegionView3D *>(fm.region->regiondata));
  const int id = sheet_pick_edge(fm.region, fm.orig, mval, 24.0f * UI_SCALE_FAC);
  if (id == 0) {
    return;
  }
  float3 anchor, axis;
  const float parameter = sheet_pick_edge_parameter(fm.region, fm.orig, id, mval);
  /* The preview has removed old coedges. Query the original body with the owner's transform;
   * never interpret the new fillet's temporary IDs as source edges. */
  if (!ed_sheet_edge_frame(fm.ob, id, anchor, axis, parameter, fm.orig)) {
    BKE_report(op->reports, RPT_WARNING, "This edge has no usable Fillet/Chamfer frame");
    return;
  }
  if (fm.todo.contains(id)) {
    fm.todo.remove_first_occurrence_and_reorder(id);
    fm.active_edge = fm.todo.is_empty() ? 0 : fm.todo.last();
    if (fm.active_edge != 0) {
      ed_sheet_edge_frame(fm.ob, fm.active_edge, fm.anchor, fm.axis, 0.5f, fm.orig);
    }
  }
  else {
    fm.todo.append(id);
    fm.active_edge = id;
    fm.anchor = anchor;
    fm.axis = axis;
  }
  fm.cache.built = false;
  fm.model_changed = true;
  fm.has_applied = false;
  fillet_session_selection_sync(fm);
  fillet_modal_changed(C, op);
}

static wmOperatorStatus fillet_session_confirm(bContext *C, wmOperator *op)
{
  SheetFilletSession &fm = *static_cast<SheetFilletSession *>(op->customdata);
  if (!isNumInputValid(&fm.num)) {
    BKE_report(op->reports, RPT_WARNING, "Finish or correct the numeric input before confirming");
    return OPERATOR_RUNNING_MODAL;
  }
  if (fm.distance == 0.0f) {
    /* CANCELLED avoids a modeling undo entry for a ready session that made no geometry. */
    sheet_fillet_cancel(C, op);
    return OPERATOR_CANCELLED;
  }
  if (fm.dirty || fm.solved_revision != fm.revision) {
    fillet_modal_apply(C, op);
  }
  if (!fm.has_applied) {
    BKE_reportf(op->reports, RPT_WARNING, "Cannot commit this preview: %s", fm.result.why);
    return OPERATOR_RUNNING_MODAL;
  }
  sheet_fillet_commit(C, fm.ob, fm.orig, fm.todo, fm.applied);
  sheet_tag(C, fm.ob);
  fillet_modal_end(C, op);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_fillet_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  SheetFilletSession &fm = *static_cast<SheetFilletSession *>(op->customdata);
  /* Changing editors can retain a modal handler after its old WINDOW region is gone. */
  if (CTX_wm_region(C) != fm.region || CTX_wm_region_view3d(C) != fm.rv3d) {
    sheet_fillet_cancel(C, op);
    return OPERATOR_CANCELLED;
  }
  const float2 mval(float(event->mval[0]), float(event->mval[1]));
  if (event->type == EVT_ESCKEY && event->val == KM_PRESS) {
    sheet_fillet_cancel(C, op);
    return OPERATOR_CANCELLED;
  }
  if (event->val == KM_PRESS && ELEM(event->type, EVT_RETKEY, EVT_PADENTER, RIGHTMOUSE)) {
    return fillet_session_confirm(C, op);
  }
  /* A modal operator must run navigation itself: PASS_THROUGH does not reach the region
   * keymap. Give the user's navigation bindings priority over point grabs and unit input. */
  const float3 tip = fm.anchor + fm.axis * fm.distance;
  if (ED_view3d_navigation_do(C, fm.navigation, event, tip)) {
    /* Navigation ends the current grab. The next grab measures from the unchanged distance
     * with the new view matrices, so orbiting/panning/zooming cannot change the fillet. */
    fm.dragging = false;
    fm.precision = (event->modifier & KM_SHIFT) != 0;
    fm.hover = false;
    fillet_modal_rebase(fm, mval);
    ED_region_tag_redraw(fm.region);
    fillet_modal_status(C, op);
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == EVT_TABKEY) {
    if (event->val == KM_PRESS && isNumInputValid(&fm.num)) {
      fillet_session_num_init(C, fm);
      fillet_modal_rebase(fm, mval);
      fillet_modal_status(C, op);
    }
    return OPERATOR_RUNNING_MODAL;
  }
  const bool numeric_event = hasNumInput(&fm.num) ||
                             (!ELEM(event->type, EVT_DKEY, EVT_CKEY, EVT_TKEY) &&
                              (ELEM(event->type,
                                    EVT_BACKSPACEKEY,
                                    EVT_MINUSKEY,
                                    EVT_PADMINUS,
                                    EVT_PERIODKEY,
                                    EVT_PADPERIOD) ||
                               (WM_event_utf8_to_ascii(event) >= '0' &&
                                WM_event_utf8_to_ascii(event) <= '9') ||
                               (event->type == EVT_VKEY && (event->modifier & KM_CTRL))));
  if (event->val == KM_PRESS && numeric_event && handleNumInput(C, &fm.num, event)) {
    float distance = fm.distance;
    applyNumInput(&fm.num, &distance);
    fm.dragging = false;
    fillet_session_distance_set(op, distance);
    fillet_modal_changed(C, op);
    return OPERATOR_RUNNING_MODAL;
  }
  switch (event->type) {
    case TIMER:
      if (event->customdata == fm.timer) {
        if (fm.distance != RNA_float_get(op->ptr, "distance")) {
          fillet_modal_changed(C, op);
        }
        if (fm.dirty && BLI_time_now_seconds() - fm.last_solve >= 0.075) {
          fillet_modal_apply(C, op);
        }
      }
      return OPERATOR_RUNNING_MODAL;
    case MOUSEMOVE:
      if (fm.dragging) {
        const float distance = fillet_modal_distance(fm, mval);
        if (distance != fm.distance) {
          fillet_session_distance_set(op, distance);
          fillet_modal_changed(C, op);
        }
      }
      else {
        fm.hover = fillet_session_hit(fm, mval);
        ED_region_tag_redraw(fm.region);
      }
      return OPERATOR_RUNNING_MODAL | OPERATOR_PASS_THROUGH;
    case LEFTMOUSE:
      if (event->val == KM_RELEASE) {
        fm.dragging = false;
        fillet_modal_status(C, op);
      }
      else if (event->val == KM_PRESS) {
        if (event->modifier & KM_CTRL) {
          if (!fm.dragging) {
            fillet_session_toggle(C, op, mval);
          }
        }
        else if (fillet_session_hit(fm, mval)) {
          fillet_session_num_init(C, fm);
          fm.dragging = true;
          fillet_modal_rebase(fm, mval);
          fillet_modal_status(C, op);
        }
      }
      return OPERATOR_RUNNING_MODAL;
    case EVT_LEFTSHIFTKEY:
    case EVT_RIGHTSHIFTKEY:
      if (ELEM(event->val, KM_PRESS, KM_RELEASE)) {
        fm.precision = event->val == KM_PRESS;
        fillet_modal_rebase(fm, mval);
        fillet_modal_status(C, op);
      }
      return OPERATOR_RUNNING_MODAL | OPERATOR_PASS_THROUGH;
    case EVT_DKEY:
    case EVT_CKEY:
      if (event->val == KM_PRESS) {
        fillet_session_distance_set(op,
                                    (event->type == EVT_CKEY ? -1 : 1) * std::abs(fm.distance));
        fillet_modal_changed(C, op);
        fillet_modal_rebase(fm, mval);
        fillet_session_num_init(C, fm);
      }
      return OPERATOR_RUNNING_MODAL;
    case EVT_TKEY:
      if (event->val == KM_PRESS) {
        RNA_boolean_set(op->ptr, "tangent_chain", !RNA_boolean_get(op->ptr, "tangent_chain"));
        fillet_modal_changed(C, op);
      }
      return OPERATOR_RUNNING_MODAL;
    default:
      break;
  }
  /* Keep modeling shortcuts, selection and undo out of the live transaction.
   * LMB never doubles as an implicit confirmation. */
  if (ISTIMER(event->type)) {
    return OPERATOR_RUNNING_MODAL | OPERATOR_PASS_THROUGH;
  }
  return OPERATOR_RUNNING_MODAL;
}
