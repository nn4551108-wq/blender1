/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Interactive sheet boolean. The active sheet is the target; every other selected body is a
 * tool, hidden and drawn see-through. Entering shows the boolean where the tools already are.
 * G moves them (X/Y/Z lock an axis, Shift+X/Y/Z a plane, a typed length sets the distance).
 * Q, W and E switch union, difference and intersection without leaving. T keeps the tools.
 * A result that does not land shows the sheet from when the command started, not the last
 * cut. Right click or Esc during G does the same. Confirm keeps a landed sheet; cancel puts
 * the sheet and the tools back.
 *
 * Part of editcurve_sheet.cc; included there after the code it draws with.
 */

/** The last confirmed Keep Tools choice, for the next interactive run in this process. */
static bool boolean_last_keep_tools = false;

struct BooleanModal {
  Object *ob = nullptr;
  /** The sheet as it was when the tool started. Every boolean is made on a copy of it. */
  Curve *orig = nullptr;
  /** The last boolean that landed, so a failed preview can return to it. */
  Curve *shown = nullptr;
  int op_type = 0;
  bool keep_tools = false;
  bool moving = false;
  bool precision = false;
  /**
   * 0 is free. 1, 2, 3 lock the world X, Y, Z axis. -1, -2, -3 lock motion to the plane
   * perpendicular to that axis.
   */
  int constraint = 0;
  Vector<Object *> tools;
  /** The world matrix of each tool where it started, to put it back and to drag from. */
  Vector<float4x4> tool_start;
  Vector<eObject_VisibilityFlag> tool_vis;
  /** Triangles of the tools where they are now, in world space, for the see-through draw. */
  Vector<float3> ghost;
  /** Screen position and translation where the current move measures from. */
  float2 move_mval = float2(0.0f);
  float3 move_base = float3(0.0f);
  /** Translation when this move began, so leaving the move can return there. */
  float3 move_start = float3(0.0f);
  /** Translation before the axis or plane projection. */
  float3 move_free = float3(0.0f);
  float3 world_delta = float3(0.0f);
  NumInput num;
  bool dirty = true;
  bool has_applied = false;
  bool valid = true;
  std::string why;
  double last_change = 0.0;
  wmTimer *timer = nullptr;
  void *draw_handle = nullptr;
  ARegion *region = nullptr;
};

/** Seconds the tool has to stay put before the boolean is made. */
static constexpr double boolean_rest_seconds = 0.15;

static void boolean_modal_num_init(bContext *C, BooleanModal &bm)
{
  initNumInput(&bm.num);
  bm.num.idx_max = 0;
  bm.num.unit_sys = CTX_data_scene(C)->unit.system;
  bm.num.unit_type[0] = B_UNIT_LENGTH;
}

/** Put every tool at its start plus `world_delta`, and lay its triangles out for the draw. */
static void boolean_modal_place(BooleanModal &bm)
{
  bm.ghost.clear();
  for (int i = 0; i < bm.tools.size(); i++) {
    Object *tool = bm.tools[i];
    float4x4 m = bm.tool_start[i];
    copy_v3_v3(m[3], float3(m[3]) + bm.world_delta);
    BKE_object_apply_mat4(tool, m.ptr(), false, false);
    DEG_id_tag_update(&tool->id, ID_RECALC_TRANSFORM);

    Curve *tcu = id_cast<Curve *>(tool->data);
    if (tcu == nullptr) {
      continue;
    }
    if (BLI_listbase_is_empty(&tcu->sheet_faces)) {
      sheet_rebuild(tool);
    }
    Vector<float3> tris;
    for (const CurveSheetFace &face : tcu->sheet_faces) {
      tris.clear();
      sheet_face_tris(tcu, face, tris);
      for (const float3 &p : tris) {
        bm.ghost.append(math::transform_point(m, p));
      }
    }
  }
}

static void boolean_modal_project(BooleanModal &bm)
{
  const float3 free = bm.move_free;
  if (bm.constraint == 0) {
    bm.world_delta = free;
    return;
  }
  const int axis = std::abs(bm.constraint) - 1;
  float3 direction(0.0f);
  direction[axis] = 1.0f;
  if (bm.constraint > 0) {
    bm.world_delta = direction * math::dot(free, direction);
  }
  else {
    bm.world_delta = free - direction * math::dot(free, direction);
  }
}

/**
 * A typed length replaces the translation: along the locked axis, along the current direction
 * in a locked plane, or along the current free direction. With no direction yet, the number
 * waits.
 */
static bool boolean_modal_use_number(BooleanModal &bm)
{
  if (!hasNumInput(&bm.num)) {
    return false;
  }
  float length = 0.0f;
  if (!applyNumInput(&bm.num, &length)) {
    return false;
  }
  float3 direction(0.0f);
  if (bm.constraint > 0) {
    direction[bm.constraint - 1] = 1.0f;
  }
  else {
    float3 in = bm.world_delta;
    if (bm.constraint < 0) {
      in[(-bm.constraint) - 1] = 0.0f;
    }
    if (math::length_squared(in) < 1.0e-12f) {
      if (bm.constraint >= 0) {
        return false;
      }
      in[((-bm.constraint) - 1 + 1) % 3] = 1.0f;
    }
    direction = math::normalize(in);
  }
  bm.world_delta = direction * length;
  bm.move_free = bm.world_delta;
  bm.move_base = bm.world_delta;
  return true;
}

static void boolean_modal_draw(const bContext * /*C*/, ARegion * /*region*/, void *arg)
{
  const BooleanModal &bm = *static_cast<const BooleanModal *>(arg);
  if (bm.ghost.is_empty()) {
    return;
  }
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  const bool depth_write = GPU_depth_mask_get();
  /* Depth test so the sheet hides the part of the tool behind it; depth write stays off so
   * the translucent triangles do not punch a hole in what is drawn after them. */
  GPU_depth_test(GPU_DEPTH_LESS_EQUAL);
  GPU_depth_mask(false);
  GPU_blend(GPU_BLEND_ALPHA);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  /* A pose whose boolean did not land reads warmer. */
  if (bm.valid) {
    immUniformColor4f(0.25f, 0.78f, 1.0f, 0.32f);
  }
  else {
    immUniformColor4f(1.0f, 0.35f, 0.25f, 0.34f);
  }
  immBegin(GPU_PRIM_TRIS, uint(bm.ghost.size()));
  for (const float3 &p : bm.ghost) {
    immVertex3fv(pos, p);
  }
  immEnd();
  immUnbindProgram();
  GPU_blend(GPU_BLEND_NONE);
  GPU_depth_mask(depth_write);
  GPU_depth_test(GPU_DEPTH_LESS_EQUAL);
}

static void boolean_modal_status(bContext *C, wmOperator *op)
{
  BooleanModal &bm = *static_cast<BooleanModal *>(op->customdata);
  static const char *names[] = {"Union", "Difference", "Intersect", "Split"};
  std::string text = IFACE_(names[bm.op_type & 3]);
  if (bm.moving) {
    text += fmt::format("   {}", IFACE_("Moving"));
  }
  if (bm.constraint > 0) {
    text += fmt::format("   {}", "XYZ"[bm.constraint - 1]);
  }
  else if (bm.constraint < 0) {
    text += fmt::format("   {} {}", IFACE_("Plane"), "XYZ"[(-bm.constraint) - 1]);
  }
  char move_str[NUM_STR_REP_LEN];
  if (hasNumInput(&bm.num)) {
    outputNumInput(&bm.num, move_str, CTX_data_scene(C)->unit);
    text += fmt::format("   {}", move_str);
  }
  else if (math::length_squared(bm.world_delta) > 0.0f) {
    BKE_unit_value_as_string_scaled({move_str, NUM_STR_REP_LEN},
                                    double(math::length(bm.world_delta)),
                                    -4,
                                    B_UNIT_LENGTH,
                                    CTX_data_scene(C)->unit,
                                    true,
                                    true);
    text += fmt::format("   {}: {}", IFACE_("Moved"), move_str);
  }
  if (bm.has_applied && !bm.dirty) {
    text += bm.valid ? fmt::format("   {}", IFACE_("shown")) :
                       fmt::format("   {}", IFACE_(bm.why.c_str()));
  }
  else if (bm.dirty && bm.moving) {
    text += fmt::format("   ({})", IFACE_("result follows the tool"));
  }
  ED_area_status_text(CTX_wm_area(C), text.c_str());

  WorkspaceStatus status(C);
  if (bm.moving) {
    status.item(IFACE_("Place"), ICON_MOUSE_LMB, ICON_EVENT_RETURN);
    status.item(IFACE_("Back"), ICON_EVENT_ESC, ICON_MOUSE_RMB);
  }
  else {
    status.item(IFACE_("Confirm"), ICON_MOUSE_LMB, ICON_EVENT_RETURN);
    status.item(IFACE_("Cancel"), ICON_EVENT_ESC, ICON_MOUSE_RMB);
  }
  status.item_bool(IFACE_("Move"), bm.moving, ICON_EVENT_G);
  status.item_bool(IFACE_("Union"), bm.op_type == 0, ICON_EVENT_Q);
  status.item_bool(IFACE_("Difference"), bm.op_type == 1, ICON_EVENT_W);
  status.item_bool(IFACE_("Intersect"), bm.op_type == 2, ICON_EVENT_E);
  status.item_bool(IFACE_("Keep Tools"), bm.keep_tools, ICON_EVENT_T);
  status.item_bool(IFACE_("X"), bm.constraint == 1, ICON_EVENT_X);
  status.item_bool(IFACE_("Y"), bm.constraint == 2, ICON_EVENT_Y);
  status.item_bool(IFACE_("Z"), bm.constraint == 3, ICON_EVENT_Z);
  status.item_bool(IFACE_("Precision"), bm.precision, ICON_EVENT_SHIFT);
}

static void boolean_modal_end(bContext *C, wmOperator *op)
{
  BooleanModal *bm = static_cast<BooleanModal *>(op->customdata);
  if (bm == nullptr) {
    return;
  }
  if (bm->draw_handle != nullptr && bm->region != nullptr) {
    ED_region_draw_cb_exit(bm->region->runtime->type, bm->draw_handle);
    ED_region_tag_redraw(bm->region);
  }
  if (bm->timer != nullptr) {
    WM_event_timer_remove(CTX_wm_manager(C), CTX_wm_window(C), bm->timer);
  }
  if (bm->shown != nullptr) {
    ed_sheet_delta_snapshot_drop(bm->shown);
    BKE_id_free(nullptr, bm->shown);
  }
  if (bm->orig != nullptr) {
    ed_sheet_delta_snapshot_drop(bm->orig);
    BKE_id_free(nullptr, bm->orig);
  }
  ED_area_status_text(CTX_wm_area(C), nullptr);
  ED_workspace_status_text(C, nullptr);
  MEM_delete(bm);
  op->customdata = nullptr;
}

/** Make the boolean with the tools where they are, on a fresh copy of the original sheet. */
static bool boolean_modal_target_ok(const BooleanModal &bm)
{
  return bm.ob != nullptr && bm.ob->data != nullptr && bm.orig != nullptr;
}

static void boolean_modal_apply(bContext *C, wmOperator *op)
{
  BooleanModal &bm = *static_cast<BooleanModal *>(op->customdata);
  if (!boolean_modal_target_ok(bm)) {
    bm.valid = false;
    bm.why = "Sheet boolean failed";
    bm.has_applied = true;
    bm.dirty = false;
    return;
  }
  const bool profile = sheet_profile_enabled();
  const double profile_start = profile ? BLI_time_now_seconds() : 0.0;
  sheet_restore(bm.ob, bm.orig);
  const char *msg = "Sheet boolean failed";
  const int status = sheet_boolean_scene(C, bm.ob, bm.op_type, &msg);
  bm.valid = status >= 0;
  bm.why = (status >= 0) ? "" : msg;
  /* The stages are the ones the plain run reports, so a modal commit is audited like any
   * other: a preview that is discarded leaves no summary behind, and the sheet it restores to
   * is the original, which was already checked when the tool started. */
  if (bm.valid) {
    sheet_validate(bm.ob, "boolean.commit");
    if (bm.shown != nullptr) {
      ed_sheet_delta_snapshot_drop(bm.shown);
      BKE_id_free(nullptr, bm.shown);
    }
    bm.shown = sheet_snapshot(bm.ob);
  }
  else {
    /* No overlap returns failure after the tool faces were copied in. The run rolls that
     * attempt back, but only to the sheet it was given. Restoring the last successful
     * boolean here would keep a cut on screen after the tool has been dragged clear.
     * The sheet goes back to what it was when the command started. */
    sheet_restore(bm.ob, bm.orig);
    sheet_validate(bm.ob, "boolean.rollback");
  }
  bm.has_applied = true;
  bm.dirty = false;
  sheet_tag(C, bm.ob);
  if (profile) {
    fprintf(stderr,
            "SHEET_PROFILE boolean_modal_apply ok=%d total_ms=%.3f\n",
            int(bm.valid),
            (BLI_time_now_seconds() - profile_start) * 1000.0);
  }
}

/** The tool moved. The sheet keeps the result already shown until the next boolean lands. */
static void boolean_modal_changed(bContext *C, wmOperator *op)
{
  BooleanModal &bm = *static_cast<BooleanModal *>(op->customdata);
  bm.dirty = true;
  bm.last_change = BLI_time_now_seconds();
  boolean_modal_place(bm);
  ED_region_tag_redraw(bm.region);
  boolean_modal_status(C, op);
}

static void boolean_modal_begin_move(BooleanModal &bm, const float2 &mval)
{
  if (bm.moving) {
    return;
  }
  bm.moving = true;
  bm.move_mval = mval;
  bm.move_start = bm.world_delta;
  bm.move_base = bm.world_delta;
  bm.move_free = bm.world_delta;
}

/** The tool is back where it started, and the sheet is as it was. */
static void boolean_modal_restore_all(bContext *C, wmOperator *op)
{
  BooleanModal &bm = *static_cast<BooleanModal *>(op->customdata);
  sheet_restore(bm.ob, bm.orig);
  bm.world_delta = float3(0.0f);
  boolean_modal_place(bm);
  for (int i = 0; i < bm.tools.size(); i++) {
    Object *tool = bm.tools[i];
    tool->visibility_flag = bm.tool_vis[i];
    DEG_id_tag_update(&tool->id, ID_RECALC_SYNC_TO_EVAL);
  }
  sheet_tag(C, bm.ob);
}

static void boolean_modal_end_move(bContext *C, wmOperator *op)
{
  BooleanModal &bm = *static_cast<BooleanModal *>(op->customdata);
  bm.moving = false;
  if (bm.dirty || !bm.has_applied) {
    boolean_modal_apply(C, op);
  }
  ED_region_tag_redraw(bm.region);
  boolean_modal_status(C, op);
}

static void boolean_modal_abort_move(bContext *C, wmOperator *op)
{
  BooleanModal &bm = *static_cast<BooleanModal *>(op->customdata);
  bm.moving = false;
  bm.world_delta = bm.move_start;
  bm.move_free = bm.move_start;
  bm.move_base = bm.move_start;
  boolean_modal_num_init(C, bm);
  boolean_modal_place(bm);
  /* Cancelling the move is the same as a tool that misses: the sheet is the body from
   * before this command, not the boolean that was on screen when G was pressed. */
  sheet_restore(bm.ob, bm.orig);
  sheet_validate(bm.ob, "boolean.rollback");
  bm.valid = false;
  bm.why.clear();
  bm.has_applied = true;
  bm.dirty = false;
  sheet_tag(C, bm.ob);
  ED_region_tag_redraw(bm.region);
  boolean_modal_status(C, op);
}

static void boolean_modal_constrain(
    bContext *C, wmOperator *op, const float2 &mval, int axis, bool plane)
{
  BooleanModal &bm = *static_cast<BooleanModal *>(op->customdata);
  boolean_modal_begin_move(bm, mval);
  const int next = plane ? -axis : axis;
  bm.constraint = (bm.constraint == next) ? 0 : next;
  if (!boolean_modal_use_number(bm)) {
    boolean_modal_project(bm);
  }
  boolean_modal_changed(C, op);
}

static void boolean_modal_set_operation(bContext *C, wmOperator *op, int op_type)
{
  BooleanModal &bm = *static_cast<BooleanModal *>(op->customdata);
  bm.op_type = op_type;
  RNA_enum_set(op->ptr, "operation", op_type);
  boolean_modal_apply(C, op);
  ED_region_tag_redraw(bm.region);
  boolean_modal_status(C, op);
}

static bool object_is_live(const Main *bmain, const Object *ob)
{
  if (bmain == nullptr || ob == nullptr) {
    return false;
  }
  for (const Object &iter : bmain->objects) {
    if (&iter == ob) {
      return true;
    }
  }
  return false;
}

static wmOperatorStatus boolean_modal_finish(bContext *C, wmOperator *op)
{
  BooleanModal &bm = *static_cast<BooleanModal *>(op->customdata);
  Main *bmain = CTX_data_main(C);
  /* The sheet or a tool can already have been deleted while the modal was open. Do not read
   * those pointers: the confirm below is what crashed on a freed tool. */
  if (!object_is_live(bmain, bm.ob)) {
    boolean_modal_end(C, op);
    return OPERATOR_CANCELLED;
  }
  for (Object *tool : bm.tools) {
    if (!object_is_live(bmain, tool)) {
      boolean_modal_end(C, op);
      return OPERATOR_CANCELLED;
    }
  }
  if (bm.dirty || !bm.has_applied) {
    boolean_modal_apply(C, op);
  }
  if (!bm.valid) {
    ED_region_tag_redraw(bm.region);
    boolean_modal_status(C, op);
    return OPERATOR_RUNNING_MODAL;
  }
  boolean_last_keep_tools = bm.keep_tools;
  if (bm.keep_tools) {
    for (int i = 0; i < bm.tools.size(); i++) {
      Object *tool = bm.tools[i];
      tool->visibility_flag = bm.tool_vis[i];
      DEG_id_tag_update(&tool->id, ID_RECALC_SYNC_TO_EVAL);
    }
  }
  else {
    for (Object *tool : bm.tools) {
      tool->visibility_flag |= OB_HIDE_VIEWPORT;
      DEG_id_tag_update(&tool->id, ID_RECALC_SYNC_TO_EVAL);
    }
  }
  const int op_type = bm.op_type;
  sheet_history_record_boolean(C, bm.ob, bm.tools, op_type, nullptr, bm.keep_tools);
  boolean_modal_end(C, op);
  static const char *names[] = {"Union", "Difference", "Intersect", "Split"};
  BKE_report(op->reports, RPT_INFO, IFACE_(names[op_type & 3]));
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_boolean_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  if (const auto status = sheet_node_command(C, op)) {
    return *status;
  }
  ARegion *region = CTX_wm_region(C);
  if (event == nullptr || region == nullptr) {
    return sheet_boolean_exec(C, op);
  }
  const char *err = "Sheet boolean failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err, false) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const int op_type = RNA_enum_get(op->ptr, "operation");
  if (op_type == 3) {
    /* Split makes a second object: there is nothing to drag across, so it runs as it did. */
    return sheet_boolean_exec(C, op);
  }
  Vector<Object *> tools;
  Vector<PointerRNA> selected;
  CTX_data_selected_objects(C, &selected);
  for (const PointerRNA &ptr : selected) {
    Object *tool = static_cast<Object *>(ptr.data);
    if (tool != nullptr && tool != ob && tool->type == OB_SURF && tool->data != nullptr) {
      tools.append(tool);
    }
  }
  const float tol = RNA_float_get(op->ptr, "tolerance");
  if (tol > 0.0f) {
    cu->sheet_tol = tol;
  }
  if (tools.is_empty()) {
    /* The active sheet alone: one face cut by another. The faces cannot be dragged apart, so
     * this keeps the plain run. */
    return sheet_boolean_exec(C, op);
  }

  BooleanModal *bm = MEM_new<BooleanModal>(__func__);
  op->customdata = bm;
  bm->ob = ob;
  bm->region = region;
  bm->op_type = op_type;
  bm->tools = std::move(tools);
  bm->orig = sheet_snapshot(ob);
  if (bm->orig == nullptr) {
    boolean_modal_end(C, op);
    BKE_report(op->reports, RPT_ERROR, "Could not save the sheet before the boolean");
    return OPERATOR_CANCELLED;
  }
  if (!RNA_struct_property_is_set(op->ptr, "keep_tools")) {
    RNA_boolean_set(op->ptr, "keep_tools", boolean_last_keep_tools);
  }
  bm->keep_tools = RNA_boolean_get(op->ptr, "keep_tools");
  bm->precision = (event->modifier & KM_SHIFT) != 0;
  for (Object *tool : bm->tools) {
    bm->tool_start.append(tool->object_to_world());
    bm->tool_vis.append(tool->visibility_flag);
    /* The tool is drawn see-through from its own faces; the object itself stays out of the
     * way so the two do not overlap. */
    tool->visibility_flag |= OB_HIDE_VIEWPORT;
    DEG_id_tag_update(&tool->id, ID_RECALC_SYNC_TO_EVAL);
  }
  boolean_modal_num_init(C, *bm);

  bm->draw_handle = ED_region_draw_cb_activate(
      region->runtime->type, boolean_modal_draw, bm, REGION_DRAW_POST_VIEW);
  bm->timer = WM_event_timer_add(CTX_wm_manager(C), CTX_wm_window(C), TIMER, 0.05);
  /* Show the result where the tools already are, so the sheet says what the boolean does
   * before the tool is moved at all. */
  boolean_modal_place(*bm);
  boolean_modal_apply(C, op);
  ED_region_tag_redraw(region);
  boolean_modal_status(C, op);
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static void sheet_boolean_cancel(bContext *C, wmOperator *op)
{
  BooleanModal *bm = static_cast<BooleanModal *>(op->customdata);
  if (bm != nullptr && bm->orig != nullptr) {
    Main *bmain = CTX_data_main(C);
    bool live = object_is_live(bmain, bm->ob);
    for (Object *tool : bm->tools) {
      live = live && object_is_live(bmain, tool);
    }
    if (live) {
      boolean_modal_restore_all(C, op);
    }
  }
  boolean_modal_end(C, op);
}

static wmOperatorStatus sheet_boolean_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  BooleanModal &bm = *static_cast<BooleanModal *>(op->customdata);
  const float2 mval(float(event->mval[0]), float(event->mval[1]));
  RegionView3D *rv3d = CTX_wm_region_view3d(C);

  if (ELEM(event->type,
           MIDDLEMOUSE,
           MOUSEPAN,
           WHEELUPMOUSE,
           WHEELDOWNMOUSE,
           WHEELINMOUSE,
           WHEELOUTMOUSE))
  {
    return OPERATOR_PASS_THROUGH;
  }

  if (event->val == KM_PRESS && handleNumInput(C, &bm.num, event)) {
    if (hasNumInput(&bm.num)) {
      const bool was_moving = bm.moving;
      if (!was_moving) {
        bm.move_start = bm.world_delta;
      }
      if (boolean_modal_use_number(bm)) {
        bm.moving = true;
        bm.move_mval = mval;
        boolean_modal_changed(C, op);
      }
      else {
        boolean_modal_status(C, op);
      }
    }
    else {
      bm.move_mval = mval;
      bm.move_base = bm.world_delta;
      bm.move_free = bm.world_delta;
      boolean_modal_status(C, op);
    }
    return OPERATOR_RUNNING_MODAL;
  }

  switch (event->type) {
    case TIMER:
      if (event->customdata == bm.timer && bm.dirty &&
          BLI_time_now_seconds() - bm.last_change >= boolean_rest_seconds)
      {
        boolean_modal_apply(C, op);
        ED_region_tag_redraw(bm.region);
        boolean_modal_status(C, op);
      }
      return OPERATOR_RUNNING_MODAL;
    case MOUSEMOVE: {
      if (!bm.moving || hasNumInput(&bm.num) || rv3d == nullptr ||
          math::distance_squared(mval, bm.move_mval) < 1.0f)
      {
        return OPERATOR_RUNNING_MODAL;
      }
      float2 pixel = (mval - bm.move_mval) * (bm.precision ? 0.1f : 1.0f);
      /* The view matrices are filled when the region draws. A move that starts before that
       * draw, or just after the view was orbited, would otherwise translate by nothing. */
      if (View3D *v3d = CTX_wm_view3d(C)) {
        ED_view3d_update_viewmat(CTX_data_depsgraph_pointer(C),
                                 CTX_data_scene(C),
                                 v3d,
                                 CTX_wm_region(C),
                                 nullptr,
                                 nullptr,
                                 nullptr,
                                 false);
      }
      float3 center(0.0f);
      for (const float4x4 &start : bm.tool_start) {
        center += float3(start[3]);
      }
      center = center / float(bm.tool_start.size()) + bm.world_delta;
      const float zfac = ED_view3d_calc_zfac(rv3d, center);
      const float delta_f[2] = {pixel.x, pixel.y};
      float world[3];
      ED_view3d_win_to_delta(CTX_wm_region(C), delta_f, zfac, world);
      bm.move_free = bm.move_base + float3(world);
      boolean_modal_project(bm);
      boolean_modal_changed(C, op);
      return OPERATOR_RUNNING_MODAL;
    }
    case EVT_GKEY:
      if (event->val != KM_PRESS) {
        return OPERATOR_RUNNING_MODAL;
      }
      if (bm.moving) {
        boolean_modal_end_move(C, op);
      }
      else {
        boolean_modal_begin_move(bm, mval);
        ED_region_tag_redraw(bm.region);
        boolean_modal_status(C, op);
      }
      return OPERATOR_RUNNING_MODAL;
    case EVT_XKEY:
    case EVT_YKEY:
    case EVT_ZKEY:
      if (event->val == KM_PRESS) {
        const int axis = (event->type == EVT_XKEY) ? 1 : (event->type == EVT_YKEY) ? 2 : 3;
        boolean_modal_constrain(C, op, mval, axis, (event->modifier & KM_SHIFT) != 0);
      }
      return OPERATOR_RUNNING_MODAL;
    case EVT_QKEY:
    case EVT_WKEY:
    case EVT_EKEY:
      if (event->val == KM_PRESS) {
        const int op_type = (event->type == EVT_QKEY) ? 0 : (event->type == EVT_WKEY) ? 1 : 2;
        boolean_modal_set_operation(C, op, op_type);
      }
      return OPERATOR_RUNNING_MODAL;
    case EVT_TKEY:
      if (event->val == KM_PRESS) {
        bm.keep_tools = !bm.keep_tools;
        RNA_boolean_set(op->ptr, "keep_tools", bm.keep_tools);
        boolean_modal_status(C, op);
      }
      return OPERATOR_RUNNING_MODAL;
    case EVT_LEFTSHIFTKEY:
    case EVT_RIGHTSHIFTKEY:
      if (ELEM(event->val, KM_PRESS, KM_RELEASE)) {
        bm.precision = event->val == KM_PRESS;
        if (bm.moving) {
          bm.move_mval = mval;
          bm.move_base = bm.world_delta;
          bm.move_free = bm.world_delta;
        }
        boolean_modal_status(C, op);
      }
      return OPERATOR_RUNNING_MODAL;
    case EVT_RETKEY:
    case EVT_PADENTER:
    case LEFTMOUSE: {
      if (event->val != KM_PRESS) {
        return OPERATOR_RUNNING_MODAL;
      }
      if (bm.moving) {
        boolean_modal_end_move(C, op);
        return OPERATOR_RUNNING_MODAL;
      }
      return boolean_modal_finish(C, op);
    }
    case RIGHTMOUSE:
    case EVT_ESCKEY:
      if (event->val != KM_PRESS) {
        return OPERATOR_RUNNING_MODAL;
      }
      if (bm.moving) {
        boolean_modal_abort_move(C, op);
        return OPERATOR_RUNNING_MODAL;
      }
      sheet_boolean_cancel(C, op);
      return OPERATOR_CANCELLED;
    default:
      break;
  }
  return OPERATOR_RUNNING_MODAL;
}
