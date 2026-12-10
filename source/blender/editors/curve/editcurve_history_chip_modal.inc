/* Inline editing of a construction dimension. The original geometry is only rebuilt on commit. */
struct HistoryChipEdit {
  NumInput num{};
  ARegion *region = nullptr;
  void *draw = nullptr;
  float2 center{};
  float initial = 0.0f;
  float value = 0.0f;
  int start_x = 0;
  int kind = VIEW_CHIP_DIM_RADIUS;
  bool button_down = true;
  bool dragging = false;
  bool changed = false;
  char text[NUM_STR_REP_LEN] = "";
};

static void history_chip_edit_text(bContext *C, HistoryChipEdit &edit)
{
  if (hasNumInput(&edit.num)) {
    STRNCPY(edit.text, edit.num.str);
  }
  else if (edit.kind == VIEW_CHIP_DIM_COUNT) {
    SNPRINTF(edit.text, "%d", int(std::lround(edit.value)));
  }
  else {
    BKE_unit_value_as_string_scaled({edit.text, sizeof(edit.text)},
                                    double(edit.value),
                                    6,
                                    edit.num.unit_type[0],
                                    CTX_data_scene(C)->unit,
                                    false,
                                    true);
  }
  if (G.f & G_FLAG_EVENT_SIMULATE) {
    IDProperty *props = IDP_EnsureProperties(&CTX_wm_manager(C)->id);
    IDPropertyTemplate val{};
    val.array.len = 5;
    val.array.type = IDP_FLOAT;
    IDProperty *arr = IDP_New(IDP_ARRAY, &val, "surface_chip_edit");
    float *data = static_cast<float *>(IDP_array_voidp_get(arr));
    data[0] = edit.center.x + edit.region->winrct.xmin;
    data[1] = edit.center.y + edit.region->winrct.ymin;
    data[2] = edit.value;
    data[3] = edit.dragging ? 1.0f : 0.0f;
    data[4] = hasNumInput(&edit.num) ? 1.0f : 0.0f;
    IDP_ReplaceInGroup(props, arr);
    IDP_ReplaceInGroup(props, IDP_NewString(edit.text, "surface_chip_edit_text"));
  }
  ED_region_tag_redraw(edit.region);
}

static void history_chip_edit_draw(const bContext * /*C*/, ARegion * /*region*/, void *arg)
{
  const HistoryChipEdit &edit = *static_cast<const HistoryChipEdit *>(arg);
  ViewChipLook look;
  look.style = VIEW_CHIP_VALUE;
  look.editing = true;
  look.caret = hasNumInput(&edit.num) ? edit.num.str_cur : -1;
  ED_view_chip_draw_look(edit.center, edit.text, look);
}

static void history_chip_edit_end(bContext *C, wmOperator *op)
{
  HistoryChipEdit *edit = static_cast<HistoryChipEdit *>(op->customdata);
  if (edit == nullptr) {
    return;
  }
  ED_region_draw_cb_exit(edit->region->runtime->type, edit->draw);
  ED_region_tag_redraw(edit->region);
  ED_area_status_text(CTX_wm_area(C), nullptr);
  if (G.f & G_FLAG_EVENT_SIMULATE) {
    IDProperty *props = IDP_EnsureProperties(&CTX_wm_manager(C)->id);
    if (IDProperty *arr = IDP_GetPropertyFromGroup(props, "surface_chip_edit")) {
      IDP_FreeFromGroup(props, arr);
    }
    if (IDProperty *text = IDP_GetPropertyFromGroup(props, "surface_chip_edit_text")) {
      IDP_FreeFromGroup(props, text);
    }
  }
  MEM_delete(edit);
  op->customdata = nullptr;
}

static void history_chip_cancel(bContext *C, wmOperator *op)
{
  history_chip_edit_end(C, op);
}

static wmOperatorStatus history_chip_edit_confirm(bContext *C, wmOperator *op)
{
  HistoryChipEdit &edit = *static_cast<HistoryChipEdit *>(op->customdata);
  if (!edit.changed) {
    history_chip_edit_end(C, op);
    return OPERATOR_CANCELLED;
  }
  const bool typed = hasNumInput(&edit.num) && edit.num.str[0] != '\0';
  if (!std::isfinite(edit.value) ||
      (edit.kind == VIEW_CHIP_DIM_COUNT && (edit.value < 1.0f || !ED_numinput_double_is_int(edit.value))) ||
      (typed && !applyNumInput(&edit.num, &edit.value)))
  {
    ED_area_status_text(CTX_wm_area(C), "Enter a valid value; counts must be positive integers");
    return OPERATOR_RUNNING_MODAL;
  }
  RNA_float_set(op->ptr, "number", edit.value);
  history_chip_edit_end(C, op);
  return history_chip_exec(C, op);
}

static wmOperatorStatus history_chip_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  HistoryChipEdit &edit = *static_cast<HistoryChipEdit *>(op->customdata);
  if (event->val == KM_PRESS && ELEM(event->type, EVT_ESCKEY, RIGHTMOUSE)) {
    history_chip_edit_end(C, op);
    return OPERATOR_CANCELLED;
  }
  if (event->val == KM_PRESS && ELEM(event->type, EVT_RETKEY, EVT_PADENTER)) {
    return history_chip_edit_confirm(C, op);
  }
  if (event->type == LEFTMOUSE) {
    if (event->val == KM_RELEASE) {
      edit.button_down = false;
      if (edit.dragging) {
        return history_chip_edit_confirm(C, op);
      }
    }
    else if (event->val == KM_PRESS) {
      return history_chip_edit_confirm(C, op);
    }
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == MOUSEMOVE && edit.button_down && !hasNumInput(&edit.num)) {
    const int dx = event->mval[0] - edit.start_x;
    if (std::abs(dx) >= 4 || edit.dragging) {
      edit.dragging = true;
      edit.changed = true;
      const float scale = (event->modifier & KM_SHIFT) ? 0.1f : 1.0f;
      const float step = edit.kind == VIEW_CHIP_DIM_COUNT ? 0.05f :
                         edit.kind == VIEW_CHIP_DIM_ANGLE ? DEG2RADF(1.0f) :
                         std::max(std::abs(edit.initial) * 0.01f, 0.001f);
      edit.value = std::clamp(edit.initial + float(dx) * step * scale, -1.0e6f, 1.0e6f);
      if (edit.kind == VIEW_CHIP_DIM_COUNT) {
        edit.value = std::max(1.0f, std::round(edit.value));
      }
      history_chip_edit_text(C, edit);
    }
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->val == KM_PRESS && handleNumInput(C, &edit.num, event)) {
    edit.changed = true;
    edit.button_down = false;
    applyNumInput(&edit.num, &edit.value);
    history_chip_edit_text(C, edit);
  }
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus history_chip_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  if (G.f & G_FLAG_EVENT_SIMULATE) {
    IDProperty *props = IDP_EnsureProperties(&CTX_wm_manager(C)->id);
    IDPropertyTemplate val{};
    val.array.len = 4;
    val.array.type = IDP_FLOAT;
    IDProperty *arr = IDP_New(IDP_ARRAY, &val, "surface_chip_invoke");
    float *data = static_cast<float *>(IDP_array_voidp_get(arr));
    data[0] = float(RNA_enum_get(op->ptr, "kind"));
    data[1] = float(RNA_int_get(op->ptr, "step"));
    data[2] = float(event->mval[0]);
    data[3] = float(event->mval[1]);
    IDP_ReplaceInGroup(props, arr);
  }
  RNA_boolean_set(op->ptr, "reverse", (event->modifier & KM_SHIFT) != 0);
  const int kind = RNA_enum_get(op->ptr, "kind");
  if (kind < VIEW_CHIP_DIM_RADIUS || kind > VIEW_CHIP_DIM_COUNT) {
    return history_chip_exec(C, op);
  }
  CurveHistStep *step = chip_find_step(CTX_data_main(C), RNA_int_get(op->ptr, "step"));
  ARegion *region = CTX_wm_region(C);
  if (step == nullptr || region == nullptr || region->regiontype != RGN_TYPE_WINDOW) {
    return OPERATOR_CANCELLED;
  }
  HistoryChipEdit *edit = MEM_new<HistoryChipEdit>(__func__);
  edit->kind = kind;
  edit->region = region;
  const float values[4] = {step->dim_radius, step->dim_depth, step->dim_angle, float(step->dim_count)};
  edit->initial = edit->value = values[kind - VIEW_CHIP_DIM_RADIUS];
  edit->start_x = event->mval[0];
  edit->center = float2(float(RNA_int_get(op->ptr, "chip_x")),
                        float(RNA_int_get(op->ptr, "chip_y")));
  initNumInput(&edit->num);
  edit->num.idx_max = 0;
  edit->num.unit_sys = CTX_data_scene(C)->unit.system;
  edit->num.unit_type[0] = kind == VIEW_CHIP_DIM_ANGLE ? B_UNIT_ROTATION :
                           kind == VIEW_CHIP_DIM_COUNT ? B_UNIT_NONE : B_UNIT_LENGTH;
  edit->num.val[0] = edit->num.val_org[0] = edit->initial;
  edit->draw = ED_region_draw_cb_activate(
      region->runtime->type, history_chip_edit_draw, edit, REGION_DRAW_POST_PIXEL);
  op->customdata = edit;
  history_chip_edit_text(C, *edit);
  ED_area_status_text(CTX_wm_area(C),
                      "Type a value, units or expression; Enter confirms, Esc/right click cancels; "
                      "drag horizontally to adjust, Shift for precision");
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}
