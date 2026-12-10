/* Interactive patch fill: the preview is the same NURBS the execute path creates. */
struct PatchFillModal {
  int continuity[16] = {};
  int nsrc = 0;
  int all_level = 1;
  int hot = -1;
  bool planar = false;
  bool sheet = false;
  int caps[16] = {};
  bool curves[16] = {};
  bool visible[16] = {};
  float3 anchors[16] = {};
  float2 centers[16] = {};
  Vector<float3> preview_tris;
  /** Actual preview control nets, exposed only to simulated GUI events. */
  Vector<float> preview_controls;
  ARegion *region = nullptr;
  void *view_draw = nullptr;
  void *pixel_draw = nullptr;
};

static const char *patch_modal_level_text(const int level)
{
  return ED_view_chip_level_text(clamp_i(level, 0, 2));
}

static void patch_modal_append_preview(Nurb *nu, Vector<float3> &r_tris)
{
  if (nu->pntsv <= 1) {
    return;
  }
  if (!BLI_listbase_is_empty(&nu->trims)) {
    BKE_nurb_compute_trimmed_UV_mesh(nu);
    if (nu->UV_verts != nullptr && nu->UV_idxs != nullptr && nu->UV_tri_count > 0) {
      float umin, umax, vmin, vmax;
      BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
      for (int i = 0; i < nu->UV_tri_count * 3; i++) {
        const int index = nu->UV_idxs[i];
        const float u = umin + nu->UV_verts[index * 2] * (umax - umin);
        const float v = vmin + nu->UV_verts[index * 2 + 1] * (vmax - vmin);
        float p[3];
        BKE_nurb_eval_surface(nu, u, v, p, nullptr, nullptr, nullptr, nullptr, nullptr);
        r_tris.append(float3(p));
      }
    }
    BKE_nurbs_cached_UV_mesh_clear(nu, true);
    return;
  }

  const bool cyclic_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyclic_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
  const int resolu = std::max(int(nu->resolu), 1);
  const int resolv = std::max(int(nu->resolv), 1);
  const int spans_u = cyclic_u ? nu->pntsu : std::max(nu->pntsu - nu->orderu + 1, 1);
  const int spans_v = cyclic_v ? nu->pntsv : std::max(nu->pntsv - nu->orderv + 1, 1);
  DispList *dl = MEM_new_zeroed<DispList>(__func__);
  dl->type = DL_SURF;
  dl->nr = spans_u * resolu + (cyclic_u ? 0 : 1);
  dl->parts = spans_v * resolv + (cyclic_v ? 0 : 1);
  dl->flag = (cyclic_u ? DL_CYCL_U : 0) | (cyclic_v ? DL_CYCL_V : 0);
  ListBaseT<DispList> displist = {};
  BLI_addtail(&displist, dl);
  BKE_nurb_make_displist(nu, dl);
  const int quads_u = cyclic_u ? dl->nr : dl->nr - 1;
  const int quads_v = cyclic_v ? dl->parts : dl->parts - 1;
  for (int j = 0; j < quads_v; j++) {
    const int j1 = (j + 1) % dl->parts;
    for (int i = 0; i < quads_u; i++) {
      const int i1 = (i + 1) % dl->nr;
      const float *a = dl->verts + 3 * (j * dl->nr + i);
      const float *b = dl->verts + 3 * (j * dl->nr + i1);
      const float *c = dl->verts + 3 * (j1 * dl->nr + i1);
      const float *d = dl->verts + 3 * (j1 * dl->nr + i);
      r_tris.extend({float3(a), float3(b), float3(c), float3(a), float3(c), float3(d)});
    }
  }
  BKE_displist_free(&displist);
}

static void patch_modal_update_chips(PatchFillModal &fm, ARegion *region)
{
  Vector<float2> centers;
  Vector<const char *> texts;
  Vector<int> indices;
  for (int i = 0; i < fm.nsrc; i++) {
    fm.visible[i] = region != nullptr &&
                    ED_view3d_project_float_global(
                        region, fm.anchors[i], fm.centers[i], V3D_PROJ_TEST_CLIP_BB) ==
                        V3D_PROJ_RET_OK;
    if (!fm.visible[i]) {
      continue;
    }
    centers.append(fm.centers[i]);
    texts.append(patch_modal_level_text(fm.continuity[i]));
    indices.append(i);
  }
  ED_view_chips_spread(texts, centers);
  for (int i = 0; i < centers.size(); i++) {
    fm.centers[indices[i]] = centers[i];
  }
}

static bool patch_modal_hit_update(PatchFillModal &fm, const int mval[2])
{
  const int old = fm.hot;
  fm.hot = -1;
  const float2 mouse{float(mval[0]), float(mval[1])};
  for (int i = 0; i < fm.nsrc; i++) {
    if (fm.visible[i] && ED_view_chip_hit(fm.centers[i], patch_modal_level_text(fm.continuity[i]), mouse)) {
      fm.hot = i;
      break;
    }
  }
  return old != fm.hot;
}

static void patch_modal_report(bContext *C, const PatchFillModal &fm)
{
  if (!(G.f & G_FLAG_EVENT_SIMULATE)) {
    return;
  }
  ID *id = &CTX_wm_manager(C)->id;
  Vector<float> tris;
  for (const float3 &p : fm.preview_tris) {
    tris.extend({p.x, p.y, p.z});
  }
  id_set_float_array(id, "patch_fill_preview_tris", tris.data(), int(tris.size()));
  id_set_float_array(id,
                     "patch_fill_preview_controls",
                     fm.preview_controls.data(),
                     int(fm.preview_controls.size()));
  id_set_int(id, "patch_fill_preview_planar", fm.planar ? 1 : 0);
}

static void patch_modal_controls(const Nurb *nu, Vector<float> &r_controls)
{
  r_controls.extend({float(nu->pntsu), float(nu->pntsv), float(nu->orderu), float(nu->orderv)});
  for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
    const float *p = nu->bp[i].vec;
    r_controls.extend({p[0], p[1], p[2], p[3]});
  }
}

static bool patch_modal_update_preview(bContext *C,
                                       wmOperator *op,
                                       PatchFillModal &fm,
                                       const char **r_err)
{
  if (fm.sheet) {
    ListBaseT<Nurb> surfaces = {};
    Vector<float3> anchors;
    Vector<int> levels, caps;
    if (!ed_sheet_patch_preview(
            C, op, Span<int>(fm.continuity, 16), surfaces, anchors, levels, caps))
    {
      *r_err = "The sheet hole could not be previewed with these settings";
      return false;
    }
    fm.preview_tris.clear();
    fm.preview_controls.clear();
    fm.nsrc = int(anchors.size());
    for (int i = 0; i < fm.nsrc; i++) {
      fm.anchors[i] = anchors[i];
      fm.continuity[i] = levels[i];
      fm.caps[i] = caps[i];
      fm.curves[i] = caps[i] == 0;
    }
    for (Nurb &nu : surfaces) {
      patch_modal_append_preview(&nu, fm.preview_tris);
      patch_modal_controls(&nu, fm.preview_controls);
    }
    free_nurb_chain(surfaces.first());
    patch_modal_report(C, fm);
    return !fm.preview_tris.is_empty();
  }
  fm.preview_tris.clear();
  fm.preview_controls.clear();
  PatchSrc src[16];
  int nsrc = 0;
  if (!collect_sources(C, src, nsrc, fm.continuity, r_err)) {
    return false;
  }
  fm.nsrc = nsrc;
  float center[3] = {};
  for (int i = 0; i < nsrc; i++) {
    float at[3];
    source_centroid(src[i], at);
    add_v3_v3(center, at);
  }
  mul_v3_fl(center, 1.0f / float(nsrc));
  for (int i = 0; i < nsrc; i++) {
    float anchor[3] = {};
    bool curve = false;
    if (!ED_patch_input_anchor(src[i].ob, src[i].nu, -1, center, anchor, &curve)) {
      source_centroid(src[i], anchor);
    }
    fm.anchors[i] = float3(anchor);
    fm.curves[i] = curve;
    if (curve) {
      fm.continuity[i] = 0;
    }
  }
  Vector<PatchPoint> points;
  collect_empty_points(C, points);
  PatchNotes notes;
  PatchStats stats;
  Nurb *preview = build_patch_fill(C,
                                   RNA_int_get(op->ptr, "degree"),
                                   RNA_int_get(op->ptr, "points_u"),
                                   RNA_int_get(op->ptr, "points_v"),
                                   fm.continuity,
                                   RNA_float_get(op->ptr, "tangent_scale"),
                                   RNA_float_get(op->ptr, "tension"),
                                   RNA_enum_get(op->ptr, "uv_flow"),
                                   RNA_float_get(op->ptr, "tolerance_g0"),
                                   RNA_float_get(op->ptr, "tolerance_g1"),
                                   RNA_boolean_get(op->ptr, "quad_corners"),
                                   points,
                                   RNA_enum_get(op->ptr, "energy"),
                                   notes,
                                   stats,
                                   r_err);
  if (preview == nullptr) {
    return false;
  }
  if (fm.planar && !sheet_patch_project_planar(preview, src, nsrc, r_err)) {
    free_nurb_chain(preview);
    return false;
  }
  for (Nurb *nu = preview; nu != nullptr; nu = nu->next) {
    patch_modal_append_preview(nu, fm.preview_tris);
    patch_modal_controls(nu, fm.preview_controls);
  }
  free_nurb_chain(preview);
  patch_modal_report(C, fm);
  return !fm.preview_tris.is_empty();
}

static void patch_modal_draw_view(const bContext * /*C*/, ARegion * /*region*/, void *arg)
{
  const PatchFillModal &fm = *static_cast<const PatchFillModal *>(arg);
  if (fm.preview_tris.is_empty()) {
    return;
  }
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  GPU_depth_test(GPU_DEPTH_NONE);
  GPU_blend(GPU_BLEND_ALPHA);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  immUniformColor4f(0.22f, 0.72f, 1.0f, 0.34f);
  immBegin(GPU_PRIM_TRIS, uint(fm.preview_tris.size()));
  for (const float3 &p : fm.preview_tris) {
    immVertex3fv(pos, p);
  }
  immEnd();
  immUnbindProgram();
  GPU_blend(GPU_BLEND_NONE);
  GPU_depth_test(GPU_DEPTH_LESS_EQUAL);
}

static void patch_modal_draw_chips(const bContext *C, ARegion *region, void *arg)
{
  PatchFillModal &fm = *static_cast<PatchFillModal *>(arg);
  patch_modal_update_chips(fm, region);
  if (G.f & G_FLAG_EVENT_SIMULATE) {
    Vector<float> chips;
    for (int i = 0; i < fm.nsrc; i++) {
      chips.extend({fm.centers[i].x + region->winrct.xmin,
                    fm.centers[i].y + region->winrct.ymin,
                    float(fm.continuity[i]),
                    float(fm.caps[i])});
    }
    id_set_float_array(
        &CTX_wm_manager(C)->id, "patch_fill_preview_chips", chips.data(), int(chips.size()));
  }
  for (int i = 0; i < fm.nsrc; i++) {
    if (!fm.visible[i]) {
      continue;
    }
    const bool enabled = !fm.curves[i];
    ED_view_chip_draw(fm.centers[i],
                      patch_modal_level_text(fm.continuity[i]),
                      fm.continuity[i],
                      enabled,
                      fm.hot == i,
                      false);
  }
}

static void patch_modal_status(bContext *C, const PatchFillModal &fm)
{
  char text[256];
  std::snprintf(text,
                sizeof(text),
                "Patch Fill: click edge G0/G1/G2, Shift-click reverse, Tab all, P planar, Enter/right click confirm, Esc cancel%s",
                fm.planar ? "  [Planar]" : "");
  ED_area_status_text(CTX_wm_area(C), text);
}

static void patch_modal_end(bContext *C, wmOperator *op)
{
  PatchFillModal *fm = static_cast<PatchFillModal *>(op->customdata);
  if (fm == nullptr) {
    return;
  }
  if (fm->region != nullptr) {
    if (fm->view_draw != nullptr) {
      ED_region_draw_cb_exit(fm->region->runtime->type, fm->view_draw);
    }
    if (fm->pixel_draw != nullptr) {
      ED_region_draw_cb_exit(fm->region->runtime->type, fm->pixel_draw);
    }
    ED_region_tag_redraw(fm->region);
  }
  ED_area_status_text(CTX_wm_area(C), nullptr);
  ED_workspace_status_text(C, nullptr);
  if (G.f & G_FLAG_EVENT_SIMULATE) {
    ID *id = &CTX_wm_manager(C)->id;
    id_set_float_array(id, "patch_fill_preview_tris", nullptr, 0);
    id_set_float_array(id, "patch_fill_preview_controls", nullptr, 0);
    id_set_float_array(id, "patch_fill_preview_chips", nullptr, 0);
  }
  MEM_delete(fm);
  op->customdata = nullptr;
}

static void patch_modal_cancel(bContext *C, wmOperator *op)
{
  patch_modal_end(C, op);
}

static wmOperatorStatus patch_modal_confirm(bContext *C, wmOperator *op)
{
  PatchFillModal *fm = static_cast<PatchFillModal *>(op->customdata);
  int edges[16];
  std::fill_n(edges, 16, -1);
  for (int i = 0; i < fm->nsrc; i++) {
    edges[i] = fm->continuity[i];
  }
  RNA_int_set_array(op->ptr, "continuity_edges", edges);
  const int fallback = fm->nsrc > 0 ? fm->continuity[0] : 1;
  RNA_enum_set(op->ptr, "continuity_0", fallback);
  RNA_enum_set(op->ptr, "continuity_1", fm->nsrc > 1 ? fm->continuity[1] : fallback);
  RNA_enum_set(op->ptr, "continuity_2", fm->nsrc > 2 ? fm->continuity[2] : fallback);
  RNA_enum_set(op->ptr, "continuity_3", fm->nsrc > 3 ? fm->continuity[3] : fallback);
  RNA_enum_set(op->ptr, "continuity_4", fm->nsrc > 4 ? fm->continuity[4] : fallback);
  RNA_enum_set(op->ptr, "continuity_5", fm->nsrc > 5 ? fm->continuity[5] : fallback);
  patch_modal_end(C, op);
  return ED_surface_patch_fill_exec(C, op);
}

static wmOperatorStatus patch_fill_invoke(bContext *C, wmOperator *op, const wmEvent * /*event*/)
{
  /* The fill-sheet and trim methods execute directly; create previews both kinds of boundary. */
  if (RNA_enum_get(op->ptr, "method") != 0) {
    return ED_surface_patch_fill_exec(C, op);
  }
  ARegion *region = CTX_wm_region(C);
  if (region == nullptr || region->regiontype != RGN_TYPE_WINDOW) {
    return OPERATOR_CANCELLED;
  }
  PatchFillModal *fm = MEM_new<PatchFillModal>(__func__);
  fm->region = region;
  fm->sheet = ed_sheet_patch_wants(C, op);
  std::fill_n(fm->caps, 16, 2);
  fm->planar = RNA_enum_get(op->ptr, "preference") == 3;
  fm->continuity[0] = RNA_enum_get(op->ptr, "continuity_0");
  fm->continuity[1] = RNA_enum_get(op->ptr, "continuity_1");
  fm->continuity[2] = RNA_enum_get(op->ptr, "continuity_2");
  fm->continuity[3] = RNA_enum_get(op->ptr, "continuity_3");
  fm->continuity[4] = RNA_enum_get(op->ptr, "continuity_4");
  fm->continuity[5] = RNA_enum_get(op->ptr, "continuity_5");
  for (int i = 6; i < 16; i++) {
    fm->continuity[i] = fm->continuity[0];
  }
  int edge_levels[16];
  RNA_int_get_array(op->ptr, "continuity_edges", edge_levels);
  for (int i = 0; i < 16; i++) {
    if (edge_levels[i] >= 0) {
      fm->continuity[i] = clamp_i(edge_levels[i], 0, 2);
    }
  }
  const char *err = "Patch fill failed";
  if (fm->sheet) {
    for (int i = 0; i < 16; i++) {
      fm->continuity[i] = edge_levels[i];
    }
  }
  PatchSrc src[16];
  if (!fm->sheet && !collect_sources(C, src, fm->nsrc, fm->continuity, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    MEM_delete(fm);
    return OPERATOR_CANCELLED;
  }
  for (int i = 0; !fm->sheet && i < fm->nsrc; i++) {
    if (!src[i].curve) {
      fm->all_level = src[i].continuity;
      break;
    }
  }
  if (!patch_modal_update_preview(C, op, *fm, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    MEM_delete(fm);
    return OPERATOR_CANCELLED;
  }
  if (fm->sheet && fm->nsrc > 0) {
    fm->all_level = fm->continuity[0];
  }
  patch_modal_update_chips(*fm, region);
  fm->view_draw = ED_region_draw_cb_activate(
      region->runtime->type, patch_modal_draw_view, fm, REGION_DRAW_POST_VIEW);
  fm->pixel_draw = ED_region_draw_cb_activate(
      region->runtime->type, patch_modal_draw_chips, fm, REGION_DRAW_POST_PIXEL);
  op->customdata = fm;
  patch_modal_status(C, *fm);
  WM_event_add_modal_handler(C, op);
  ED_region_tag_redraw(region);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus patch_fill_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  PatchFillModal &fm = *static_cast<PatchFillModal *>(op->customdata);
  const char *err = "Patch fill failed";
  if (event->type == MOUSEMOVE) {
    patch_modal_update_chips(fm, fm.region);
    if (patch_modal_hit_update(fm, event->mval)) {
      ED_region_tag_redraw(fm.region);
    }
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->val != KM_PRESS) {
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == LEFTMOUSE) {
    patch_modal_update_chips(fm, fm.region);
    patch_modal_hit_update(fm, event->mval);
    if (fm.hot >= 0) {
      const int index = fm.hot;
      if (fm.curves[index]) {
        BKE_report(op->reports,
                   RPT_WARNING,
                   fm.sheet ? "This sheet boundary is limited to G0" : NOTE_CURVE_G0);
      }
      else {
        const int old = fm.continuity[index];
        const int direction = (event->modifier & KM_SHIFT) ? -1 : 1;
        const int levels = fm.caps[index] + 1;
        fm.continuity[index] = (old + direction + levels) % levels;
        if (!patch_modal_update_preview(C, op, fm, &err)) {
          fm.continuity[index] = old;
          BKE_report(op->reports, RPT_WARNING, err);
        }
      }
      patch_modal_status(C, fm);
      ED_region_tag_redraw(fm.region);
    }
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == EVT_TABKEY) {
    const int before_level = fm.all_level;
    int before[16];
    std::copy_n(fm.continuity, 16, before);
    const int direction = (event->modifier & KM_SHIFT) ? -1 : 1;
    fm.all_level = (fm.all_level + direction + 3) % 3;
    for (int i = 0; i < fm.nsrc; i++) {
      if (!fm.curves[i]) {
        fm.continuity[i] = std::min(fm.all_level, fm.caps[i]);
      }
    }
    if (!patch_modal_update_preview(C, op, fm, &err)) {
      fm.all_level = before_level;
      std::copy_n(before, 16, fm.continuity);
      BKE_report(op->reports, RPT_WARNING, err);
    }
    patch_modal_status(C, fm);
    ED_region_tag_redraw(fm.region);
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == EVT_PKEY) {
    const int old_preference = RNA_enum_get(op->ptr, "preference");
    fm.planar = !fm.planar;
    RNA_enum_set(op->ptr, "preference", fm.planar ? 3 : 0);
    if (!patch_modal_update_preview(C, op, fm, &err)) {
      fm.planar = !fm.planar;
      RNA_enum_set(op->ptr, "preference", old_preference);
      BKE_report(op->reports, RPT_WARNING, err);
    }
    patch_modal_status(C, fm);
    ED_region_tag_redraw(fm.region);
    return OPERATOR_RUNNING_MODAL;
  }
  if (ELEM(event->type, EVT_RETKEY, EVT_PADENTER, RIGHTMOUSE)) {
    return patch_modal_confirm(C, op);
  }
  if (event->type == EVT_ESCKEY) {
    patch_modal_end(C, op);
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_RUNNING_MODAL;
}
