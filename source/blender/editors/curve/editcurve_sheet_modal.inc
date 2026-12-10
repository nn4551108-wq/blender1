/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Interactive edge fillet: a persistent point drives a signed distance along a fixed axis.
 * Actual previews are rebuilt from the original sheet at a bounded rate. Cancel restores the
 * body from before any preprocessing; confirmation records the entire session once.
 */

/** The outline of the fillet at the radius being dragged, in object space. */
struct FilletOutline {
  /** Pairs of points: the rails and sections of the fillet. */
  Vector<float3> lines;
  /** Pairs of points: the edges of the chains being rounded. */
  Vector<float3> edges;
  /** Pairs of points: edges of chains the last fillet skipped. */
  Vector<float3> skipped;
  /** Chain ends that meet a fillet already there, where the new one stops short. */
  Vector<float3> setback;
};

/**
 * What one chain link keeps of the drag that the radius never changes: the samples, the side of
 * each face there, and the direction the fillet leaves the edge in. The drag recomputes only the
 * rails and sections from these.
 */
struct FilletLinkCache {
  Vector<float3> pts;
  /** Direction along the edge at each sample, unit length. */
  Vector<float3> tangent;
  /** Direction from the edge into each face, unit length, at each sample. */
  Vector<float3> dir_a;
  Vector<float3> dir_b;
  /** Angle between the two faces across the edge at each sample, radians. */
  Vector<float> beta;
  /** False where the faces fold back on each other and no fillet fits. */
  Vector<bool> valid;
};

/** Everything of the outline that stays the same while the radius is dragged. */
struct FilletOutlineCache {
  Vector<FilletLinkCache> links;
  /** Source edges stay visible after the preview has replaced their topology. */
  Vector<float3> selected_edges;
  Vector<float3> propagated_edges;
  int propagated_count = 0;
  /** Chain ends that stop short, and the corner points where three or more chains meet. */
  Vector<float3> setback;
  bool tangent_chain = false;
  bool built = false;
};

/** A ready point and all repeated drags share this transaction and original body. */
struct SheetFilletSession {
  wmOperator *op = nullptr;
  Object *ob = nullptr;
  Curve *orig = nullptr;
  Vector<int> todo;
  NumInput num;
  float3 anchor = float3(0.0f);
  float3 axis = float3(0.0f);
  float2 mouse_start = float2(0.0f);
  float3 drag_plane = float3(0.0f);
  float coordinate_start = 0.0f;
  float distance_start = 0.0f;
  float pixel = 1.0f;
  float distance = 0.0f;
  bool screen_fallback = false;
  bool precision = false;
  bool dragging = false;
  bool hover = false;
  FilletOpts applied;
  bool has_applied = false;
  bool dirty = false;
  bool model_changed = false;
  double last_solve = 0.0;
  int revision = 0;
  int solved_revision = 0;
  FilletResult result;
  FilletOutline outline;
  FilletOutlineCache cache;
  wmTimer *timer = nullptr;
  void *draw_handle = nullptr;
  void *draw_pixel_handle = nullptr;
  ARegion *region = nullptr;
  RegionView3D *rv3d = nullptr;
  ViewOpsData *navigation = nullptr;
  ARegionType *region_type = nullptr;
  wmWindow *window = nullptr;
  int active_edge = 0;
  int selection_before = 0;
  float parameter_before = 0.5f;
};

/**
 * Where the fillet of `r` touches the two faces of `ea` at each sample, and its section there.
 * The faces are taken as their tangent planes at the sample, so on curved faces this is the
 * outline of the fillet, not the fillet.
 *
 * This half of the work does not depend on the radius, so a radius drag keeps it.
 */
static bool fillet_outline_link_cache(Curve *cu, const CurveSheetEdge *ea, FilletLinkCache &link)
{
  const CurveSheetEdge *eb = edge_by_id(cu, ea->partner_edge_id);
  if (eb == nullptr) {
    return false;
  }
  const CurveSheetFace *fa = face_by_id(cu, ea->face_id);
  const CurveSheetFace *fb = face_by_id(cu, eb->face_id);
  const Nurb *na = (fa != nullptr) ? nurb_at(cu, fa->nu_index) : nullptr;
  const Nurb *nb = (fb != nullptr) ? nurb_at(cu, fb->nu_index) : nullptr;
  Vector<float2> uv_a, uv_b;
  if (!is_face_nurb(na) || !is_face_nurb(nb) || !coedge_points(cu, ea, link.pts) ||
      !coedge_uv(cu, ea, uv_a) || !coedge_uv(cu, eb, uv_b) || uv_a.size() != link.pts.size() ||
      uv_b.size() != link.pts.size() || link.pts.size() < 2)
  {
    return false;
  }
  std::reverse(uv_b.begin(), uv_b.end());
  const int count = int(link.pts.size());
  link.tangent.resize(count);
  auto tangent_at = [&](const int i) {
    for (int k = 1; k < count; k++) {
      const float3 d = link.pts[std::min(i + k, count - 1)] - link.pts[std::max(i - k, 0)];
      if (math::length_squared(d) > 1.0e-18f) {
        return math::normalize(d);
      }
    }
    return float3(0.0f);
  };
  for (int i = 0; i < count; i++) {
    link.tangent[i] = tangent_at(i);
  }
  float len = 0.0f;
  for (int i = 0; i + 1 < count; i++) {
    len += math::distance(link.pts[i], link.pts[i + 1]);
  }
  /* The side of each face, as #chain_frame finds it: at the middle of the edge, then carried
   * from sample to sample. */
  const int m = count / 2;
  float3 n_a, n_b, d_a, d_b;
  if (!carrier_normal_uv(na, uv_a[m], n_a) || !carrier_normal_uv(nb, uv_b[m], n_b) ||
      !face_inward_dir(cu, fa, na, n_a, tangent_at(m), link.pts[m], len, d_a) ||
      !face_inward_dir(cu, fb, nb, n_b, tangent_at(m), link.pts[m], len, d_b))
  {
    return false;
  }
  if (math::dot(d_a, math::cross(n_a, tangent_at(m))) < 0.0f) {
    n_a = -n_a;
  }
  if (math::dot(d_b, math::cross(n_b, tangent_at(m))) < 0.0f) {
    n_b = -n_b;
  }
  Vector<float3> norm_a(count), norm_b(count);
  norm_a[m] = n_a;
  norm_b[m] = n_b;
  for (const int step : {1, -1}) {
    float3 ka = n_a, kb = n_b;
    for (int i = m + step; i >= 0 && i < count; i += step) {
      float3 a, b;
      if (!carrier_normal_uv(na, uv_a[i], a) || !carrier_normal_uv(nb, uv_b[i], b)) {
        a = ka;
        b = kb;
      }
      ka = (math::dot(a, ka) < 0.0f) ? -a : a;
      kb = (math::dot(b, kb) < 0.0f) ? -b : b;
      norm_a[i] = ka;
      norm_b[i] = kb;
    }
  }
  link.dir_a.resize(count);
  link.dir_b.resize(count);
  link.beta.resize(count);
  link.valid.resize(count);
  for (int i = 0; i < count; i++) {
    const float3 t = link.tangent[i];
    const float3 da = math::normalize(math::cross(norm_a[i], t));
    const float3 db = math::normalize(math::cross(norm_b[i], t));
    const float beta = angle_normalized_v3v3(da, db);
    link.dir_a[i] = da;
    link.dir_b[i] = db;
    link.beta[i] = beta;
    link.valid[i] = beta > DEG2RADF(2.0f) && beta < DEG2RADF(178.0f);
  }
  return true;
}

/** Rails and sections of one link at `o.radius`, from the cached samples. */
static void fillet_outline_link_build(const FilletLinkCache &link,
                                      const FilletOpts &o,
                                      FilletOutline &out)
{
  const int count = int(link.pts.size());
  if (count < 2) {
    return;
  }
  for (int i = 0; i + 1 < count; i++) {
    out.edges.append(link.pts[i]);
    out.edges.append(link.pts[i + 1]);
  }
  float len = 0.0f;
  for (int i = 0; i + 1 < count; i++) {
    len += math::distance(link.pts[i], link.pts[i + 1]);
  }
  const int sections = std::max(2,
                                std::min(count, 2 + int(len / std::max(4.0f * o.radius, 1e-6f))));
  Vector<float3> rail_a(count, float3(0.0f)), rail_b(count, float3(0.0f));
  Vector<bool> valid(count, false);
  for (int i = 0; i < count; i++) {
    rail_a[i] = link.pts[i];
    rail_b[i] = link.pts[i];
    if (!link.valid[i]) {
      continue;
    }
    const float beta = link.beta[i];
    const float reach = o.radius / tanf(0.5f * beta);
    rail_a[i] = link.pts[i] + link.dir_a[i] * reach;
    rail_b[i] = link.pts[i] + link.dir_b[i] * reach;
    valid[i] = true;
    const bool section = i == 0 || i == count - 1 ||
                         (i * (sections - 1)) / std::max(count - 1, 1) !=
                             ((i - 1) * (sections - 1)) / std::max(count - 1, 1);
    if (!section) {
      continue;
    }
    if (o.chamfer) {
      out.lines.append(rail_a[i]);
      out.lines.append(rail_b[i]);
      continue;
    }
    const float3 center = link.pts[i] + math::normalize(link.dir_a[i] + link.dir_b[i]) *
                                            (o.radius / sinf(0.5f * beta));
    const float3 ra = rail_a[i] - center;
    const float3 rb = rail_b[i] - center;
    constexpr int arc = 8;
    float3 prev = rail_a[i];
    for (int k = 1; k <= arc; k++) {
      const float s = float(k) / float(arc);
      float3 dir;
      interp_v3_v3v3_slerp_safe(dir, math::normalize(ra), math::normalize(rb), s);
      const float3 p = center + dir * o.radius;
      out.lines.append(prev);
      out.lines.append(p);
      prev = p;
    }
  }
  for (int i = 0; i + 1 < count; i++) {
    if (valid[i] && valid[i + 1]) {
      out.lines.append(rail_a[i]);
      out.lines.append(rail_a[i + 1]);
      out.lines.append(rail_b[i]);
      out.lines.append(rail_b[i + 1]);
    }
  }
}

/** A chain end at `vert` meets a fillet already there: a face there is a fillet. */
static bool fillet_end_meets_round(Curve *cu, const int vert, const Span<CurveSheetEdge *> chain)
{
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.vert_a_id != vert && edge.vert_b_id != vert) {
      continue;
    }
    bool own = false;
    for (const CurveSheetEdge *link : chain) {
      own |= link->face_id == edge.face_id;
      if (const CurveSheetEdge *p = edge_by_id(cu, link->partner_edge_id)) {
        own |= p->face_id == edge.face_id;
      }
    }
    const CurveSheetFace *face = face_by_id(cu, edge.face_id);
    if (!own && face != nullptr && (face->flag & CU_SHEET_FACE_FILLET) != 0) {
      return true;
    }
  }
  return false;
}

/**
 * The parts of the outline that do not change with the radius: the chain links' samples and the
 * places where a chain stops short. Kept in the modal, so dragging the radius only lays out the
 * rails and sections again.
 */
static void fillet_outline_cache_build(SheetFilletSession &fm, const FilletOpts &o)
{
  const bool profile = sheet_profile_enabled();
  const double profile_start = profile ? BLI_time_now_seconds() : 0.0;
  FilletOutlineCache &cache = fm.cache;
  cache.links.clear();
  cache.selected_edges.clear();
  cache.propagated_edges.clear();
  cache.propagated_count = 0;
  cache.setback.clear();
  cache.tangent_chain = o.tangent_chain;
  cache.built = true;
  Curve *cu = fm.orig;
  Vector<int> done;
  Map<int, int> ends_at;
  for (const int id : fm.todo) {
    if (done.contains(id)) {
      continue;
    }
    CurveSheetEdge *edge = edge_by_id(cu, id);
    if (edge == nullptr || edge->partner_edge_id == 0) {
      continue;
    }
    Vector<CurveSheetEdge *> chain = {edge};
    bool closed = false;
    if (o.tangent_chain) {
      fillet_chain_collect(cu, edge, chain, closed);
    }
    for (const CurveSheetEdge *link : chain) {
      if (done.contains(link->edge_id)) {
        continue;
      }
      done.append(link->edge_id);
      done.append(link->partner_edge_id);
      const bool selected = fm.todo.contains(link->edge_id) ||
                            fm.todo.contains(link->partner_edge_id);
      Vector<float3> points;
      if (coedge_points(cu, link, points)) {
        Vector<float3> &segments = selected ? cache.selected_edges : cache.propagated_edges;
        for (int i = 0; i + 1 < points.size(); i++) {
          segments.append(points[i]);
          segments.append(points[i + 1]);
        }
      }
      if (!selected) {
        cache.propagated_count++;
      }
      FilletLinkCache cached;
      if (fillet_outline_link_cache(cu, link, cached)) {
        cache.links.append(std::move(cached));
      }
    }
    if (!closed) {
      for (const int vert : {chain.first()->vert_a_id, chain.last()->vert_b_id}) {
        ends_at.lookup_or_add(vert, 0)++;
        const CurveSheetVertex *v = vert_by_id(cu, vert);
        if (v != nullptr && fillet_end_meets_round(cu, vert, chain)) {
          cache.setback.append(float3(v->co));
        }
      }
    }
  }
  /* Where three or more chains end, all of them stop short and one patch closes the corner. */
  for (const auto item : ends_at.items()) {
    const CurveSheetVertex *v = vert_by_id(cu, item.key);
    if (v != nullptr && item.value >= 3 && !cache.setback.contains(float3(v->co))) {
      cache.setback.append(float3(v->co));
    }
  }
  if (profile) {
    fprintf(stderr,
            "SHEET_PROFILE fillet_outline_cache todo=%d links=%d setback=%d total_ms=%.3f\n",
            int(fm.todo.size()),
            int(cache.links.size()),
            int(cache.setback.size()),
            (BLI_time_now_seconds() - profile_start) * 1000.0);
  }
}

static void fillet_outline_build(SheetFilletSession &fm, const FilletOpts &o)
{
  const bool profile = sheet_profile_enabled();
  const double profile_start = profile ? BLI_time_now_seconds() : 0.0;
  FilletOutline &out = fm.outline;
  out.lines.clear();
  out.edges.clear();
  out.setback.clear();
  if (!fm.cache.built || fm.cache.tangent_chain != o.tangent_chain) {
    fillet_outline_cache_build(fm, o);
  }
  for (const FilletLinkCache &link : fm.cache.links) {
    fillet_outline_link_build(link, o, out);
  }
  out.setback.extend(fm.cache.setback);
  if (profile) {
    fprintf(stderr,
            "SHEET_PROFILE fillet_outline todo=%d lines=%d edges=%d setback=%d total_ms=%.3f\n",
            int(fm.todo.size()),
            int(out.lines.size()),
            int(out.edges.size()),
            int(out.setback.size()),
            (BLI_time_now_seconds() - profile_start) * 1000.0);
  }
}

static void fillet_modal_draw(const bContext * /*C*/, ARegion *region, void *arg)
{
  const SheetFilletSession &fm = *static_cast<const SheetFilletSession *>(arg);
  if (region != fm.region) {
    return;
  }
  const FilletOutline &out = fm.outline;
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  GPU_matrix_push();
  GPU_matrix_mul(fm.ob->object_to_world().ptr());
  GPU_depth_test(GPU_DEPTH_NONE);
  GPU_blend(GPU_BLEND_ALPHA);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  auto lines = [&](const Vector<float3> &pts, const float width, const float color[4]) {
    if (pts.size() < 2) {
      return;
    }
    GPU_line_width(width);
    immUniformColor4fv(color);
    immBegin(GPU_PRIM_LINES, uint(pts.size() & ~size_t(1)));
    for (int i = 0; i + 1 < pts.size(); i += 2) {
      immVertex3fv(pos, pts[i]);
      immVertex3fv(pos, pts[i + 1]);
    }
    immEnd();
  };
  const float col_edge[4] = {1.0f, 0.75f, 0.1f, 0.9f};
  const float col_propagated[4] = {0.25f, 0.8f, 1.0f, 0.9f};
  const float col_line[4] = {0.3f, 0.85f, 1.0f, 0.9f};
  const float col_skip[4] = {1.0f, 0.2f, 0.2f, 1.0f};
  const float col_setback[4] = {1.0f, 0.5f, 0.0f, 1.0f};
  lines(out.lines, 1.5f, col_line);
  lines(fm.cache.propagated_edges, 2.0f, col_propagated);
  lines(fm.cache.selected_edges, 3.0f, col_edge);
  lines(out.skipped, 4.0f, col_skip);
  if (!out.setback.is_empty()) {
    GPU_point_size(12.0f);
    immUniformColor4fv(col_setback);
    immBegin(GPU_PRIM_POINTS, uint(out.setback.size()));
    for (const float3 &p : out.setback) {
      immVertex3fv(pos, p);
    }
    immEnd();
    GPU_point_size(1.0f);
  }
  immUnbindProgram();
  GPU_line_width(1.0f);
  GPU_blend(GPU_BLEND_NONE);
  GPU_depth_test(GPU_DEPTH_LESS_EQUAL);
  GPU_matrix_pop();
}

#include "editcurve_sheet_fillet_session.inc"

static Vector<SheetPullModal *> sheet_pull_sessions;

bool ED_curve_sheet_tool_session_active(const Object *ob)
{
  if (ED_curve_sheet_fillet_session_active(ob) || ED_curve_sheet_transform_active(ob)) {
    return true;
  }
  for (const SheetPullModal *session : sheet_pull_sessions) {
    if (session->ob == ob) {
      return true;
    }
  }
  return false;
}

/* -------------------------------------------------------------------- */
/** \name Face pull / Move Face
 * \{ */

static void sheet_pull_status(bContext *C, wmOperator *op)
{
  SheetPullModal &pm = *static_cast<SheetPullModal *>(op->customdata);
  char distance_str[NUM_STR_REP_LEN];
  if (hasNumInput(&pm.num)) {
    outputNumInput(&pm.num, distance_str, CTX_data_scene(C)->unit);
  }
  else {
    BKE_unit_value_as_string_scaled({distance_str, NUM_STR_REP_LEN},
                                    double(pm.pending),
                                    -4,
                                    B_UNIT_LENGTH,
                                    CTX_data_scene(C)->unit,
                                    true,
                                    true);
  }
  std::string text = fmt::format("{}: {}", IFACE_("Distance"), distance_str);
  if (pm.dirty) {
    text += fmt::format("   {}", IFACE_("Updating preview"));
  }
  else if (!pm.valid) {
    text += fmt::format("   {}", pm.why);
  }
  else if (!pm.moving && pm.has_applied && fabsf(pm.distance) > 1.0e-8f) {
    Curve *cu = id_cast<Curve *>(pm.ob->data);
    CurveSheetFace *face = face_by_id(cu, pm.face_id);
    if (face == nullptr) {
      text += fmt::format("   {}", IFACE_("Through"));
    }
    else if (face_neighbors_coplanar(cu, face, std::max(sheet_tol_of(cu), sheet_sample_tol(cu)))) {
      text += fmt::format("   {}", IFACE_("Flush"));
    }
  }
  ED_area_status_text(CTX_wm_area(C), text.c_str());

  WorkspaceStatus status(C);
  status.item(IFACE_("Grab Point"), ICON_MOUSE_LMB);
  status.item(IFACE_("Navigate View"), ICON_MOUSE_MMB);
  status.item(IFACE_("Confirm"), ICON_EVENT_RETURN, ICON_MOUSE_RMB);
  status.item(IFACE_("Cancel"), ICON_EVENT_ESC);
  status.item_bool(IFACE_("Precision"), pm.precision, ICON_EVENT_SHIFT);
  if (!pm.moving) {
    status.item_bool(IFACE_("Snap to Face"), pm.snap, ICON_EVENT_CTRL);
  }
  if (hasNumInput(&pm.num)) {
    status.item(IFACE_("Finish Input"), ICON_EVENT_TAB);
  }
}

static void sheet_pull_end(bContext *C, wmOperator *op)
{
  SheetPullModal *pm = static_cast<SheetPullModal *>(op->customdata);
  if (pm == nullptr) {
    return;
  }
  sheet_pull_sessions.remove_first_occurrence_and_reorder(pm);
  ED_view3d_navigation_free(
      C, pm->navigation, CTX_wm_region(C) == pm->region && CTX_wm_region_view3d(C) == pm->rv3d);
  if (pm->draw_handle) {
    ED_region_draw_cb_exit(pm->region_type, pm->draw_handle);
  }
  if (pm->timer != nullptr) {
    WM_event_timer_remove(CTX_wm_manager(C), pm->window, pm->timer);
    pm->timer = nullptr;
  }
  if (pm->orig != nullptr) {
    BKE_id_free(nullptr, pm->orig);
  }
  ED_area_status_text(CTX_wm_area(C), nullptr);
  ED_workspace_status_text(C, nullptr);
  if (ARegion *region = CTX_wm_region(C)) {
    ED_region_tag_redraw(region);
  }
  MEM_delete(pm);
  op->customdata = nullptr;
}

/**
 * Preview the latest requested distance from the original sheet, at most 30 times a second.
 * Linked sketches and construction history are updated only on confirmation.
 */
static void sheet_pull_apply_modal(bContext *C, wmOperator *op)
{
  SheetPullModal &pm = *static_cast<SheetPullModal *>(op->customdata);
  pm.distance = pm.pending;
  pm.dirty = false;
  RNA_float_set(op->ptr, "distance", pm.distance);
  sheet_restore(pm.ob, pm.orig);
  pm.model_changed = true;
  if (fabsf(pm.distance) <= 1.0e-8f) {
    pm.valid = true;
    pm.why = "";
    pm.has_applied = true;
    sheet_tag(C, pm.ob);
    sheet_pull_status(C, op);
    ED_region_tag_redraw(pm.region);
    return;
  }
  const char *why = pm.moving ? "Move face failed" : "Pull face failed";
  pm.valid = pm.moving ? sheet_move_apply(
                             pm.ob, pm.face_id, pm.in_plane[pm.move_axis], pm.distance, &why) :
                         sheet_pull_apply(pm.ob, pm.face_id, pm.distance, &why);
  pm.why = pm.valid ? "" : why;
  pm.has_applied = pm.valid;
  /* Same stages as the plain run, so a modal commit is audited like any other. A preview that
   * is rolled back leaves the original, which was checked when the tool started. */
  if (pm.valid) {
    sheet_validate(pm.ob, "pull.preview");
  }
  else {
    sheet_restore(pm.ob, pm.orig);
    sheet_validate(pm.ob, "pull.rollback");
  }
  sheet_tag(C, pm.ob);
  sheet_pull_status(C, op);
}

static void sheet_pull_changed(bContext *C, wmOperator *op, const float distance)
{
  SheetPullModal &pm = *static_cast<SheetPullModal *>(op->customdata);
  pm.pending = distance;
  if (pm.moving && std::abs(distance) > 1e-8f) {
    pm.move_axis_locked = true;
  }
  RNA_float_set(op->ptr, "distance", distance);
  if (std::abs(distance) <= 1e-8f && !pm.model_changed) {
    pm.dirty = false;
    sheet_pull_status(C, op);
    return;
  }
  pm.dirty = true;
  /* Rate, not rest: a drag has to follow the mouse, so the exact pull runs whenever the last
   * one is a frame old, and the timer catches the mouse moves that came in between. Waiting
   * for the mouse to rest froze the face for as long as the drag lasted. */
  const double now = BLI_time_now_seconds();
  if (now - pm.last_apply >= sheet_pull_apply_seconds) {
    sheet_pull_apply_modal(C, op);
    pm.last_apply = now;
    ED_region_tag_redraw(pm.region);
  }
  sheet_pull_status(C, op);
}

/**
 * Every distance along the normal at which another face of the body stands, both ways. Taken
 * from the planes of the faces across the pull: a face whose plane is across the direction
 * of the pull is one the moved face can land on, and its distance is a candidate. Reading the
 * planes needs no rays, which walk grazing along a wall and miss the shoulder behind it.
 */
static void sheet_pull_face_snaps(const SheetPullModal &pm, Vector<float> &r_snaps)
{
  r_snaps.clear();
  if (pm.ob == nullptr || pm.ob->type != OB_SURF) {
    return;
  }
  Curve *cu = id_cast<Curve *>(pm.ob->data);
  const float tol = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  const float4x4 to_local = math::invert(pm.ob->object_to_world());
  const float3 local_start = math::transform_point(to_local, pm.start_co);
  const float3 local_normal = math::normalize(math::transform_direction(to_local, pm.normal));
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.face_id == pm.face_id) {
      continue;
    }
    float3 normal;
    if (!face_plane(cu, &face, tol, normal) || fabsf(math::dot(normal, local_normal)) < 0.99f) {
      continue;
    }
    float center[3];
    face_centroid(cu, face.face_id, center);
    const float distance = math::dot(float3(center) - local_start, local_normal);
    if (fabsf(distance) > 1.0e-6f) {
      r_snaps.append(distance);
    }
  }
  if (std::getenv("SHEET_PULL_SNAP_DEBUG") != nullptr) {
    fprintf(stderr,
            "PULL_SNAP face=%d start=(%.4f,%.4f,%.4f) n=(%.3f,%.3f,%.3f) snaps=%d",
            pm.face_id,
            pm.start_co.x,
            pm.start_co.y,
            pm.start_co.z,
            pm.normal.x,
            pm.normal.y,
            pm.normal.z,
            int(r_snaps.size()));
    for (const float s : r_snaps) {
      fprintf(stderr, " %.4f", s);
    }
    fprintf(stderr, "\n");
  }
}

static float sheet_pull_snap(const SheetPullModal &pm, const float distance)
{
  /* The face the distance is nearest, within a few pixels of it: pushing a boss down stops at
   * the shoulder it stands on, not at the bottom under it. */
  if (!pm.snap) {
    return distance;
  }
  float best = distance;
  float best_px = 14.0f;
  for (const float snap : pm.snaps) {
    const float px = fabsf(distance - snap) * pm.pixels_per_unit;
    if (px < best_px) {
      best_px = px;
      best = snap;
    }
  }
  return best;
}

/**
 * How far along the normal the mouse says the face has moved: the point of the line through the
 * face start along its normal nearest the mouse ray, in world units, taken against where the
 * drag started.
 *
 * A fixed pixels-per-unit scale taken at the start is wrong under perspective: the further the
 * face goes from that point, the more world units a pixel covers, so a drag onto the face across
 * read short of it and the pull stopped just before the hole. Reading the ray itself is exact
 * at any distance.
 *
 * \return False when the view looks along the normal, where the ray and the line are nearly
 * parallel and the distance would swing wildly; the caller falls back to the pixel scale.
 */
static bool sheet_pull_ray_distance(const SheetPullModal &pm,
                                    const float2 &mval,
                                    const float2 &ref_mval,
                                    float *r_distance)
{
  ARegion *region = pm.region;
  if (region == nullptr) {
    return false;
  }
  auto along_normal = [&](const float2 &at, float *r_t) {
    float orig[3], dir[3];
    const float m[2] = {float(at.x), float(at.y)};
    ED_view3d_win_to_ray(region, m, orig, dir);
    const float3 d = math::normalize(float3(dir));
    const float3 n = pm.normal;
    const float3 w = pm.start_co - float3(orig);
    const float dn = math::dot(d, n);
    const float denom = 1.0f - dn * dn;
    /* Looking straight down the normal, or a ray missing it: no usable reading. */
    if (denom < 1.0e-4f) {
      return false;
    }
    const float dw = math::dot(d, w);
    const float nw = math::dot(n, w);
    /* The closest point of the line C + t·n to the ray O + s·d: t = ((d·n)(d·w) - n·w) /
     * (1 - (d·n)²), with w = C - O. */
    *r_t = (dn * dw - nw) / denom;
    return true;
  };
  float t_now = 0.0f, t_ref = 0.0f;
  if (!along_normal(mval, &t_now) || !along_normal(ref_mval, &t_ref)) {
    return false;
  }
  *r_distance = pm.distance0 + (t_now - t_ref) / pm.world_per_unit;
  return true;
}

static float sheet_pull_distance(SheetPullModal &pm, const float2 &mval)
{
  const float2 delta2 = mval - pm.start_mval;
  const float scale = (pm.precision ? 0.1f : 1.0f) / std::max(pm.pixels_per_unit, 1.0e-5f);
  if (pm.moving) {
    /* Which of the two directions on the plane the drag goes along, then how far along it. The
     * two are the camera's right and up taken onto the plane, so a drag to the right slides
     * the face to the right on screen. */
    const float along0 = math::dot(delta2, pm.in_plane_screen[0]);
    const float along1 = math::dot(delta2, pm.in_plane_screen[1]);
    if (!pm.move_axis_locked && math::length_squared(delta2) > square_f(3.0f * UI_SCALE_FAC)) {
      pm.move_axis = (fabsf(along0) >= fabsf(along1)) ? 0 : 1;
      pm.move_axis_locked = true;
    }
    return pm.distance0 + (pm.move_axis == 0 ? along0 : along1) * (pm.precision ? 0.1f : 1.0f) /
                              std::max(pm.in_plane_pixels_per_unit[pm.move_axis], 1.0e-5f);
  }
  /* The ray along the normal where the drag is, exactly; the pixel scale only when the view
   * looks down the normal and the ray cannot say. */
  float exact = 0.0f;
  if (sheet_pull_ray_distance(pm, mval, pm.start_mval, &exact)) {
    if (pm.precision) {
      exact = pm.distance0 + 0.1f * (exact - pm.distance0);
    }
    return sheet_pull_snap(pm, exact);
  }
  const float delta = math::dot(delta2, pm.screen_dir);
  return sheet_pull_snap(pm, pm.distance0 + delta * scale);
}

static float3 sheet_pull_axis(const SheetPullModal &pm)
{
  return pm.moving ?
             math::transform_direction(pm.ob->object_to_world(), pm.in_plane[pm.move_axis]) :
             pm.normal * pm.world_per_unit;
}

static bool sheet_pull_point_hit(const SheetPullModal &pm, const float2 mval)
{
  float2 screen;
  const float3 tip = pm.start_co + sheet_pull_axis(pm) * pm.pending;
  return ED_view3d_project_float_global(pm.region, tip, screen, V3D_PROJ_TEST_NOP) ==
             V3D_PROJ_RET_OK &&
         math::distance_squared(screen, mval) <= square_f(11.0f * UI_SCALE_FAC);
}

static void sheet_pull_num_init(const bContext *C, SheetPullModal &pm)
{
  initNumInput(&pm.num, true);
  pm.num.idx_max = 0;
  pm.num.unit_sys = CTX_data_scene(C)->unit.system;
  pm.num.unit_type[0] = B_UNIT_LENGTH;
}

static void sheet_pull_rebase(SheetPullModal &pm, const float2 mval)
{
  pm.start_mval = mval;
  pm.distance0 = pm.pending;
  float2 a, b;
  const float3 axis = sheet_pull_axis(pm);
  if (ED_view3d_project_float_global(pm.region, pm.start_co, a, V3D_PROJ_TEST_NOP) ==
          V3D_PROJ_RET_OK &&
      ED_view3d_project_float_global(pm.region, pm.start_co + axis, b, V3D_PROJ_TEST_NOP) ==
          V3D_PROJ_RET_OK &&
      math::length_squared(b - a) > 1e-8f)
  {
    pm.screen_dir = math::normalize(b - a);
    pm.pixels_per_unit = math::length(b - a);
  }
  else {
    pm.screen_dir = float2(0.0f, -1.0f);
    pm.pixels_per_unit = math::length(axis) /
                         std::max(ED_view3d_pixel_size(pm.rv3d, pm.start_co), 1e-6f);
  }
  if (pm.moving) {
    for (int i = 0; i < 2; i++) {
      const float3 world_axis = math::transform_direction(pm.ob->object_to_world(),
                                                          pm.in_plane[i]);
      if (ED_view3d_project_float_global(pm.region, pm.start_co, a, V3D_PROJ_TEST_NOP) ==
              V3D_PROJ_RET_OK &&
          ED_view3d_project_float_global(
              pm.region, pm.start_co + world_axis, b, V3D_PROJ_TEST_NOP) == V3D_PROJ_RET_OK &&
          math::length_squared(b - a) > 1e-8f)
      {
        pm.in_plane_screen[i] = math::normalize(b - a);
        pm.in_plane_pixels_per_unit[i] = math::length(b - a);
      }
    }
  }
}

static void sheet_pull_draw_pixel(const bContext *C, ARegion *region, void *arg)
{
  const SheetPullModal &pm = *static_cast<const SheetPullModal *>(arg);
  if (region != pm.region || CTX_wm_window(C) != pm.window) {
    return;
  }
  char value[NUM_STR_REP_LEN];
  NumInput display = pm.num;
  if (hasNumInput(&display)) {
    outputNumInput(&display, value, CTX_data_scene(C)->unit);
  }
  else {
    BKE_unit_value_as_string_scaled({value, sizeof(value)}, pm.pending, -4, B_UNIT_LENGTH, CTX_data_scene(C)->unit, true, true);
  }
  std::string label = fmt::format(
      "{}: {}", pm.moving ? IFACE_("Move Face") : IFACE_("Push Face"), value);
  if (!isNumInputValid(&pm.num)) {
    label += fmt::format(" ({})", IFACE_("Invalid input"));
  }
  else if (pm.dirty) {
    label += fmt::format(" ({})", IFACE_("Previewing"));
  }
  else if (!pm.valid) {
    label += fmt::format(" ? {}", pm.why);
  }
  const float3 axis = sheet_pull_axis(pm);
  ed_sheet_fillet_handle_draw(
      C, region, pm.start_co, axis, pm.pending, pm.dragging || pm.hover, label.c_str());
}

static wmOperatorStatus sheet_pull_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  if (const auto status = sheet_node_command_pick(C, op, event, false)) {
    return *status;
  }
  ARegion *region = CTX_wm_region(C);
  RegionView3D *rv3d = CTX_wm_region_view3d(C);
  if (event == nullptr || region == nullptr || rv3d == nullptr) {
    return sheet_pull_exec(C, op);
  }
  const char *err = "Pull face failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err, false) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (!sheet_owner_writable(ob) || ED_curve_sheet_tool_session_active(ob)) {
    BKE_report(
        op->reports, RPT_ERROR, "Finish the current tool and select a writable Sheet owner");
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (BLI_listbase_is_empty(&cu->sheet_faces)) {
    BKE_report(op->reports, RPT_ERROR, "Initialize the Sheet topology before editing a face");
    return OPERATOR_CANCELLED;
  }
  ED_view3d_init_mats_rv3d(ob, rv3d);
  const float2 mval(float(event->mval[0]), float(event->mval[1]));
  /* The face: the one named (the handle on a selected face names it), else the one under the
   * cursor. A drag that starts on a handle starts off the face, so the cursor cannot say. */
  SheetFaceHit hit;
  int named = RNA_struct_property_is_set(op->ptr, "face_id") ? RNA_int_get(op->ptr, "face_id") : 0;
  if (named == 0) {
    int selected = 0;
    for (const CurveSheetFace &face : cu->sheet_faces) {
      if (face.flag & CU_SHEET_FACE_SELECT) {
        named = face.face_id;
        selected++;
      }
    }
    if (selected > 1) {
      BKE_report(op->reports, RPT_ERROR, "Select exactly one face for this command");
      return OPERATOR_CANCELLED;
    }
  }
  if (named != 0) {
    if (!ed_sheet_face_frame(ob, named, hit.co, hit.normal)) {
      BKE_report(op->reports, RPT_ERROR, "The named face is no longer on the sheet");
      return OPERATOR_CANCELLED;
    }
    hit.face_id = named;
  }
  else {
    float ray_orig[3], ray_dir[3];
    ED_view3d_win_to_ray(region, mval, ray_orig, ray_dir);
    if (!ed_sheet_ray_face(ob, ray_orig, ray_dir, &hit)) {
      BKE_report(op->reports, RPT_ERROR, "Point at a sheet face to pull it");
      return OPERATOR_CANCELLED;
    }
  }

  std::string capability_error;
  if (!sheet_query::face_edit_supported(
          *cu, hit.face_id, RNA_boolean_get(op->ptr, "move"), capability_error))
  {
    BKE_report(op->reports, RPT_WARNING, capability_error.c_str());
    return OPERATOR_CANCELLED;
  }
  SheetPullModal *pm = MEM_new<SheetPullModal>(__func__);
  op->customdata = pm;
  pm->op = op;
  pm->ob = ob;
  pm->rv3d = rv3d;
  pm->region_type = region->runtime->type;
  pm->window = CTX_wm_window(C);
  pm->snap = (event->modifier & KM_CTRL) != 0;
  pm->precision = (event->modifier & KM_SHIFT) != 0;
  pm->region = region;
  pm->face_id = hit.face_id;
  pm->start_co = float3(hit.co);
  /* Convert the picked world normal back to a local normal, then transform the actual
   * local pull vector to world space. Under non-uniform scale these are different vectors. */
  const float4x4 to_world = ob->object_to_world();
  const float3 local_normal = math::normalize(
      math::transform_direction(math::transpose(to_world), float3(hit.normal)));
  const float3 world_move = math::transform_direction(to_world, local_normal);
  pm->world_per_unit = std::max(math::length(world_move), 1.0e-8f);
  pm->normal = world_move / pm->world_per_unit;
  pm->start_mval = mval;
  pm->orig = sheet_snapshot(ob);
  if (pm->orig == nullptr) {
    sheet_pull_end(C, op);
    BKE_report(op->reports, RPT_ERROR, "Could not save the sheet before pulling the face");
    return OPERATOR_CANCELLED;
  }
  float2 s0, s1;
  const float3 normal_end = pm->start_co + pm->normal * pm->world_per_unit;
  if (ED_view3d_project_float_global(region, pm->start_co, s0, V3D_PROJ_TEST_NOP) ==
          V3D_PROJ_RET_OK &&
      ED_view3d_project_float_global(region, normal_end, s1, V3D_PROJ_TEST_NOP) ==
          V3D_PROJ_RET_OK &&
      math::length_squared(s1 - s0) > 1.0e-8f)
  {
    pm->screen_dir = math::normalize(s1 - s0);
    pm->pixels_per_unit = math::length(s1 - s0);
  }
  else {
    pm->screen_dir = float2(0.0f, -1.0f);
    pm->pixels_per_unit = pm->world_per_unit /
                          std::max(ED_view3d_pixel_size(rv3d, pm->start_co), 1.0e-6f);
  }
  if (RNA_struct_property_is_set(op->ptr, "distance")) {
    pm->distance = RNA_float_get(op->ptr, "distance");
  }
  else {
    pm->distance = 0.0f;
    RNA_float_set(op->ptr, "distance", pm->distance);
  }
  pm->distance0 = pm->distance;
  pm->pending = pm->distance;
  /* The faces a pull would meet, for the drag to snap onto. A solid only: on an open sheet
   * there is nothing across. */
  if (pm->ob->type == OB_SURF) {
    const Curve *pull_cu = id_cast<const Curve *>(pm->ob->data);
    if (pull_cu->sheet_kind == CU_SHEET_KIND_SOLID) {
      sheet_pull_face_snaps(*pm, pm->snaps);
    }
  }
  RNA_int_set(op->ptr, "face_id", pm->face_id);
  /* A move stays in the face's plane: two directions there that read best on screen, and the
   * drag picks the one it is nearest. A pull has one direction, the normal. */
  pm->moving = RNA_boolean_get(op->ptr, "move");
  if (pm->moving) {
    /* Camera right and up, taken onto the plane: a drag to the right slides the face to the
     * right on screen, which is the direction the user reads as "across". */
    const float3 right(rv3d->viewinv[0][0], rv3d->viewinv[0][1], rv3d->viewinv[0][2]);
    const float3 up(rv3d->viewinv[1][0], rv3d->viewinv[1][1], rv3d->viewinv[1][2]);
    for (int i = 0; i < 2; i++) {
      float3 v = (i == 0) ? right : up;
      const float3 plane_normal(hit.normal);
      v -= plane_normal * math::dot(v, plane_normal);
      if (math::length_squared(v) < 1.0e-8f) {
        /* Looking straight at the plane: either axis of the plane will do. */
        v = math::cross(plane_normal,
                        (i == 0) ? float3(0.0f, 0.0f, 1.0f) : float3(1.0f, 0.0f, 0.0f));
      }
      pm->in_plane[i] = math::normalize(math::transform_direction(math::invert(to_world), v));
      const float3 world_axis = math::transform_direction(to_world, pm->in_plane[i]);
      float2 a, b;
      if (ED_view3d_project_float_global(region, pm->start_co, a, V3D_PROJ_TEST_NOP) ==
              V3D_PROJ_RET_OK &&
          ED_view3d_project_float_global(
              region, pm->start_co + world_axis, b, V3D_PROJ_TEST_NOP) == V3D_PROJ_RET_OK &&
          math::length_squared(b - a) > 1.0e-8f)
      {
        pm->in_plane_screen[i] = math::normalize(b - a);
        pm->in_plane_pixels_per_unit[i] = math::length(b - a);
      }
      else {
        pm->in_plane_screen[i] = (i == 0) ? float2(1.0f, 0.0f) : float2(0.0f, 1.0f);
      }
    }
    pm->move_axis = 0;
    pm->screen_dir = pm->in_plane_screen[0];
  }
  sheet_pull_num_init(C, *pm);
  const bool from_handle = RNA_boolean_get(op->ptr, "from_handle");
  pm->dragging = from_handle && event->type == LEFTMOUSE && event->val == KM_PRESS;
  RNA_boolean_set(op->ptr, "from_handle", false);
  sheet_pull_rebase(*pm, mval);
  pm->navigation = ED_view3d_navigation_init(C, nullptr);
  pm->draw_handle = ED_region_draw_cb_activate(
      pm->region_type, sheet_pull_draw_pixel, pm, REGION_DRAW_POST_PIXEL);
  pm->timer = WM_event_timer_add(CTX_wm_manager(C), pm->window, TIMER, 0.02);
  sheet_pull_sessions.append(pm);
  WM_event_add_modal_handler(C, op);
  if (std::abs(pm->pending) > 1e-8f) {
    sheet_pull_changed(C, op, pm->pending);
  }
  sheet_pull_status(C, op);
  ED_region_tag_redraw(region);
  return OPERATOR_RUNNING_MODAL;
}

static void sheet_pull_cancel(bContext *C, wmOperator *op)
{
  SheetPullModal *pm = static_cast<SheetPullModal *>(op->customdata);
  if (pm != nullptr && pm->orig != nullptr && pm->model_changed) {
    sheet_restore(pm->ob, pm->orig);
    sheet_tag(C, pm->ob);
  }
  sheet_pull_end(C, op);
}

static wmOperatorStatus sheet_pull_confirm(bContext *C, wmOperator *op)
{
  SheetPullModal &pm = *static_cast<SheetPullModal *>(op->customdata);
  if (!isNumInputValid(&pm.num)) {
    BKE_report(op->reports, RPT_WARNING, "Correct or finish the numeric input before confirming");
    return OPERATOR_RUNNING_MODAL;
  }
  if (std::abs(pm.pending) <= 1e-8f) {
    sheet_pull_cancel(C, op);
    return OPERATOR_CANCELLED;
  }
  if (!pm.has_applied || pm.dirty) {
    sheet_pull_apply_modal(C, op);
  }
  if (!pm.valid) {
    BKE_report(op->reports, RPT_WARNING, pm.why);
    return OPERATOR_RUNNING_MODAL;
  }
  sheet_validate(pm.ob, "pull.commit");
  ed_sketch_follow_sheet(C, pm.ob);
  Vector<CurveHistRef> pulled_refs;
  sheet_refs_of_faces(pm.orig, {pm.face_id}, pulled_refs);
  if (!ed_curve_history_replaying()) {
    ed_curve_history_append_sheet_faces(
        C, pm.ob, CU_HIST_SHEET_PULL, pulled_refs, pm.distance, 0.0f, pm.moving ? 1 : 0);
    if (pm.moving) {
      Curve *cu = id_cast<Curve *>(pm.ob->data);
      if (CurveHistStep *step = cu->hist_steps.last()) {
        if (step->type == CU_HIST_SHEET_PULL) {
          copy_v3_v3(step->extrude_dir, pm.in_plane[pm.move_axis]);
        }
      }
    }
  }
  sheet_pull_end(C, op);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_pull_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  SheetPullModal &pm = *static_cast<SheetPullModal *>(op->customdata);
  if (CTX_wm_region(C) != pm.region || CTX_wm_region_view3d(C) != pm.rv3d) {
    sheet_pull_cancel(C, op);
    return OPERATOR_CANCELLED;
  }
  const float2 mval(event->mval[0], event->mval[1]);
  if (event->val == KM_PRESS && event->type == EVT_ESCKEY) {
    sheet_pull_cancel(C, op);
    return OPERATOR_CANCELLED;
  }
  if (event->val == KM_PRESS && ELEM(event->type, EVT_RETKEY, EVT_PADENTER, RIGHTMOUSE)) {
    return sheet_pull_confirm(C, op);
  }
  const float3 tip = pm.start_co + sheet_pull_axis(pm) * pm.pending;
  if (ED_view3d_navigation_do(C, pm.navigation, event, tip)) {
    pm.dragging = false;
    pm.hover = false;
    sheet_pull_rebase(pm, mval);
    ED_region_tag_redraw(pm.region);
    sheet_pull_status(C, op);
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == EVT_TABKEY) {
    if (event->val == KM_PRESS && isNumInputValid(&pm.num)) {
      sheet_pull_num_init(C, pm);
      sheet_pull_rebase(pm, mval);
      sheet_pull_status(C, op);
    }
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->val == KM_PRESS && handleNumInput(C, &pm.num, event)) {
    float distance = pm.pending;
    applyNumInput(&pm.num, &distance);
    pm.dragging = false;
    sheet_pull_changed(C, op, distance);
    return OPERATOR_RUNNING_MODAL;
  }
  switch (event->type) {
    case TIMER:
      if (event->customdata == pm.timer) {
        if (pm.pending != RNA_float_get(op->ptr, "distance")) {
          sheet_pull_changed(C, op, RNA_float_get(op->ptr, "distance"));
        }
        if (pm.dirty && BLI_time_now_seconds() - pm.last_apply >= sheet_pull_apply_seconds) {
          sheet_pull_apply_modal(C, op);
          pm.last_apply = BLI_time_now_seconds();
          ED_region_tag_redraw(pm.region);
        }
      }
      return OPERATOR_RUNNING_MODAL;
    case MOUSEMOVE:
      if (pm.dragging) {
        sheet_pull_changed(C, op, sheet_pull_distance(pm, mval));
      }
      else {
        pm.hover = sheet_pull_point_hit(pm, mval);
        ED_region_tag_redraw(pm.region);
      }
      return OPERATOR_RUNNING_MODAL | OPERATOR_PASS_THROUGH;
    case LEFTMOUSE:
      if (event->val == KM_RELEASE) {
        pm.dragging = false;
      }
      else if (event->val == KM_PRESS && sheet_pull_point_hit(pm, mval)) {
        pm.dragging = true;
        sheet_pull_num_init(C, pm);
        sheet_pull_rebase(pm, mval);
      }
      sheet_pull_status(C, op);
      return OPERATOR_RUNNING_MODAL;
    case EVT_LEFTCTRLKEY:
    case EVT_RIGHTCTRLKEY:
      if (ELEM(event->val, KM_PRESS, KM_RELEASE)) {
        pm.snap = event->val == KM_PRESS;
        sheet_pull_rebase(pm, mval);
        sheet_pull_status(C, op);
      }
      return OPERATOR_RUNNING_MODAL;
    case EVT_LEFTSHIFTKEY:
    case EVT_RIGHTSHIFTKEY:
      if (ELEM(event->val, KM_PRESS, KM_RELEASE)) {
        pm.precision = event->val == KM_PRESS;
        sheet_pull_rebase(pm, mval);
        sheet_pull_status(C, op);
      }
      return OPERATOR_RUNNING_MODAL;
    default:
      return OPERATOR_RUNNING_MODAL;
  }
}

/** \} */
