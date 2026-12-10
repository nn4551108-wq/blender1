/* Selection modes, window and crossing boxes, chain picks, G / R / S on the selection and the
 * transform gizmo of the sketch session. Included in editcurve_sketch_session.inc. */

/* Defined further down in editcurve_sketch_session.inc. */
static bool sketch_constrain_poll(bContext *C);

/* -------------------------------------------------------------------- */
/** \name Selection modes
 *
 * Points, curves and regions can be picked in any mix, as the selection filters of and
 * the vertex, edge and face modes of. The mode and the gizmo switch live on the window
 * manager as `sketch_select_mode` and `sketch_gizmo_off`, so the menu shows them as check boxes.
 * \{ */

static int session_wm_int(const bContext *C, const char *name, int fallback)
{
  wmWindowManager *wm = CTX_wm_manager(C);
  IDProperty *props = (wm != nullptr) ? IDP_GetProperties(&wm->id) : nullptr;
  const IDProperty *prop = (props != nullptr) ? IDP_GetPropertyFromGroup(props, name) : nullptr;
  return (prop != nullptr && prop->type == IDP_INT) ? IDP_int_get(prop) : fallback;
}

static void session_wm_int_set(bContext *C, const char *name, int value)
{
  wmWindowManager *wm = CTX_wm_manager(C);
  if (wm == nullptr) {
    return;
  }
  IDProperty *props = IDP_EnsureProperties(&wm->id);
  IDProperty *prop = IDP_GetPropertyFromGroup(props, name);
  if (prop != nullptr && prop->type != IDP_INT) {
    IDP_FreeFromGroup(props, prop);
    prop = nullptr;
  }
  if (prop == nullptr) {
    IDP_AddToGroup(props, bke::idprop::create(name, value).release());
    return;
  }
  IDP_int_set(prop, value);
}

static int session_select_mode(const bContext *C)
{
  const int mode = session_wm_int(C, "sketch_select_mode", SKETCH_SEL_ALL) & SKETCH_SEL_ALL;
  return (mode != 0) ? mode : SKETCH_SEL_ALL;
}

static const char *session_select_mode_text(int mode)
{
  switch (mode) {
    case SKETCH_SEL_POINT:
      return "只选点";
    case SKETCH_SEL_CURVE:
      return "只选线";
    case SKETCH_SEL_REGION:
      return "只选面（闭合区域）";
    case SKETCH_SEL_POINT | SKETCH_SEL_CURVE:
      return "选点和线";
    case SKETCH_SEL_POINT | SKETCH_SEL_REGION:
      return "选点和面";
    case SKETCH_SEL_CURVE | SKETCH_SEL_REGION:
      return "选线和面";
    default:
      return "点、线、面都能选";
  }
}

/** Alt+1/2/3 picks one kind, with Shift it adds or removes that kind. */
static void session_select_mode_key(bContext *C, SketchSession *session, int bit, bool extend)
{
  int mode = session_select_mode(C);
  if (!extend) {
    mode = (mode == bit) ? SKETCH_SEL_ALL : bit;
  }
  else {
    mode ^= bit;
    if (mode == 0) {
      mode = bit;
    }
  }
  session_wm_int_set(C, "sketch_select_mode", mode);
  char note[256];
  SNPRINTF(note, "选择模式：%s。Alt+1 点 · Alt+2 线 · Alt+3 面，Shift 加减", session_select_mode_text(mode));
  session_note(session, note);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Window and crossing boxes, chains
 * \{ */

/** Points along a curve in sketch XY, dense enough for a box test. */
static void session_entity_samples(const Sketch *sk, const SketchEntity &e, Vector<float2> &r)
{
  r.clear();
  auto co = [&](int p) { return float2(sk->points[p].co[0], sk->points[p].co[1]); };
  if (e.type == SKETCH_ENT_POINT && session_idx_ok(sk, e.p0)) {
    r.append(co(e.p0));
  }
  else if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1)) {
    r.append(co(e.p0));
    r.append(co(e.p1));
  }
  else if (e.type == SKETCH_ENT_ARC && session_idx_ok(sk, e.p0)) {
    const float2 c = co(e.p0);
    const bool full = e.p1 < 0 || !session_idx_ok(sk, e.p1);
    const float a0 = full ? 0.0f : std::atan2(sk->points[e.p1].co[1] - c.y, sk->points[e.p1].co[0] - c.x);
    const float sweep = full ? 6.2831853f : e.sweep;
    const int n = full ? 48 : std::max(4, int(std::fabs(sweep) / 0.13f));
    for (int k = 0; k <= n; k++) {
      const float a = a0 + sweep * float(k) / float(n);
      r.append(c + float2(std::cos(a), std::sin(a)) * e.radius);
    }
  }
  else if (e.type == SKETCH_ENT_ELLIPSE && session_idx_ok(sk, e.p0)) {
    const float rot = session_ellipse_rot(e);
    for (int k = 0; k <= 48; k++) {
      float q[2];
      session_ellipse_at(sk->points[e.p0].co, e.radius, e.sweep, rot, 6.2831853f * float(k) / 48.0f, q);
      r.append(float2(q[0], q[1]));
    }
  }
  else if (e.type == SKETCH_ENT_SPLINE && session_spline_ok(sk, e)) {
    for (int k = 0; k <= 48; k++) {
      float q[2];
      session_spline_eval(sk, e, float(k) / 48.0f, q);
      r.append(float2(q[0], q[1]));
    }
  }
}

/** Whole polyline in the screen rectangle (window), or touching it (crossing). */
static bool session_box_takes(const ARegion *region, const Sketch *sk, Span<float2> xy, const rctf &rect, bool crossing)
{
  if (xy.is_empty()) {
    return false;
  }
  Vector<float2> px;
  for (const float2 &p : xy) {
    float w[3], s[2];
    session_local_to_world(sk, p.x, p.y, 0.0f, w);
    if (ED_view3d_project_float_global(region, w, s, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK) {
      return false;
    }
    px.append(float2(s[0], s[1]));
  }
  for (const float2 &s : px) {
    const bool inside = BLI_rctf_isect_pt(&rect, s.x, s.y);
    if (crossing && inside) {
      return true;
    }
    if (!crossing && !inside) {
      return false;
    }
  }
  if (!crossing) {
    return true;
  }
  for (int i = 0; i + 1 < int(px.size()); i++) {
    if (BLI_rctf_isect_segment(&rect, px[i], px[i + 1])) {
      return true;
    }
  }
  return false;
}

/** The point entity of \a point, made as a construction point when it has none. */
static int session_point_pick_entity(Sketch *sk, int point)
{
  for (int i = 0; i < sk->entities_num; i++) {
    if (sk->entities[i].type == SKETCH_ENT_POINT && sk->entities[i].p0 == point) {
      return i;
    }
  }
  return session_point_entity(sk, point);
}

/**
 * Box selection: dragged left to right only takes what lies wholly inside (window), right to left
 * whatever it touches (crossing). Points, curves and regions by mode.
 * \return The number of things picked.
 */
static int session_box_select(bContext *C, SketchSession *session, Sketch *sk, const rctf &rect, bool crossing)
{
  const int mode = session_select_mode(C);
  const ARegion *region = session->region;
  int picked = 0;
  Vector<float2> samples;
  const int ent_n = sk->entities_num;
  if (mode & SKETCH_SEL_CURVE) {
    for (int i = 0; i < ent_n; i++) {
      const SketchEntity &e = sk->entities[i];
      if (!session_ent_pickable(e) || e.type == SKETCH_ENT_POINT) {
        continue;
      }
      session_entity_samples(sk, e, samples);
      if (session_box_takes(region, sk, samples, rect, crossing) && !session->sel.contains(i)) {
        session->sel.append(i);
        picked++;
      }
    }
  }
  if (mode & SKETCH_SEL_POINT) {
    Set<int> seen;
    Vector<int> pts;
    const Vector<bool> hidden = session_points_hidden(sk, session->hide_cvs);
    for (int i = 0; i < ent_n; i++) {
      const SketchEntity e = sk->entities[i];
      if (e.flag & (SKETCH_ENT_REFERENCE | SKETCH_ENT_DERIVED | SKETCH_ENT_HIDDEN)) {
        continue;
      }
      session_ent_points(sk, e, pts);
      for (const int p : pts) {
        if (seen.contains(p) || (sk->points[p].flag & SKETCH_POINT_REF) || hidden[p] ||
            session_point_is_inner_control(sk, p))
        {
          continue;
        }
        seen.add(p);
        const float2 at(sk->points[p].co[0], sk->points[p].co[1]);
        if (session_box_takes(region, sk, Span<float2>(&at, 1), rect, false)) {
          const int pent = session_point_pick_entity(sk, p);
          if (!session->sel.contains(pent)) {
            session->sel.append(pent);
            picked++;
          }
        }
      }
    }
  }
  if (mode & SKETCH_SEL_REGION) {
    SketchRegions *regions = BKE_sketch_regions_new(sk);
    if (regions != nullptr) {
      static float xy[512][2];
      for (int r = 0; r < regions->region_num; r++) {
        const int n = BKE_sketch_region_sample(sk, regions, r, xy, 512);
        Vector<float2> loop;
        for (int k = 0; k < n; k++) {
          loop.append(float2(xy[k][0], xy[k][1]));
        }
        if (!loop.is_empty()) {
          loop.append(loop.first());
        }
        if (session_box_takes(region, sk, loop, rect, crossing) &&
            !BKE_sketch_region_is_picked(sk, regions, r))
        {
          BKE_sketch_region_pick(sk, regions, r, SKETCH_PICK_ADD);
          picked++;
        }
      }
      BKE_sketch_regions_free(regions);
    }
  }
  return picked;
}

/** The two ends of a curve, as point indexes. Splines end on their first and last controls;
 * elliptical arcs and conics take part too (round 4, C6). */
static bool session_chain_ends(const Sketch *sk, const SketchEntity &e, int &r_a, int &r_b)
{
  if (ELEM(e.type, SKETCH_ENT_LINE, SKETCH_ENT_CONIC)) {
    r_a = e.p0;
    r_b = e.p1;
  }
  else if (ELEM(e.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE) && e.p1 >= 0 && e.p2 >= 0) {
    r_a = e.p1;
    r_b = e.p2;
  }
  else if (e.type == SKETCH_ENT_SPLINE && session_spline_ok(sk, e)) {
    r_a = sk->extra_pts[e.p0];
    r_b = sk->extra_pts[e.p0 + e.p1 - 1];
  }
  else {
    return false;
  }
  return session_idx_ok(sk, r_a) && session_idx_ok(sk, r_b);
}

/** Double click: the curve and every curve joined to it end to end. */
static int session_select_chain(SketchSession *session, const Sketch *sk, int ent, bool extend)
{
  if (ent < 0 || ent >= sk->entities_num) {
    return 0;
  }
  const bool construction = (sk->entities[ent].flag & SKETCH_ENT_CONSTRUCTION) != 0;
  auto same = [&](int p, int q) {
    return p == q || len_v2v2(sk->points[p].co, sk->points[q].co) < 1.0e-5f;
  };
  Vector<int> chain = {ent};
  Vector<int> todo = {ent};
  while (!todo.is_empty()) {
    const int cur = todo.pop_last();
    int a, b;
    if (!session_chain_ends(sk, sk->entities[cur], a, b)) {
      continue;
    }
    for (int i = 0; i < sk->entities_num; i++) {
      const SketchEntity &e = sk->entities[i];
      int c, d;
      if (chain.contains(i) || !session_ent_pickable(e) ||
          ((e.flag & SKETCH_ENT_CONSTRUCTION) != 0) != construction ||
          !session_chain_ends(sk, e, c, d))
      {
        continue;
      }
      if (same(a, c) || same(a, d) || same(b, c) || same(b, d)) {
        chain.append(i);
        todo.append(i);
      }
    }
  }
  if (!extend) {
    session->sel.clear();
  }
  for (const int i : chain) {
    session->sel.append_non_duplicates(i);
  }
  return int(chain.size());
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name G / R / S on the selection
 *
 * The picked points are put where the transform takes them and held there while the sketch is
 * solved, so connected curves follow and constraints stay. What the constraints cannot follow
 * stays at the last place that solved, as a drag does.
 * \{ */

/**
 * The curves and points G, R and S act on: the picks, the curves around picked regions, and the
 * construction pieces that only hang on those (rim points, ellipse axes, through points). With
 * \a fallback, the curve under the cursor or the current one when nothing is picked.
 */
static void session_xform_entities(const SketchSession *session, const Sketch *sk, bool fallback, Vector<int> &r_ents)
{
  r_ents.clear();
  auto ok = [&](int ent) {
    return ent >= 0 && ent < sk->entities_num &&
           !(sk->entities[ent].flag & (SKETCH_ENT_REFERENCE | SKETCH_ENT_DERIVED));
  };
  for (const int ent : session->sel) {
    if (ok(ent)) {
      r_ents.append_non_duplicates(ent);
    }
  }
  if (sk->region_picks_num > 0) {
    SketchRegions *regions = BKE_sketch_regions_new(sk);
    if (regions != nullptr) {
      int picked[64];
      const int picked_num = BKE_sketch_region_picked(sk, regions, picked, 64);
      for (int k = 0; k < picked_num; k++) {
        const int r = picked[k];
        for (int l = regions->region_loops[r]; l < regions->region_loops[r + 1]; l++) {
          for (int s = regions->loop_spans[l]; s < regions->loop_spans[l + 1]; s++) {
            if (ok(regions->spans[s].entity)) {
              r_ents.append_non_duplicates(regions->spans[s].entity);
            }
          }
        }
      }
      BKE_sketch_regions_free(regions);
    }
  }
  if (r_ents.is_empty() && fallback) {
    for (const int ent : {session->hover_ent, session->active_line, session->active_circle}) {
      if (ok(ent) && session_ent_pickable(sk->entities[ent])) {
        r_ents.append(ent);
        break;
      }
    }
  }
  if (r_ents.is_empty()) {
    return;
  }
  /* Construction pieces whose constraints only reach into the set, or whose points all belong to
   * it, go along: otherwise a moved circle would be held back by its rim point. */
  Set<int> pts;
  Vector<int> tmp;
  auto add_points = [&](int ent) {
    session_ent_points(sk, sk->entities[ent], tmp);
    for (const int p : tmp) {
      pts.add(p);
    }
  };
  for (const int ent : r_ents) {
    add_points(ent);
  }
  for (int pass = 0; pass < 2; pass++) {
    for (int i = 0; i < sk->entities_num; i++) {
      const SketchEntity &e = sk->entities[i];
      if (r_ents.contains(i) || !ok(i) || !(e.flag & SKETCH_ENT_CONSTRUCTION)) {
        continue;
      }
      session_ent_points(sk, e, tmp);
      bool all_in = !tmp.is_empty();
      for (const int p : tmp) {
        all_in = all_in && pts.contains(p);
      }
      bool touches = false;
      bool only_in = true;
      for (int c = 0; c < sk->constraints_num && only_in; c++) {
        const SketchConstraint &con = sk->constraints[c];
        const int other = (con.entity_a == i) ? con.entity_b : (con.entity_b == i) ? con.entity_a : -2;
        if (other == -2 || other == -1 || other == i) {
          continue;
        }
        if (r_ents.contains(other)) {
          touches = true;
        }
        else {
          only_in = false;
        }
      }
      if (all_in || (touches && only_in)) {
        r_ents.append(i);
        add_points(i);
      }
    }
  }
}

static bool session_xform_can_start(const SketchSession *session, const Sketch *sk)
{
  if (session->tool != SKETCH_TOOL_SELECT || session->phase != 0 || sk == nullptr) {
    return false;
  }
  Vector<int> ents;
  session_xform_entities(session, sk, false, ents);
  return !ents.is_empty();
}

/** Middle of the bounds of what \a ents draw. */
static bool session_xform_pivot(const Sketch *sk, Span<int> ents, float r_pivot[2])
{
  float lo[2] = {FLT_MAX, FLT_MAX}, hi[2] = {-FLT_MAX, -FLT_MAX};
  Vector<float2> samples;
  bool any = false;
  for (const int ent : ents) {
    const SketchEntity &e = sk->entities[ent];
    if ((e.flag & SKETCH_ENT_CONSTRUCTION) && e.type != SKETCH_ENT_POINT && ents.size() > 1) {
      continue;
    }
    session_entity_samples(sk, e, samples);
    for (const float2 &p : samples) {
      lo[0] = std::min(lo[0], p.x);
      lo[1] = std::min(lo[1], p.y);
      hi[0] = std::max(hi[0], p.x);
      hi[1] = std::max(hi[1], p.y);
      any = true;
    }
  }
  if (!any) {
    return false;
  }
  r_pivot[0] = 0.5f * (lo[0] + hi[0]);
  r_pivot[1] = 0.5f * (lo[1] + hi[1]);
  return true;
}

static void session_xform_clear(SketchSession *session)
{
  session->xf_mode = 0;
  session->xf_axis = 0;
  session->xf_drag = false;
  session->xf_blocked = false;
  session->xf_angle = 0.0f;
  session->xf_ents.clear();
  session->xf_pts.clear();
  session->xf_orig.clear();
  session->xf_shape.clear();
  session->xf_cons.clear();
  session->xf_cons_orig.clear();
  session->xf_orient.clear();
  session->xf_picks.clear();
}

static const char *session_xform_name(int mode)
{
  return mode == SKETCH_XF_ROTATE ? "旋转" : mode == SKETCH_XF_SCALE ? "缩放" : "移动";
}

/**
 * Start G, R or S at \a xy on the sketch plane. \a fallback lets G take the curve under the cursor
 * when nothing is picked. \return False when there is nothing to transform.
 */
static bool session_xform_begin(SketchSession *session, Sketch *sk, int mode, const float xy[2], bool fallback)
{
  Vector<int> ents;
  session_xform_entities(session, sk, fallback, ents);
  if (ents.is_empty()) {
    return false;
  }
  float pivot[2];
  if (!session_xform_pivot(sk, ents, pivot)) {
    return false;
  }
  session_xform_clear(session);
  session->xf_ents = ents;
  Vector<int> tmp;
  for (const int ent : ents) {
    const SketchEntity &e = sk->entities[ent];
    session_ent_points(sk, e, tmp);
    for (const int p : tmp) {
      /* A fixed point is not carried along. */
      if (session_point_held(sk->points[p]) || session->xf_pts.contains(p)) {
        continue;
      }
      session->xf_pts.append(p);
      session->xf_orig.append(float2(sk->points[p].co[0], sk->points[p].co[1]));
    }
    session->xf_shape.append(float3(e.radius, e.sweep, e.type == SKETCH_ENT_ELLIPSE ? session_ellipse_rot(e) : 0.0f));
  }
  if (session->xf_pts.is_empty()) {
    return false;
  }
  auto inside =[&](int ent) { return ent == -1 || ents.contains(ent); };
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.flag & SKETCH_CONS_REFERENCE) {
      continue;
    }
    const bool all_in = inside(c.entity_a) && inside(c.entity_b) &&
                        (!BKE_sketch_constraint_pad_entity(c) || inside(c._pad));
    /* Sizes scale with S. */
    if (all_in && ELEM(c.type, SKETCH_CONS_DISTANCE, SKETCH_CONS_OFFSET, SKETCH_CONS_CURVATURE)) {
      session->xf_cons.append(i);
      session->xf_cons_orig.append(c.value);
    }
    /* Directions measured from the sketch axes turn with R. */
    const int type_a = sk->entities[c.entity_a].type;
    if (ents.contains(c.entity_a) &&
        ((type_a == SKETCH_ENT_LINE && ELEM(c.type, SKETCH_CONS_HORIZONTAL, SKETCH_CONS_VERTICAL)) ||
         (c.type == SKETCH_CONS_ANGLE && c.entity_b < 0 && ELEM(type_a, SKETCH_ENT_LINE, SKETCH_ENT_SPLINE))))
    {
      session->xf_orient.append(int2(i, c.flag));
      if (c.type == SKETCH_CONS_ANGLE) {
        session->xf_cons.append(i);
        session->xf_cons_orig.append(c.value);
      }
    }
  }
  for (int k = 0; k < sk->region_picks_num; k++) {
    session->xf_picks.append(float2(sk->region_picks[k * 3], sk->region_picks[k * 3 + 1]));
  }
  session->xf_mode = mode;
  copy_v2_v2(session->xf_pivot, pivot);
  copy_v2_v2(session->xf_start, xy);
  copy_v2_v2(session->xf_last, xy);
  session->phase = SKETCH_PHASE_XFORM;
  session_num_reset(session);
  session->num.val_flag[0] = (mode == SKETCH_XF_SCALE) ? (NUM_NO_ZERO | NUM_NO_NEGATIVE) : 0;
  return true;
}

/** The transform at the cursor \a xy, or from the typed number. */
static void session_xform_params(SketchSession *session, const float xy[2], bool steps, float2 &r_move, float &r_angle, float &r_scale)
{
  r_move = float2(0.0f);
  r_angle = 0.0f;
  r_scale = 1.0f;
  const float2 pivot(session->xf_pivot[0], session->xf_pivot[1]);
  const float2 start(session->xf_start[0], session->xf_start[1]);
  const float2 cur(xy[0], xy[1]);
  float typed = 0.0f;
  const bool has_typed = hasNumInput(&session->num) && applyNumInput(&session->num, &typed);
  if (session->xf_mode == SKETCH_XF_MOVE) {
    float2 d = cur - start;
    if (session->xf_axis == 1) {
      d.y = 0.0f;
    }
    else if (session->xf_axis == 2) {
      d.x = 0.0f;
    }
    if (has_typed) {
      float2 dir = (session->xf_axis == 1) ? float2(1.0f, 0.0f) :
                   (session->xf_axis == 2) ? float2(0.0f, 1.0f) :
                                             d;
      const float len = math::length(dir);
      dir = (len > 1.0e-8f) ? dir / len : float2(1.0f, 0.0f);
      d = dir * typed;
    }
    else if (steps) {
      const float step = std::max(session->grid_step, 1.0e-4f);
      d.x = std::round(d.x / step) * step;
      d.y = std::round(d.y / step) * step;
    }
    r_move = d;
  }
  else if (session->xf_mode == SKETCH_XF_ROTATE) {
    /* Accumulated, so turns past half a circle keep their sign. */
    const float2 a = start - pivot;
    const float2 b = cur - pivot;
    if (math::length(a) > 1.0e-8f && math::length(b) > 1.0e-8f) {
      const float now = std::atan2(a.x * b.y - a.y * b.x, a.x * b.x + a.y * b.y);
      float delta = now - session->xf_angle_raw;
      while (delta > float(M_PI)) {
        delta -= float(2.0 * M_PI);
      }
      while (delta < -float(M_PI)) {
        delta += float(2.0 * M_PI);
      }
      session->xf_angle_raw += delta;
    }
    r_angle = session->xf_angle_raw;
    if (has_typed) {
      r_angle = DEG2RADF(typed);
    }
    else if (steps) {
      const float step = DEG2RADF(15.0f);
      r_angle = std::round(r_angle / step) * step;
    }
  }
  else {
    const float a = math::length(start - pivot);
    const float b = math::length(cur - pivot);
    r_scale = (a > 1.0e-8f) ? b / a : 1.0f;
    if (has_typed) {
      r_scale = typed;
    }
    else if (steps) {
      r_scale = std::max(0.1f, std::round(r_scale * 10.0f) / 10.0f);
    }
    r_scale = std::max(r_scale, 1.0e-4f);
  }
}

/** Put the picked points where the transform at \a xy takes them and solve around them. */
static void session_xform_update(bContext *C, SketchSession *session, Sketch *sk, const float xy[2], bool steps)
{
  if (session->xf_pts.is_empty()) {
    return;
  }
  copy_v2_v2(session->xf_last, xy);
  float2 move;
  float angle, scale;
  session_xform_params(session, xy, steps, move, angle, scale);
  session->xf_angle = angle;
  session->xf_scale = scale;
  copy_v2_v2(session->xf_move, move);
  const float2 pivot(session->xf_pivot[0], session->xf_pivot[1]);
  const float cs = std::cos(angle), sn = std::sin(angle);
  auto map = [&](const float2 &p) {
    if (session->xf_mode == SKETCH_XF_MOVE) {
      return p + move;
    }
    const float2 d = p - pivot;
    if (session->xf_mode == SKETCH_XF_ROTATE) {
      return pivot + float2(d.x * cs - d.y * sn, d.x * sn + d.y * cs);
    }
    return pivot + d * scale;
  };
  Sketch *before = session_sketch(session->ob);
  Vector<int> flags;
  for (const int i : session->xf_pts.index_range()) {
    const int p = session->xf_pts[i];
    flags.append(sk->points[p].flag);
    const float2 q = map(session->xf_orig[i]);
    sk->points[p].co[0] = q.x;
    sk->points[p].co[1] = q.y;
    sk->points[p].flag |= SKETCH_POINT_FIXED;
  }
  for (const int k : session->xf_ents.index_range()) {
    SketchEntity &e = sk->entities[session->xf_ents[k]];
    const float3 &shape = session->xf_shape[k];
    if (session->xf_mode == SKETCH_XF_SCALE && ELEM(e.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE)) {
      e.radius = shape.x * scale;
      if (e.type == SKETCH_ENT_ELLIPSE) {
        e.sweep = shape.y * scale;
      }
    }
    if (session->xf_mode == SKETCH_XF_ROTATE && e.type == SKETCH_ENT_ELLIPSE) {
      session_ellipse_set_rot(e, shape.z + angle);
    }
  }
  for (const int k : session->xf_cons.index_range()) {
    SketchConstraint &c = sk->constraints[session->xf_cons[k]];
    const float v = session->xf_cons_orig[k];
    if (c.type == SKETCH_CONS_ANGLE) {
      c.value = (session->xf_mode == SKETCH_XF_ROTATE) ? v + angle : v;
    }
    else if (c.type == SKETCH_CONS_CURVATURE) {
      c.value = (session->xf_mode == SKETCH_XF_SCALE) ? v / scale : v;
    }
    else {
      c.value = (session->xf_mode == SKETCH_XF_SCALE) ? v * scale : v;
    }
  }
  /* Horizontal and vertical would hold a turned line back: off while turning, see the end. */
  for (const int2 &o : session->xf_orient) {
    SketchConstraint &c = sk->constraints[o.x];
    if (c.type != SKETCH_CONS_ANGLE) {
      c.flag = (session->xf_mode == SKETCH_XF_ROTATE) ? (o.y | SKETCH_CONS_REFERENCE) : o.y;
    }
  }
  for (int k = 0; k < sk->region_picks_num && k < int(session->xf_picks.size()); k++) {
    const float2 q = map(session->xf_picks[k]);
    sk->region_picks[k * 3] = q.x;
    sk->region_picks[k * 3 + 1] = q.y;
  }
  const bool ok = session_solve_held(C, session, sk);
  for (const int i : session->xf_pts.index_range()) {
    sk->points[session->xf_pts[i]].flag = flags[i];
  }
  if (!ok && before != nullptr && before->constraints_num == sk->constraints_num) {
    /* The geometry went back to the last place that solved: so do the sizes. */
    for (const int c : session->xf_cons) {
      sk->constraints[c].value = before->constraints[c].value;
    }
    if (before->region_picks_num == sk->region_picks_num) {
      for (int k = 0; k < sk->region_picks_num * 3; k++) {
        sk->region_picks[k] = before->region_picks[k];
      }
    }
  }
  session->xf_blocked = !ok;
  BKE_sketch_write_id(static_cast<ID *>(session->ob->data), sk);
  if (before != nullptr) {
    BKE_sketch_free(before);
  }
}

/**
 * After a turn: horizontal and vertical come back where the angle is a multiple of 90 degrees
 * (swapped at odd ones). Otherwise they become parallel or perpendicular to the first of them,
 * so a turned rectangle stays a rectangle.
 */
static void session_xform_settle_orientation(SketchSession *session, Sketch *sk)
{
  Vector<int2> hv;
  for (const int2 &o : session->xf_orient) {
    if (o.x < sk->constraints_num && sk->constraints[o.x].type != SKETCH_CONS_ANGLE) {
      hv.append(o);
    }
  }
  if (hv.is_empty()) {
    return;
  }
  const float quarter = float(M_PI_2);
  const float turns = session->xf_angle / quarter;
  const float k = std::round(turns);
  if (session->xf_mode != SKETCH_XF_ROTATE || std::fabs(turns - k) < 1.0e-4f) {
    const bool swap = session->xf_mode == SKETCH_XF_ROTATE && (int(std::fabs(k)) % 2) == 1;
    for (const int2 &o : hv) {
      SketchConstraint &c = sk->constraints[o.x];
      c.flag = o.y;
      if (swap) {
        c.type = (c.type == SKETCH_CONS_HORIZONTAL) ? SKETCH_CONS_VERTICAL : SKETCH_CONS_HORIZONTAL;
      }
    }
    return;
  }
  const SketchConstraint base = sk->constraints[hv[0].x];
  Vector<int2> relations;
  for (int k2 = 1; k2 < int(hv.size()); k2++) {
    const SketchConstraint &c = sk->constraints[hv[k2].x];
    if (c.entity_a == base.entity_a) {
      continue;
    }
    relations.append(int2(c.entity_a, c.type == base.type ? SKETCH_CONS_PARALLEL : SKETCH_CONS_PERPENDICULAR));
  }
  Vector<int> gone;
  for (const int2 &o : hv) {
    gone.append(o.x);
  }
  std::sort(gone.begin(), gone.end());
  for (int i = int(gone.size()) - 1; i >= 0; i--) {
    session_delete_constraint(sk, gone[i]);
  }
  for (const int2 &r : relations) {
    session_add_constraint(sk, r.y, base.entity_a, r.x, 0, 0, 0.0f, nullptr);
  }
}

static void session_xform_note(bContext *C, SketchSession *session)
{
  char value[64];
  if (hasNumInput(&session->num)) {
    char typed[NUM_STR_REP_LEN];
    outputNumInput(&session->num, typed, CTX_data_scene(C)->unit);
    SNPRINTF(value, "输入 %s", typed);
  }
  else if (session->xf_mode == SKETCH_XF_ROTATE) {
    SNPRINTF(value, "%.2f°", double(RAD2DEGF(session->xf_angle)));
  }
  else if (session->xf_mode == SKETCH_XF_SCALE) {
    SNPRINTF(value, "×%.3f", double(session->xf_scale));
  }
  else {
    SNPRINTF(value, "%.4g, %.4g", double(session->xf_move[0]), double(session->xf_move[1]));
  }
  const char *axis = session->xf_axis == 1 ? "  沿 X" : session->xf_axis == 2 ? "  沿 Y" : "";
  SNPRINTF(session->status,
           "%s %s%s%s。打数字指定，%sCtrl 分档，左键或回车确定，右键或 Esc 取消",
           session_xform_name(session->xf_mode),
           value,
           axis,
           session->xf_blocked ? "（被约束挡住，停在能解的位置）" : "",
           session->xf_mode == SKETCH_XF_MOVE ? "X / Y 锁轴，" : "");
  session->keep_status = true;
}

static void session_xform_finish(bContext *C, SketchSession *session, Sketch *sk)
{
  session_xform_settle_orientation(session, sk);
  const int mode = session->xf_mode;
  const bool blocked = session->xf_blocked;
  session_solve(C, session, sk, true);
  session_xform_clear(session);
  session_reset_stroke_state(session);
  char note[256];
  SNPRINTF(note,
           "已%s%s。Ctrl+Z 撤销",
           session_xform_name(mode),
           blocked ? "（有约束挡住，只走到了能解的位置）" : "");
  session_note(session, note);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Transform gizmo
 *
 * Drawn at the pivot of the selection with the select tool: X and Y arrows move along the
 * sketch axes, the square in the middle moves freely, the ring turns and the corner square scales.
 * \{ */

enum {
  SKETCH_GZ_NONE = 0,
  SKETCH_GZ_FREE = 1,
  SKETCH_GZ_X = 2,
  SKETCH_GZ_Y = 3,
  SKETCH_GZ_ROTATE = 4,
  SKETCH_GZ_SCALE = 5,
};

struct SketchGizmoGeom {
  float2 center;
  /** Screen directions of the sketch X and Y axes. */
  float2 dx, dy;
  float arrow, ring, box, scale_at;
};

static bool session_gizmo_enabled(const bContext *C, const SketchSession *session)
{
  if (session->tool != SKETCH_TOOL_SELECT || session_wm_int(C, "sketch_gizmo_off", 0) != 0) {
    return false;
  }
  const View3D *v3d = CTX_wm_view3d(C);
  if (v3d == nullptr && session->area != nullptr && session->area->spacetype == SPACE_VIEW3D) {
    v3d = reinterpret_cast<const View3D *>(session->area->spacedata.first());
  }
  return v3d == nullptr || !(v3d->gizmo_flag & V3D_GIZMO_HIDE);
}

/** Where the gizmo sits on screen, for drawing and for hits. */
static bool session_gizmo_geom(const SketchSession *session, const Sketch *sk, SketchGizmoGeom &r)
{
  if (session->region == nullptr) {
    return false;
  }
  float pivot[2];
  if (session->phase == SKETCH_PHASE_XFORM) {
    /* Follows what it moves. */
    pivot[0] = session->xf_pivot[0] + (session->xf_mode == SKETCH_XF_MOVE ? session->xf_move[0] : 0.0f);
    pivot[1] = session->xf_pivot[1] + (session->xf_mode == SKETCH_XF_MOVE ? session->xf_move[1] : 0.0f);
  }
  else if (session->phase == 0) {
    Vector<int> ents;
    session_xform_entities(session, sk, false, ents);
    if (ents.is_empty() || !session_xform_pivot(sk, ents, pivot)) {
      return false;
    }
  }
  else {
    return false;
  }
  float w[3], wx[3], wy[3], s[2], sx[2], sy[2];
  RegionView3D *rv3d = static_cast<RegionView3D *>(session->region->regiondata);
  session_local_to_world(sk, pivot[0], pivot[1], 0.0f, w);
  const float unit = (rv3d != nullptr) ? ED_view3d_pixel_size(rv3d, w) * 40.0f : 0.1f;
  session_local_to_world(sk, pivot[0] + unit, pivot[1], 0.0f, wx);
  session_local_to_world(sk, pivot[0], pivot[1] + unit, 0.0f, wy);
  if (ED_view3d_project_float_global(session->region, w, s, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK ||
      ED_view3d_project_float_global(session->region, wx, sx, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK ||
      ED_view3d_project_float_global(session->region, wy, sy, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK)
  {
    return false;
  }
  r.center = float2(s[0], s[1]);
  r.dx = float2(sx[0], sx[1]) - r.center;
  r.dy = float2(sy[0], sy[1]) - r.center;
  if (math::length(r.dx) < 1.0e-3f || math::length(r.dy) < 1.0e-3f) {
    return false;
  }
  r.dx = math::normalize(r.dx);
  r.dy = math::normalize(r.dy);
  const float ui = UI_SCALE_FAC;
  r.arrow = 78.0f * ui;
  r.ring = 104.0f * ui;
  r.box = 7.0f * ui;
  r.scale_at = 52.0f * ui;
  return true;
}

static float session_seg_gap_px(const float2 &a, const float2 &b, const float2 &p)
{
  const float2 ab = b - a;
  const float l2 = math::dot(ab, ab);
  const float t = (l2 > 1.0e-6f) ? std::clamp(math::dot(p - a, ab) / l2, 0.0f, 1.0f) : 0.0f;
  return math::length(a + ab * t - p);
}

/** The part of the gizmo under the screen point \a mval. */
static int session_gizmo_part(const SketchGizmoGeom &g, const float2 &mval)
{
  const float ui = UI_SCALE_FAC;
  const float2 d = mval - g.center;
  if (std::fabs(d.x) <= g.box + 4.0f * ui && std::fabs(d.y) <= g.box + 4.0f * ui) {
    return SKETCH_GZ_FREE;
  }
  const float2 corner = g.center + (g.dx + g.dy) * (g.scale_at * float(M_SQRT1_2));
  if (math::length(mval - corner) <= g.box + 5.0f * ui) {
    return SKETCH_GZ_SCALE;
  }
  if (session_seg_gap_px(g.center + g.dx * (g.box * 2.0f), g.center + g.dx * g.arrow, mval) <= 7.0f * ui) {
    return SKETCH_GZ_X;
  }
  if (session_seg_gap_px(g.center + g.dy * (g.box * 2.0f), g.center + g.dy * g.arrow, mval) <= 7.0f * ui) {
    return SKETCH_GZ_Y;
  }
  if (std::fabs(math::length(d) - g.ring) <= 7.0f * ui) {
    return SKETCH_GZ_ROTATE;
  }
  return SKETCH_GZ_NONE;
}

static void session_draw_gizmo(const bContext *C, ARegion *region, const SketchSession *session, const Sketch *sk)
{
  if (!session_gizmo_enabled(C, session)) {
    return;
  }
  if (session->phase == SKETCH_PHASE_XFORM && !session->xf_from_gizmo) {
    return;
  }
  SketchGizmoGeom g;
  if (!session_gizmo_geom(session, sk, g)) {
    return;
  }
  const int hot = (session->phase == SKETCH_PHASE_XFORM) ? session->xf_part : session->gizmo_hot;
  GPU_matrix_push_projection();
  wmOrtho2_region_pixelspace(region);
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_line_smooth(true);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  auto shade = [&](int part, float r, float gg, float b) {
    const float k = (part == hot) ? 1.0f : 0.78f;
    immUniformColor4f(std::min(1.0f, r * k + (part == hot ? 0.15f : 0.0f)),
                      std::min(1.0f, gg * k + (part == hot ? 0.15f : 0.0f)),
                      std::min(1.0f, b * k + (part == hot ? 0.15f : 0.0f)),
                      part == hot ? 1.0f : 0.85f);
    GPU_line_width(part == hot ? 3.0f : 2.0f);
  };
  auto quad = [&](const float2 &c, const float2 &u, const float2 &v, float h) {
    const float2 a = c - u * h - v * h, b = c + u * h - v * h, cc = c + u * h + v * h, d = c - u * h + v * h;
    immBegin(GPU_PRIM_TRIS, 6);
    immVertex2f(pos, a.x, a.y);
    immVertex2f(pos, b.x, b.y);
    immVertex2f(pos, cc.x, cc.y);
    immVertex2f(pos, a.x, a.y);
    immVertex2f(pos, cc.x, cc.y);
    immVertex2f(pos, d.x, d.y);
    immEnd();
  };
  auto arrow = [&](const float2 &dir, const float2 &side) {
    const float2 a = g.center + dir * (g.box * 2.0f);
    const float2 b = g.center + dir * g.arrow;
    immBegin(GPU_PRIM_LINES, 2);
    immVertex2f(pos, a.x, a.y);
    immVertex2f(pos, b.x, b.y);
    immEnd();
    const float head = 12.0f * UI_SCALE_FAC;
    const float2 tip = b + dir * head;
    const float2 l = b + side * (head * 0.45f);
    const float2 r = b - side * (head * 0.45f);
    immBegin(GPU_PRIM_TRIS, 3);
    immVertex2f(pos, tip.x, tip.y);
    immVertex2f(pos, l.x, l.y);
    immVertex2f(pos, r.x, r.y);
    immEnd();
  };
  /* Ring. */
  shade(SKETCH_GZ_ROTATE, 0.35f, 0.75f, 1.0f);
  immBegin(GPU_PRIM_LINE_LOOP, 64);
  for (int k = 0; k < 64; k++) {
    const float a = float(k) / 64.0f * 6.2831853f;
    immVertex2f(pos, g.center.x + std::cos(a) * g.ring, g.center.y + std::sin(a) * g.ring);
  }
  immEnd();
  if (session->phase == SKETCH_PHASE_XFORM && session->xf_mode == SKETCH_XF_ROTATE) {
    /* The swept angle as a fan, from where the turn started. */
    const float2 st = float2(session->xf_start[0] - session->xf_pivot[0], session->xf_start[1] - session->xf_pivot[1]);
    float w0[3], w1[3], s0[2], s1[2];
    session_local_to_world(sk, session->xf_pivot[0], session->xf_pivot[1], 0.0f, w0);
    session_local_to_world(sk, session->xf_start[0], session->xf_start[1], 0.0f, w1);
    if (math::length(st) > 1.0e-8f &&
        ED_view3d_project_float_global(region, w0, s0, V3D_PROJ_TEST_NOP) == V3D_PROJ_RET_OK &&
        ED_view3d_project_float_global(region, w1, s1, V3D_PROJ_TEST_NOP) == V3D_PROJ_RET_OK)
    {
      const float a0 = std::atan2(s1[1] - s0[1], s1[0] - s0[0]);
      /* Screen angles turn the other way when the sketch faces away. */
      const float handed = (g.dx.x * g.dy.y - g.dx.y * g.dy.x) < 0.0f ? -1.0f : 1.0f;
      const int n = std::max(2, int(std::fabs(session->xf_angle) / 0.05f));
      immUniformColor4f(0.35f, 0.75f, 1.0f, 0.25f);
      immBegin(GPU_PRIM_TRIS, uint(n * 3));
      for (int k = 0; k < n; k++) {
        const float t0 = a0 + handed * session->xf_angle * float(k) / float(n);
        const float t1 = a0 + handed * session->xf_angle * float(k + 1) / float(n);
        immVertex2f(pos, g.center.x, g.center.y);
        immVertex2f(pos, g.center.x + std::cos(t0) * g.ring, g.center.y + std::sin(t0) * g.ring);
        immVertex2f(pos, g.center.x + std::cos(t1) * g.ring, g.center.y + std::sin(t1) * g.ring);
      }
      immEnd();
    }
  }
  shade(SKETCH_GZ_X, 0.95f, 0.3f, 0.3f);
  arrow(g.dx, g.dy);
  shade(SKETCH_GZ_Y, 0.4f, 0.85f, 0.3f);
  arrow(g.dy, g.dx);
  shade(SKETCH_GZ_SCALE, 1.0f, 0.8f, 0.25f);
  const float2 corner = g.center + (g.dx + g.dy) * (g.scale_at * float(M_SQRT1_2));
  quad(corner, g.dx, g.dy, g.box * 0.9f);
  shade(SKETCH_GZ_FREE, 0.95f, 0.95f, 0.95f);
  quad(g.center, g.dx, g.dy, g.box);
  immUnbindProgram();
  GPU_line_smooth(false);
  GPU_line_width(1.0f);
  GPU_blend(GPU_BLEND_NONE);
  GPU_matrix_pop_projection();
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Events
 * \{ */

/** The key that made \a event, also when the modal map turned it into a command. */
static int session_raw_key(const wmEvent *event)
{
  return (event->type == EVT_MODAL_MAP) ? event->prev_type : event->type;
}

/**
 * Selection modes, double clicks, the gizmo and G / R / S. Runs before the rest of the modal
 * handler. \return True when the event was used.
 */
static bool session_xform_modal(bContext *C, SketchSession *session, const wmEvent *event, int cmd)
{
  if (ELEM(cmd, SKETCH_KM_SELECT_POINT, SKETCH_KM_SELECT_CURVE, SKETCH_KM_SELECT_REGION)) {
    const int bit = (cmd == SKETCH_KM_SELECT_POINT) ? SKETCH_SEL_POINT :
                    (cmd == SKETCH_KM_SELECT_CURVE) ? SKETCH_SEL_CURVE :
                                                      SKETCH_SEL_REGION;
    session_select_mode_key(C, session, bit, (event->modifier & KM_SHIFT) != 0);
    return true;
  }
  if (cmd == SKETCH_KM_SELECT_LINKED && session->phase == 0) {
    if (Sketch *sk = session_sketch(session->ob)) {
      Vector<int> seeds = session->sel;
      if (seeds.is_empty() && session->hover_ent >= 0) {
        seeds.append(session->hover_ent);
      }
      for (const int s : seeds) {
        if (s >= 0 && s < sk->entities_num && sk->entities[s].type != SKETCH_ENT_POINT) {
          session_select_chain(session, sk, s, true);
        }
      }
      char note[160];
      SNPRINTF(note, "已选中相连的线，共 %d 个", int(session->sel.size()));
      session_note(session, seeds.is_empty() ? "选择相连：先选一条线，或者把光标放到线上" : note);
      BKE_sketch_free(sk);
    }
    return true;
  }
  const bool in_xform = session->phase == SKETCH_PHASE_XFORM;
  const bool starts = session->phase == 0 && ELEM(cmd, SKETCH_KM_MOVE, SKETCH_KM_ROTATE, SKETCH_KM_SCALE);
  const bool gizmo_event = session->phase == 0 && session->tool == SKETCH_TOOL_SELECT &&
                           (event->type == MOUSEMOVE || (event->type == LEFTMOUSE && event->val == KM_PRESS) ||
                            (event->type == LEFTMOUSE && event->val == KM_DBL_CLICK));
  if (!in_xform && !starts && !gizmo_event && cmd != SKETCH_KM_MOVE) {
    return false;
  }
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return false;
  }
  float xy[2] = {session->xf_last[0], session->xf_last[1]};
  float tol = session->last_tol;
  const bool hit = session_mouse_xy(C, session, sk, event, xy, &tol);
  const bool steps = (event->modifier & KM_CTRL) != 0;
  bool used = false;
  auto finish = [&]() {
    BKE_sketch_free(sk);
    return used;
  };

  if (!in_xform) {
    if (cmd == SKETCH_KM_MOVE && session->phase != 0) {
      /* G in the middle of a stroke drops the stroke and moves what is under the cursor. */
      session_cancel_stroke(C, session);
      BKE_sketch_free(sk);
      sk = session_sketch(session->ob);
      if (sk == nullptr) {
        return true;
      }
    }
    if (ELEM(cmd, SKETCH_KM_MOVE, SKETCH_KM_ROTATE, SKETCH_KM_SCALE)) {
      used = true;
      const int mode = (cmd == SKETCH_KM_ROTATE) ? SKETCH_XF_ROTATE :
                       (cmd == SKETCH_KM_SCALE) ? SKETCH_XF_SCALE :
                                                  SKETCH_XF_MOVE;
      session->xf_from_gizmo = false;
      session->xf_part = SKETCH_GZ_NONE;
      session->xf_angle_raw = 0.0f;
      if (!hit || !session_xform_begin(session, sk, mode, xy, mode == SKETCH_XF_MOVE)) {
        session_note(session, "移动、旋转、缩放：先选中点、线或区域（G 也能直接移动光标下的线）");
        return finish();
      }
      if (mode != SKETCH_XF_MOVE &&
          len_v2v2(xy, session->xf_pivot) < std::max(tol * 0.5f, 1.0e-5f))
      {
        /* A turn or scale needs a lever: start from a point beside the pivot. */
        session->xf_start[0] = session->xf_pivot[0] + tol * 3.0f;
        session->xf_start[1] = session->xf_pivot[1];
      }
      session_xform_note(C, session);
      return finish();
    }
    if (event->type == LEFTMOUSE && event->val == KM_DBL_CLICK && hit) {
      const int ent = session_pick_entity(sk, xy, tol);
      if (ent >= 0 && sk->entities[ent].type != SKETCH_ENT_POINT &&
          (session_select_mode(C) & SKETCH_SEL_CURVE))
      {
        const int n = session_select_chain(session, sk, ent, (event->modifier & KM_SHIFT) != 0);
        char note[160];
        SNPRINTF(note, "已选中相连的 %d 条线（双击选链）", n);
        session_note(session, note);
        used = true;
      }
      return finish();
    }
    /* Gizmo hover and press. */
    SketchGizmoGeom g;
    const bool shown = session_gizmo_enabled(C, session) && session_gizmo_geom(session, sk, g);
    const int part = shown ? session_gizmo_part(g, float2(float(event->mval[0]), float(event->mval[1]))) :
                             SKETCH_GZ_NONE;
    if (event->type == MOUSEMOVE) {
      if (part != session->gizmo_hot) {
        session->gizmo_hot = part;
        ED_region_tag_redraw(session->region);
      }
      return finish();
    }
    if (event->type == LEFTMOUSE && event->val == KM_PRESS && part != SKETCH_GZ_NONE && hit) {
      const int mode = (part == SKETCH_GZ_ROTATE) ? SKETCH_XF_ROTATE :
                       (part == SKETCH_GZ_SCALE) ? SKETCH_XF_SCALE :
                                                   SKETCH_XF_MOVE;
      session->xf_angle_raw = 0.0f;
      if (session_xform_begin(session, sk, mode, xy, false)) {
        session->xf_axis = (part == SKETCH_GZ_X) ? 1 : (part == SKETCH_GZ_Y) ? 2 : 0;
        session->xf_drag = true;
        session->xf_from_gizmo = true;
        session->xf_part = part;
        session_xform_note(C, session);
        used = true;
      }
    }
    return finish();
  }

  /* While transforming. */
  used = true;
  const int key = session_raw_key(event);
  const bool press = ((event->type == EVT_MODAL_MAP) ? event->prev_val : event->val) == KM_PRESS;
  if (event->type == EVT_MODAL_MAP && ELEM(cmd, SKETCH_KM_CANCEL, SKETCH_KM_CONTEXT)) {
    session_cancel_stroke(C, session);
    session_xform_clear(session);
    session_note(session, "已取消，回到原处");
    return finish();
  }
  if ((event->type == EVT_MODAL_MAP && cmd == SKETCH_KM_CONFIRM) ||
      (event->type == LEFTMOUSE && press && !session->xf_drag) ||
      (event->type == LEFTMOUSE && event->val == KM_RELEASE && session->xf_drag))
  {
    if (hit && event->type == LEFTMOUSE) {
      session_xform_update(C, session, sk, xy, steps);
    }
    session_xform_finish(C, session, sk);
    return finish();
  }
  if (press && ELEM(key, EVT_XKEY, EVT_YKEY) && session->xf_mode == SKETCH_XF_MOVE &&
      (event->modifier & (KM_CTRL | KM_ALT | KM_SHIFT)) == 0)
  {
    const int axis = (key == EVT_XKEY) ? 1 : 2;
    session->xf_axis = (session->xf_axis == axis) ? 0 : axis;
    session_xform_update(C, session, sk, session->xf_last, steps);
    session_xform_note(C, session);
    return finish();
  }
  if (press && ELEM(key, EVT_GKEY, EVT_RKEY, EVT_SKEY) &&
      (event->modifier & (KM_CTRL | KM_ALT | KM_SHIFT)) == 0)
  {
    /* Another kind of transform from where this one started, as Blender's G, R and S switch. */
    const int mode = (key == EVT_RKEY) ? SKETCH_XF_ROTATE : (key == EVT_SKEY) ? SKETCH_XF_SCALE : SKETCH_XF_MOVE;
    if (mode != session->xf_mode) {
      Vector<int> sel = session->sel;
      session_cancel_stroke(C, session);
      BKE_sketch_free(sk);
      sk = session_sketch(session->ob);
      if (sk == nullptr) {
        return true;
      }
      session->sel = sel;
      const bool drag = session->xf_drag;
      const bool gizmo = session->xf_from_gizmo;
      session->xf_angle_raw = 0.0f;
      if (session_xform_begin(session, sk, mode, xy, true)) {
        session->xf_drag = drag;
        session->xf_from_gizmo = gizmo;
        session->xf_part = (mode == SKETCH_XF_ROTATE) ? SKETCH_GZ_ROTATE :
                           (mode == SKETCH_XF_SCALE) ? SKETCH_GZ_SCALE :
                                                       SKETCH_GZ_FREE;
      }
    }
    session_xform_note(C, session);
    return finish();
  }
  if (press && event->type != EVT_MODAL_MAP && handleNumInput(C, &session->num, event)) {
    session_xform_update(C, session, sk, session->xf_last, steps);
    session_xform_note(C, session);
    return finish();
  }
  if (event->type == MOUSEMOVE && hit) {
    session_xform_update(C, session, sk, xy, steps);
    session_xform_note(C, session);
    return finish();
  }
  if (ELEM(event->type, EVT_LEFTCTRLKEY, EVT_RIGHTCTRLKEY)) {
    session_xform_update(C, session, sk, session->xf_last, steps);
    session_xform_note(C, session);
    return finish();
  }
  return finish();
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Operators for the menu
 * \{ */

static wmOperatorStatus sketch_select_mode_exec(bContext *C, wmOperator *op)
{
  const int mode = RNA_enum_get(op->ptr, "mode");
  if (mode == 0) {
    session_wm_int_set(C, "sketch_gizmo_off", session_wm_int(C, "sketch_gizmo_off", 0) ? 0 : 1);
  }
  else if (mode == SKETCH_SEL_ALL) {
    session_wm_int_set(C, "sketch_select_mode", SKETCH_SEL_ALL);
  }
  else {
    int cur = session_select_mode(C);
    cur = RNA_boolean_get(op->ptr, "extend") ? (cur ^ mode) : mode;
    session_wm_int_set(C, "sketch_select_mode", (cur & SKETCH_SEL_ALL) ? cur : mode);
  }
  if (session_live != nullptr && session_live->region != nullptr) {
    ED_region_tag_redraw(session_live->region);
  }
  return OPERATOR_FINISHED;
}

void CURVE_OT_sketch_select_mode(wmOperatorType *ot)
{
  ot->name = "Sketch Select Mode";
  ot->idname = "CURVE_OT_sketch_select_mode";
  ot->description = "Pick points, curves or regions in the sketch, or show the transform gizmo";
  ot->exec = sketch_select_mode_exec;

  static const EnumPropertyItem items[] = {
      {SKETCH_SEL_POINT, "POINT", 0, "Points", ""},
      {SKETCH_SEL_CURVE, "CURVE", 0, "Curves", ""},
      {SKETCH_SEL_REGION, "REGION", 0, "Regions", "Closed regions, as faces"},
      {SKETCH_SEL_ALL, "ALL", 0, "All", "Points, curves and regions"},
      {0, "GIZMO", 0, "Transform Gizmo", "Show or hide the gizmo of the selection"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "mode", items, SKETCH_SEL_ALL, "Mode", "");
  RNA_def_boolean(ot->srna, "extend", true, "Extend", "Add or remove this kind instead of only it");
}

static wmOperatorStatus sketch_transform_exec(bContext *C, wmOperator *op)
{
  SketchSession *session = session_live;
  if (session == nullptr || !session_object_alive(C, session->ob)) {
    BKE_report(op->reports, RPT_ERROR, "Open a sketch first");
    return OPERATOR_CANCELLED;
  }
  session_cancel_stroke(C, session);
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return OPERATOR_CANCELLED;
  }
  const int mode = RNA_enum_get(op->ptr, "type");
  session->xf_from_gizmo = false;
  session->xf_part = SKETCH_GZ_NONE;
  session->xf_angle_raw = 0.0f;
  if (!session_xform_begin(session, sk, mode, session->hover, false)) {
    session_note(session, "移动、旋转、缩放：先选中点、线或区域");
  }
  else {
    if (mode != SKETCH_XF_MOVE && len_v2v2(session->hover, session->xf_pivot) < session->last_tol * 0.5f) {
      session->xf_start[0] = session->xf_pivot[0] + session->last_tol * 3.0f;
      session->xf_start[1] = session->xf_pivot[1];
    }
    session_xform_note(C, session);
  }
  BKE_sketch_free(sk);
  session_show_status(C, session);
  session->keep_status = false;
  if (session->region != nullptr) {
    ED_region_tag_redraw(session->region);
  }
  /* The sketch keeps its own undo history. */
  return OPERATOR_CANCELLED;
}

void CURVE_OT_sketch_transform(wmOperatorType *ot)
{
  ot->name = "Sketch Transform";
  ot->idname = "CURVE_OT_sketch_transform";
  ot->description = "Move, rotate or scale what is picked in the open sketch";
  ot->exec = sketch_transform_exec;
  ot->poll = sketch_constrain_poll;

  static const EnumPropertyItem items[] = {
      {SKETCH_XF_MOVE, "MOVE", 0, "Move", ""},
      {SKETCH_XF_ROTATE, "ROTATE", 0, "Rotate", ""},
      {SKETCH_XF_SCALE, "SCALE", 0, "Scale", ""},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "type", items, SKETCH_XF_MOVE, "Type", "");
}

/** \} */
