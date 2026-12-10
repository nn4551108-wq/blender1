/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, phase 36: offsets of free curves that follow their source, the loose offset (36.6,
 * ) and the curves between two curves (36.7,
 * equidistant line between two curves).
 *
 * A fitted offset keeps its control point count and is fitted again after every solve. A loose
 * offset is the source's own control points, each moved along the normal at its Greville point:
 * as many points, the same knots, and nothing fitted. Curves between two curves are kept by uid in
 * the `sketch_tweens` system property and fitted again after every solve, so they stay between
 * the two when either changes. Included in editcurve_sketch_round4b.inc.
 */

static constexpr const char *SKETCH_TWEEN_GROUP = "sketch_tweens";

/* -------------------------------------------------------------------- */
/** \name Offsets that refit when the source or the distance changes
 * \{ */

static void session_offset_fit_one(Sketch *sk, int src, int copy, float signed_d)
{
  SketchCurve c;
  if (!session_curve(sk, src, c) || copy < 0 || copy >= sk->entities_num) {
    return;
  }
  SketchEntity &sp = sk->entities[copy];
  if (sp.type != SKETCH_ENT_SPLINE || sp.p1 < 4 || sp.p0 < 0 || sk->extra_pts == nullptr ||
      sp.p0 + sp.p1 > sk->extra_pts_num)
  {
    return;
  }
  const bool closed = (sp.flag & SKETCH_ENT_CYCLIC) != 0;
  const int samples = 80;
  const int n = closed ? samples : samples + 1;
  Vector<double2> pts;
  Vector<double> ts(n);
  double total = 0.0;
  for (int s = 0; s < n; s++) {
    const double u = double(s) / double(samples);
    const double t = c.at_frac(u);
    const double2 g = c.tangent(t);
    pts.append(c.eval(t) + double2(-g.y, g.x) * double(signed_d));
  }
  ts[0] = 0.0;
  for (int i = 1; i < n; i++) {
    total += math::distance(pts[i - 1], pts[i]);
    ts[i] = total;
  }
  if (closed) {
    total += math::distance(pts.last(), pts.first());
  }
  if (!(total > 0.0)) {
    return;
  }
  for (double &t : ts) {
    t /= total;
  }
  Vector<double2> ctrl;
  if (!session_fit_spline(pts, ts, sp.p1, closed, ctrl) || int(ctrl.size()) != sp.p1) {
    return;
  }
  for (int i = 0; i < sp.p1; i++) {
    const int p = sk->extra_pts[sp.p0 + i];
    if (!session_idx_ok(sk, p)) {
      return;
    }
    sk->points[p].co[0] = float(ctrl[i].x);
    sk->points[p].co[1] = float(ctrl[i].y);
  }
}

/**
 * Where the loose offset of spline \a src by \a signed_d puts each of its points: a control point
 * along the normal at its Greville point, a through point along the normal where the curve passes
 * it. False when \a src is not such a spline.
 */
static bool session_offset_loose_points(const Sketch *sk, const int src, const float signed_d, Vector<float2> &r_at)
{
  r_at.clear();
  SketchCurve c;
  if (!session_curve(sk, src, c) || c.type != SKETCH_CURVE_SPLINE) {
    return false;
  }
  const SketchEntity &e = sk->entities[src];
  if (!session_spline_ok(sk, e)) {
    return false;
  }
  const bool fit = (e.flag & SKETCH_ENT_FIT) != 0;
  const int p = c.degree;
  for (int i = 0; i < e.p1; i++) {
    const int pt = sk->extra_pts[e.p0 + i];
    const double2 co(sk->points[pt].co[0], sk->points[pt].co[1]);
    double t = 0.0;
    if (fit) {
      BKE_sketch_curve_closest(c, co, false, &t);
    }
    else {
      double g = 0.0;
      for (int k = 1; k <= p; k++) {
        g += c.knots[i + k];
      }
      t = g / double(p);
      if (c.periodic) {
        /* Greville points of a closed curve run round its period. */
        while (t < c.t0) {
          t += c.period;
        }
        while (t > c.t0 + c.period) {
          t -= c.period;
        }
      }
      t = c.periodic ? t : std::clamp(t, std::min(c.t0, c.t1), std::max(c.t0, c.t1));
    }
    const double2 g = c.tangent(t);
    const double2 nrm(-g.y, g.x);
    r_at.append(float2(co + nrm * double(signed_d)));
  }
  return true;
}

/** The points of loose offset \a copy of \a src placed again; false when they no longer pair up. */
static bool session_offset_loose_place(Sketch *sk, const int src, const int copy, const float signed_d)
{
  if (copy < 0 || copy >= sk->entities_num) {
    return false;
  }
  const SketchEntity &e = sk->entities[copy];
  Vector<float2> at;
  if (e.type != SKETCH_ENT_SPLINE || !session_offset_loose_points(sk, src, signed_d, at) || at.size() != e.p1) {
    return false;
  }
  for (int i = 0; i < e.p1; i++) {
    const int p = sk->extra_pts[e.p0 + i];
    if (session_idx_ok(sk, p)) {
      sk->points[p].co[0] = at[i].x;
      sk->points[p].co[1] = at[i].y;
    }
  }
  /* Knots and degree as the source has them now. */
  sk->entities[copy]._pad = sk->entities[src]._pad;
  sk->entities[copy].p2 = sk->entities[src].p2;
  return true;
}

/**
 * 36.6: the loose offset of spline \a ent by \a distance, to the side of \a side_xy, held by an
 * offset constraint with #SKETCH_CONS_OFFSET_LOOSE. \return The copy, or -1.
 */
static int session_offset_loose(Sketch *sk, const int ent, const float side_xy[2], const float distance)
{
  SketchCurve c;
  if (!session_curve(sk, ent, c) || c.type != SKETCH_CURVE_SPLINE || !(distance > 0.0f)) {
    return -1;
  }
  double tc = 0.0;
  BKE_sketch_curve_closest(c, double2(side_xy[0], side_xy[1]), false, &tc);
  const double2 tg = c.tangent(tc);
  const double2 nrm(-tg.y, tg.x);
  const float d = (math::dot(double2(side_xy[0], side_xy[1]) - c.eval(tc), nrm) >= 0.0) ? distance : -distance;
  Vector<float2> at;
  if (!session_offset_loose_points(sk, ent, d, at)) {
    return -1;
  }
  const SketchEntity e = sk->entities[ent];
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  /* A point stacked for a kink is one point in the copy too. */
  Map<int, int> copied;
  Vector<int> ids;
  for (int i = 0; i < e.p1; i++) {
    const int src_pt = sk->extra_pts[e.p0 + i];
    ids.append(copied.lookup_or_add_cb(src_pt, [&]() { return session_add_point(sk, at[i].x, at[i].y, 0, z, as_3d); }));
  }
  const int copy = session_push_spline(sk, ids.data(), int(ids.size()), session_spline_order(e));
  if (copy < 0) {
    return -1;
  }
  sk->entities[copy].flag |= e.flag & (SKETCH_ENT_FIT | SKETCH_ENT_CYCLIC);
  sk->entities[copy].p2 = e.p2;
  const int id = session_add_constraint(sk, SKETCH_CONS_OFFSET, ent, copy, 0, 0, d, nullptr);
  if (id >= 0) {
    sk->constraints[id].flag |= SKETCH_CONS_OFFSET_LOOSE;
  }
  return copy;
}

static void session_offset_fit_refresh(Sketch *sk)
{
  if (sk == nullptr) {
    return;
  }
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.type != SKETCH_CONS_OFFSET || c.entity_b < 0 || c.entity_b >= sk->entities_num) {
      continue;
    }
    if (sk->entities[c.entity_b].type != SKETCH_ENT_SPLINE) {
      continue;
    }
    if (!ELEM(sk->entities[c.entity_a].type, SKETCH_ENT_SPLINE, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC)) {
      continue;
    }
    /* A loose offset whose source got another number of points is fitted from then on. */
    if ((c.flag & SKETCH_CONS_OFFSET_LOOSE) && session_offset_loose_place(sk, c.entity_a, c.entity_b, c.value)) {
      continue;
    }
    session_offset_fit_one(sk, c.entity_a, c.entity_b, c.value);
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Curves between two curves
 * \{ */

/** What a set of curves between two curves is made from. */
struct SessionTween {
  int a_uid = 0, b_uid = 0;
  /** The second curve runs the other way (open), or starts \a shift along and turns the other way
   * (closed). */
  bool flip = false;
  double shift = 0.0;
  Vector<int> made;
};

/** Point at fraction \a f of the length of \a c (round the period of a closed one). */
static double2 session_curve_at_length(const SketchCurve &c, const SessionArcTable &tab, const double f)
{
  return c.eval(session_arc_param(tab, f * tab.total));
}

/** The pairing of \a b to \a a: which way and, round a closed one, from where. */
static void session_tween_pairing(const SketchCurve &a, const SketchCurve &b, bool &r_flip, double &r_shift)
{
  r_flip = false;
  r_shift = 0.0;
  if (!a.closed()) {
    const double same = math::distance(a.start(), b.start()) + math::distance(a.end(), b.end());
    const double swap = math::distance(a.start(), b.end()) + math::distance(a.end(), b.start());
    r_flip = swap < same;
    return;
  }
  SessionArcTable tb;
  session_arc_table(b, tb);
  /* Start of b where a starts; the same turn by the sign of the area each one encloses. */
  double t = b.t0;
  BKE_sketch_curve_closest(b, a.start(), false, &t);
  r_shift = (tb.total > 0.0) ? session_arc_length_to(b, tb, t) / tb.total : 0.0;
  auto area = [](const SketchCurve &c) {
    double s = 0.0;
    double2 prev = c.eval(c.at_frac(0.0));
    for (int i = 1; i <= 128; i++) {
      const double2 p = c.eval(c.at_frac(double(i) / 128.0));
      s += prev.x * p.y - p.x * prev.y;
      prev = p;
    }
    return s;
  };
  r_flip = (area(a) > 0.0) != (area(b) > 0.0);
}

/** Samples of the curve at \a f of the way from \a a to \a b, paired by length. */
static void session_tween_samples(const SketchCurve &a,
                                  const SketchCurve &b,
                                  const bool flip,
                                  const double shift,
                                  const double f,
                                  const int m,
                                  Vector<double2> &r_pts)
{
  r_pts.clear();
  SessionArcTable ta, tb;
  session_arc_table(a, ta);
  session_arc_table(b, tb);
  const bool closed = a.closed();
  for (int i = 0; i < (closed ? m : m + 1); i++) {
    const double u = double(i) / double(m);
    double v = flip ? 1.0 - u : u;
    if (closed) {
      v = shift + (flip ? -u : u);
      v -= std::floor(v);
    }
    const double2 p = session_curve_at_length(a, ta, u);
    const double2 q = session_curve_at_length(b, tb, v);
    r_pts.append(p * (1.0 - f) + q * f);
  }
}

/** Fit \a n control points to \a pts by chord length; \return the worst gap, negative on failure. */
static double session_tween_fit(Span<double2> pts, const bool closed, const int n, Vector<double2> &r_ctrl)
{
  Vector<double> ts(pts.size(), 0.0);
  double run = 0.0;
  for (int i = 1; i < pts.size(); i++) {
    run += math::distance(pts[i - 1], pts[i]);
    ts[i] = run;
  }
  if (closed) {
    run += math::distance(pts.last(), pts.first());
  }
  if (!(run > 0.0)) {
    return -1.0;
  }
  for (double &t : ts) {
    t /= run;
  }
  if (!session_fit_spline(pts, ts, n, closed, r_ctrl)) {
    return -1.0;
  }
  const SketchCurve fit = session_even_cubic(r_ctrl, closed);
  double worst = 0.0;
  for (int i = 0; i < pts.size(); i++) {
    worst = std::max(worst, math::distance(fit.eval(ts[i]), pts[i]));
  }
  return worst;
}

static void session_tween_store(Object *ob, Sketch *sk, const SessionTween &tw)
{
  IDProperty *group = session_sys_group(ob, SKETCH_TWEEN_GROUP, true);
  if (group == nullptr || tw.made.is_empty()) {
    return;
  }
  char name[32];
  SNPRINTF(name, "t%d", tw.made.first());
  if (IDProperty *old = IDP_GetPropertyFromGroup(group, name)) {
    IDP_FreeFromGroup(group, old);
  }
  IDProperty *rec = bke::idprop::create_group(name).release();
  const int head[3] = {tw.a_uid, tw.b_uid, int(tw.flip)};
  IDP_AddToGroup(rec, bke::idprop::create("ab", Span<int>(head, 3)).release());
  IDP_AddToGroup(rec, bke::idprop::create("shift", float(tw.shift)).release());
  IDP_AddToGroup(rec, bke::idprop::create("made", tw.made.as_span()).release());
  IDP_AddToGroup(group, rec);
  (void)sk;
}

static bool session_tween_read(const IDProperty *rec, SessionTween &r_tw)
{
  const IDProperty *ab = IDP_GetPropertyTypeFromGroup(rec, "ab", IDP_ARRAY);
  const IDProperty *made = IDP_GetPropertyTypeFromGroup(rec, "made", IDP_ARRAY);
  const IDProperty *shift = IDP_GetPropertyTypeFromGroup(rec, "shift", IDP_FLOAT);
  if (ab == nullptr || made == nullptr || ab->len != 3 || ab->subtype != IDP_INT || made->subtype != IDP_INT) {
    return false;
  }
  const int *h = static_cast<const int *>(IDP_array_voidp_get(ab));
  r_tw.a_uid = h[0];
  r_tw.b_uid = h[1];
  r_tw.flip = h[2] != 0;
  r_tw.shift = (shift != nullptr) ? double(IDP_float_get(shift)) : 0.0;
  r_tw.made = Span<int>(static_cast<const int *>(IDP_array_voidp_get(made)), made->len);
  return true;
}

/** Curve \a ent placed again as the curve at \a f of the way between \a a and \a b. */
static void session_tween_place(Sketch *sk, const int ent, const SketchCurve &a, const SketchCurve &b, const SessionTween &tw, const double f)
{
  SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_LINE && a.type == SKETCH_CURVE_LINE && b.type == SKETCH_CURVE_LINE) {
    const double2 bs = tw.flip ? b.end() : b.start();
    const double2 be = tw.flip ? b.start() : b.end();
    const double2 s = a.start() * (1.0 - f) + bs * f;
    const double2 t = a.end() * (1.0 - f) + be * f;
    if (session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1)) {
      sk->points[e.p0].co[0] = float(s.x);
      sk->points[e.p0].co[1] = float(s.y);
      sk->points[e.p1].co[0] = float(t.x);
      sk->points[e.p1].co[1] = float(t.y);
    }
    return;
  }
  if (e.type != SKETCH_ENT_SPLINE || !session_spline_ok(sk, e)) {
    return;
  }
  const bool closed = (e.flag & SKETCH_ENT_CYCLIC) != 0;
  Vector<double2> pts;
  session_tween_samples(a, b, tw.flip, tw.shift, f, 160, pts);
  Vector<double2> ctrl;
  if (session_tween_fit(pts, closed, e.p1, ctrl) < 0.0 || ctrl.size() != e.p1) {
    return;
  }
  for (int i = 0; i < e.p1; i++) {
    const int p = sk->extra_pts[e.p0 + i];
    if (session_idx_ok(sk, p)) {
      sk->points[p].co[0] = float(ctrl[i].x);
      sk->points[p].co[1] = float(ctrl[i].y);
    }
  }
}

/** Every set of curves between two curves placed between them as they are now. */
static void session_tweens_refresh(Object *ob, Sketch *sk)
{
  IDProperty *group = session_sys_group(ob, SKETCH_TWEEN_GROUP, false);
  if (group == nullptr) {
    return;
  }
  Vector<IDProperty *> stale;
  for (IDProperty &rec : group->data.group) {
    SessionTween tw;
    SketchCurve a, b;
    if (!session_tween_read(&rec, tw) || !session_curve(sk, session_ent_of_uid(sk, tw.a_uid), a) ||
        !session_curve(sk, session_ent_of_uid(sk, tw.b_uid), b) || a.closed() != b.closed())
    {
      /* A source gone: the curves stay as they are, as plain curves. */
      stale.append(&rec);
      continue;
    }
    const int n = int(tw.made.size());
    for (int k = 0; k < n; k++) {
      const int ent = session_ent_of_uid(sk, tw.made[k]);
      if (ent >= 0) {
        session_tween_place(sk, ent, a, b, tw, double(k + 1) / double(n + 1));
      }
    }
  }
  for (IDProperty *rec : stale) {
    IDP_FreeFromGroup(group, rec);
  }
}

/**
 * 36.7: \a count curves evenly between curves \a ea and \a eb (both open or both closed): lines
 * between two lines, else control-point curves within \a tol. \return The new curves.
 */
static Vector<int> session_tween_make(Object *ob, Sketch *sk, const int ea, const int eb, const int count, const float tol)
{
  SketchCurve a, b;
  if (!session_curve(sk, ea, a) || !session_curve(sk, eb, b) || a.closed() != b.closed()) {
    return {};
  }
  SessionTween tw;
  tw.a_uid = session_uid(sk, ea);
  tw.b_uid = session_uid(sk, eb);
  session_tween_pairing(a, b, tw.flip, tw.shift);
  const bool closed = a.closed();
  const bool lines = a.type == SKETCH_CURVE_LINE && b.type == SKETCH_CURVE_LINE;
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ea, z, as_3d);
  /* The same number of control points for every one of them: the most the middle one needs. */
  int n = closed ? 6 : 4;
  if (!lines) {
    Vector<double2> pts;
    session_tween_samples(a, b, tw.flip, tw.shift, 0.5, 160, pts);
    Vector<double2> ctrl;
    for (; n < 60; n++) {
      const double e = session_tween_fit(pts, closed, n, ctrl);
      if (e >= 0.0 && e <= double(tol)) {
        break;
      }
    }
  }
  const int total = std::clamp(count, 1, 32);
  for (int k = 0; k < total; k++) {
    int ent = -1;
    if (lines) {
      const int p = session_add_point(sk, 0.0f, 0.0f, 0, z, as_3d);
      const int q = session_add_point(sk, 1.0f, 0.0f, 0, z, as_3d);
      ent = session_add_entity(sk, SKETCH_ENT_LINE, p, q, -1, 0.0f, 0.0f);
    }
    else {
      Vector<int> ids;
      for (int i = 0; i < n; i++) {
        ids.append(session_add_point(sk, 0.0f, 0.0f, 0, z, as_3d));
      }
      ent = session_push_spline(sk, ids.data(), n, 4);
      if (ent >= 0 && closed) {
        sk->entities[ent].flag |= SKETCH_ENT_CYCLIC;
      }
    }
    if (ent < 0) {
      break;
    }
    session_tween_place(sk, ent, a, b, tw, double(k + 1) / double(total + 1));
    tw.made.append(session_uid(sk, ent));
  }
  session_tween_store(ob, sk, tw);
  Vector<int> out;
  for (const int uid : tw.made) {
    out.append(session_ent_of_uid(sk, uid));
  }
  return out;
}

/** The tween record one of \a ents belongs to, or null. */
static IDProperty *session_tween_of(Object *ob, const Sketch *sk, Span<int> ents)
{
  IDProperty *group = session_sys_group(ob, SKETCH_TWEEN_GROUP, false);
  if (group == nullptr) {
    return nullptr;
  }
  for (IDProperty &rec : group->data.group) {
    SessionTween tw;
    if (!session_tween_read(&rec, tw)) {
      continue;
    }
    for (const int e : ents) {
      if (e >= 0 && e < sk->entities_num && tw.made.contains(sk->entities[e].uid)) {
        return &rec;
      }
    }
  }
  return nullptr;
}

/**
 * A number typed with curves between two curves picked: that many of them, made again.
 * \return False when none is picked.
 */
static bool session_tween_take_number(bContext *C, SketchSession *session, Sketch *sk, const float value)
{
  if (session->phase != 0 || session->tool != SKETCH_TOOL_SELECT || session->active_cons >= 0 ||
      session->sel.is_empty())
  {
    return false;
  }
  IDProperty *rec = session_tween_of(session->ob, sk, session->sel);
  SessionTween tw;
  if (rec == nullptr || !session_tween_read(rec, tw)) {
    return false;
  }
  const int count = int(std::lround(value));
  if (count < 1 || count > 32) {
    session_note(session, "中间线 1 到 32 条");
    session->keep_status = true;
    return true;
  }
  const int ea = session_ent_of_uid(sk, tw.a_uid);
  const int eb = session_ent_of_uid(sk, tw.b_uid);
  Vector<int> gone;
  for (const int uid : tw.made) {
    const int e = session_ent_of_uid(sk, uid);
    if (e >= 0) {
      gone.append(e);
    }
  }
  IDP_FreeFromGroup(session_sys_group(session->ob, SKETCH_TWEEN_GROUP, false), rec);
  const int a_uid = tw.a_uid, b_uid = tw.b_uid;
  session_delete_entities(sk, gone);
  (void)ea;
  (void)eb;
  const float tol = (session->offset_tol > 0.0f) ? session->offset_tol : 1.0e-3f;
  const Vector<int> made = session_tween_make(
      session->ob, sk, session_ent_of_uid(sk, a_uid), session_ent_of_uid(sk, b_uid), count, tol);
  session->sel = made;
  session->active_line = made.is_empty() ? -1 : made.last();
  session_publish(C, session, sk);
  session_solve(C, session, sk, true);
  char note[96];
  SNPRINTF(note, "中间线 %d 条", int(made.size()));
  session_note(session, note);
  session->keep_status = true;
  return true;
}

/** \} */

static bool session_run_b_offset(bContext *C, SketchSession *session, Sketch *sk, const int cmd)
{
  switch (cmd) {
    case SKETCH_KM_OFFSET_LOOSE:
      session->offset_loose = !session->offset_loose;
      session_note(session,
                   session->offset_loose ?
                       "偏移：Loose（样条的控制点各自沿法向移，点数、节点和原曲线一样；源一变跟着重算）" :
                       "偏移：拟合（样条的偏移按公差拟合成三次曲线）");
      return true;
    case SKETCH_KM_CURVE_TWEEN: {
      Vector<int> curves;
      for (const int e : session_picks(session, sk)) {
        if (sk->entities[e].type != SKETCH_ENT_POINT) {
          curves.append_non_duplicates(e);
        }
      }
      if (curves.size() != 2) {
        session_note(session, "中间线：选两条曲线（都开放或都闭合）。做好后打数字改条数");
        return true;
      }
      const bool typed = hasNumInput(&session->num) && session->num.val[0] >= 1.0;
      const int count = typed ? int(std::lround(session->num.val[0])) : 1;
      session_num_reset(session);
      const float tol = (session->offset_tol > 0.0f) ? session->offset_tol : 1.0e-3f;
      const Vector<int> made = session_tween_make(session->ob, sk, curves[0], curves[1], count, tol);
      if (made.is_empty()) {
        session_note(session, "中间线没有做成：两条曲线要都开放或都闭合");
        return true;
      }
      session_forget_picks(session);
      session->sel = made;
      session->active_line = made.last();
      session_publish(C, session, sk);
      session_solve(C, session, sk, true);
      if (!session->keep_status) {
        char note[160];
        SNPRINTF(note, "已在两条曲线之间放 %d 条中间线，两条一变跟着走。现在打数字改条数", int(made.size()));
        session_note(session, note);
      }
      return true;
    }
    default:
      return false;
  }
}
