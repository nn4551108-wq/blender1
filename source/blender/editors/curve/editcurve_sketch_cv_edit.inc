/* Control point editing (round 4, phase 35): go on drawing an existing curve from one of its
 * ends, sharp corners at a control point or a through point, any degree from 2 to 7, and lines,
 * arcs, ellipses and conics as control-point curves. Included inside namespace blender. */

/* 35.4: weights, and the exact rational controls of arcs and conics. */
#include "editcurve_sketch_cv_weight.inc"

/* -------------------------------------------------------------------- */
/** \name Going on from an end (35.1)
 *
 * The curve tool clicked on a free end of an open curve of its own kind (through points or
 * control points) goes on drawing that curve,: the points clicked
 * next are added after that end, and the curve is made again with all of them when the stroke
 * ends. Clicking its other end closes it.
 * \{ */

/** The through points or the controls of spline \a ent, in curve order. */
static Vector<int> session_cv_points(const Sketch *sk, int ent)
{
  const SketchEntity &e = sk->entities[ent];
  if (e.flag & SKETCH_ENT_FIT) {
    return session_fit_points(sk, ent);
  }
  Vector<int> out;
  for (int k = 0; k < e.p1; k++) {
    out.append(sk->extra_pts[e.p0 + k]);
  }
  return out;
}

/** An open spline of the kind of the curve tool (\a control) that ends at \a point, and which end. */
static int session_cv_end_of(const Sketch *sk, int point, bool control, bool *r_at_start)
{
  if (!session_idx_ok(sk, point)) {
    return -1;
  }
  int found = -1;
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.type != SKETCH_ENT_SPLINE || !session_spline_ok(sk, e) ||
        (e.flag & (SKETCH_ENT_CYCLIC | SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_DERIVED | SKETCH_ENT_REFERENCE)) ||
        ((e.flag & SKETCH_ENT_FIT) != 0) == control)
    {
      continue;
    }
    const int first = sk->extra_pts[e.p0];
    const int last = sk->extra_pts[e.p0 + e.p1 - 1];
    if (point != first && point != last) {
      continue;
    }
    if (found >= 0) {
      /* Two curves end here: going on would leave one of them behind. */
      return -1;
    }
    found = i;
    *r_at_start = point == first && point != last;
  }
  return found;
}

/** The curve the stroke goes on from, found by its uid when it has one; -1 when it is gone. */
static int session_cv_reenter_ent(const SketchSession *session, const Sketch *sk)
{
  if (session->reenter_ent < 0) {
    return -1;
  }
  if (session->reenter_uid > 0) {
    return session_ent_of_uid(sk, session->reenter_uid);
  }
  return session->reenter_ent < sk->entities_num ? session->reenter_ent : -1;
}

/** The points of the curve the stroke goes on from, ordered to end at the end clicked. */
static Vector<int> session_cv_reenter_points(const SketchSession *session, const Sketch *sk)
{
  Vector<int> out;
  const int ent = session_cv_reenter_ent(session, sk);
  if (ent < 0 || ent >= sk->entities_num || sk->entities[ent].type != SKETCH_ENT_SPLINE ||
      !session_spline_ok(sk, sk->entities[ent]))
  {
    return out;
  }
  out = session_cv_points(sk, ent);
  if (session->reenter_start) {
    std::reverse(out.begin(), out.end());
  }
  return out;
}

/**
 * End a stroke that goes on from an end of curve #SketchSession.reenter_ent: the curve made again
 * through its points and the clicked ones \a fit (the first is the end it went on from).
 * \return False when nothing could be made; the stroke stays open.
 */
static bool session_cv_reenter_finish(bContext *C, SketchSession *session, Sketch *sk, Span<int> fit, bool closed)
{
  const int ent = session_cv_reenter_ent(session, sk);
  Vector<int> pts = session_cv_reenter_points(session, sk);
  if (pts.is_empty()) {
    session->reenter_ent = -1;
    return false;
  }
  for (int k = 1; k < fit.size(); k++) {
    if (fit[k] != pts.last()) {
      pts.append(fit[k]);
    }
  }
  if (closed && pts.size() > 1 && pts.last() == pts.first()) {
    pts.pop_last();
  }
  const SketchEntity e = sk->entities[ent];
  const bool fit_curve = (e.flag & SKETCH_ENT_FIT) != 0;
  const int added = int(fit.size()) - 1;
  if (added <= 0 && !closed) {
    /* Nothing was added: the curve stays as it was. */
    session->reenter_ent = -1;
    session->spline_pts.clear();
    session->phase = 0;
    session->anchor = -1;
    return true;
  }
  const int n = int(pts.size());
  if (n < (closed ? 3 : 2) || (fit_curve && !closed ? n + 2 : n) > 64) {
    session_note(session, "曲线的点太多（最多 62 个）");
    return false;
  }
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  int made = -1;
  if (fit_curve) {
    /* The far end keeps its handle; the end it went on from gets a new one. */
    int h0 = -1, h1 = -1;
    session_fit_handles(sk, ent, h0, h1);
    made = session_build_fit(sk, pts, closed, session->reenter_start ? h1 : h0, -1, z, as_3d);
  }
  else {
    made = session_push_spline(sk, pts.data(), n, std::min(BKE_sketch_spline_order(e), n));
    if (closed) {
      sk->entities[made].flag |= SKETCH_ENT_CYCLIC;
    }
  }
  if (made < 0) {
    session_note(session, "接着画没有做成");
    return false;
  }
  /* It runs the way it did: going on from its start turned the list round. */
  sk->entities[made].flag |= e.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_REVERSED);
  if (session->reenter_start) {
    sk->entities[made].flag ^= SKETCH_ENT_REVERSED;
  }
  session_pass_uid(sk, e.uid, made);
  session->active_line = session_replace_spline(sk, ent, made);
  session->reenter_ent = -1;
  session->spline_pts.clear();
  session->phase = 0;
  session->anchor = -1;
  session_solve(C, session, sk, true);
  if (!session->keep_status) {
    char note[160];
    SNPRINTF(note,
             closed ? "已接着画完并闭合：曲线现在有 %d 个点" : "已接着画完：曲线现在有 %d 个点，原来的点不变",
             int(pts.size()));
    session_note(session, note);
  }
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Sharp corners (35.2)
 * \{ */

/**
 * Make the curve sharp at \a point, or smooth again.
 * A control point of a control-point curve is repeated as many times as the degree: the curve
 * passes through it with a corner, and dragging it drags the corner; again, and the copies go.
 * A through point of a through-point curve gets its two handles apart (the curve is split there
 * with a handle each side, Alt+H) so they can make a corner; again, and they are held in line.
 * \return 1 sharp, 0 smooth again, -1 when \a point shapes no curve, -2 at an end of an open
 * control-point curve (always sharp), -3 on a closed through-point curve, -4 with too many points.
 */
static int session_cv_toggle_kink(Sketch *sk, int point)
{
  /* The end two through-point curves share after Alt+H: a handle line from it each side. */
  Vector<int> handles;
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &o = sk->entities[i];
    if (o.type == SKETCH_ENT_LINE && (o.flag & SKETCH_ENT_CONSTRUCTION) && !(o.flag & SKETCH_ENT_REFERENCE) &&
        o.p0 == point)
    {
      handles.append(i);
    }
  }
  bool fit = false;
  const int ent = session_curve_of_point(sk, point, &fit);
  if (ent < 0 || (fit && handles.size() == 2)) {
    if (handles.size() != 2) {
      return -1;
    }
    for (int c = 0; c < sk->constraints_num; c++) {
      const SketchConstraint &con = sk->constraints[c];
      if (con.type == SKETCH_CONS_COLLINEAR &&
          ((con.entity_a == handles[0] && con.entity_b == handles[1]) ||
           (con.entity_a == handles[1] && con.entity_b == handles[0])))
      {
        session_delete_constraint(sk, c);
        return 1;
      }
    }
    session_add_constraint(sk, SKETCH_CONS_COLLINEAR, handles[0], handles[1], 0, 0, 0.0f, nullptr);
    return 0;
  }
  const SketchEntity e = sk->entities[ent];
  const bool closed = (e.flag & SKETCH_ENT_CYCLIC) != 0;
  if (fit) {
    if (closed) {
      return -3;
    }
    const Vector<int> fp = session_fit_points(sk, ent);
    if (fp.first() == point || fp.last() == point) {
      return -1;
    }
    const int before = sk->constraints_num;
    if (!session_curve_show_handle(sk, point)) {
      return -1;
    }
    /* Alt+H holds the two new handles in line: that is what goes. */
    for (int c = sk->constraints_num - 1; c >= 0 && c >= before - 1; c--) {
      if (sk->constraints[c].type == SKETCH_CONS_COLLINEAR) {
        session_delete_constraint(sk, c);
        break;
      }
    }
    return 1;
  }
  Vector<int> ids;
  for (int k = 0; k < e.p1; k++) {
    ids.append(sk->extra_pts[e.p0 + k]);
  }
  const int n = int(ids.size());
  const int at = int(ids.first_index_of(point));
  /* How many times the point is there in a row (round the loop of a closed curve). */
  int run = 0;
  for (int k = 0; k < n; k++) {
    run += ids[k] == point;
  }
  Vector<int> out;
  bool kinked = false;
  if (run >= 2) {
    for (int k = 0; k < n; k++) {
      if (ids[k] != point || !out.contains(point)) {
        out.append(ids[k]);
      }
    }
    if (closed && out.size() > 1 && out.first() == out.last()) {
      out.pop_last();
    }
  }
  else {
    if (!closed && (at == 0 || at == n - 1)) {
      return -2;
    }
    const int p = BKE_sketch_spline_order(e) - 1;
    out = ids;
    for (int k = 1; k < p; k++) {
      out.insert(at, point);
    }
    kinked = true;
  }
  if (out.size() > 64 || out.size() < 2) {
    return -4;
  }
  const int order = std::min(BKE_sketch_spline_order(e), int(out.size()) - (closed ? 1 : 0));
  const int made = session_push_spline(sk, out.data(), int(out.size()), std::max(order, 2));
  sk->entities[made].flag |= e.flag & (SKETCH_ENT_CYCLIC | SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_REVERSED |
                                       SKETCH_ENT_SEAM);
  /* Even knots: own knots no longer match the number of controls. What held the old curve holds
   * this one, its contact parameters found again. */
  for (int i = 0; i < sk->constraints_num; i++) {
    SketchConstraint &con = sk->constraints[i];
    if (con.entity_a == ent || con.entity_b == ent) {
      con.entity_a = (con.entity_a == ent) ? made : con.entity_a;
      con.entity_b = (con.entity_b == ent) ? made : con.entity_b;
      con.flag &= ~SKETCH_CONS_PARAM_SET;
    }
  }
  session_pass_uid(sk, e.uid, made);
  session_replace_spline(sk, ent, made);
  return kinked ? 1 : 0;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Curves as control-point curves (35.5)
 * \{ */

/**
 * Line, arc, circle, ellipse, elliptical arc or conic \a ent as a control-point curve, only when
 * asked (an analytic curve keeps its sizes as it is). A line is an exact cubic; the others are
 * exact rational quadratics (35.4, #session_conic_rational), or, should that fail, cubics fitted
 * with as few controls as stay within a ten-thousandth of their size (\a r_err, the largest
 * distance; 0 when exact). An open curve keeps its end points, so what is joined there stays
 * joined. \return The new spline, or -1.
 */
static int session_cv_to_spline(Sketch *sk, int ent, double *r_err)
{
  *r_err = 0.0;
  SketchCurve c;
  if (ent < 0 || ent >= sk->entities_num || !session_curve(sk, ent, c)) {
    return -1;
  }
  const SketchEntity e = sk->entities[ent];
  if (!ELEM(e.type, SKETCH_ENT_LINE, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC)) {
    return -1;
  }
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  const bool closed = c.closed();
  int first = -1, last = -1;
  if (e.type == SKETCH_ENT_LINE || e.type == SKETCH_ENT_CONIC) {
    first = e.p0;
    last = e.p1;
  }
  else if (!closed) {
    first = e.p1;
    last = e.p2;
  }
  if (!closed && session_idx_ok(sk, first) && session_idx_ok(sk, last)) {
    /* The new curve starts where the evaluator starts the drawn span (a clockwise arc at its end). */
    const double2 s = c.start();
    if (math::distance(s, double2(sk->points[last].co[0], sk->points[last].co[1])) <
        math::distance(s, double2(sk->points[first].co[0], sk->points[first].co[1])))
    {
      std::swap(first, last);
    }
  }
  Vector<double2> ctrl;
  Vector<double> weights;
  Vector<float> own_knots;
  int order = 4;
  bool rational_closed = false;
  if (e.type == SKETCH_ENT_LINE) {
    const double2 a = c.start(), b = c.end();
    ctrl = {a, a + (b - a) / 3.0, a + (b - a) * (2.0 / 3.0), b};
  }
  else if (session_conic_rational(c, e, ctrl, weights, own_knots, rational_closed) &&
           rational_closed == closed && ctrl.size() <= 64)
  {
    order = 3;
  }
  else {
    ctrl.clear();
    weights.clear();
    own_knots.clear();
    double2 lo, hi;
    BKE_sketch_curve_bounds(c, lo, hi);
    const double tol = std::max(math::distance(lo, hi), 1.0e-6) * 1.0e-4;
    /* Samples evenly in the curve's parameter, which runs evenly round a circle. */
    const int m = 400;
    Vector<double2> pts;
    Vector<double> ts;
    for (int i = 0; i < (closed ? m : m + 1); i++) {
      const double f = double(i) / double(m);
      pts.append(c.eval(c.at_frac(f)));
      ts.append(f);
    }
    double best = DBL_MAX;
    for (int n = closed ? 4 : 4; n <= 32; n++) {
      Vector<double2> trial;
      if (!session_fit_spline(pts, ts, n, closed, trial)) {
        continue;
      }
      SketchCurve s;
      session_freehand_curve(trial, closed, s);
      double worst = 0.0;
      for (int k = 0; k <= 4 * m; k++) {
        const double2 q = s.eval(s.t0 + (s.t1 - s.t0) * double(k) / double(4 * m));
        worst = std::max(worst, BKE_sketch_curve_closest(c, q, false, nullptr));
      }
      if (worst < best) {
        best = worst;
        ctrl = trial;
      }
      if (worst <= tol) {
        break;
      }
    }
    if (ctrl.is_empty()) {
      return -1;
    }
    *r_err = best <= tol * 1.0e-3 ? 0.0 : best;
  }
  Vector<int> ids;
  for (int i = 0; i < ctrl.size(); i++) {
    if (!closed && i == 0 && session_idx_ok(sk, first)) {
      ids.append(first);
    }
    else if (!closed && i == ctrl.size() - 1 && session_idx_ok(sk, last)) {
      ids.append(last);
    }
    else {
      ids.append(session_add_point(sk, float(ctrl[i].x), float(ctrl[i].y), 0, z, as_3d));
      if (!weights.is_empty()) {
        session_set_weight(sk, ids.last(), weights[i]);
      }
    }
  }
  const int made = session_push_spline(sk, ids.data(), int(ids.size()), order);
  sk->entities[made].flag |= e.flag & SKETCH_ENT_CONSTRUCTION;
  if (closed) {
    sk->entities[made].flag |= SKETCH_ENT_CYCLIC;
  }
  if (!own_knots.is_empty()) {
    sk->entities[made].p2 = session_push_knots(sk, int(own_knots.size()), own_knots.data());
  }
  session_pass_uid(sk, e.uid, made);
  const Vector<int> gone = {ent};
  const Vector<int> keep = {made};
  const Vector<int> now = session_delete_keeping(sk, gone, keep);
  return now.is_empty() ? -1 : now[0];
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Commands
 * \{ */

/** Sharp corner, degree up and down, and to a control-point curve. \return False for other commands. */
static bool session_run_cv_edit(bContext *C, SketchSession *session, Sketch *sk, int cmd, const float xy[2], float tol)
{
  if (session_run_cv_weight(C, session, sk, cmd, xy, tol)) {
    return true;
  }
  if (!ELEM(cmd, SKETCH_KM_CURVE_KINK, SKETCH_KM_CURVE_DEGREE_UP, SKETCH_KM_CURVE_DEGREE_DOWN, SKETCH_KM_CURVE_TO_SPLINE)) {
    return false;
  }
  auto finish = [&](const char *text, int active) {
    session_forget_picks(session);
    session->active_line = active;
    session_publish(C, session, sk);
    session_solve(C, session, sk, true);
    if (!session->keep_status) {
      session_note(session, text);
    }
  };
  if (cmd == SKETCH_KM_CURVE_KINK) {
    const int point = session_picked_point(session, sk, xy, tol);
    const int r = (point >= 0) ? session_cv_toggle_kink(sk, point) : -1;
    switch (r) {
      case 1:
        finish("已改成尖角：控制点曲线在这个点折一下（控制点叠了起来，拖它就拖尖角）；通过点曲线这一点两侧的手柄解开，拖手柄折出尖角。再按一次恢复光滑",
               -1);
        break;
      case 0:
        finish("已恢复光滑", -1);
        break;
      case -2:
        session_note(session, "尖角：开放曲线的两端本来就是尖的，选中间的控制点");
        break;
      case -3:
        session_note(session, "尖角：闭合的通过点曲线先用 开口 断开，或者转成控制点曲线");
        break;
      case -4:
        session_note(session, "尖角：控制点太多（最多 64 个）");
        break;
      default:
        session_note(session, "尖角：先选曲线上的一个控制点或通过点");
        break;
    }
    return true;
  }
  if (cmd == SKETCH_KM_CURVE_TO_SPLINE) {
    Vector<int> ents;
    for (const int e : session_picks(session, sk)) {
      if (ELEM(sk->entities[e].type, SKETCH_ENT_LINE, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC) &&
          !(sk->entities[e].flag & SKETCH_ENT_REFERENCE))
      {
        ents.append(e);
      }
    }
    if (ents.is_empty()) {
      const int near = session_nearest_curve(sk, xy, tol);
      if (near >= 0 && ELEM(sk->entities[near].type, SKETCH_ENT_LINE, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC)) {
        ents.append(near);
      }
    }
    if (ents.is_empty()) {
      session_note(session, "转成控制点曲线：选直线、圆弧、圆、椭圆或圆锥曲线");
      return true;
    }
    /* Converting renumbers: find each again by its uid, or by being the only one. */
    Vector<int> uids;
    for (const int e : ents) {
      uids.append(sk->entities[e].uid);
    }
    int done = 0, active = -1;
    double worst = 0.0;
    for (int k = 0; k < ents.size(); k++) {
      const int e = (uids[k] > 0) ? session_ent_of_uid(sk, uids[k]) : (ents.size() == 1 ? ents[0] : -1);
      double err = 0.0;
      const int made = (e >= 0) ? session_cv_to_spline(sk, e, &err) : -1;
      if (made >= 0) {
        done++;
        active = made;
        worst = std::max(worst, err);
      }
    }
    char note[192];
    if (done == 0) {
      STRNCPY(note, "没有转成控制点曲线");
    }
    else if (worst == 0.0) {
      SNPRINTF(note, "已把 %d 条转成控制点曲线，形状不变（圆、椭圆、圆锥曲线是带权值的二次曲线；一次性：原来的尺寸和约束去掉）", done);
    }
    else {
      SNPRINTF(note,
               "已把 %d 条转成控制点曲线（有的只能三次拟合，最大偏差 %.3g；原来的尺寸和约束去掉）",
               done,
               worst);
    }
    finish(note, active);
    return true;
  }
  /* Degree up or down. */
  int ent = -1;
  for (const int e : session_picks(session, sk)) {
    if (sk->entities[e].type == SKETCH_ENT_SPLINE && !(sk->entities[e].flag & SKETCH_ENT_FIT)) {
      ent = e;
      break;
    }
  }
  if (ent < 0) {
    const int near = session_nearest_curve(sk, xy, tol);
    ent = (near >= 0 && sk->entities[near].type == SKETCH_ENT_SPLINE && !(sk->entities[near].flag & SKETCH_ENT_FIT)) ?
              near :
              -1;
  }
  if (ent < 0) {
    session_note(session, "阶数：先选一条控制点曲线（通过点曲线先转成控制点曲线）");
    return true;
  }
  const int from = BKE_sketch_spline_order(sk->entities[ent]) - 1;
  const int to = from + (cmd == SKETCH_KM_CURVE_DEGREE_UP ? 1 : -1);
  if (to < 2 || to > 7) {
    session_note(session, to < 2 ? "阶数：已经是二次，不能再降" : "阶数：已经是七次，不能再升");
    return true;
  }
  if (BKE_sketch_spline_weighted(sk, sk->entities[ent])) {
    session_note(session, "阶数：带权值的曲线不能升降阶（先把权值都改回 1）");
    return true;
  }
  double err = 0.0;
  const int made = session_curve_set_degree(sk, ent, to + 1, &err);
  if (made < 0) {
    session_note(session, "阶数没有改成（控制点太多，或者点太少放不下这个阶数）");
    return true;
  }
  char note[160];
  if (err == 0.0) {
    SNPRINTF(note, "已改成 %d 次：形状不变，控制点 %d 个", to, sk->entities[made].p1);
  }
  else {
    SNPRINTF(note, "已改成 %d 次（降阶是拟合），最大偏差 %.3g，控制点 %d 个", to, err, sk->entities[made].p1);
  }
  finish(note, made);
  return true;
}

/** \} */
