/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Curve topology in the sketch (round 4, phase 30): curves joined end to end. A chain of curves
 * that meet end to end is already written as one NURBS, so joining puts the
 * ends on one point; two splines that meet also become one control-point curve, so their control
 * points edit as one. Lines, arcs, elliptical arcs and conics keep their exact
 * shapes and stay their own entities. Included in editcurve_sketch_session.inc.
 */

/** Find entities again after a delete renumbers them, as #SESSION_ENT_KEEP_MARK does. */
static constexpr int SESSION_ENT_TOPO_MARK = 1 << 29;
static constexpr int SESSION_ENT_TOPO_A = 1 << 28;
static constexpr int SESSION_ENT_TOPO_B = 1 << 27;
static constexpr int SESSION_ENT_TOPO_ALL = SESSION_ENT_TOPO_MARK | SESSION_ENT_TOPO_A |
                                            SESSION_ENT_TOPO_B;

static int session_topo_find(const Sketch *sk, int bit)
{
  for (int i = 0; i < sk->entities_num; i++) {
    if (sk->entities[i].flag & bit) {
      return i;
    }
  }
  return -1;
}

/** A drawn curve with two separate ends another curve can be joined to. */
static bool session_topo_open(const Sketch *sk, int ent)
{
  if (ent < 0 || ent >= sk->entities_num) {
    return false;
  }
  const SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_POINT ||
      (e.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_REFERENCE | SKETCH_ENT_DERIVED)))
  {
    return false;
  }
  const int a = session_curve_end_point(sk, ent, false);
  const int b = session_curve_end_point(sk, ent, true);
  return a >= 0 && b >= 0 && a != b;
}

/** How many ends of drawn curves are at point \a p. */
static int session_topo_end_uses(const Sketch *sk, int p)
{
  int n = 0;
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.type == SKETCH_ENT_POINT || (e.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_REFERENCE))) {
      continue;
    }
    n += int(session_curve_end_point(sk, i, false) == p) + int(session_curve_end_point(sk, i, true) == p);
  }
  return n;
}

static bool session_topo_point_held(const Sketch *sk, int p)
{
  return (sk->points[p].flag & (SKETCH_POINT_LOCK_X | SKETCH_POINT_LOCK_Y | SKETCH_POINT_REF)) != 0;
}

/** The point a constraint names with entity \a ent and \a sub, or -1 (a body, a spline). */
static int session_topo_cons_point(const Sketch *sk, int ent, int sub)
{
  if (ent < 0 || ent >= sk->entities_num || sk->entities[ent].type == SKETCH_ENT_SPLINE) {
    return -1;
  }
  const SketchEntity &e = sk->entities[ent];
  const int p = sub == SKETCH_SUB_P0 ? e.p0 : sub == SKETCH_SUB_P1 ? e.p1 : sub == SKETCH_SUB_P2 ? e.p2 : -1;
  return session_idx_ok(sk, p) ? p : -1;
}

/** Drop the constraints \a drop says to, with their names. */
static void session_topo_drop_constraints(Sketch *sk, Span<bool> drop)
{
  int kept = 0;
  for (int i = 0; i < sk->constraints_num; i++) {
    if (drop[i]) {
      continue;
    }
    sk->constraints[kept] = sk->constraints[i];
    if (sk->names != nullptr && kept != i) {
      memcpy(sk->names + size_t(kept) * 64, sk->names + size_t(i) * 64, 64);
    }
    kept++;
  }
  sk->constraints_num = kept;
}

/**
 * Point \a gone becomes point \a keep in every curve. Constraints that only tied the two together
 * (coincident, a zero distance, level or plumb) go.
 */
static void session_merge_point(Sketch *sk, int keep, int gone)
{
  if (keep == gone) {
    return;
  }
  for (int i = 0; i < sk->entities_num; i++) {
    SketchEntity &e = sk->entities[i];
    if (e.type == SKETCH_ENT_SPLINE) {
      if (session_spline_ok(sk, e)) {
        for (int k = 0; k < e.p1; k++) {
          if (sk->extra_pts[e.p0 + k] == gone) {
            sk->extra_pts[e.p0 + k] = keep;
          }
        }
      }
      continue;
    }
    for (int *p : {&e.p0, &e.p1, &e.p2}) {
      if (*p == gone) {
        *p = keep;
      }
    }
  }
  Vector<bool> drop(sk->constraints_num, false);
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (!ELEM(c.type,
              SKETCH_CONS_COINCIDENT,
              SKETCH_CONS_DISTANCE,
              SKETCH_CONS_HORIZONTAL,
              SKETCH_CONS_VERTICAL))
    {
      continue;
    }
    const int pa = session_topo_cons_point(sk, c.entity_a, c.sub_a);
    const int pb = session_topo_cons_point(sk, c.entity_b, c.sub_b);
    drop[i] = pa >= 0 && pa == pb;
  }
  session_topo_drop_constraints(sk, drop);
}

/** Remove the points no entity uses any more. Links find their points by place, not number. */
static void session_drop_unused_points(Sketch *sk)
{
  Vector<bool> used(sk->points_num, false);
  Vector<int> pts;
  for (int i = 0; i < sk->entities_num; i++) {
    session_ent_points(sk, sk->entities[i], pts);
    for (const int p : pts) {
      used[p] = true;
    }
  }
  Vector<int> map(sk->points_num, -1);
  int n = 0;
  for (int i = 0; i < sk->points_num; i++) {
    if (used[i]) {
      map[i] = n;
      sk->points[n++] = sk->points[i];
    }
  }
  if (n == sk->points_num) {
    return;
  }
  const int old_num = sk->points_num;
  sk->points_num = n;
  auto remap = [&](int p) { return (p >= 0 && p < old_num) ? map[p] : -1; };
  for (int i = 0; i < sk->entities_num; i++) {
    SketchEntity &e = sk->entities[i];
    if (e.type == SKETCH_ENT_SPLINE) {
      if (e.p0 >= 0 && e.p1 > 0 && e.p0 + e.p1 <= sk->extra_pts_num) {
        for (int k = 0; k < e.p1; k++) {
          sk->extra_pts[e.p0 + k] = remap(sk->extra_pts[e.p0 + k]);
        }
      }
      continue;
    }
    e.p0 = remap(e.p0);
    e.p1 = remap(e.p1);
    e.p2 = remap(e.p2);
  }
}

/** The controls and clamped knots (on 0 to 1) of an open control-point spline, from end to end. */
struct SessionTopoPiece {
  Vector<int> ids;
  Vector<double> knots;
  int degree = 0;
  double length = 0.0;
  bool reversed = false;
};

static bool session_topo_piece(const Sketch *sk, int ent, bool reverse, SessionTopoPiece &r)
{
  const SketchEntity &e = sk->entities[ent];
  SketchCurve c;
  Vector<double> U;
  if (e.type != SKETCH_ENT_SPLINE || (e.flag & (SKETCH_ENT_FIT | SKETCH_ENT_CYCLIC)) ||
      !session_spline_ok(sk, e) || !session_curve(sk, ent, c) || !BKE_sketch_spline_knots(sk, e, U))
  {
    return false;
  }
  const int p = BKE_sketch_spline_order(e) - 1;
  const int n = e.p1;
  const double lo = U[p], hi = U[n];
  if (hi - lo < 1.0e-12) {
    return false;
  }
  r = {};
  r.degree = p;
  r.length = c.length;
  r.reversed = reverse;
  for (int k = 0; k < n; k++) {
    r.ids.append(sk->extra_pts[e.p0 + k]);
  }
  for (const double u : U) {
    r.knots.append(std::clamp((u - lo) / (hi - lo), 0.0, 1.0));
  }
  if (reverse) {
    std::reverse(r.ids.begin(), r.ids.end());
    Vector<double> back;
    for (int i = r.knots.size() - 1; i >= 0; i--) {
      back.append(1.0 - r.knots[i]);
    }
    r.knots = back;
  }
  return true;
}

/**
 * One control-point spline of \a a then \a b, which share the last control of \a a and the first
 * of \a b: their controls in a row, and the knots of each squeezed into its share of 0 to 1 by
 * length, the join repeated to a corner knot, so the shape is the same. \return The new entity,
 * or -1. \a r_share is where \a a ends.
 */
static int session_topo_concat(Sketch *sk, const SessionTopoPiece &a, const SessionTopoPiece &b, double *r_share)
{
  const int p = a.degree;
  const int na = a.ids.size(), nb = b.ids.size();
  const int n = na + nb - 1;
  if (b.degree != p || n > 64 || a.ids.last() != b.ids.first()) {
    return -1;
  }
  const double total = a.length + b.length;
  const double s = total > 1.0e-12 ? std::clamp(a.length / total, 0.02, 0.98) : 0.5;
  Vector<int> ids(a.ids);
  for (int k = 1; k < nb; k++) {
    ids.append(b.ids[k]);
  }
  Vector<float> knots;
  for (int i = 0; i <= p; i++) {
    knots.append(0.0f);
  }
  for (int i = p + 1; i < na; i++) {
    knots.append(float(s * a.knots[i]));
  }
  for (int i = 0; i < p; i++) {
    knots.append(float(s));
  }
  for (int i = p + 1; i < nb; i++) {
    knots.append(float(s + (1.0 - s) * b.knots[i]));
  }
  for (int i = 0; i <= p; i++) {
    knots.append(1.0f);
  }
  BLI_assert(knots.size() == n + p + 1);
  const int ent = session_push_spline(sk, ids.data(), n, p + 1);
  if (ent < 0) {
    return -1;
  }
  sk->entities[ent].p2 = session_push_knots(sk, int(knots.size()), knots.data());
  *r_share = s;
  return ent;
}

/**
 * The constraints on splines \a a and \a b, now joined as \a m (\a a first, ending at \a share),
 * go to \a m: an end that is not the join stays an end, a parameter on either curve moves to its
 * part of \a m, and contact points start again from the nearest point. Constraints at the join,
 * between the two, or pairing points of \a a or \a b with another spline, are left on \a a to go
 * when it does.
 */
static void session_topo_rehome(
    Sketch *sk, int a, const SessionTopoPiece &pa, int b, const SessionTopoPiece &pb, int m, double share)
{
  for (int i = 0; i < sk->constraints_num; i++) {
    SketchConstraint &c = sk->constraints[i];
    const bool on_a = ELEM(a, c.entity_a, c.entity_b), on_b = ELEM(b, c.entity_a, c.entity_b);
    if (!on_a && !on_b) {
      continue;
    }
    bool drop = (on_a && on_b) || (c.type == SKETCH_CONS_SYMMETRIC && c.sub_a == SKETCH_SUB_BODY);
    SketchConstraint moved = c;
    for (const int side : {0, 1}) {
      int &ent = side ? moved.entity_b : moved.entity_a;
      int &sub = side ? moved.sub_b : moved.sub_a;
      if (ent != a && ent != b) {
        continue;
      }
      const bool first = ent == a;
      const SessionTopoPiece &piece = first ? pa : pb;
      ent = m;
      if (ELEM(sub, SKETCH_SUB_P0, SKETCH_SUB_P1) && c.type != SKETCH_CONS_SPLINE_POINT) {
        /* An end of the spline (smooth, curvature, tangent at an end). */
        const bool at_end = (sub == SKETCH_SUB_P1) != piece.reversed;
        if (at_end == first) {
          drop = true;
        }
        sub = first ? SKETCH_SUB_P0 : SKETCH_SUB_P1;
      }
    }
    if (drop) {
      continue;
    }
    if (c.type == SKETCH_CONS_SPLINE_POINT && ELEM(c.entity_a, a, b)) {
      const bool first = c.entity_a == a;
      const SessionTopoPiece &piece = first ? pa : pb;
      const double t = piece.reversed ? 1.0 - double(c.value) : double(c.value);
      moved.value = float(first ? share * t : share + (1.0 - share) * t);
    }
    moved.flag &= ~SKETCH_CONS_PARAM_SET;
    c = moved;
  }
}

/** What #session_join_curves did, for the status line. */
struct SessionJoinReport {
  int joins = 0;
  int merged = 0;
  /** Ends that met with nothing to close, or splines left apart (degree, too many controls). */
  int kept_apart = 0;
  float moved = 0.0f;
  /** The nearest gap left that was too wide, or -1. */
  float gap = -1.0f;
  /** Both ends of the nearest gap were fixed. */
  bool held = false;
  /** Two curves that already meet and stay two (lines, arcs). */
  bool already = false;
};

/** Through-point splines \a bit names become control-point splines, with the same shape. */
static bool session_topo_controls(Sketch *sk, int bit)
{
  const int ent = session_topo_find(sk, bit);
  if (ent < 0) {
    return false;
  }
  if (!(sk->entities[ent].flag & SKETCH_ENT_FIT)) {
    return true;
  }
  bool exact = false;
  return session_curve_convert(sk, ent, &exact) >= 0 && session_topo_find(sk, bit) >= 0;
}

/** The point that is an end of both \a a and \a b, or -1. */
static int session_topo_joint(const Sketch *sk, int a, int b)
{
  for (const bool ea : {false, true}) {
    const int p = session_curve_end_point(sk, a, ea);
    if (p >= 0 && (p == session_curve_end_point(sk, b, false) || p == session_curve_end_point(sk, b, true))) {
      return p;
    }
  }
  return -1;
}

/**
 * Splines \a a and \a b, which end on the same point, as one control-point spline. A through-point
 * curve becomes a control-point curve first (same shape); a cubic and a quintic meet as quintics.
 * \return The new entity, or -1 with the two left as they were but for those conversions.
 */
static int session_topo_merge(Sketch *sk, int a, int b)
{
  /* A mirror or a pattern names its curves by uid: one of them going would break it. */
  const Vector<SessionPatternRec> recs = session_patterns_get(sk);
  if (session_pattern_of(sk, recs, a) >= 0 || session_pattern_of(sk, recs, b) >= 0) {
    return -1;
  }
  for (int i = 0; i < sk->entities_num; i++) {
    sk->entities[i].flag &= ~(SESSION_ENT_TOPO_A | SESSION_ENT_TOPO_B);
  }
  sk->entities[a].flag |= SESSION_ENT_TOPO_A;
  sk->entities[b].flag |= SESSION_ENT_TOPO_B;
  if (!session_topo_controls(sk, SESSION_ENT_TOPO_A) || !session_topo_controls(sk, SESSION_ENT_TOPO_B)) {
    return -1;
  }
  int order[2] = {BKE_sketch_spline_order(sk->entities[session_topo_find(sk, SESSION_ENT_TOPO_A)]),
                  BKE_sketch_spline_order(sk->entities[session_topo_find(sk, SESSION_ENT_TOPO_B)])};
  if (order[0] != order[1]) {
    /* A cubic goes up to a quintic exactly; other degrees stay apart. */
    if (!((order[0] == 4 && order[1] == 6) || (order[0] == 6 && order[1] == 4))) {
      return -1;
    }
    const int bit = order[0] == 4 ? SESSION_ENT_TOPO_A : SESSION_ENT_TOPO_B;
    int new_order = 0;
    double err = 0.0;
    if (session_curve_toggle_degree(sk, session_topo_find(sk, bit), &new_order, &err) < 0 ||
        new_order != 6 || session_topo_find(sk, bit) < 0)
    {
      return -1;
    }
  }
  /* The conversions drop points, which renumbers them: find the join again. */
  a = session_topo_find(sk, SESSION_ENT_TOPO_A);
  b = session_topo_find(sk, SESSION_ENT_TOPO_B);
  const int joint = session_topo_joint(sk, a, b);
  SessionTopoPiece pa, pb;
  if (joint < 0 || !session_topo_piece(sk, a, session_curve_end_point(sk, a, false) == joint, pa) ||
      !session_topo_piece(sk, b, session_curve_end_point(sk, b, true) == joint, pb))
  {
    return -1;
  }
  double share = 0.5;
  const int m = session_topo_concat(sk, pa, pb, &share);
  if (m < 0) {
    return -1;
  }
  sk->entities[m].flag |= sk->entities[a].flag & SESSION_ENT_TOPO_MARK;
  session_topo_rehome(sk, a, pa, b, pb, m, share);
  session_pass_uid(sk, sk->entities[a].uid, m);
  const Vector<int> gone = {a, b};
  const Vector<int> keep = {m};
  const Vector<int> now = session_delete_keeping(sk, gone, keep);
  return now.is_empty() ? -1 : now[0];
}

/**
 * Put end \a pa of curve \a a and end \a pb of curve \a b on one point. A fixed end stays where it
 * is; the end of a line or a spline goes onto the end of an arc, an elliptical arc or a conic,
 * which keeps its exact shape; else both meet halfway. \return The point they share, or -1 when
 * both ends are fixed apart. \a r_moved is how far an end went.
 */
static int session_topo_weld(Sketch *sk, int a, int pa, int b, int pb, float *r_moved)
{
  auto flexible = [&](int e) { return ELEM(sk->entities[e].type, SKETCH_ENT_LINE, SKETCH_ENT_SPLINE); };
  const float d = len_v2v2(sk->points[pa].co, sk->points[pb].co);
  const bool hold_a = session_topo_point_held(sk, pa);
  const bool hold_b = session_topo_point_held(sk, pb);
  if (hold_a && hold_b && d > 1.0e-6f) {
    return -1;
  }
  int keep = pa, gone = pb;
  *r_moved = d;
  if (hold_a || hold_b) {
    if (hold_b) {
      std::swap(keep, gone);
    }
  }
  else if (flexible(a) != flexible(b)) {
    if (flexible(a)) {
      std::swap(keep, gone);
    }
  }
  else {
    float mid[2];
    mid_v2_v2v2(mid, sk->points[pa].co, sk->points[pb].co);
    keep = std::min(pa, pb);
    gone = std::max(pa, pb);
    copy_v2_v2(sk->points[keep].co, mid);
    *r_moved = 0.5f * d;
  }
  session_merge_point(sk, keep, gone);
  return keep;
}

/**
 * Join the curves \a picks end to end. With two curves, at their nearest ends however far apart
 *; with more, wherever two free ends are within \a reach, nearest first. A gap closes by moving the end of a line or a spline onto the end of an arc, an
 * elliptical arc or a conic, else both ends to the middle; a fixed end stays where it is. Two
 * splines that then meet become one. Nothing is solved here. \return Indexes of the joined
 * curves, as they are at the end.
 */
static Vector<int> session_join_curves(Sketch *sk, Span<int> picks, float reach, SessionJoinReport &r)
{
  r = {};
  for (int i = 0; i < sk->entities_num; i++) {
    sk->entities[i].flag &= ~SESSION_ENT_TOPO_ALL;
  }
  int count = 0;
  for (const int e : picks) {
    if (session_topo_open(sk, e) && !(sk->entities[e].flag & SESSION_ENT_TOPO_MARK)) {
      sk->entities[e].flag |= SESSION_ENT_TOPO_MARK;
      count++;
    }
  }
  const bool two = count == 2;
  auto is_spline = [&](int e) { return sk->entities[e].type == SKETCH_ENT_SPLINE; };
  Set<std::pair<int, int>> skip;
  for (int iter = 0; iter < 256 && count >= 2; iter++) {
    Vector<int> marked;
    for (int i = 0; i < sk->entities_num; i++) {
      if ((sk->entities[i].flag & SESSION_ENT_TOPO_MARK) && session_topo_open(sk, i)) {
        marked.append(i);
      }
    }
    struct Best {
      int a = -1, b = -1, pa = -1, pb = -1;
      float d = FLT_MAX;
    } best;
    for (int x = 0; x < marked.size(); x++) {
      for (int y = x + 1; y < marked.size(); y++) {
        for (const bool ea : {false, true}) {
          for (const bool eb : {false, true}) {
            const int pa = session_curve_end_point(sk, marked[x], ea);
            const int pb = session_curve_end_point(sk, marked[y], eb);
            if (skip.contains({std::min(pa, pb), std::max(pa, pb)})) {
              continue;
            }
            float d = 0.0f;
            if (pa == pb) {
              if (session_topo_end_uses(sk, pa) != 2) {
                continue;
              }
            }
            else {
              if (session_topo_end_uses(sk, pa) != 1 || session_topo_end_uses(sk, pb) != 1) {
                continue;
              }
              d = len_v2v2(sk->points[pa].co, sk->points[pb].co);
              if (!two && d > reach) {
                r.gap = (r.gap < 0.0f) ? d : std::min(r.gap, d);
                continue;
              }
            }
            if (d < best.d) {
              best = {marked[x], marked[y], pa, pb, d};
            }
          }
        }
      }
    }
    if (best.a < 0) {
      break;
    }
    const std::pair<int, int> key = {std::min(best.pa, best.pb), std::max(best.pa, best.pb)};
    int joint = best.pa;
    if (best.pa == best.pb) {
      /* Already meeting: only two splines have anything left to do. */
      if (!(is_spline(best.a) && is_spline(best.b))) {
        skip.add(key);
        r.already = true;
        if (two) {
          break;
        }
        continue;
      }
    }
    else {
      float moved = 0.0f;
      joint = session_topo_weld(sk, best.a, best.pa, best.b, best.pb, &moved);
      if (joint < 0) {
        skip.add(key);
        r.held = true;
        if (two) {
          break;
        }
        continue;
      }
      r.moved = std::max(r.moved, moved);
    }
    r.joins++;
    skip.add(key);
    if (is_spline(best.a) && is_spline(best.b) && session_topo_end_uses(sk, joint) == 2) {
      if (session_topo_merge(sk, best.a, best.b) >= 0) {
        r.merged++;
        count--;
      }
      else {
        r.kept_apart++;
      }
      /* Points were renumbered: the pairs set aside name other points now. */
      skip.clear();
    }
    if (two) {
      break;
    }
  }
  Vector<int> out;
  for (int i = 0; i < sk->entities_num; i++) {
    if (sk->entities[i].flag & SESSION_ENT_TOPO_MARK) {
      out.append(i);
    }
    sk->entities[i].flag &= ~SESSION_ENT_TOPO_ALL;
  }
  session_drop_unused_points(sk);
  return out;
}

/** Ctrl+J. \return True: the command was handled, whatever came of it. */
static bool session_run_join(bContext *C, SketchSession *session, Sketch *sk, float tol)
{
  const Vector<int> picks = session_picks(session, sk);
  int open = 0;
  float shortest = FLT_MAX;
  for (const int e : picks) {
    if (session_topo_open(sk, e)) {
      open++;
      shortest = std::min(shortest, session_curve_span(sk, e));
    }
  }
  if (open < 2) {
    session_note(session, "拼接：选两条或更多开放曲线（Shift 加选），再按 Ctrl+J。闭合的曲线和圆没有端点可接");
    return true;
  }
  int conflicts_before = 0;
  for (int i = 0; i < sk->constraints_num; i++) {
    conflicts_before += (sk->constraints[i].flag & SKETCH_CONS_CONFLICT) != 0;
  }
  const float reach = std::max(tol, 0.1f * shortest);
  SessionJoinReport rep;
  const Vector<int> joined = session_join_curves(sk, picks, reach, rep);
  if (rep.joins == 0) {
    char note[256];
    if (rep.held) {
      STRNCPY(note, "拼接没有做：最近的两个端点都固定着。先解开一个（Shift+F）");
    }
    else if (rep.already) {
      STRNCPY(note, "这几条曲线已经首尾相接（直线、圆弧接在一起本来就是一条链，写出时是一条曲线）");
    }
    else if (rep.gap >= 0.0f) {
      SNPRINTF(note,
               "拼接没有做：最近的两个空端点相距 %.4g，超过拼接距离 %.4g。只选这两条再按 Ctrl+J，不管多远都接",
               rep.gap,
               reach);
    }
    else {
      STRNCPY(note, "拼接：没有可以接的空端点（端点已经接着别的曲线）");
    }
    session_note(session, note);
    return true;
  }
  SketchSolveResult info;
  const char *err = nullptr;
  const bool solved = BKE_sketch_solve(sk, &info, &err);
  int conflicts = 0;
  for (int i = 0; i < sk->constraints_num; i++) {
    conflicts += (sk->constraints[i].flag & SKETCH_CONS_CONFLICT) != 0;
  }
  if (!solved || conflicts > conflicts_before) {
    /* \a sk is a copy: leaving it unpublished leaves the sketch as it was. */
    session_note(session, "拼接没有做：端点合到一起后约束解不开（尺寸或固定定住了端点）。先删掉挡路的尺寸");
    return true;
  }
  char note[256];
  if (rep.merged > 0) {
    SNPRINTF(note,
             "已拼接 %d 处，其中 %d 处两条曲线合成了一条控制点曲线（形状不变，接点是尖点）%s",
             rep.joins,
             rep.merged,
             rep.kept_apart > 0 ? "；阶数不同的没有合成一条，只接了端点" : "");
  }
  else if (rep.moved > 1.0e-6f) {
    SNPRINTF(note, "已拼接 %d 处：端点合到一起（最多挪了 %.4g），直线和圆弧保持原样，连成一条链", rep.joins, rep.moved);
  }
  else {
    SNPRINTF(note, "已拼接 %d 处：端点合到一起，连成一条链", rep.joins);
  }
  session_forget_picks(session);
  session->active_line = joined.is_empty() ? -1 : joined.last();
  session_publish(C, session, sk);
  session_solve(C, session, sk, true);
  for (const int e : joined) {
    session->sel.append(e);
  }
  if (!session->keep_status) {
    session_note(session, note);
  }
  return true;
}

/* -------------------------------------------------------------------- */
/** \name Close and open (30.2)
 * \{ */

static bool session_topo_drawn(const Sketch *sk, int ent)
{
  const SketchEntity &e = sk->entities[ent];
  return e.type != SKETCH_ENT_POINT && !(e.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_REFERENCE));
}

/**
 * The drawn curves that \a seeds reach end to end through shared end points, and the points where
 * only one of them ends. \return False when they branch (three or more ends on a point).
 */
static bool session_topo_chain(const Sketch *sk, Span<int> seeds, Vector<int> &r_curves, Vector<int> &r_free)
{
  r_curves.clear();
  r_free.clear();
  Vector<int> stack;
  for (const int s : seeds) {
    if (s >= 0 && s < sk->entities_num && session_topo_drawn(sk, s) && !r_curves.contains(s)) {
      r_curves.append(s);
      stack.append(s);
    }
  }
  while (!stack.is_empty()) {
    const int e = stack.pop_last();
    for (const bool end : {false, true}) {
      const int p = session_curve_end_point(sk, e, end);
      if (p < 0) {
        continue;
      }
      for (int i = 0; i < sk->entities_num; i++) {
        if (!r_curves.contains(i) && session_topo_drawn(sk, i) &&
            (session_curve_end_point(sk, i, false) == p || session_curve_end_point(sk, i, true) == p))
        {
          r_curves.append(i);
          stack.append(i);
        }
      }
    }
  }
  bool branched = false;
  for (const int e : r_curves) {
    for (const bool end : {false, true}) {
      const int p = session_curve_end_point(sk, e, end);
      if (p < 0) {
        continue;
      }
      const int uses = session_topo_end_uses(sk, p);
      if (uses == 1) {
        r_free.append_non_duplicates(p);
      }
      branched |= uses > 2;
    }
  }
  return !branched;
}

/** The constraints on the ends of spline \a ent go; its contact points are found again. */
static void session_topo_drop_end_constraints(Sketch *sk, int ent)
{
  Vector<bool> drop(sk->constraints_num, false);
  for (int i = 0; i < sk->constraints_num; i++) {
    SketchConstraint &c = sk->constraints[i];
    if (c.type == SKETCH_CONS_SPLINE_POINT) {
      continue;
    }
    for (const int side : {0, 1}) {
      if ((side ? c.entity_b : c.entity_a) == ent) {
        drop[i] = drop[i] || ELEM(side ? c.sub_b : c.sub_a, SKETCH_SUB_P0, SKETCH_SUB_P1);
        c.flag &= ~SKETCH_CONS_PARAM_SET;
      }
    }
  }
  session_topo_drop_constraints(sk, drop);
}

/**
 * Spline \a ent closed into a loop. A through-point curve goes through the same points round a
 * closed curve; a control-point curve takes its controls round, the last one dropped when it sits on the first. \return The closed spline,
 * or -1 with too few points.
 */
static int session_close_spline(Sketch *sk, int ent)
{
  const SketchEntity e = sk->entities[ent];
  if (e.type != SKETCH_ENT_SPLINE || (e.flag & SKETCH_ENT_CYCLIC) || !session_spline_ok(sk, e)) {
    return -1;
  }
  auto same = [&](int a, int b) { return a == b || len_v2v2(sk->points[a].co, sk->points[b].co) < 1.0e-6f; };
  if (e.flag & SKETCH_ENT_FIT) {
    Vector<int> fit = session_fit_points(sk, ent);
    if (fit.size() >= 2 && same(fit.first(), fit.last())) {
      fit.pop_last();
    }
    if (fit.size() < 3) {
      return -1;
    }
    float z = 0.0f;
    bool as_3d = false;
    session_curve_lift(sk, ent, z, as_3d);
    const int made = session_build_fit(sk, fit, true, -1, -1, z, as_3d);
    if (made < 0) {
      return -1;
    }
    session_pass_uid(sk, e.uid, made);
    return session_replace_spline(sk, ent, made);
  }
  int n = e.p1;
  if (same(sk->extra_pts[e.p0], sk->extra_pts[e.p0 + n - 1])) {
    n--;
  }
  if (n < BKE_sketch_spline_order(e) || n < 3) {
    return -1;
  }
  session_topo_drop_end_constraints(sk, ent);
  SketchEntity &out = sk->entities[ent];
  out.p1 = n;
  out.p2 = -1;
  out.flag |= SKETCH_ENT_CYCLIC;
  session_drop_unused_points(sk);
  return ent;
}

/**
 * Closed spline \a ent opened at parameter \a t, with the same shape: the knot goes in until the
 * curve passes through a control there, and the turn from \a t round to \a t again becomes an open
 * curve whose two ends are separate points in one place. Constraints follow it. \return The open
 * spline, or -1.
 */
static int session_open_cyclic(Sketch *sk, int ent, double t)
{
  const SketchEntity e = sk->entities[ent];
  Vector<double> U;
  if (e.type != SKETCH_ENT_SPLINE || !(e.flag & SKETCH_ENT_CYCLIC) || (e.flag & SKETCH_ENT_FIT) ||
      !session_spline_ok(sk, e) || !BKE_sketch_spline_knots(sk, e, U))
  {
    return -1;
  }
  const int p = BKE_sketch_spline_order(e) - 1;
  const int n = e.p1;
  Vector<int> ids;
  Vector<double2> P;
  for (int k = 0; k < n; k++) {
    const int id = sk->extra_pts[e.p0 + k];
    ids.append(id);
    P.append(double2(sk->points[id].co[0], sk->points[id].co[1]));
  }
  Vector<double> u(n + 1);
  for (int i = 0; i <= n; i++) {
    u[i] = U[p + i];
  }
  const double period = u[n] - u[0];
  if (period < 1.0e-12) {
    return -1;
  }
  double tt = u[0] + period * ((t - u[0]) / period - std::floor((t - u[0]) / period));
  /* A cut a hair from a knot would leave a sliver of a span: cut on the knot. */
  for (int i = 0; i <= n; i++) {
    if (std::fabs(tt - u[i]) < 1.0e-6 * period) {
      tt = (i == n) ? u[0] : u[i];
    }
  }
  /* Two turns of the periodic curve as one open B-spline, so a whole turn from tt fits in it. */
  const Vector<double> PW = session_spline_weights(sk, e);
  Vector<double> WW;
  Vector<double2> W;
  for (int r = 0; r < 2; r++) {
    W.extend(P);
    WW.extend(PW);
  }
  for (int i = 0; i < p; i++) {
    W.append(P[i]);
    if (!PW.is_empty()) {
      WW.append(PW[i]);
    }
  }
  Vector<double> WU(2 * n + 2 * p + 1);
  for (int i = 0; i <= n; i++) {
    WU[p + i] = u[i];
    WU[p + n + i] = u[i] + period;
  }
  for (int j = 1; j <= p; j++) {
    WU[p - j] = u[n - j] - period;
    WU[2 * n + p + j] = u[j] + 2.0 * period;
  }
  const double eps = 1.0e-9 * period;
  for (const double v : {tt, tt + period}) {
    int m = 0;
    for (const double w : WU) {
      m += std::fabs(w - v) < eps;
    }
    for (; m < p; m++) {
      session_knot_insert(W, WU, p, v, PW.is_empty() ? nullptr : &WW);
    }
  }
  int j = -1, j2 = -1;
  for (int i = 0; i < WU.size(); i++) {
    if (j < 0 && std::fabs(WU[i] - tt) < eps) {
      j = i;
    }
    if (j2 < 0 && std::fabs(WU[i] - (tt + period)) < eps) {
      j2 = i;
    }
  }
  const int m = j2 - j + 1;
  if (j < 1 || j2 <= j || m > 64 || m < p + 1) {
    return -1;
  }
  Vector<float> knots;
  for (int i = 0; i <= p; i++) {
    knots.append(0.0f);
  }
  for (int i = j + p; i < j2; i++) {
    knots.append(float((WU[i] - tt) / period));
  }
  for (int i = 0; i <= p; i++) {
    knots.append(1.0f);
  }
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  /* The controls the knot left alone keep their points; the two ends are separate points. */
  Vector<int> new_ids;
  for (int i = j - 1; i <= j2 - 1; i++) {
    int same = -1;
    for (int k = 0; k < n && same < 0; k++) {
      if (math::distance(W[i], P[k]) < 1.0e-12 && !new_ids.contains(ids[k]) &&
          (PW.is_empty() || std::fabs(WW[i] - PW[k]) < 1.0e-9))
      {
        same = ids[k];
      }
    }
    new_ids.append(same >= 0 ? same : session_add_point(sk, float(W[i].x), float(W[i].y), 0, z, as_3d));
    if (same < 0 && !PW.is_empty()) {
      session_set_weight(sk, new_ids.last(), WW[i]);
    }
  }
  const int made = session_push_spline(sk, new_ids.data(), m, p + 1);
  if (made < 0) {
    return -1;
  }
  sk->entities[made].flag |= e.flag & ~(SKETCH_ENT_CYCLIC | SESSION_ENT_TOPO_ALL);
  sk->entities[made].p2 = session_push_knots(sk, int(knots.size()), knots.data());
  const double shift = (tt - u[0]) / period;
  for (int i = 0; i < sk->constraints_num; i++) {
    SketchConstraint &c = sk->constraints[i];
    if (c.entity_a != ent && c.entity_b != ent) {
      continue;
    }
    if (c.type == SKETCH_CONS_SPLINE_POINT && c.entity_a == ent) {
      const double v = double(c.value) - shift;
      c.value = float(v - std::floor(v));
    }
    c.entity_a = (c.entity_a == ent) ? made : c.entity_a;
    c.entity_b = (c.entity_b == ent) ? made : c.entity_b;
    c.flag &= ~SKETCH_CONS_PARAM_SET;
  }
  session_pass_uid(sk, e.uid, made);
  const Vector<int> gone = {ent};
  const Vector<int> keep = {made};
  const Vector<int> now = session_delete_keeping(sk, gone, keep);
  return now.is_empty() ? -1 : now[0];
}

/**
 * The closed chain of \a curves opened at its join \a vertex: the curve with the higher index
 * among the two that end there gets a new point in the same place. \return That curve, or -1.
 */
static int session_open_chain_at(Sketch *sk, Span<int> curves, int vertex)
{
  int ent = -1;
  bool at_end = false;
  for (const int c : curves) {
    for (const bool end : {false, true}) {
      if (session_curve_end_point(sk, c, end) == vertex && c > ent) {
        ent = c;
        at_end = end;
      }
    }
  }
  if (ent < 0) {
    return -1;
  }
  const SketchPoint pt = sk->points[vertex];
  const int fresh = session_add_point(sk, pt.co[0], pt.co[1], pt.flag & SKETCH_POINT_3D);
  sk->points[fresh]._pad = pt._pad;
  SketchEntity &e = sk->entities[ent];
  switch (e.type) {
    case SKETCH_ENT_LINE:
    case SKETCH_ENT_CONIC:
      (at_end ? e.p1 : e.p0) = fresh;
      break;
    case SKETCH_ENT_ARC:
    case SKETCH_ENT_ELLIPSE:
      (at_end ? e.p2 : e.p1) = fresh;
      break;
    case SKETCH_ENT_SPLINE:
      sk->extra_pts[e.p0 + (at_end ? e.p1 - 1 : 0)] = fresh;
      break;
    default:
      return -1;
  }
  return ent;
}

static int session_topo_conflicts(const Sketch *sk)
{
  int n = 0;
  for (int i = 0; i < sk->constraints_num; i++) {
    n += (sk->constraints[i].flag & SKETCH_CONS_CONFLICT) != 0;
  }
  return n;
}

/** Solve a copy a command changed. \return False, with a note, when that made new conflicts. */
static bool session_topo_solves(SketchSession *session, Sketch *sk, int conflicts_before, const char *what)
{
  SketchSolveResult info;
  const char *err = nullptr;
  const bool solved = BKE_sketch_solve(sk, &info, &err);
  if (solved && session_topo_conflicts(sk) <= conflicts_before) {
    return true;
  }
  char note[256];
  SNPRINTF(note, "%s没有做：做完后约束解不开。先删掉挡路的尺寸或固定", what);
  session_note(session, note);
  return false;
}

static void session_topo_finish(bContext *C, SketchSession *session, Sketch *sk, int active, const char *note)
{
  session_forget_picks(session);
  session->active_line = active;
  session_publish(C, session, sk);
  session_solve(C, session, sk, true);
  if (active >= 0 && active < sk->entities_num) {
    session->sel.append(active);
  }
  if (!session->keep_status) {
    session_note(session, note);
  }
}

/** Close the picked curve, or the curve under the cursor, with what it is joined to end to end. */
static bool session_run_close(bContext *C, SketchSession *session, Sketch *sk, const float xy[2], float tol)
{
  Vector<int> seeds;
  for (const int e : session_picks(session, sk)) {
    if (session_topo_drawn(sk, e)) {
      seeds.append(e);
    }
  }
  if (seeds.is_empty()) {
    const int near = session_nearest_curve(sk, xy, tol);
    if (near >= 0 && session_topo_drawn(sk, near)) {
      seeds.append(near);
    }
  }
  if (seeds.is_empty()) {
    session_note(session, "封闭：选一条开放曲线，或一串首尾相接的曲线");
    return true;
  }
  const int before = session_topo_conflicts(sk);
  Vector<int> curves, ends;
  const bool chain_ok = session_topo_chain(sk, seeds, curves, ends);
  const SketchEntity &first = sk->entities[seeds[0]];
  if (chain_ok && curves.size() == 1 && first.type == SKETCH_ENT_SPLINE && !(first.flag & SKETCH_ENT_CYCLIC)) {
    /* One spline joined to nothing (or only to itself): round into a loop. */
    const bool fit = (first.flag & SKETCH_ENT_FIT) != 0;
    const int made = session_close_spline(sk, seeds[0]);
    if (made < 0) {
      session_note(session, "封闭没有做：曲线的点太少（控制点曲线至少要和阶数一样多，通过点曲线至少 3 个点）");
      return true;
    }
    if (!session_topo_solves(session, sk, before, "封闭")) {
      return true;
    }
    session_topo_finish(C,
                        session,
                        sk,
                        made,
                        fit ? "已封闭：通过点曲线经过原来的各点连成一圈，首尾光滑" :
                              "已封闭：控制点首尾连成一圈，两端附近形状会变");
    return true;
  }
  if (!chain_ok) {
    session_note(session, "封闭：这串曲线有分叉（三条以上接在一点），不知道该连哪两端");
    return true;
  }
  if (ends.is_empty()) {
    session_note(session, "这串曲线已经是闭合的");
    return true;
  }
  if (ends.size() != 2) {
    session_note(session, "封闭：选中的曲线不是首尾相接的一串，先拼接（Ctrl+J）");
    return true;
  }
  if (curves.size() == 1 && sk->entities[curves[0]].type == SKETCH_ENT_LINE) {
    session_note(session, "封闭：一条直线自己围不成一圈");
    return true;
  }
  float shortest = FLT_MAX;
  for (const int c : curves) {
    shortest = std::min(shortest, session_curve_span(sk, c));
  }
  const float reach = std::max(tol, 0.1f * shortest);
  const float gap = len_v2v2(sk->points[ends[0]].co, sk->points[ends[1]].co);
  int owner[2] = {-1, -1};
  for (const int k : {0, 1}) {
    for (const int c : curves) {
      if (session_curve_end_point(sk, c, false) == ends[k] || session_curve_end_point(sk, c, true) == ends[k]) {
        owner[k] = c;
      }
    }
  }
  bool welded = false;
  float moved = 0.0f;
  if (curves.size() > 1 && gap <= reach) {
    welded = session_topo_weld(sk, owner[0], ends[0], owner[1], ends[1], &moved) >= 0;
  }
  int active = owner[0];
  if (!welded) {
    active = session_add_entity(sk, SKETCH_ENT_LINE, ends[0], ends[1], -1, 0.0f, 0.0f);
  }
  session_drop_unused_points(sk);
  if (!session_topo_solves(session, sk, before, "封闭")) {
    return true;
  }
  char note[192];
  if (welded) {
    SNPRINTF(note, "已封闭：两端相距 %.4g，直接合到一起", gap);
  }
  else {
    SNPRINTF(note, "已封闭：在两端之间补了一条直线（长 %.4g）", gap);
  }
  session_topo_finish(C, session, sk, active, note);
  return true;
}

/** Open the closed curve under the cursor (or the picked one) where the cursor is. */
static bool session_run_open(bContext *C, SketchSession *session, Sketch *sk, const float xy[2], float tol)
{
  int ent = session_nearest_curve(sk, xy, tol);
  if (ent < 0 || !session_topo_drawn(sk, ent)) {
    ent = -1;
    for (const int e : session_picks(session, sk)) {
      if (session_topo_drawn(sk, e)) {
        ent = e;
        break;
      }
    }
  }
  if (ent < 0) {
    session_note(session, "开口：把光标放到闭合曲线要断开的地方再按");
    return true;
  }
  const int before = session_topo_conflicts(sk);
  if (sk->entities[ent].type == SKETCH_ENT_SPLINE && (sk->entities[ent].flag & SKETCH_ENT_CYCLIC)) {
    if (sk->entities[ent].flag & SKETCH_ENT_FIT) {
      for (int i = 0; i < sk->entities_num; i++) {
        sk->entities[i].flag &= ~SESSION_ENT_TOPO_ALL;
      }
      sk->entities[ent].flag |= SESSION_ENT_TOPO_A;
      const bool ok = session_topo_controls(sk, SESSION_ENT_TOPO_A);
      ent = session_topo_find(sk, SESSION_ENT_TOPO_A);
      for (int i = 0; i < sk->entities_num; i++) {
        sk->entities[i].flag &= ~SESSION_ENT_TOPO_ALL;
      }
      if (!ok || ent < 0) {
        session_note(session, "开口没有做：这条通过点曲线转不成控制点曲线");
        return true;
      }
    }
    SketchCurve c;
    double t = 0.0;
    if (!session_curve(sk, ent, c)) {
      return true;
    }
    BKE_sketch_curve_closest(c, double2(xy[0], xy[1]), false, &t);
    const int made = session_open_cyclic(sk, ent, t);
    if (made < 0) {
      session_note(session, "开口没有做：控制点会超过 64 个，或曲线退化");
      return true;
    }
    session_drop_unused_points(sk);
    if (!session_topo_solves(session, sk, before, "开口")) {
      return true;
    }
    session_topo_finish(C,
                        session,
                        sk,
                        made,
                        "已开口：形状不变，两端都在光标处，拖开一端就是缺口（通过点曲线会先变成控制点曲线）");
    return true;
  }
  Vector<int> curves, ends;
  const Vector<int> seed = {ent};
  if (!session_topo_chain(sk, seed, curves, ends)) {
    session_note(session, "开口：这串曲线有分叉，不知道在哪断");
    return true;
  }
  if (!ends.is_empty()) {
    session_note(session, "这条曲线本来就是开放的");
    return true;
  }
  Vector<int> joins;
  for (const int c : curves) {
    for (const bool end : {false, true}) {
      const int p = session_curve_end_point(sk, c, end);
      if (p >= 0) {
        joins.append_non_duplicates(p);
      }
    }
  }
  if (joins.is_empty()) {
    session_note(session, "整圆、整椭圆没有接点：用切开（Shift+Y）或修剪（Y）断开");
    return true;
  }
  int vertex = joins[0];
  for (const int p : joins) {
    if (len_squared_v2v2(sk->points[p].co, xy) < len_squared_v2v2(sk->points[vertex].co, xy)) {
      vertex = p;
    }
  }
  const int made = session_open_chain_at(sk, curves, vertex);
  if (made < 0) {
    session_note(session, "开口没有做");
    return true;
  }
  if (!session_topo_solves(session, sk, before, "开口")) {
    return true;
  }
  session_topo_finish(C, session, sk, made, "已在离光标最近的接点处开口：两端还在原处，拖开一端就是缺口");
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Break and explode (30.3)
 * \{ */

/**
 * Open control-point spline \a ent cut at the parameters \a cuts (inside its knot domain, sorted),
 * each piece a control-point spline with the same shape: a knot goes in at each cut until the curve
 * passes through a control there. Neighbouring pieces share the cut point, or with \a apart each
 * has its own. Points on the curve go to the piece they are on, the ends' constraints to the first
 * and the last piece; the rest of the constraints on it go. \return The pieces, in order.
 */
static Vector<int> session_split_spline_at(Sketch *sk, int ent, Span<double> cuts, bool apart)
{
  Vector<int> out;
  const SketchEntity e = sk->entities[ent];
  Vector<double> U;
  if (e.type != SKETCH_ENT_SPLINE || (e.flag & (SKETCH_ENT_CYCLIC | SKETCH_ENT_FIT)) ||
      !session_spline_ok(sk, e) || !BKE_sketch_spline_knots(sk, e, U))
  {
    return out;
  }
  const int p = BKE_sketch_spline_order(e) - 1;
  const int n = e.p1;
  const double lo = U[p], hi = U[n];
  const double eps = 1.0e-9 * std::max(hi - lo, 1.0e-12);
  Vector<double> at;
  for (const double t : cuts) {
    if (t > lo + 1.0e-6 * (hi - lo) && t < hi - 1.0e-6 * (hi - lo) && (at.is_empty() || t > at.last() + eps)) {
      at.append(t);
    }
  }
  if (at.is_empty()) {
    return out;
  }
  Vector<int> ids;
  Vector<double2> P;
  for (int k = 0; k < n; k++) {
    const int id = sk->extra_pts[e.p0 + k];
    ids.append(id);
    P.append(double2(sk->points[id].co[0], sk->points[id].co[1]));
  }
  const Vector<double2> orig = P;
  const Vector<double> orig_w = session_spline_weights(sk, e);
  Vector<double> PW = orig_w;
  for (const double t : at) {
    int m = 0;
    for (const double w : U) {
      m += std::fabs(w - t) < eps;
    }
    for (; m < p; m++) {
      session_knot_insert(P, U, p, t, orig_w.is_empty() ? nullptr : &PW);
    }
  }
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  /* Breaks: the start, each cut, the end, as (value, index of the control at it). */
  Vector<std::pair<double, int>> breaks = {{lo, 0}};
  for (const double t : at) {
    for (int i = 0; i < U.size(); i++) {
      if (std::fabs(U[i] - t) < eps) {
        breaks.append({t, i - 1});
        break;
      }
    }
  }
  breaks.append({hi, int(P.size()) - 1});
  Vector<int> used = {ids[0], ids[n - 1]};
  auto point_for = [&](int i) {
    for (int k = 0; k < n; k++) {
      if (math::distance(P[i], orig[k]) < 1.0e-12 && !used.contains(ids[k]) &&
          (orig_w.is_empty() || std::fabs(PW[i] - orig_w[k]) < 1.0e-9))
      {
        used.append(ids[k]);
        return ids[k];
      }
    }
    const int made = session_add_point(sk, float(P[i].x), float(P[i].y), 0, z, as_3d);
    if (!orig_w.is_empty()) {
      session_set_weight(sk, made, PW[i]);
    }
    return made;
  };
  int carried = -1;
  for (int b = 0; b + 1 < breaks.size(); b++) {
    const auto [ua, ia] = breaks[b];
    const auto [ub, ib] = breaks[b + 1];
    Vector<int> piece;
    for (int i = ia; i <= ib; i++) {
      if (i == ia && carried >= 0) {
        piece.append(carried);
      }
      else if (i == 0) {
        piece.append(ids[0]);
      }
      else if (i == int(P.size()) - 1) {
        piece.append(ids[n - 1]);
      }
      else {
        piece.append(point_for(i));
      }
    }
    carried = -1;
    if (b + 2 < breaks.size()) {
      const int end = piece.last();
      carried = apart ? session_add_point(sk, sk->points[end].co[0], sk->points[end].co[1], 0, z, as_3d) : end;
      sk->points[carried].weight = sk->points[end].weight;
    }
    Vector<float> knots;
    for (int i = 0; i <= p; i++) {
      knots.append(0.0f);
    }
    for (int i = 0; i < U.size(); i++) {
      if (U[i] > ua + eps && U[i] < ub - eps) {
        knots.append(float((U[i] - ua) / (ub - ua)));
      }
    }
    for (int i = 0; i <= p; i++) {
      knots.append(1.0f);
    }
    if (piece.size() + p + 1 != knots.size() || piece.size() > 64) {
      return {};
    }
    const int made = session_push_spline(sk, piece.data(), int(piece.size()), p + 1);
    sk->entities[made].flag |= e.flag & ~SESSION_ENT_TOPO_ALL;
    sk->entities[made].p2 = session_push_knots(sk, int(knots.size()), knots.data());
    out.append(made);
  }
  /* Constraints: points on the curve by their parameter, the ends to the first and last piece. */
  for (int i = 0; i < sk->constraints_num; i++) {
    SketchConstraint &c = sk->constraints[i];
    if (c.type == SKETCH_CONS_SPLINE_POINT && c.entity_a == ent) {
      const double t = lo + double(c.value) * (hi - lo);
      for (int b = 0; b + 1 < breaks.size(); b++) {
        if (t <= breaks[b + 1].first + eps || b + 2 == breaks.size()) {
          c.entity_a = out[b];
          c.value = float((t - breaks[b].first) / (breaks[b + 1].first - breaks[b].first));
          break;
        }
      }
      continue;
    }
    for (const int side : {0, 1}) {
      int &cent = side ? c.entity_b : c.entity_a;
      const int sub = side ? c.sub_b : c.sub_a;
      if (cent == ent && ELEM(sub, SKETCH_SUB_P0, SKETCH_SUB_P1)) {
        cent = (sub == SKETCH_SUB_P0) ? out.first() : out.last();
        c.flag &= ~SKETCH_CONS_PARAM_SET;
      }
    }
  }
  session_pass_uid(sk, e.uid, out.first());
  const Vector<int> gone = {ent};
  return session_delete_keeping(sk, gone, out);
}

/** The points where two or more drawn curves end. */
static Vector<int> session_topo_joins(const Sketch *sk)
{
  Vector<int> out;
  for (int i = 0; i < sk->entities_num; i++) {
    if (!session_topo_drawn(sk, i)) {
      continue;
    }
    for (const bool end : {false, true}) {
      const int p = session_curve_end_point(sk, i, end);
      if (p >= 0 && session_topo_end_uses(sk, p) >= 2) {
        out.append_non_duplicates(p);
      }
    }
  }
  return out;
}

/**
 * Every curve but the first that ends on point \a vertex gets its own point there, so they come
 * apart when dragged. Only the curves in \a only, when given. \return How many were split off.
 */
static int session_topo_disconnect(Sketch *sk, int vertex, Span<int> only = {})
{
  int split = 0;
  bool first = true;
  for (int i = 0; i < sk->entities_num; i++) {
    if (!session_topo_drawn(sk, i) || (!only.is_empty() && !only.contains(i))) {
      continue;
    }
    for (const bool end : {false, true}) {
      if (session_curve_end_point(sk, i, end) != vertex) {
        continue;
      }
      if (first) {
        first = false;
        continue;
      }
      const Vector<int> one = {i};
      if (session_open_chain_at(sk, one, vertex) >= 0) {
        split++;
      }
    }
  }
  return split;
}

/**
 * Break where the cursor is: at a join the curves come apart; inside a curve it is cut there
 * with the same shape and two separate ends. A closed spline opens.
 */
static bool session_run_break(bContext *C, SketchSession *session, Sketch *sk, const float xy[2], float tol)
{
  const int before = session_topo_conflicts(sk);
  int vertex = -1;
  float best = tol;
  for (const int p : session_topo_joins(sk)) {
    const float d = len_v2v2(sk->points[p].co, xy);
    if (d <= best) {
      best = d;
      vertex = p;
    }
  }
  if (vertex >= 0) {
    if (session_topo_disconnect(sk, vertex) == 0 || !session_topo_solves(session, sk, before, "断开")) {
      return true;
    }
    session_topo_finish(C, session, sk, -1, "已在这个接点断开：各条曲线有了自己的端点，拖开就分开了");
    return true;
  }
  int ent = session_nearest_curve(sk, xy, tol);
  if (ent < 0 || !session_topo_drawn(sk, ent)) {
    session_note(session, "断开：把光标放到曲线上要断开的地方，或两条曲线的接点上");
    return true;
  }
  if (sk->entities[ent].type == SKETCH_ENT_SPLINE && (sk->entities[ent].flag & SKETCH_ENT_CYCLIC)) {
    return session_run_open(C, session, sk, xy, tol);
  }
  SketchCurve c;
  if (!session_curve(sk, ent, c) || c.closed()) {
    session_note(session, "整圆、整椭圆：用切开（Shift+Y）或修剪（Y）断开");
    return true;
  }
  double t = 0.0;
  BKE_sketch_curve_closest(c, double2(xy[0], xy[1]), false, &t);
  const double f = c.span_frac(t);
  if (f < 1.0e-4 || f > 1.0 - 1.0e-4) {
    session_note(session, "断开：光标在曲线的端点上，这一端没有接别的曲线");
    return true;
  }
  const int type = sk->entities[ent].type;
  int made = -1;
  if (type == SKETCH_ENT_SPLINE) {
    if (sk->entities[ent].flag & SKETCH_ENT_FIT) {
      for (int i = 0; i < sk->entities_num; i++) {
        sk->entities[i].flag &= ~SESSION_ENT_TOPO_ALL;
      }
      sk->entities[ent].flag |= SESSION_ENT_TOPO_A;
      const bool ok = session_topo_controls(sk, SESSION_ENT_TOPO_A);
      ent = session_topo_find(sk, SESSION_ENT_TOPO_A);
      for (int i = 0; i < sk->entities_num; i++) {
        sk->entities[i].flag &= ~SESSION_ENT_TOPO_ALL;
      }
      if (!ok || ent < 0 || !session_curve(sk, ent, c)) {
        session_note(session, "断开没有做：这条通过点曲线转不成控制点曲线");
        return true;
      }
      BKE_sketch_curve_closest(c, double2(xy[0], xy[1]), false, &t);
    }
    const Vector<double> cuts = {t};
    const Vector<int> parts = session_split_spline_at(sk, ent, cuts, true);
    made = parts.is_empty() ? -1 : parts.last();
  }
  else if (type == SKETCH_ENT_LINE) {
    /* The line stays as the first part, with its direction constraints; its length goes. */
    const SketchEntity e = sk->entities[ent];
    const double2 q = c.eval(t);
    const float z = session_point_local_z(sk->points[e.p0]);
    const bool as_3d = (sk->points[e.p0].flag & SKETCH_POINT_3D) != 0;
    const int a = session_add_point(sk, float(q.x), float(q.y), 0, z, as_3d);
    const int b = session_add_point(sk, float(q.x), float(q.y), 0, z, as_3d);
    made = session_add_entity(sk, SKETCH_ENT_LINE, b, e.p1, -1, 0.0f, 0.0f);
    sk->entities[ent].p1 = a;
    Vector<bool> drop(sk->constraints_num, false);
    for (int i = 0; i < sk->constraints_num; i++) {
      SketchConstraint &con = sk->constraints[i];
      drop[i] = (con.entity_a == ent && con.entity_b == ent) ||
                (con.type == SKETCH_CONS_MIDPOINT && ELEM(ent, con.entity_a, con.entity_b));
      if (con.entity_a == ent && con.sub_a == SKETCH_SUB_P1) {
        con.entity_a = made;
      }
      if (con.entity_b == ent && con.sub_b == SKETCH_SUB_P1) {
        con.entity_b = made;
      }
    }
    session_topo_drop_constraints(sk, drop);
  }
  else {
    if (session_arc_span_referenced(sk, ent)) {
      session_note(session, "断开没有做：这段弧的角度或弧长被别的尺寸的算式引用着，先解除引用");
      return true;
    }
    const Vector<std::pair<double, double>> parts = {{0.0, f}, {f, 1.0}};
    const Vector<int> kept = session_curve_keep_parts(sk, ent, parts);
    if (kept.size() == 2) {
      const int cut = session_curve_end_point(sk, kept[0], true);
      const Vector<int> second = {kept[1]};
      if (cut >= 0) {
        session_open_chain_at(sk, second, cut);
      }
      made = kept[1];
    }
  }
  if (made < 0) {
    session_note(session, "断开没有做");
    return true;
  }
  session_drop_unused_points(sk);
  if (!session_topo_solves(session, sk, before, "断开")) {
    return true;
  }
  session_topo_finish(C, session, sk, made, "已在光标处断开：形状不变，两段各有自己的端点，拖开就分开了");
  return true;
}

/**
 * Explode the picked curves: splines come apart at their corners (where a knot is full), and the
 * picked curves no longer share their ends with each other.
 */
static bool session_run_explode(bContext *C, SketchSession *session, Sketch *sk)
{
  const int before = session_topo_conflicts(sk);
  for (int i = 0; i < sk->entities_num; i++) {
    sk->entities[i].flag &= ~SESSION_ENT_TOPO_ALL;
  }
  int picked = 0;
  for (const int e : session_picks(session, sk)) {
    if (session_topo_drawn(sk, e)) {
      sk->entities[e].flag |= SESSION_ENT_TOPO_MARK;
      picked++;
    }
  }
  if (picked == 0) {
    session_note(session, "炸开：先选曲线（一条带尖点的样条，或一串首尾相接的曲线）");
    return true;
  }
  int corners = 0;
  for (int guard = 0; guard < 256; guard++) {
    int ent = -1;
    Vector<double> cuts;
    for (int i = 0; i < sk->entities_num && ent < 0; i++) {
      const SketchEntity &e = sk->entities[i];
      Vector<double> U;
      if (!(e.flag & SESSION_ENT_TOPO_MARK) || (e.flag & SESSION_ENT_TOPO_B) || e.type != SKETCH_ENT_SPLINE ||
          (e.flag & (SKETCH_ENT_CYCLIC | SKETCH_ENT_FIT)) || !session_spline_ok(sk, e) ||
          !BKE_sketch_spline_knots(sk, e, U))
      {
        continue;
      }
      const int p = BKE_sketch_spline_order(e) - 1;
      for (int k = p + 1; k < e.p1; k++) {
        int m = 1;
        while (k + m < e.p1 && std::fabs(U[k + m] - U[k]) < 1.0e-9) {
          m++;
        }
        if (m >= p && (cuts.is_empty() || U[k] > cuts.last())) {
          cuts.append(U[k]);
        }
        k += m - 1;
      }
      if (!cuts.is_empty()) {
        ent = i;
      }
      else {
        sk->entities[i].flag |= SESSION_ENT_TOPO_B;
      }
    }
    if (ent < 0) {
      break;
    }
    const Vector<int> parts = session_split_spline_at(sk, ent, cuts, false);
    if (parts.is_empty()) {
      sk->entities[ent].flag |= SESSION_ENT_TOPO_B;
      continue;
    }
    for (const int m : parts) {
      sk->entities[m].flag |= SESSION_ENT_TOPO_MARK | SESSION_ENT_TOPO_B;
    }
    corners += parts.size() - 1;
  }
  Vector<int> marked;
  for (int i = 0; i < sk->entities_num; i++) {
    if (sk->entities[i].flag & SESSION_ENT_TOPO_MARK) {
      marked.append(i);
    }
    sk->entities[i].flag &= ~SESSION_ENT_TOPO_ALL;
  }
  int apart = 0;
  for (const int p : session_topo_joins(sk)) {
    apart += session_topo_disconnect(sk, p, marked);
  }
  if (corners == 0 && apart == 0) {
    session_note(session, "炸开：选中的曲线没有尖点，彼此也不相接，没有可拆的");
    return true;
  }
  session_drop_unused_points(sk);
  if (!session_topo_solves(session, sk, before, "炸开")) {
    return true;
  }
  char note[192];
  SNPRINTF(note, "已炸开：样条在 %d 个尖点处拆开，%d 处接点分开（形状不变，拖开就分开了）", corners, apart);
  session_forget_picks(session);
  session_publish(C, session, sk);
  session_solve(C, session, sk, true);
  for (const int m : marked) {
    session->sel.append(m);
  }
  if (!session->keep_status) {
    session_note(session, note);
  }
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Direction and seam (30.4)
 *
 * A chain is written the way its lowest-numbered curve runs, turned by #SKETCH_ENT_REVERSED on
 * that curve, and a closed one from its #SKETCH_ENT_SEAM curve: the commands set the flags and
 * never swap end points, so no constraint has to change. A closed spline has its seam in its
 * data: its controls are turned round to start there.
 * \{ */

static int session_chain_of(Span<SketchChain> chains, int ent)
{
  for (const int c : chains.index_range()) {
    for (const SketchChainItem &item : chains[c].items) {
      if (item.entity == ent) {
        return c;
      }
    }
  }
  return -1;
}

/** The written chains of the picked curves in the order they were picked, or the one under the cursor. */
static Vector<int> session_topo_target_chains(
    const SketchSession *session, const Sketch *sk, Span<SketchChain> chains, const float xy[2], float tol)
{
  Vector<int> out;
  for (const int e : session_picks(session, sk)) {
    const int c = session_chain_of(chains, e);
    if (c >= 0) {
      out.append_non_duplicates(c);
    }
  }
  if (out.is_empty() && xy != nullptr) {
    const int near = session_nearest_curve(sk, xy, tol);
    const int c = near >= 0 ? session_chain_of(chains, near) : -1;
    if (c >= 0) {
      out.append(c);
    }
  }
  return out;
}

/** Chain \a chain written the other way: each curve marked with the way it runs then. */
static void session_chain_reverse(Sketch *sk, const SketchChain &chain)
{
  for (const SketchChainItem &item : chain.items) {
    int &flag = sk->entities[item.entity].flag;
    flag = item.flip ? (flag & ~SKETCH_ENT_REVERSED) : (flag | SKETCH_ENT_REVERSED);
  }
}

/** The picked curves stay picked, so their direction stays drawn. */
static void session_topo_finish_chains(
    bContext *C, SketchSession *session, Sketch *sk, Span<SketchChain> chains, Span<int> shown, const char *note)
{
  session_topo_finish(C, session, sk, -1, note);
  for (const int c : shown) {
    for (const SketchChainItem &item : chains[c].items) {
      if (item.entity < sk->entities_num) {
        session->sel.append_non_duplicates(item.entity);
      }
    }
  }
}

static bool session_run_reverse(bContext *C, SketchSession *session, Sketch *sk, const float xy[2], float tol)
{
  Vector<SketchChain> chains;
  BKE_sketch_chains(sk, chains);
  const Vector<int> targets = session_topo_target_chains(session, sk, chains, xy, tol);
  if (targets.is_empty()) {
    session_note(session, "反向：选曲线，或把光标放在曲线上再按（构造线不写出，没有方向）");
    return true;
  }
  int open = 0;
  for (const int c : targets) {
    session_chain_reverse(sk, chains[c]);
    open += !chains[c].closed;
  }
  char note[192];
  SNPRINTF(note,
           "已反向 %d 条%s：点和约束都没动",
           int(targets.size()),
           open == 0 ? "（闭合的从原来的起点往回走）" :
           open == int(targets.size()) ? "（起点换到了另一端）" :
                                         "（开放的起点换到另一端，闭合的起点不动）");
  session_topo_finish_chains(C, session, sk, chains, targets, note);
  return true;
}

/** The control points of written chain \a c in the sketch plane, from its start. */
static Vector<float2> session_chain_controls(const Sketch *sk, const ListBaseT<Nurb> &nurbs, int c)
{
  float inv[4][4];
  if (!invert_m4_m4(inv, sk->basis)) {
    unit_m4(inv);
  }
  Vector<float2> out;
  for (const Nurb &nu : nurbs) {
    if (nu.charidx != c + 1 || nu.bp == nullptr) {
      continue;
    }
    for (int i = (out.is_empty() ? 0 : 1); i < nu.pntsu; i++) {
      float co[3];
      mul_v3_m4v3(co, inv, nu.bp[i].vec);
      out.append(float2(co[0], co[1]));
    }
  }
  return out;
}

/** Twice the signed area the closed control polygon \a pts goes round: positive counter-clockwise. */
static double session_turn_area(Span<float2> pts)
{
  double a = 0.0;
  for (const int i : pts.index_range()) {
    const float2 p = pts[i], q = pts[(i + 1) % pts.size()];
    a += double(p.x) * double(q.y) - double(q.x) * double(p.y);
  }
  return a;
}

/**: the picked chains run the way the first one does. */
static bool session_run_match_dir(bContext *C, SketchSession *session, Sketch *sk)
{
  Vector<SketchChain> chains;
  ListBaseT<Nurb> nurbs = {nullptr, nullptr};
  BKE_sketch_chains(sk, chains, &nurbs, 2);
  const Vector<int> targets = session_topo_target_chains(session, sk, chains, nullptr, 0.0f);
  if (targets.size() < 2) {
    BKE_nurbList_free(&nurbs);
    session_note(session, "方向一致：选两条或更多曲线（Shift 加选），第一条是基准");
    return true;
  }
  /* Closed chains follow the first closed one by their turn, open ones the first open one. */
  int ref_closed = -1, ref_open = -1;
  double ref_turn = 0.0;
  float2 ref_chord(0.0f);
  int turned = 0, kept = 0;
  for (const int c : targets) {
    const Vector<float2> pts = session_chain_controls(sk, nurbs, c);
    if (pts.size() < 2) {
      continue;
    }
    bool flip = false;
    if (chains[c].closed) {
      const double turn = session_turn_area(pts);
      if (ref_closed < 0) {
        ref_closed = c;
        ref_turn = turn;
        continue;
      }
      flip = turn * ref_turn < 0.0;
    }
    else {
      const float2 chord = pts.last() - pts.first();
      if (ref_open < 0) {
        ref_open = c;
        ref_chord = chord;
        continue;
      }
      flip = math::dot(chord, ref_chord) < 0.0f;
    }
    if (flip) {
      session_chain_reverse(sk, chains[c]);
      turned++;
    }
    else {
      kept++;
    }
  }
  BKE_nurbList_free(&nurbs);
  if (turned == 0) {
    session_note(session,
                 kept > 0 ? "方向一致：选中的已经和第一条同向" :
                            "方向一致：要两条都闭合或都开放才能比（闭合的比绕向，开放的比首尾方向）");
    return true;
  }
  char note[160];
  SNPRINTF(note, "已把 %d 条转成和第一条同向（闭合的比绕向，开放的比首尾方向）", turned);
  session_topo_finish_chains(C, session, sk, chains, targets, note);
  return true;
}

/**
 * Closed control-point spline \a ent turned round to start at parameter \a t, the same shape: a
 * knot goes in there, unless the curve passes within \a tol of where it is at a knot, which is
 * taken instead. Points on the curve keep their place. \return The new spline, -2 when it starts
 * there already, or -1.
 */
static int session_seam_cyclic(Sketch *sk, int ent, double t, float tol)
{
  const SketchEntity e = sk->entities[ent];
  Vector<double> U;
  SketchCurve c;
  if (e.type != SKETCH_ENT_SPLINE || !(e.flag & SKETCH_ENT_CYCLIC) || (e.flag & SKETCH_ENT_FIT) ||
      !session_spline_ok(sk, e) || !BKE_sketch_spline_knots(sk, e, U) || !session_curve(sk, ent, c))
  {
    return -1;
  }
  const int p = BKE_sketch_spline_order(e) - 1;
  const int n = e.p1;
  Vector<int> ids;
  Vector<double2> P;
  for (int k = 0; k < n; k++) {
    const int id = sk->extra_pts[e.p0 + k];
    ids.append(id);
    P.append(double2(sk->points[id].co[0], sk->points[id].co[1]));
  }
  Vector<double> u;
  for (int i = 0; i <= n; i++) {
    u.append(U[p + i]);
  }
  const double tt = u[0] + (t - u[0]) - std::floor(t - u[0]);
  const double2 at_t = c.eval(tt);
  int at = -1;
  double best = tol;
  for (int i = 0; i < n; i++) {
    const double d = math::distance(c.eval(u[i]), at_t);
    if (d <= best) {
      best = d;
      at = i;
    }
  }
  if (at == 0) {
    return -2;
  }
  const double shift = (at > 0 ? u[at] : tt) - u[0];
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  Vector<int> new_ids = ids;
  if (at < 0) {
    int start = 0;
    Vector<double> W = session_spline_weights(sk, e);
    at = session_cyclic_knot_insert(P, ids, u, p, tt, &start, W.is_empty() ? nullptr : &W);
    if (at < 0) {
      return -1;
    }
    /* The same points where the knot left the controls alone, new ones where it moved them. */
    new_ids.clear();
    for (int i = 0; i < P.size(); i++) {
      int same = -1;
      for (const int id : ids) {
        if (math::distance(P[i], double2(sk->points[id].co[0], sk->points[id].co[1])) < 1.0e-12 &&
            !new_ids.contains(id) && session_same_weight(sk, id, W, i))
        {
          same = id;
          break;
        }
      }
      new_ids.append(same >= 0 ? same : session_add_point(sk, float(P[i].x), float(P[i].y), 0, z, as_3d));
      if (same < 0 && !W.is_empty()) {
        session_set_weight(sk, new_ids.last(), W[i]);
      }
    }
  }
  new_ids = session_turned<int>(new_ids, at);
  const Vector<double> knots = session_turned_knots(u, at);
  bool even = e.p2 < 0;
  for (int i = 0; even && i <= int(new_ids.size()); i++) {
    even = std::fabs(knots[i] - double(i) / double(new_ids.size())) < 1.0e-9;
  }
  const int made = session_push_spline(sk, new_ids.data(), int(new_ids.size()), p + 1);
  if (made < 0) {
    return -1;
  }
  sk->entities[made].flag |= e.flag & ~SESSION_ENT_TOPO_ALL;
  if (!even) {
    Vector<float> own;
    for (const double v : knots) {
      own.append(float(v));
    }
    sk->entities[made].p2 = session_push_knots(sk, int(own.size()), own.data());
  }
  for (int i = 0; i < sk->constraints_num; i++) {
    SketchConstraint &con = sk->constraints[i];
    if (con.entity_a != ent && con.entity_b != ent) {
      continue;
    }
    if (con.type == SKETCH_CONS_SPLINE_POINT && con.entity_a == ent) {
      const double v = double(con.value) - shift;
      con.value = float(v - std::floor(v));
    }
    con.entity_a = (con.entity_a == ent) ? made : con.entity_a;
    con.entity_b = (con.entity_b == ent) ? made : con.entity_b;
    con.flag &= ~SKETCH_CONS_PARAM_SET;
  }
  session_pass_uid(sk, e.uid, made);
  const Vector<int> gone = {ent};
  const Vector<int> keep = {made};
  const Vector<int> now = session_delete_keeping(sk, gone, keep);
  return now.is_empty() ? -1 : now[0];
}

/**
 * Closed through-point spline \a ent started at its through point nearest \a xy: the same points
 * in the same order round, so the same curve. \return The new spline, -2 when it starts there
 * already, or -1.
 */
static int session_seam_fit(Sketch *sk, int ent, const float xy[2])
{
  const SketchEntity e = sk->entities[ent];
  const Vector<int> fit = session_fit_points(sk, ent);
  if (fit.size() < 3) {
    return -1;
  }
  int at = 0;
  for (const int i : fit.index_range()) {
    if (len_squared_v2v2(sk->points[fit[i]].co, xy) < len_squared_v2v2(sk->points[fit[at]].co, xy)) {
      at = i;
    }
  }
  if (at == 0) {
    return -2;
  }
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  const int made = session_build_fit(sk, session_turned<int>(fit, at), true, -1, -1, z, as_3d);
  if (made < 0) {
    return -1;
  }
  sk->entities[made].flag |= e.flag & (SKETCH_ENT_REVERSED | SKETCH_ENT_SEAM);
  session_pass_uid(sk, e.uid, made);
  return session_replace_spline(sk, ent, made);
}

/**: where the closed curve under the cursor starts. */
static bool session_run_seam(bContext *C, SketchSession *session, Sketch *sk, const float xy[2], float tol)
{
  int ent = session_nearest_curve(sk, xy, tol);
  if (ent < 0 || !session_topo_drawn(sk, ent)) {
    session_note(session, "接缝：把光标放到闭合曲线上要起写的地方再按（一串曲线放在接点上）");
    return true;
  }
  const SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_SPLINE && (e.flag & SKETCH_ENT_CYCLIC)) {
    const int before = session_topo_conflicts(sk);
    const bool fit = (e.flag & SKETCH_ENT_FIT) != 0;
    int made = -1;
    if (fit) {
      made = session_seam_fit(sk, ent, xy);
    }
    else {
      SketchCurve c;
      double t = 0.0;
      if (session_curve(sk, ent, c)) {
        BKE_sketch_curve_closest(c, double2(xy[0], xy[1]), false, &t);
        made = session_seam_cyclic(sk, ent, t, tol);
      }
    }
    if (made == -2) {
      session_note(session, "接缝已经在这里");
      return true;
    }
    if (made < 0) {
      session_note(session, "接缝没有做：控制点会超过 64 个，或曲线太短");
      return true;
    }
    session_drop_unused_points(sk);
    if (!session_topo_solves(session, sk, before, "接缝")) {
      return true;
    }
    session_topo_finish(C,
                        session,
                        sk,
                        made,
                        fit ? "接缝已放到最近的通过点：形状不变，曲线从这一点起写" :
                              "接缝已放到光标处：形状不变（这里加了一个节点，离节点近就用那个节点）");
    return true;
  }
  Vector<SketchChain> chains;
  BKE_sketch_chains(sk, chains);
  const int c = session_chain_of(chains, ent);
  if (c < 0) {
    return true;
  }
  const SketchChain &chain = chains[c];
  if (!chain.closed) {
    session_note(session, "接缝只用在闭合曲线上：开放的从一端起写，换起点用反向");
    return true;
  }
  const int n = int(chain.items.size());
  if (n < 2) {
    session_note(session, "整圆、整椭圆的接缝还不能移（写出时从最下面那点起）：要换起点先在那里断开（Shift+Y）");
    return true;
  }
  int k = 0;
  float best = FLT_MAX;
  for (int i = 0; i < n; i++) {
    const int p = session_curve_end_point(sk, chain.items[i].entity, chain.items[i].flip);
    if (p >= 0 && len_v2v2(sk->points[p].co, xy) < best) {
      best = len_v2v2(sk->points[p].co, xy);
      k = i;
    }
  }
  /* The curve that starts there the way the chain's lowest-numbered curve runs. */
  const int seam = chain.items[chain.reversed ? (k + n - 1) % n : k].entity;
  if (k == 0) {
    session_note(session, "接缝已经在这个接点");
    return true;
  }
  for (const SketchChainItem &item : chain.items) {
    sk->entities[item.entity].flag &= ~SKETCH_ENT_SEAM;
  }
  sk->entities[seam].flag |= SKETCH_ENT_SEAM;
  const Vector<int> shown = {c};
  session_topo_finish_chains(C, session, sk, chains, shown, "接缝已放到离光标最近的接点：这串闭合曲线从这里起写");
  return true;
}

/**
 * Which way chains run: arrowheads along each, as many as it has curves, and a ring where it
 * starts (a closed one's seam). Every chain with the Direction display on, else the chains of
 * the picked curves. Drawn from the curves as written, so it is what loft and sweep get.
 */
static void session_draw_direction(const SketchSession *session,
                                   const Sketch *sk,
                                   const RegionView3D *rv3d,
                                   uint pos)
{
  if ((!session->show_dir && session->sel.is_empty()) || rv3d == nullptr) {
    return;
  }
  Vector<SketchChain> chains;
  ListBaseT<Nurb> nurbs = {nullptr, nullptr};
  BKE_sketch_chains(sk, chains, &nurbs, 12);
  float view[3], right[3], up[3];
  copy_v3_v3(view, rv3d->viewinv[2]);
  copy_v3_v3(right, rv3d->viewinv[0]);
  copy_v3_v3(up, rv3d->viewinv[1]);
  normalize_v3(view);
  normalize_v3(right);
  normalize_v3(up);
  GPU_line_width(2.0f);
  for (const int c : chains.index_range()) {
    bool shown = session->show_dir;
    for (const SketchChainItem &item : chains[c].items) {
      shown |= session->sel.contains(item.entity);
    }
    if (!shown) {
      continue;
    }
    /* The chain as a polyline from its start. */
    Vector<float3> line;
    for (const Nurb &nu : nurbs) {
      if (nu.charidx != c + 1 || nu.bp == nullptr || nu.knotsu == nullptr || nu.pntsu < nu.orderu) {
        continue;
      }
      const bool cyclic = (nu.flagu & CU_NURB_CYCLIC) != 0;
      const int p = nu.orderu - 1;
      const int pnts = nu.pntsu + (cyclic ? p : 0);
      Vector<BPoint> bp;
      for (int i = 0; i < pnts; i++) {
        bp.append(nu.bp[i % nu.pntsu]);
      }
      const float lo = nu.knotsu[p], hi = nu.knotsu[pnts];
      const int steps = 24 * std::max(1, pnts - p);
      for (int s = (line.is_empty() ? 0 : 1); s <= steps; s++) {
        BPoint out;
        BKE_nurbs_curve_eval(lo + (hi - lo) * float(s) / float(steps), nu.knotsu, pnts, nu.orderu, bp.data(), 1, 0, &out);
        line.append(float3(out.vec[0], out.vec[1], out.vec[2]));
      }
    }
    if (line.size() < 2) {
      continue;
    }
    Vector<float> run = {0.0f};
    for (int i = 1; i < line.size(); i++) {
      run.append(run.last() + math::distance(line[i - 1], line[i]));
    }
    const float total = run.last();
    if (!(total > 0.0f)) {
      continue;
    }
    const int arrows = std::clamp(int(chains[c].items.size()), 1, 24);
    immUniformColor3f(0.3f, 0.85f, 0.45f);
    immBegin(GPU_PRIM_LINES, uint(arrows * 4));
    int seg = 1;
    for (int a = 0; a < arrows; a++) {
      const float want = total * (float(a) + 0.5f) / float(arrows);
      while (seg < line.size() - 1 && run[seg] < want) {
        seg++;
      }
      const float span = run[seg] - run[seg - 1];
      const float f = span > 0.0f ? (want - run[seg - 1]) / span : 0.0f;
      const float3 tip = math::interpolate(line[seg - 1], line[seg], f);
      float3 dir = line[seg] - line[seg - 1];
      float side[3];
      cross_v3_v3v3(side, dir, view);
      const float px = ED_view3d_pixel_size(rv3d, tip) * 7.0f;
      if (normalize_v3(dir) < 1.0e-12f || normalize_v3(side) < 1.0e-6f) {
        /* Seen end on: a stub keeps the vertex count. */
        for (int k = 0; k < 4; k++) {
          immVertex3fv(pos, tip);
        }
        continue;
      }
      for (const float s : {1.0f, -1.0f}) {
        float3 back = tip - dir * px + float3(side) * (0.55f * px * s);
        immVertex3fv(pos, tip);
        immVertex3fv(pos, back);
      }
    }
    immEnd();
    /* A ring at the start. */
    const float r = ED_view3d_pixel_size(rv3d, line[0]) * 5.0f;
    immUniformColor3f(0.95f, 0.95f, 0.35f);
    immBegin(GPU_PRIM_LINE_LOOP, 12);
    for (int k = 0; k < 12; k++) {
      const float ang = float(k) * float(2.0 * M_PI) / 12.0f;
      const float3 q = line[0] + float3(right) * (r * std::cos(ang)) + float3(up) * (r * std::sin(ang));
      immVertex3fv(pos, q);
    }
    immEnd();
  }
  BKE_nurbList_free(&nurbs);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Connect, and fillets of curves that do not meet (31)
 *
 *, Chamfer and Connect on two curves that do not share an end: both are extended
 * or trimmed to where they meet and their ends put on one point, then the corner is made as on
 * curves that were drawn joined.
 * \{ */

/** One side of a Connect: a curve and, when it was clicked, where (that part of it is kept). */
struct SessionConnectSide {
  int ent = -1;
  bool clicked = false;
  float2 xy = float2(0.0f);
};

/** Why #session_connect_curves did nothing. */
enum {
  SESSION_CONNECT_FAIL = 0,
  /** Two parallel lines: they do not meet however far they go. */
  SESSION_CONNECT_PARALLEL,
  /** The two do not meet even extended (or an arc would go round past itself). */
  SESSION_CONNECT_APART,
  /** A fixed end would have to move. */
  SESSION_CONNECT_HELD,
  /** One of them is closed, a point or construction. */
  SESSION_CONNECT_KIND,
};

/** Two lines side by side, apart. */
static bool session_lines_parallel(const Sketch *sk, int a, int b)
{
  const SketchEntity &ea = sk->entities[a], &eb = sk->entities[b];
  if (ea.type != SKETCH_ENT_LINE || eb.type != SKETCH_ENT_LINE) {
    return false;
  }
  const float2 pa(sk->points[ea.p0].co), qa(sk->points[ea.p1].co);
  const float2 pb(sk->points[eb.p0].co), qb(sk->points[eb.p1].co);
  const float2 da = qa - pa, db = qb - pb;
  const float la = math::length(da), lb = math::length(db);
  if (la < 1.0e-6f || lb < 1.0e-6f) {
    return false;
  }
  const float cross = (da.x * db.y - da.y * db.x) / (la * lb);
  const float gap = std::fabs(da.x * (pb.y - pa.y) - da.y * (pb.x - pa.x)) / la;
  return std::fabs(cross) < 1.0e-5f && gap > 1.0e-5f;
}

/**
 * Curves \a sa and \a sb extended or trimmed to where they meet, their ends there on one point
 *. A clicked curve keeps the part that was clicked; else the end nearer the
 * meeting goes there. Of several meetings, the one nearest the clicks along the curves, or nearest
 * the ends that move. An end another curve shares comes off it first, so only these two change.
 * Nothing is solved. \return The shared point, or -1 with \a r_why a `SESSION_CONNECT_*`.
 * \a r_a and \a r_b are where the two curves are then.
 */
static int session_connect_curves(
    Sketch *sk, const SessionConnectSide &sa, const SessionConnectSide &sb, int *r_a, int *r_b, int *r_why)
{
  *r_why = SESSION_CONNECT_FAIL;
  *r_a = sa.ent;
  *r_b = sb.ent;
  SketchCurve ca, cb;
  if (sa.ent == sb.ent || !session_topo_open(sk, sa.ent) || !session_topo_open(sk, sb.ent) ||
      !session_curve(sk, sa.ent, ca) || !session_curve(sk, sb.ent, cb) || ca.closed() || cb.closed())
  {
    *r_why = SESSION_CONNECT_KIND;
    return -1;
  }
  const int joint = session_topo_joint(sk, sa.ent, sb.ent);
  if (joint >= 0) {
    return joint;
  }
  const double tol = std::max(1.0e-6, std::min(ca.length, cb.length) * 1.0e-6);
  Vector<SketchCurveHit> hits;
  BKE_sketch_curve_intersect(ca, cb, tol, SKETCH_ISECT_EXTEND_A | SKETCH_ISECT_EXTEND_B, hits);
  if (hits.is_empty()) {
    *r_why = session_lines_parallel(sk, sa.ent, sb.ent) ? SESSION_CONNECT_PARALLEL : SESSION_CONNECT_APART;
    return -1;
  }
  auto click_frac = [](const SketchCurve &c, const SessionConnectSide &s) {
    if (!s.clicked) {
      return 0.5;
    }
    double t = 0.0;
    BKE_sketch_curve_closest(c, double2(s.xy.x, s.xy.y), false, &t);
    return std::clamp(c.span_frac(t), 0.0, 1.0);
  };
  const double fca = click_frac(ca, sa), fcb = click_frac(cb, sb);
  /* Whether moving one end of \a ent to fraction \a f keeps a curve, and what it costs. */
  struct Move {
    double f = 0.0;
    bool at_end = false;
    double cost = 0.0;
  };
  bool held = false;
  auto plan = [&](int ent, const SketchCurve &c, double f, double fc, bool clicked, double2 at, Move &r) {
    r.f = f;
    r.at_end = f > fc;
    if (r.at_end ? f < 1.0e-6 : f > 1.0 - 1.0e-6) {
      return false;
    }
    const SketchEntity &e = sk->entities[ent];
    if (e.type == SKETCH_ENT_ARC && !(std::fabs(double(e.sweep) * (r.at_end ? f : 1.0 - f)) < 2.0 * M_PI - 1.0e-6)) {
      return false;
    }
    const int p = session_curve_end_point(sk, ent, r.at_end);
    if (p >= 0 && session_topo_point_held(sk, p) && math::distance(double2(sk->points[p].co[0], sk->points[p].co[1]), at) > tol) {
      held = true;
      return false;
    }
    r.cost = (clicked ? std::fabs(f - fc) : std::min(std::fabs(f), std::fabs(1.0 - f))) * c.length;
    return true;
  };
  Move ma, mb;
  double best = DBL_MAX;
  for (const SketchCurveHit &h : hits) {
    Move a, b;
    if (plan(sa.ent, ca, ca.span_frac(h.ta), fca, sa.clicked, h.co, a) &&
        plan(sb.ent, cb, cb.span_frac(h.tb), fcb, sb.clicked, h.co, b) && a.cost + b.cost < best)
    {
      best = a.cost + b.cost;
      ma = a;
      mb = b;
    }
  }
  if (best == DBL_MAX) {
    *r_why = held ? SESSION_CONNECT_HELD : SESSION_CONNECT_APART;
    return -1;
  }
  /* An end another curve shares comes off it, so that curve stays where it is. */
  for (const auto &[ent, m] : {std::pair<int, Move>(sa.ent, ma), std::pair<int, Move>(sb.ent, mb)}) {
    const int p = session_curve_end_point(sk, ent, m.at_end);
    if (p >= 0 && session_topo_end_uses(sk, p) > 1) {
      const Vector<int> one = {ent};
      session_open_chain_at(sk, one, p);
    }
  }
  /* Moving a spline's end makes it again, which renumbers: find the other one by a mark. */
  for (int i = 0; i < sk->entities_num; i++) {
    sk->entities[i].flag &= ~SESSION_ENT_TOPO_ALL;
  }
  sk->entities[sb.ent].flag |= SESSION_ENT_TOPO_B;
  const int a = session_curve_end_to(sk, sa.ent, ma.at_end, ma.f);
  if (a < 0) {
    return -1;
  }
  sk->entities[a].flag |= SESSION_ENT_TOPO_A;
  const int b0 = session_topo_find(sk, SESSION_ENT_TOPO_B);
  const int b = b0 < 0 ? -1 : session_curve_end_to(sk, b0, mb.at_end, mb.f);
  const int a1 = session_topo_find(sk, SESSION_ENT_TOPO_A);
  for (int i = 0; i < sk->entities_num; i++) {
    sk->entities[i].flag &= ~SESSION_ENT_TOPO_ALL;
  }
  if (b < 0 || a1 < 0) {
    return -1;
  }
  const int pa = session_curve_end_point(sk, a1, ma.at_end);
  const int pb = session_curve_end_point(sk, b, mb.at_end);
  if (pa < 0 || pb < 0) {
    return -1;
  }
  float moved = 0.0f;
  const int shared = pa == pb ? pa : session_topo_weld(sk, a1, pa, b, pb, &moved);
  if (shared < 0) {
    *r_why = SESSION_CONNECT_HELD;
    return -1;
  }
  session_drop_unused_points(sk);
  /* Dropping points renumbers points, not entities. */
  *r_a = a1;
  *r_b = b;
  return session_topo_joint(sk, a1, b);
}

/** What a Connect that did nothing says. */
static const char *session_connect_why(int why)
{
  switch (why) {
    case SESSION_CONNECT_PARALLEL:
      return "两条平行线没有交点";
    case SESSION_CONNECT_APART:
      return "两条曲线延长了也碰不到（或者圆弧要绕过一整圈）";
    case SESSION_CONNECT_HELD:
      return "要动的端点是固定的。先解开（Shift+F）";
    case SESSION_CONNECT_KIND:
      return "两条都要是开放曲线（闭合曲线、整圆、点和构造线不行）";
    default:
      return "没接上";
  }
}

/**
 * Two parallel lines closed by a half circle between the ends nearer their clicks (or the nearest
 * two ends),: the shorter line is extended so the ends are level,
 * and the half circle is held tangent to both. \return The arc, or -1.
 */
static int session_fillet_parallel(Sketch *sk, const SessionConnectSide &sa, const SessionConnectSide &sb)
{
  if (!session_lines_parallel(sk, sa.ent, sb.ent)) {
    return -1;
  }
  SketchEntity &la = sk->entities[sa.ent];
  SketchEntity &lb = sk->entities[sb.ent];
  auto co = [&](int p) { return float2(sk->points[p].co); };
  auto nearer = [&](const SketchEntity &e, const float2 &q) {
    return math::distance(co(e.p1), q) < math::distance(co(e.p0), q);
  };
  bool end_a, end_b;
  if (sa.clicked && sb.clicked) {
    end_a = nearer(la, sa.xy);
    end_b = nearer(lb, sb.xy);
  }
  else {
    float best = FLT_MAX;
    end_a = end_b = false;
    for (const bool ea : {false, true}) {
      for (const bool eb : {false, true}) {
        const float d = math::distance(co(ea ? la.p1 : la.p0), co(eb ? lb.p1 : lb.p0));
        if (d < best) {
          best = d;
          end_a = ea;
          end_b = eb;
        }
      }
    }
  }
  const int ta = end_a ? la.p1 : la.p0, fa = end_a ? la.p0 : la.p1;
  const int tb = end_b ? lb.p1 : lb.p0, fb = end_b ? lb.p0 : lb.p1;
  const float2 out_a = math::normalize(co(ta) - co(fa));
  const float2 out_b = math::normalize(co(tb) - co(fb));
  if (math::dot(out_a, out_b) < 0.0f) {
    return -1;
  }
  /* Level the two ends at the one further out. */
  const float sa_out = math::dot(co(ta), out_a), sb_out = math::dot(co(tb), out_a);
  const int lag = sa_out < sb_out ? ta : tb;
  const float gain = std::fabs(sa_out - sb_out);
  if (gain > 1.0e-7f) {
    if (session_topo_point_held(sk, lag)) {
      return -1;
    }
    const float2 q = co(lag) + out_a * gain;
    copy_v2_v2(sk->points[lag].co, q);
    session_sync_line_length(sk, sa.ent);
    session_sync_line_length(sk, sb.ent);
  }
  const float2 mid = (co(ta) + co(tb)) * 0.5f;
  const float r = 0.5f * math::distance(co(ta), co(tb));
  if (r < 1.0e-6f) {
    return -1;
  }
  const float z = session_point_local_z(sk->points[ta]);
  const bool as_3d = (sk->points[ta].flag & SKETCH_POINT_3D) != 0;
  const int center = session_add_point(sk, mid.x, mid.y, 0, z, as_3d);
  /* From the end of a round to the end of b, bulging outwards. */
  const float2 v = co(ta) - mid;
  const float sweep = math::dot(float2(-v.y, v.x), out_a) > 0.0f ? float(M_PI) : -float(M_PI);
  const int arc = session_add_entity(sk, SKETCH_ENT_ARC, center, ta, tb, r, sweep);
  session_add_constraint(sk, SKETCH_CONS_TANGENT, sa.ent, arc, 0, 0, 0.0f, nullptr);
  session_add_constraint(sk, SKETCH_CONS_TANGENT, sb.ent, arc, 0, 0, 0.0f, nullptr);
  return arc;
}

/** The two curves picked, in the order they were picked; false unless there are two. */
static bool session_two_picks(const SketchSession *session, const Sketch *sk, int &r_a, int &r_b)
{
  Vector<int> curves;
  for (const int e : session_picks(session, sk)) {
    if (session_topo_drawn(sk, e)) {
      curves.append_non_duplicates(e);
    }
  }
  if (curves.size() != 2) {
    return false;
  }
  r_a = curves[0];
  r_b = curves[1];
  return true;
}

/**: the two picked curves extended or trimmed to meet. */
static bool session_run_connect(bContext *C, SketchSession *session, Sketch *sk)
{
  int a, b;
  if (!session_two_picks(session, sk, a, b)) {
    session_note(session, "接到一起：选两条开放曲线（Shift 加选）。在倒角工具里打 0 再点两条，按点的位置决定留哪一段");
    return true;
  }
  if (session_topo_joint(sk, a, b) >= 0) {
    session_note(session, "这两条已经接在一起");
    return true;
  }
  const int before = session_topo_conflicts(sk);
  int why = 0, na = -1, nb = -1;
  const SessionConnectSide sa{a}, sb{b};
  if (session_connect_curves(sk, sa, sb, &na, &nb, &why) < 0) {
    char note[192];
    SNPRINTF(note, "接到一起没有做：%s", session_connect_why(why));
    session_note(session, note);
    return true;
  }
  if (!session_topo_solves(session, sk, before, "接到一起")) {
    return true;
  }
  session_topo_finish(C, session, sk, nb, "已接到一起：两条都延伸或修剪到交点，端点合成一个（离交点近的那端动）");
  if (na >= 0 && na < sk->entities_num) {
    session->sel.append_non_duplicates(na);
  }
  return true;
}

/** The outgoing tangents of curves \a a and \a b at their shared end \a p run on into each other. */
static bool session_join_smooth(const Sketch *sk, int a, int b, int p)
{
  double2 dir[2];
  int k = 0;
  for (const int ent : {a, b}) {
    SketchCurve c;
    if (!session_curve(sk, ent, c)) {
      return false;
    }
    const bool at_end = session_curve_end_point(sk, ent, true) == p;
    dir[k++] = c.tangent(at_end ? c.t1 : c.t0) * (at_end ? -1.0 : 1.0);
  }
  return math::dot(dir[0], dir[1]) < -std::cos(1.0e-3);
}

/**
 *: every corner of the chains of the picked curves gets a fillet of the
 * fillet tool's radius (or a tenth of the shortest curve); corners it does not fit, or where the
 * curves run on smoothly, are left.
 */
static bool session_run_fillet_corners(bContext *C, SketchSession *session, Sketch *sk)
{
  Vector<int> seeds;
  for (const int e : session_picks(session, sk)) {
    if (session_topo_drawn(sk, e)) {
      seeds.append(e);
    }
  }
  Vector<int> curves, ends;
  if (seeds.is_empty() || !session_topo_chain(sk, seeds, curves, ends)) {
    session_note(session,
                 seeds.is_empty() ? "倒全部角：先选一条折线（一串首尾相接的曲线）" :
                                    "倒全部角：这串曲线有分叉（三条以上接在一点），先断开");
    return true;
  }
  float shortest = FLT_MAX;
  for (const int c : curves) {
    shortest = std::min(shortest, session_curve_span(sk, c));
  }
  const bool own = session->fillet_radius > 1.0e-5f;
  const float radius = own ? session->fillet_radius : 0.1f * shortest;
  /* The corners by place: a fillet renumbers what it cuts, but leaves the other corners where they are. */
  Vector<float2> corners;
  for (const int c : curves) {
    for (const bool end : {false, true}) {
      const int p = session_curve_end_point(sk, c, end);
      if (p >= 0 && session_topo_end_uses(sk, p) == 2) {
        const float2 q(sk->points[p].co);
        bool seen = false;
        for (const float2 &o : corners) {
          seen |= math::distance(o, q) < 1.0e-7f;
        }
        if (!seen) {
          corners.append(q);
        }
      }
    }
  }
  if (corners.is_empty()) {
    session_note(session, "倒全部角：选中的曲线之间没有接点");
    return true;
  }
  const int before = session_topo_conflicts(sk);
  int done = 0, no_room = 0, smooth = 0;
  for (const float2 &q : corners) {
    const int p = session_nearest_point(sk, q, 1.0e-6f);
    Vector<int> two;
    for (int i = 0; p >= 0 && i < sk->entities_num; i++) {
      if (session_topo_drawn(sk, i) && (session_curve_end_point(sk, i, false) == p || session_curve_end_point(sk, i, true) == p)) {
        two.append(i);
      }
    }
    if (two.size() != 2) {
      continue;
    }
    if (session_join_smooth(sk, two[0], two[1], p)) {
      smooth++;
      continue;
    }
    int why = 2;
    if (session_fillet_lines(sk, two[0], two[1], radius, &why)) {
      done++;
    }
    else {
      no_room++;
    }
  }
  if (done == 0) {
    char note[192];
    SNPRINTF(note, "倒全部角：一个角也没倒（%d 个放不下半径 %.4g，%d 个本来就光滑）", no_room, radius, smooth);
    session_note(session, note);
    return true;
  }
  if (!session_topo_solves(session, sk, before, "倒全部角")) {
    return true;
  }
  const char *source = own ? "倒角工具上次的半径" : "最短那条长度的 10%；在倒角工具里倒过一次就用那个半径";
  char note[256];
  if (no_room + smooth > 0) {
    SNPRINTF(note,
             "已倒 %d 个角，半径 %.4g（%s）；跳过 %d 个放不下的、%d 个光滑的",
             done,
             radius,
             source,
             no_room,
             smooth);
  }
  else {
    SNPRINTF(note, "已倒 %d 个角，半径 %.4g（%s）", done, radius, source);
  }
  session_topo_finish(C, session, sk, -1, note);
  return true;
}

/**
 * Before a fillet or a chamfer of \a a and \a b made with clicks at \a xy_a and \a xy_b (null when
 * not known): when the two do not share an end, they are connected, keeping the clicked parts.
 * Two parallel lines get a half circle instead with \a cap. \return 0 with \a r_why when none of
 * that worked, 1 when the two now share an end (\a r_a, \a r_b are where they are), 2 when a half
 * circle closed them.
 */
static int session_corner_prepare(
    Sketch *sk, int a, const float *xy_a, int b, const float *xy_b, bool cap, int *r_a, int *r_b, const char **r_why)
{
  *r_a = a;
  *r_b = b;
  *r_why = nullptr;
  if (session_topo_joint(sk, a, b) >= 0) {
    return 1;
  }
  const SessionConnectSide sa{a, xy_a != nullptr, xy_a != nullptr ? float2(xy_a) : float2(0.0f)};
  const SessionConnectSide sb{b, xy_b != nullptr, xy_b != nullptr ? float2(xy_b) : float2(0.0f)};
  int why = 0;
  if (session_connect_curves(sk, sa, sb, r_a, r_b, &why) >= 0) {
    return 1;
  }
  if (why == SESSION_CONNECT_PARALLEL && cap && session_fillet_parallel(sk, sa, sb) >= 0) {
    return 2;
  }
  *r_why = session_connect_why(why);
  return 0;
}

/** \} */
