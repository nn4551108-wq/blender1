/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Modify tools on every curve kind: where other curves cut a curve, trim, split, extend and
 * offset ellipses, elliptical arcs, conics and splines. Splines are cut exactly: their pieces
 * between the cuts become control-point splines with the same shape. Included in
 * editcurve_sketch_tools.inc.
 */

static int session_delete_entities(Sketch *sk, Span<int> targets);
static void session_ent_points(const Sketch *sk, const SketchEntity &e, Vector<int> &r_points);
static int session_push_knots(Sketch *sk, int count, const float *values);
static int session_push_spline(Sketch *sk, const int *ids, int count, int order);

/** A place where another curve cuts a curve: the parameter there, and the cutter. */
struct SessionCut {
  double t;
  int cutter;
};

/** Curves that cut: drawn, not reference geometry, not points. */
static bool session_is_cutter(const Sketch *sk, int ent)
{
  const SketchEntity &e = sk->entities[ent];
  return e.type != SKETCH_ENT_POINT && !(e.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_REFERENCE));
}

/**
 * Where the other curves meet entity \a ent, as parameters of its curve: crossings, touches,
 * the ends of other curves that land on it, and a spline's crossings with itself. With
 * \a extend, along the extended curve too (lines endless, arcs whole, splines along their ends).
 */
static void session_curve_cuts(const Sketch *sk, int ent, std::vector<SessionCut> &r_cuts, bool extend = false)
{
  r_cuts.clear();
  SketchCurve c;
  if (!session_curve(sk, ent, c)) {
    return;
  }
  const double tol = std::max(1.0e-6, c.length * 1.0e-6);
  Vector<SketchCurveHit> hits;
  for (int i = 0; i < sk->entities_num; i++) {
    if (i == ent || !session_is_cutter(sk, i)) {
      continue;
    }
    SketchCurve o;
    if (!session_curve(sk, i, o)) {
      continue;
    }
    BKE_sketch_curve_intersect(c, o, tol, extend ? SKETCH_ISECT_EXTEND_A : 0, hits);
    for (const SketchCurveHit &h : hits) {
      r_cuts.push_back({h.ta, i});
    }
  }
  BKE_sketch_curve_self_intersect(c, tol, hits);
  for (const SketchCurveHit &h : hits) {
    r_cuts.push_back({h.ta, ent});
    r_cuts.push_back({h.tb, ent});
  }
}

/**
 * The cuts of entity \a ent by ellipses, conics and splines only: the line and circle tools
 * find lines and arcs themselves and add these.
 */
static void session_curved_cuts(const Sketch *sk, int ent, std::vector<SessionCut> &r_cuts, bool extend = false)
{
  session_curve_cuts(sk, ent, r_cuts, extend);
  r_cuts.erase(std::remove_if(r_cuts.begin(),
                              r_cuts.end(),
                              [&](const SessionCut &cut) {
                                return !ELEM(sk->entities[cut.cutter].type,
                                             SKETCH_ENT_ELLIPSE,
                                             SKETCH_ENT_SPLINE,
                                             SKETCH_ENT_CONIC);
                              }),
               r_cuts.end());
}

static int session_point_entity(Sketch *sk, int point);

/**
 * The construction point entity on \a point, a new one when there is none. A through point keeps
 * one such entity, so the constraints on it (a drawing mode's pairs, 33) stay when its curve is
 * made again: a carrier tied only to other carriers is dropped with the curve it was made for.
 */
static int session_point_carrier(Sketch *sk, int point)
{
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.type == SKETCH_ENT_POINT && e.p0 == point && (e.flag & SKETCH_ENT_CONSTRUCTION) &&
        !(e.flag & (SKETCH_ENT_REFERENCE | SKETCH_ENT_DERIVED)))
    {
      return i;
    }
  }
  return session_point_entity(sk, point);
}

static int session_curve_end_point(const Sketch *sk, int ent, bool at_end);
static void session_near_ends(const Sketch *sk, int a, int b, bool &r_end_a, bool &r_end_b);
static void session_sync_line_length(Sketch *sk, int line);

/**
 * A cubic through the points \a fit, with chord-length knots,
 * uneven spacing does not make it bulge; the solver keeps the knots on the points' shares of
 * the polygon.
 *
 * Open: one control more than the points at each end. Its ends are the first and last points, its
 * second and second-to-last controls are tangent handles (a construction line from the end; the
 * points \a h0 and \a h1 when given, else a third of the way to the next point), and each inner
 * point lies on the curve at its knot. Closed: a periodic cubic with a control per point, all
 * placed by the curve. \return The spline entity, or -1.
 */
static int session_build_fit(Sketch *sk, Span<int> fit, bool closed, int h0, int h1, float z, bool as_3d)
{
  const int n = int(fit.size());
  if (n < (closed ? 3 : 2) || (closed ? n : n + 2) > 64) {
    return -1;
  }
  Vector<float2> f(n);
  for (int j = 0; j < n; j++) {
    f[j] = float2(sk->points[fit[j]].co);
  }
  Vector<int> ctrl;
  Vector<int> held(fit);
  int spline = -1;
  if (closed) {
    for (int k = 0; k < n; k++) {
      ctrl.append(session_add_point(sk, f[k].x, f[k].y, 0, z, as_3d));
    }
    spline = session_push_spline(sk, ctrl.data(), n, 4);
    sk->entities[spline].flag |= SKETCH_ENT_FIT | SKETCH_ENT_CHORD | SKETCH_ENT_CYCLIC;
    sk->entities[spline].p2 = session_push_knots(sk, n + 1, nullptr);
    for (int j = 0; j < n; j++) {
      const int pent = session_point_carrier(sk, fit[j]);
      session_add_constraint(sk, SKETCH_CONS_SPLINE_POINT, spline, pent, 0, SKETCH_SUB_P0, float(j) / float(n), nullptr);
      sk->constraints[sk->constraints_num - 1].flag |= SKETCH_CONS_HIDDEN;
    }
  }
  else {
    ctrl.resize(n + 2);
    ctrl[0] = fit[0];
    ctrl[n + 1] = fit[n - 1];
    if (h0 < 0) {
      const float2 p = f[0] + (f[1] - f[0]) / 3.0f;
      h0 = session_add_point(sk, p.x, p.y, 0, z, as_3d);
    }
    if (h1 < 0) {
      const float2 p = f[n - 1] - (f[n - 1] - f[n - 2]) / 3.0f;
      h1 = session_add_point(sk, p.x, p.y, 0, z, as_3d);
    }
    ctrl[1] = h0;
    ctrl[n] = h1;
    for (int k = 2; k < n; k++) {
      ctrl[k] = session_add_point(sk, f[k - 1].x, f[k - 1].y, 0, z, as_3d);
    }
    spline = session_push_spline(sk, ctrl.data(), n + 2, 4);
    sk->entities[spline].flag |= SKETCH_ENT_FIT | SKETCH_ENT_CHORD;
    sk->entities[spline].p2 = session_push_knots(sk, n + 2 + 4, nullptr);
    for (int j = 1; j < n - 1; j++) {
      const int pent = session_point_carrier(sk, fit[j]);
      session_add_constraint(sk, SKETCH_CONS_SPLINE_POINT, spline, pent, 0, SKETCH_SUB_P0, float(j) / float(n - 1), nullptr);
      sk->constraints[sk->constraints_num - 1].flag |= SKETCH_CONS_HIDDEN;
    }
    for (const int k : {1, n}) {
      const int end = (k == 1) ? ctrl[0] : ctrl[n + 1];
      /* A reused handle keeps its line. */
      bool have = false;
      for (int i = 0; i < sk->entities_num; i++) {
        const SketchEntity &o = sk->entities[i];
        have |= o.type == SKETCH_ENT_LINE && (o.flag & SKETCH_ENT_CONSTRUCTION) && o.p0 == end && o.p1 == ctrl[k];
      }
      if (!have) {
        const int handle = session_add_entity(sk, SKETCH_ENT_LINE, end, ctrl[k], -1, 0.0f, 0.0f);
        sk->entities[handle].flag |= SKETCH_ENT_CONSTRUCTION;
      }
    }
    held.append(ctrl[1]);
    held.append(ctrl[n]);
  }
  /* Only the controls the curve places move in this one solve: the points and the handles are
   * held, so the curve goes through the points where they are. */
  Vector<int> keep;
  for (const int p : held) {
    keep.append(sk->points[p].flag);
    sk->points[p].flag |= SKETCH_POINT_FIXED;
  }
  SketchSolveResult info;
  BKE_sketch_solve(sk, &info, nullptr);
  for (const int i : held.index_range()) {
    sk->points[held[i]].flag = keep[i];
  }
  return spline;
}

/**
 * Give curve  ent the uid  uid of the curve it was cut from, so construction history that read
 * that curve's chain still finds it; the uid leaves every other entity.
 */
static void session_pass_uid(Sketch *sk, int uid, int ent)
{
  if (uid <= 0 || ent < 0 || ent >= sk->entities_num) {
    return;
  }
  for (int i = 0; i < sk->entities_num; i++) {
    if (sk->entities[i].uid == uid) {
      sk->entities[i].uid = 0;
    }
  }
  sk->entities[ent].uid = uid;
}

/** After a cut that added curves from entity  before on: the first of them takes  uid. */
static void session_pass_uid_to_new(Sketch *sk, int uid, int before)
{
  for (int i = before; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.type != SKETCH_ENT_POINT && !(e.flag & SKETCH_ENT_CONSTRUCTION)) {
      session_pass_uid(sk, uid, i);
      return;
    }
  }
}

/** A flag bit no stored entity has, to find entities again after a delete renumbers them. */
static constexpr int SESSION_ENT_KEEP_MARK = 1 << 30;

/** Delete \a gone and \return where the entities \a keep are after the renumbering. */
static Vector<int> session_delete_keeping(Sketch *sk, Span<int> gone, Span<int> keep)
{
  for (const int k : keep) {
    sk->entities[k].flag |= SESSION_ENT_KEEP_MARK;
  }
  session_delete_entities(sk, gone);
  Vector<int> out;
  for (int i = 0; i < sk->entities_num; i++) {
    if (sk->entities[i].flag & SESSION_ENT_KEEP_MARK) {
      sk->entities[i].flag &= ~SESSION_ENT_KEEP_MARK;
      out.append(i);
    }
  }
  return out;
}

/** Reuse a point already at \a p so later trims still see the crossing, or add one. */
static int session_point_at(Sketch *sk, const double2 &p, float z, bool as_3d)
{
  const float co[2] = {float(p.x), float(p.y)};
  const int near = session_nearest_point(sk, co, 1.0e-4f);
  if (near >= 0) {
    return near;
  }
  return session_add_point(sk, co[0], co[1], 0, z, as_3d);
}

/**
 * The weights of rational Bezier \a pieces in a row, one per control of the spline they make: each
 * piece scaled to start with the weight its neighbour ends with, and the first and last weights
 * \a w_first and \a w_last. Scaling a piece's weights, or w_i by c^i, leaves its shape alone.
 * Empty when every weight is 1.
 */
static void session_set_weight(Sketch *sk, int p, double w);

static Vector<double> session_pieces_weights(Span<SketchBezier> pieces, const double w_first, const double w_last)
{
  /* #SketchBezier holds up to ten points. */
  constexpr int GEOM_PIECE_MAX = 9;
  bool rational = w_first != 1.0 || w_last != 1.0;
  for (const SketchBezier &bz : pieces) {
    for (int i = 0; i <= bz.degree; i++) {
      rational |= std::fabs(bz.w[i] - 1.0) > 1.0e-12;
    }
  }
  Vector<double> out;
  if (!rational) {
    return out;
  }
  const int k = int(pieces.size());
  double carry = w_first;
  for (int s = 0; s < k; s++) {
    const SketchBezier &bz = pieces[s];
    const int p = bz.degree;
    double w[GEOM_PIECE_MAX + 1];
    const double scale = carry / std::max(bz.w[0], 1.0e-300);
    for (int i = 0; i <= p; i++) {
      w[i] = bz.w[i] * scale;
    }
    if (s == k - 1 && w[p] > 0.0) {
      /* The last end weighs \a w_last: w_i c^i with c^p = w_last / w_p. */
      const double c = std::pow(w_last / w[p], 1.0 / double(p));
      double ci = 1.0;
      for (int i = 0; i <= p; i++, ci *= c) {
        w[i] *= ci;
      }
    }
    for (int i = (s == 0) ? 0 : 1; i <= p; i++) {
      out.append(w[i]);
    }
    carry = w[p];
  }
  return out;
}

/**
 * A control-point spline with exactly the shape of Bezier \a pieces in a row: their control
 * points, and knots repeated at each join so the pieces stay as they are. Rational pieces make a
 * rational spline (35.4). The ends are the points \a first and \a last when given.
 * \return The new entity, or -1.
 */
static int session_spline_from_pieces(
    Sketch *sk, const Vector<SketchBezier> &pieces, int first, int last, float z, bool as_3d)
{
  if (pieces.is_empty()) {
    return -1;
  }
  const int p = pieces[0].degree;
  for (const SketchBezier &bz : pieces) {
    if (bz.degree != p) {
      return -1;
    }
  }
  const int k = int(pieces.size());
  const int n = k * p + 1;
  if (n > 64 || p < 1) {
    return -1;
  }
  /* Copies of the coordinates first: adding points grows the point array. */
  Vector<double2> cps;
  for (int s = 0; s < k; s++) {
    for (int i = (s == 0) ? 0 : 1; i <= p; i++) {
      cps.append(pieces[s].p[i]);
    }
  }
  const double w_first = (first >= 0) ? BKE_sketch_point_weight(sk->points[first]) : 1.0;
  const double w_last = (last >= 0) ? BKE_sketch_point_weight(sk->points[last]) : 1.0;
  const Vector<double> weights = session_pieces_weights(pieces, w_first, w_last);
  Vector<int> ids(n);
  for (int i = 0; i < n; i++) {
    if (i == 0 && first >= 0) {
      ids[i] = first;
    }
    else if (i == n - 1 && last >= 0) {
      ids[i] = last;
    }
    else if ((i == 0 || i == n - 1) && weights.is_empty()) {
      ids[i] = session_point_at(sk, cps[i], z, as_3d);
    }
    else {
      ids[i] = session_add_point(sk, float(cps[i].x), float(cps[i].y), 0, z, as_3d);
      if (!weights.is_empty()) {
        session_set_weight(sk, ids[i], weights[i]);
      }
    }
  }
  /* Knots by the share of the parameter each piece covers. */
  double total = 0.0;
  for (const SketchBezier &bz : pieces) {
    total += std::fabs(bz.tb - bz.ta);
  }
  Vector<float> knots;
  for (int i = 0; i <= p; i++) {
    knots.append(0.0f);
  }
  double run = 0.0;
  for (int s = 0; s + 1 < k; s++) {
    run += std::fabs(pieces[s].tb - pieces[s].ta);
    const float u = float(total > 0.0 ? run / total : double(s + 1) / double(k));
    for (int i = 0; i < p; i++) {
      knots.append(u);
    }
  }
  for (int i = 0; i <= p; i++) {
    knots.append(1.0f);
  }
  const int ent = session_push_spline(sk, ids.data(), n, p + 1);
  if (ent >= 0 && k > 1) {
    sk->entities[ent].p2 = session_push_knots(sk, int(knots.size()), knots.data());
  }
  return ent;
}

/** The lift and the 3D flag of a curve, to give its new points. */
static void session_curve_lift(const Sketch *sk, int ent, float &r_z, bool &r_3d)
{
  Vector<int> pts;
  session_ent_points(sk, sk->entities[ent], pts);
  r_z = 0.0f;
  r_3d = false;
  if (!pts.is_empty()) {
    r_z = session_point_local_z(sk->points[pts[0]]);
    r_3d = (sk->points[pts[0]].flag & SKETCH_POINT_3D) != 0;
  }
}

/** Other entities that only exist for spline \a ent: the handle lines of a through-point curve. */
static void session_spline_extras(const Sketch *sk, int ent, Vector<int> &r_extra)
{
  const SketchEntity &e = sk->entities[ent];
  if (!(e.flag & SKETCH_ENT_FIT) || !session_spline_ok(sk, e)) {
    return;
  }
  Set<int> controls;
  for (int k = 0; k < e.p1; k++) {
    controls.add(sk->extra_pts[e.p0 + k]);
  }
  /* Controls another through-point curve shares: its handle lines stay with it. */
  Set<int> shared;
  for (int j = 0; j < sk->entities_num; j++) {
    const SketchEntity &o = sk->entities[j];
    if (j == ent || o.type != SKETCH_ENT_SPLINE || !(o.flag & SKETCH_ENT_FIT) || !session_spline_ok(sk, o)) {
      continue;
    }
    for (int k = 0; k < o.p1; k++) {
      shared.add(sk->extra_pts[o.p0 + k]);
    }
  }
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &o = sk->entities[i];
    if (o.type == SKETCH_ENT_LINE && (o.flag & SKETCH_ENT_CONSTRUCTION) && controls.contains(o.p0) &&
        controls.contains(o.p1) && !(shared.contains(o.p0) && shared.contains(o.p1)))
    {
      r_extra.append(i);
    }
  }
}

/**
 * Keep the parts of the curve of entity \a ent between the given fractions of its drawn span,
 * as new entities of the same kind (elliptical arcs, conics, control-point splines), and remove
 * the original. \return The new entities.
 */
static Vector<int> session_curve_keep_parts(Sketch *sk, int ent, Span<std::pair<double, double>> parts)
{
  Vector<int> made;
  SketchCurve c;
  if (!session_curve(sk, ent, c)) {
    return made;
  }
  const SketchEntity e = sk->entities[ent];
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  if (e.type == SKETCH_ENT_ARC && !parts.is_empty()) {
    /* Keep the first piece in place: radius/body constraints and history retain their owner.
     * All pieces share a center and cut points; no polygonal approximation or new radius size. */
    for (const int k : parts.index_range()) {
      const double fa = parts[k].first, fb = parts[k].second;
      const int pa = e.p1 >= 0 && std::fabs(fa) < 1.0e-9 ?
                         e.p1 :
                         session_point_at(sk, c.eval(c.at_frac(fa)), z, as_3d);
      const int pb = e.p2 >= 0 && std::fabs(fb - 1.0) < 1.0e-9 ?
                         e.p2 :
                         session_point_at(sk, c.eval(c.at_frac(fb)), z, as_3d);
      const float sweep = float(c.at_frac(fb) - c.at_frac(fa));
      if (k == 0) {
        sk->entities[ent].p1 = pa;
        sk->entities[ent].p2 = pb;
        sk->entities[ent].sweep = sweep;
        made.append(ent);
      }
      else {
        const int arc = session_add_entity(sk, SKETCH_ENT_ARC, e.p0, pa, pb, e.radius, sweep);
        sk->entities[arc].flag = e.flag & SKETCH_ENT_RADIUS_FIXED;
        made.append(arc);
      }
    }
    /* Whole-span dimensions and midpoint relationships cease to describe a single entity.
     * Preserve endpoint constraints by moving references to the old end onto the last piece.
     * Compact names with constraints, including their expressions, without renumbering entities. */
    int kept = 0;
    for (int i = 0; i < sk->constraints_num; i++) {
      SketchConstraint con = sk->constraints[i];
      const bool span_size = con.entity_a == ent &&
                             ((con.type == SKETCH_CONS_ANGLE && con.entity_b < 0) ||
                              (con.type == SKETCH_CONS_DISTANCE && con.entity_b == ent &&
                               con.sub_a == SKETCH_SUB_BODY && con.sub_b == SKETCH_SUB_BODY));
      if (span_size || (con.type == SKETCH_CONS_MIDPOINT && con.entity_b == ent)) {
        continue;
      }
      if (ELEM(con.type,
               SKETCH_CONS_DISTANCE,
               SKETCH_CONS_COINCIDENT,
               SKETCH_CONS_HORIZONTAL,
               SKETCH_CONS_VERTICAL,
               SKETCH_CONS_SYMMETRIC,
               SKETCH_CONS_TANGENT,
               SKETCH_CONS_SMOOTH,
               SKETCH_CONS_MIDPOINT))
      {
        if (con.entity_a == ent && con.sub_a == SKETCH_SUB_P2) {
          con.entity_a = made.last();
        }
        if (con.entity_b == ent && con.sub_b == SKETCH_SUB_P2) {
          con.entity_b = made.last();
        }
      }
      sk->constraints[kept] = con;
      if (sk->names != nullptr && kept != i) {
        memcpy(sk->names + size_t(kept) * 64, sk->names + size_t(i) * 64, 64);
      }
      kept++;
    }
    sk->constraints_num = kept;
    /* With a shared center and end, the arc equations already imply equal radii for connected
     * pieces. Adding equality rows here would introduce redundant constraints. */
    return made;
  }
  if (e.type == SKETCH_ENT_ELLIPSE) {
    /* The ellipse stays, as the first part, so its axes and sizes keep their constraints. Other
     * parts are arcs of it: one center, equal radii (which with one center also turn together). */
    for (int k = 0; k < parts.size(); k++) {
      const double2 a = c.eval(c.at_frac(parts[k].first)), b = c.eval(c.at_frac(parts[k].second));
      const int pa = session_point_at(sk, a, z, as_3d);
      const int pb = session_point_at(sk, b, z, as_3d);
      if (k == 0) {
        sk->entities[ent].p1 = pa;
        sk->entities[ent].p2 = pb;
        made.append(ent);
        continue;
      }
      const int arc = session_add_entity(sk, SKETCH_ENT_ELLIPSE, e.p0, pa, pb, e.radius, e.sweep);
      sk->entities[arc]._pad = e._pad;
      sk->entities[arc].flag = e.flag & (SKETCH_ENT_RY_FIXED | SKETCH_ENT_ROT_FIXED | SKETCH_ENT_RADIUS_FIXED);
      session_add_constraint(sk, SKETCH_CONS_EQUAL, ent, arc, 0, 0, 0.0f, nullptr);
      sk->constraints[sk->constraints_num - 1].flag |= SKETCH_CONS_HIDDEN;
      made.append(arc);
    }
    return made;
  }
  for (const auto &part : parts) {
    const double ta = c.at_frac(part.first), tb = c.at_frac(part.second);
    const double2 a = c.eval(ta), b = c.eval(tb);
    if (e.type == SKETCH_ENT_CONIC) {
      Vector<SketchBezier> pieces;
      BKE_sketch_curve_range_beziers(c, ta, tb, pieces);
      if (pieces.size() != 1 || pieces[0].degree != 2) {
        continue;
      }
      const SketchBezier &bz = pieces[0];
      const double w = bz.w[1] / std::sqrt(std::max(bz.w[0] * bz.w[2], 1.0e-300));
      const double2 shoulder = bz.p[1];
      const int pa = session_point_at(sk, a, z, as_3d);
      const int pb = session_point_at(sk, b, z, as_3d);
      const int ps = session_add_point(sk, float(shoulder.x), float(shoulder.y), 0, z, as_3d);
      made.append(session_add_entity(sk, SKETCH_ENT_CONIC, pa, pb, ps, float(w), 0.0f));
    }
    else if (e.type == SKETCH_ENT_SPLINE) {
      Vector<SketchBezier> pieces;
      BKE_sketch_curve_range_beziers(c, ta, tb, pieces);
      const int pa = session_point_at(sk, a, z, as_3d);
      const int pb = session_point_at(sk, b, z, as_3d);
      const int sp = session_spline_from_pieces(sk, pieces, pa, pb, z, as_3d);
      if (sp >= 0) {
        made.append(sp);
      }
    }
  }
  /* Remove the original after the new ones are made; the first part keeps its uid. */
  Vector<int> gone = {ent};
  if (e.type == SKETCH_ENT_SPLINE) {
    session_spline_extras(sk, ent, gone);
  }
  if (!made.is_empty()) {
    session_pass_uid(sk, e.uid, made[0]);
  }
  return session_delete_keeping(sk, gone, made);
}

/** The drawn-span fractions of the cuts of a curve, sorted, without repeats. */
static Vector<double> session_cut_fracs(const SketchCurve &c, const std::vector<SessionCut> &cuts)
{
  Vector<double> fr;
  const double merge = 1.0e-6 * std::max(c.length, 1.0e-9) / std::max(c.length, 1.0e-300);
  for (const SessionCut &cut : cuts) {
    double f = c.span_frac(cut.t);
    if (f < -1.0e-9 || f > 1.0 + 1.0e-9) {
      continue;
    }
    f = std::clamp(f, 0.0, 1.0);
    if (c.closed() && f >= 1.0 - 1.0e-9) {
      f = 0.0;
    }
    fr.append(f);
  }
  std::sort(fr.begin(), fr.end());
  Vector<double> out;
  for (const double f : fr) {
    if (out.is_empty() || f - out.last() > std::max(merge, 1.0e-7)) {
      out.append(f);
    }
  }
  return out;
}

/** Trim an ellipse, an elliptical arc, a conic or a spline at the cuts round the clicked place. */
static bool session_trim_curve(Sketch *sk, int ent, const float xy[2])
{
  SketchCurve c;
  if (!session_curve(sk, ent, c)) {
    return false;
  }
  std::vector<SessionCut> cuts;
  session_curve_cuts(sk, ent, cuts);
  Vector<double> fr = session_cut_fracs(c, cuts);
  double tc = 0.0;
  BKE_sketch_curve_closest(c, double2(xy[0], xy[1]), false, &tc);
  const double fc = std::clamp(c.span_frac(tc), 0.0, 1.0);
  Vector<std::pair<double, double>> keep;
  if (c.closed()) {
    if (fr.size() < 2) {
      /* Nothing to keep a piece between: the whole curve goes. */
      session_delete_entities(sk, Span<int>(&ent, 1));
      return true;
    }
    /* The gap round the click, from the cut before it to the cut after it, going round. */
    int after = 0;
    while (after < fr.size() && fr[after] <= fc) {
      after++;
    }
    const double hi = (after < fr.size()) ? fr[after] : fr[0] + 1.0;
    const double lo = (after > 0) ? fr[after - 1] : fr.last() - 1.0;
    keep.append({hi, lo + 1.0});
  }
  else {
    double lo = 0.0, hi = 1.0;
    for (const double f : fr) {
      if (f < fc && f > lo) {
        lo = f;
      }
      if (f > fc && f < hi) {
        hi = f;
      }
    }
    if (lo <= 1.0e-9 && hi >= 1.0 - 1.0e-9) {
      session_delete_entities(sk, Span<int>(&ent, 1));
      return true;
    }
    if (lo > 1.0e-9) {
      keep.append({0.0, lo});
    }
    if (hi < 1.0 - 1.0e-9) {
      keep.append({hi, 1.0});
    }
  }
  return !session_curve_keep_parts(sk, ent, keep).is_empty();
}

/** A named whole-arc size cannot disappear while another dimension's formula reads it. */
static bool session_arc_span_referenced(const Sketch *sk, int ent)
{
  if (sk->entities[ent].type != SKETCH_ENT_ARC || sk->names == nullptr) {
    return false;
  }
  auto identifier = [](char ch) {
    return (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
           (ch >= '0' && ch <= '9') || ch == '_';
  };
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &con = sk->constraints[i];
    if (con.entity_a != ent ||
        !((con.type == SKETCH_CONS_ANGLE && con.entity_b < 0) ||
          (con.type == SKETCH_CONS_DISTANCE && con.entity_b == ent &&
           con.sub_a == SKETCH_SUB_BODY && con.sub_b == SKETCH_SUB_BODY)))
    {
      continue;
    }
    const std::string name(sk->names + size_t(i) * 64);
    if (name.empty()) {
      continue;
    }
    for (int j = 0; j < sk->constraints_num; j++) {
      if (j == i) {
        continue;
      }
      const std::string expression(sk->constraints[j].expression);
      size_t at = expression.find(name);
      while (at != std::string::npos) {
        const size_t end = at + name.size();
        if ((at == 0 || !identifier(expression[at - 1])) &&
            (end == expression.size() || !identifier(expression[end])))
        {
          return true;
        }
        at = expression.find(name, at + 1);
      }
    }
  }
  return false;
}

/** Split an arc, ellipse, conic or spline at every cut. A closed curve needs two cuts. */
static bool session_split_curve(Sketch *sk, int ent, bool *r_dimension_used = nullptr)
{
  const bool dimension_used = session_arc_span_referenced(sk, ent);
  if (r_dimension_used != nullptr) {
    *r_dimension_used = dimension_used;
  }
  if (dimension_used) {
    return false;
  }
  SketchCurve c;
  if (!session_curve(sk, ent, c)) {
    return false;
  }
  std::vector<SessionCut> cuts;
  session_curve_cuts(sk, ent, cuts);
  Vector<double> fr = session_cut_fracs(c, cuts);
  Vector<std::pair<double, double>> parts;
  if (c.closed()) {
    if (fr.size() < 2) {
      return false;
    }
    for (int k = 0; k < fr.size(); k++) {
      parts.append({fr[k], (k + 1 < fr.size()) ? fr[k + 1] : fr[0] + 1.0});
    }
  }
  else {
    fr.remove_if([](double f) { return f <= 1.0e-7 || f >= 1.0 - 1.0e-7; });
    if (fr.is_empty()) {
      return false;
    }
    double prev = 0.0;
    for (const double f : fr) {
      parts.append({prev, f});
      prev = f;
    }
    parts.append({prev, 1.0});
  }
  return !session_curve_keep_parts(sk, ent, parts).is_empty();
}

/** Dimensions of the sweep and the length of arc \a arc follow the sweep it has now. */
static void session_sync_arc_size(Sketch *sk, int arc)
{
  const SketchEntity &e = sk->entities[arc];
  for (int i = 0; i < sk->constraints_num; i++) {
    SketchConstraint &c = sk->constraints[i];
    if (c.entity_a != arc) {
      continue;
    }
    if (c.type == SKETCH_CONS_ANGLE && c.entity_b < 0) {
      c.value = e.sweep;
    }
    else if (c.type == SKETCH_CONS_DISTANCE && c.entity_b == arc && c.sub_a == SKETCH_SUB_BODY &&
             c.sub_b == SKETCH_SUB_BODY)
    {
      c.value = std::copysign(e.radius * std::fabs(e.sweep), c.value);
    }
  }
}

/**
 * Carry conic \a ent on along itself to cover \a ta to \a tb of its parameter (beyond 0 or 1 is
 * the same conic): the piece over that range in standard form, end weights 1. Its rho dimension
 * follows. False where the range runs through the conic's point at infinity.
 */
static bool session_conic_to_range(Sketch *sk, int ent, const SketchCurve &c, double ta, double tb)
{
  Vector<SketchBezier> pieces;
  BKE_sketch_curve_range_beziers(c, ta, tb, pieces);
  if (pieces.size() != 1 || pieces[0].degree != 2) {
    return false;
  }
  const SketchBezier &bz = pieces[0];
  const double w02 = bz.w[0] * bz.w[2];
  if (!(w02 > 1.0e-12) || bz.w[1] * bz.w[0] < 0.0) {
    return false;
  }
  const double w = bz.w[1] / std::sqrt(w02) * (bz.w[0] < 0.0 ? -1.0 : 1.0);
  if (!(w > 1.0e-6) || !std::isfinite(w)) {
    return false;
  }
  SketchEntity &e = sk->entities[ent];
  copy_v2_v2(sk->points[e.p0].co, session_f2(bz.p[0]));
  copy_v2_v2(sk->points[e.p2].co, session_f2(bz.p[1]));
  copy_v2_v2(sk->points[e.p1].co, session_f2(bz.p[2]));
  e.radius = float(w);
  for (int i = 0; i < sk->constraints_num; i++) {
    SketchConstraint &con = sk->constraints[i];
    if (con.type == SKETCH_CONS_RATIO && con.entity_a == ent && con.entity_b == ent) {
      con.value = float(w / (1.0 + w));
    }
  }
  return true;
}

/**
 * Extend the end of curve \a ent nearer \a xy with a straight line along its tangent there
 *, up to the first curve that line reaches, else \a fallback
 * long. The line starts on the curve's end point and is held tangent to the curve.
 * \return The line, or -1.
 */
static int session_extend_linear(Sketch *sk, int ent, const float xy[2], float fallback, bool *r_reached)
{
  SketchCurve c;
  *r_reached = false;
  if (!session_curve(sk, ent, c) || c.closed() || c.type == SKETCH_CURVE_LINE) {
    return -1;
  }
  const double2 click(xy[0], xy[1]);
  const bool at_end = math::distance(click, c.end()) < math::distance(click, c.start());
  const int tip = session_curve_end_point(sk, ent, at_end);
  if (tip < 0) {
    return -1;
  }
  double2 p, d1, d2;
  c.derivs(at_end ? c.t1 : c.t0, p, d1, d2);
  if (math::length(d1) < 1.0e-12) {
    return -1;
  }
  const double2 dir = math::normalize(at_end ? d1 : -d1);
  const double far = 1.0e3 * std::max({c.length, double(fallback), 1.0});
  SketchCurve ray;
  ray.type = SKETCH_CURVE_LINE;
  ray.a = p;
  ray.b = p + dir * far;
  ray.length = far;
  const double tol = std::max(1.0e-6, c.length * 1.0e-6);
  double reach = DBL_MAX;
  Vector<SketchCurveHit> hits;
  for (int i = 0; i < sk->entities_num; i++) {
    SketchCurve o;
    if (!session_is_cutter(sk, i) || !session_curve(sk, i, o)) {
      continue;
    }
    BKE_sketch_curve_intersect(ray, o, tol, 0, hits);
    for (const SketchCurveHit &h : hits) {
      const double s = h.ta * far;
      if (s > 10.0 * tol && s < reach) {
        reach = s;
      }
    }
  }
  *r_reached = reach < DBL_MAX;
  const double len = *r_reached ? reach : double(fallback);
  if (!(len > 1.0e-6)) {
    return -1;
  }
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  const double2 q = p + dir * len;
  const int end = session_add_point(sk, float(q.x), float(q.y), 0, z, as_3d);
  const int line = session_add_entity(sk, SKETCH_ENT_LINE, tip, end, -1, 0.0f, 0.0f);
  if (sk->entities[ent].type == SKETCH_ENT_SPLINE) {
    session_add_constraint(sk, SKETCH_CONS_TANGENT, ent, line, at_end ? SKETCH_SUB_P1 : SKETCH_SUB_P0, 0, 0.0f, nullptr);
  }
  else {
    session_add_constraint(sk, SKETCH_CONS_TANGENT, line, ent, 0, 0, 0.0f, nullptr);
  }
  return line;
}

/**
 * Move the start or the end (\a at_end) of the open curve \a ent to the fraction \a f of its
 * drawn span, trimming it back (0 < f < 1) or extending it (f beyond), with the same shape: a line
 * along itself, an arc round its circle, an elliptical arc round its ellipse, a conic along
 * itself, a spline along its end polynomial, exactly. \return The curve's entity then (a spline
 * or a trimmed conic is made again), or -1.
 */
static int session_curve_end_to(Sketch *sk, int ent, bool at_end, double f)
{
  SketchCurve c;
  if (!session_curve(sk, ent, c) || c.closed()) {
    return -1;
  }
  const SketchEntity e = sk->entities[ent];
  const double2 p = c.eval(c.at_frac(f));
  if (e.type == SKETCH_ENT_LINE) {
    const int end_pt = at_end ? e.p1 : e.p0;
    sk->points[end_pt].co[0] = float(p.x);
    sk->points[end_pt].co[1] = float(p.y);
    session_sync_line_length(sk, ent);
    return ent;
  }
  if (e.type == SKETCH_ENT_ELLIPSE) {
    const int end_pt = at_end ? e.p2 : e.p1;
    sk->points[end_pt].co[0] = float(p.x);
    sk->points[end_pt].co[1] = float(p.y);
    return ent;
  }
  if (e.type == SKETCH_ENT_ARC) {
    /* Round the circle: the end moves and the sweep changes by as much. */
    const double sweep = double(e.sweep) * (at_end ? f : 1.0 - f);
    if (!(std::fabs(sweep) < 2.0 * M_PI - 1.0e-6) || !(std::fabs(sweep) > 1.0e-6)) {
      return -1;
    }
    const int end_pt = at_end ? e.p2 : e.p1;
    sk->points[end_pt].co[0] = float(p.x);
    sk->points[end_pt].co[1] = float(p.y);
    sk->entities[ent].sweep = float(sweep);
    session_sync_arc_size(sk, ent);
    return ent;
  }
  if (e.type == SKETCH_ENT_CONIC) {
    const bool ok = at_end ? session_conic_to_range(sk, ent, c, c.t0, c.at_frac(f)) :
                             session_conic_to_range(sk, ent, c, c.at_frac(f), c.t1);
    return ok ? ent : -1;
  }
  const std::pair<double, double> part = at_end ? std::pair<double, double>(0.0, f) :
                                                  std::pair<double, double>(f, 1.0);
  const Vector<int> kept = session_curve_keep_parts(sk, ent, Span(&part, 1));
  return kept.is_empty() ? -1 : kept[0];
}

/**
 * Extend the end of an arc, an elliptical arc, a conic or an open spline nearer the click to the
 * first curve it reaches: an arc round its circle or ellipse, a conic along itself, a spline along
 * its end polynomial, exactly.
 */
static bool session_extend_curve(Sketch *sk, int ent, const float xy[2])
{
  SketchCurve c;
  if (!session_curve(sk, ent, c) || c.closed()) {
    return false;
  }
  const double2 click(xy[0], xy[1]);
  const bool at_end = math::distance(click, c.end()) < math::distance(click, c.start());
  std::vector<SessionCut> cuts;
  session_curve_cuts(sk, ent, cuts, true);
  /* The nearest cut past that end. */
  double best = 0.0, best_gap = 1.0e300;
  for (const SessionCut &cut : cuts) {
    const double f = c.span_frac(cut.t);
    const double past = at_end ? f - 1.0 : -f;
    if (past > 1.0e-6 && past < best_gap) {
      best_gap = past;
      best = cut.t;
    }
  }
  if (!(best_gap < 1.0e299)) {
    return false;
  }
  return session_curve_end_to(sk, ent, at_end, c.span_frac(best)) >= 0;
}

/**
 * Least squares fit of a cubic spline to points \a pts at parameters \a ts (0 to 1), with \a n
 * control points: clamped, even knots, ends on the first and last point; periodic for a closed
 * curve (then \a pts do not repeat the first point at the end). False when the system is singular.
 */
static bool session_fit_spline(Span<double2> pts, Span<double> ts, int n, bool closed, Vector<double2> &r_ctrl)
{
  const int m = int(pts.size());
  const int p = 3;
  if (n < p + 1 || m < n) {
    return false;
  }
  SketchEntity e{};
  e.type = SKETCH_ENT_SPLINE;
  e.p1 = n;
  e.p2 = -1;
  e._pad = 4;
  e.flag = closed ? SKETCH_ENT_CYCLIC : 0;
  Sketch dummy{};
  /* Basis rows. Open: the end controls are the end points, the inner ones are unknown. */
  const int first = closed ? 0 : 1;
  const int unknowns = closed ? n : n - 2;
  std::vector<double> A(size_t(unknowns) * size_t(unknowns), 0.0);
  std::vector<double> bx(size_t(unknowns), 0.0), by(size_t(unknowns), 0.0);
  double basis[64];
  for (int r = 0; r < m; r++) {
    if (!BKE_sketch_spline_basis_at(&dummy, e, ts[r], basis, nullptr)) {
      return false;
    }
    double2 rhs = pts[r];
    if (!closed) {
      rhs -= pts[0] * basis[0] + pts[m - 1] * basis[n - 1];
    }
    for (int i = 0; i < unknowns; i++) {
      const double bi = basis[first + i];
      if (bi == 0.0) {
        continue;
      }
      bx[size_t(i)] += bi * rhs.x;
      by[size_t(i)] += bi * rhs.y;
      for (int j = 0; j < unknowns; j++) {
        A[size_t(i) * size_t(unknowns) + size_t(j)] += bi * basis[first + j];
      }
    }
  }
  /* Gaussian elimination with partial pivots, both right-hand sides together. */
  for (int col = 0; col < unknowns; col++) {
    int piv = col;
    for (int r = col + 1; r < unknowns; r++) {
      if (std::fabs(A[size_t(r) * size_t(unknowns) + size_t(col)]) >
          std::fabs(A[size_t(piv) * size_t(unknowns) + size_t(col)]))
      {
        piv = r;
      }
    }
    if (std::fabs(A[size_t(piv) * size_t(unknowns) + size_t(col)]) < 1.0e-14) {
      return false;
    }
    if (piv != col) {
      for (int j = 0; j < unknowns; j++) {
        std::swap(A[size_t(piv) * size_t(unknowns) + size_t(j)], A[size_t(col) * size_t(unknowns) + size_t(j)]);
      }
      std::swap(bx[size_t(piv)], bx[size_t(col)]);
      std::swap(by[size_t(piv)], by[size_t(col)]);
    }
    for (int r = col + 1; r < unknowns; r++) {
      const double f = A[size_t(r) * size_t(unknowns) + size_t(col)] / A[size_t(col) * size_t(unknowns) + size_t(col)];
      if (f == 0.0) {
        continue;
      }
      for (int j = col; j < unknowns; j++) {
        A[size_t(r) * size_t(unknowns) + size_t(j)] -= f * A[size_t(col) * size_t(unknowns) + size_t(j)];
      }
      bx[size_t(r)] -= f * bx[size_t(col)];
      by[size_t(r)] -= f * by[size_t(col)];
    }
  }
  std::vector<double2> sol(static_cast<size_t>(unknowns));
  for (int r = unknowns - 1; r >= 0; r--) {
    double sx = bx[size_t(r)], sy = by[size_t(r)];
    for (int j = r + 1; j < unknowns; j++) {
      sx -= A[size_t(r) * size_t(unknowns) + size_t(j)] * sol[size_t(j)].x;
      sy -= A[size_t(r) * size_t(unknowns) + size_t(j)] * sol[size_t(j)].y;
    }
    const double d = A[size_t(r) * size_t(unknowns) + size_t(r)];
    sol[size_t(r)] = double2(sx / d, sy / d);
  }
  r_ctrl.clear();
  if (!closed) {
    r_ctrl.append(pts[0]);
  }
  for (const double2 &q : sol) {
    r_ctrl.append(q);
  }
  if (!closed) {
    r_ctrl.append(pts[m - 1]);
  }
  return true;
}

/**
 * Offset an ellipse, a conic or a spline by \a distance to the side of \a side_xy. The true offset
 * is not a curve of the same kind: it is fitted with a cubic control-point spline, with more
 * controls until it is within \a fit_tol, or a ten-thousandth of the curve's size. An offset
 * constraint stores the signed distance; the copy is refit when that value or the source changes.
 */
static int session_offset_curve(Sketch *sk, int ent, const float side_xy[2], float distance, float fit_tol = 0.0f)
{
  SketchCurve c;
  if (!session_curve(sk, ent, c) || !(distance > 0.0f)) {
    return -1;
  }
  double tc = 0.0;
  BKE_sketch_curve_closest(c, double2(side_xy[0], side_xy[1]), false, &tc);
  const double2 tg = c.tangent(tc);
  const double2 nrm(-tg.y, tg.x);
  const double side = (math::dot(double2(side_xy[0], side_xy[1]) - c.eval(tc), nrm) >= 0.0) ? 1.0 : -1.0;
  const double d = side * double(distance);
  /* Dense samples of the offset, at even parameters (a period without its end when closed). */
  const bool closed = c.closed();
  const int samples = 400;
  Vector<double2> pts;
  Vector<double> us;
  for (int s = 0; s < (closed ? samples : samples + 1); s++) {
    const double u = double(s) / double(samples);
    const double t = c.at_frac(u);
    const double2 q = c.eval(t);
    const double2 g = c.tangent(t);
    pts.append(q + double2(-g.y, g.x) * d);
    us.append(u);
  }
  /* Chord-length parameters of the offset points. */
  Vector<double> ts(pts.size());
  double total = 0.0;
  ts[0] = 0.0;
  for (int i = 1; i < pts.size(); i++) {
    total += math::distance(pts[i - 1], pts[i]);
    ts[i] = total;
  }
  if (closed) {
    total += math::distance(pts.last(), pts.first());
  }
  if (!(total > 0.0)) {
    return -1;
  }
  for (double &t : ts) {
    t /= total;
  }
  double2 lo, hi;
  BKE_sketch_curve_bounds(c, lo, hi);
  const double tol = (fit_tol > 0.0f) ? double(fit_tol) : std::max(1.0e-6, math::distance(lo, hi) * 1.0e-4);
  Vector<double2> ctrl;
  bool ok = false;
  for (int n = closed ? 6 : 5; n <= 60; n += (n < 16 ? 1 : 4)) {
    if (!session_fit_spline(pts, ts, n, closed, ctrl)) {
      continue;
    }
    /* The worst gap at the samples. */
    SketchCurve fit;
    fit.type = SKETCH_CURVE_SPLINE;
    fit.degree = 3;
    fit.cp = ctrl;
    if (closed) {
      for (int k = 0; k < 3; k++) {
        fit.cp.append(ctrl[k]);
      }
      for (int k = 0; k < n + 7; k++) {
        fit.knots.append(double(k - 3) / double(n));
      }
      fit.periodic = true;
    }
    else {
      for (int k = 0; k < n + 4; k++) {
        fit.knots.append(k < 4 ? 0.0 : (k < n ? double(k - 3) / double(n - 3) : 1.0));
      }
    }
    fit.update();
    double worst = 0.0;
    for (int i = 0; i < pts.size(); i += 4) {
      worst = std::max(worst, math::distance(fit.eval(ts[i]), pts[i]));
    }
    ok = worst <= tol;
    if (ok) {
      break;
    }
  }
  if (ctrl.is_empty()) {
    return -1;
  }
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  Vector<int> ids;
  for (const double2 &q : ctrl) {
    ids.append(session_add_point(sk, float(q.x), float(q.y), 0, z, as_3d));
  }
  const int sp = session_push_spline(sk, ids.data(), int(ids.size()), 4);
  if (sp >= 0 && closed) {
    sk->entities[sp].flag |= SKETCH_ENT_CYCLIC;
  }
  if (sp >= 0) {
    /* Signed distance, so editing the dimension refits the copy. Tolerance, when set, is the
     * bits of #SketchConstraint._pad. */
    const int id = session_add_constraint(sk, SKETCH_CONS_OFFSET, ent, sp, 0, 0, float(d), nullptr);
    if (id >= 0 && fit_tol > 0.0f) {
      memcpy(&sk->constraints[id]._pad, &fit_tol, sizeof(int));
    }
  }
  return sp;
}

/* -------------------------------------------------------------------- */
/** \name Editing curves
 *
 * Insert and delete points, convert between through-point and control-point curves, change the
 * degree, and show a handle at an inner through point.
 * \{ */

/** The through points of fit spline \a ent in order along it, its ends included when open. */
static Vector<int> session_fit_points(const Sketch *sk, int ent)
{
  Vector<int> out;
  const SketchEntity &e = sk->entities[ent];
  if (!(e.flag & SKETCH_ENT_FIT) || !session_spline_ok(sk, e)) {
    return out;
  }
  const bool closed = (e.flag & SKETCH_ENT_CYCLIC) != 0;
  Vector<std::pair<float, int>> inner;
  for (int c = 0; c < sk->constraints_num; c++) {
    const SketchConstraint &con = sk->constraints[c];
    if (con.type == SKETCH_CONS_SPLINE_POINT && con.entity_a == ent && con.entity_b >= 0 &&
        con.entity_b < sk->entities_num && session_idx_ok(sk, sk->entities[con.entity_b].p0))
    {
      inner.append({con.value, sk->entities[con.entity_b].p0});
    }
  }
  std::sort(inner.begin(), inner.end());
  if (!closed) {
    out.append(sk->extra_pts[e.p0]);
  }
  for (const auto &item : inner) {
    out.append(item.second);
  }
  if (!closed) {
    out.append(sk->extra_pts[e.p0 + e.p1 - 1]);
  }
  return out;
}

/** The parameters of the through points of \a ent, in the order of #session_fit_points. */
static Vector<double> session_fit_params(const Sketch *sk, int ent)
{
  Vector<double> out;
  const SketchEntity &e = sk->entities[ent];
  const bool closed = (e.flag & SKETCH_ENT_CYCLIC) != 0;
  Vector<double> inner;
  for (int c = 0; c < sk->constraints_num; c++) {
    const SketchConstraint &con = sk->constraints[c];
    if (con.type == SKETCH_CONS_SPLINE_POINT && con.entity_a == ent) {
      inner.append(double(con.value));
    }
  }
  std::sort(inner.begin(), inner.end());
  if (!closed) {
    out.append(0.0);
  }
  out.extend(inner);
  if (!closed) {
    out.append(1.0);
  }
  return out;
}

/** The spline whose through point or control point is \a point; -1 when none. */
static int session_curve_of_point(const Sketch *sk, int point, bool *r_fit)
{
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.type != SKETCH_ENT_SPLINE || !session_spline_ok(sk, e)) {
      continue;
    }
    if (e.flag & SKETCH_ENT_FIT) {
      if (session_fit_points(sk, i).contains(point)) {
        *r_fit = true;
        return i;
      }
      continue;
    }
    for (int k = 0; k < e.p1; k++) {
      if (sk->extra_pts[e.p0 + k] == point) {
        *r_fit = false;
        return i;
      }
    }
  }
  return -1;
}

/** Remove spline \a old_ent and what only exists for it; \return where \a new_ent is then. */
static int session_replace_spline(Sketch *sk, int old_ent, int new_ent)
{
  Vector<int> gone = {old_ent};
  session_spline_extras(sk, old_ent, gone);
  const Vector<int> keep = {new_ent};
  const Vector<int> now = session_delete_keeping(sk, gone, keep);
  return now.is_empty() ? -1 : now[0];
}

/** The handle points of an open through-point curve: its second and second-to-last controls. */
static void session_fit_handles(const Sketch *sk, int ent, int &r_h0, int &r_h1)
{
  const SketchEntity &e = sk->entities[ent];
  r_h0 = sk->extra_pts[e.p0 + 1];
  r_h1 = sk->extra_pts[e.p0 + e.p1 - 2];
}

/**
 * Insert knot \a t once into the B-spline of controls \a P and knots \a U of degree \a p (Boehm):
 * the curve keeps its shape, with one control more.
 */
/**
 * Knot \a t into the spline of controls \a P and knots \a U, the same shape (The NURBS Book, A5.1).
 * With weights \a W (a rational spline, 35.4) the new controls are mixed as w P and w, and \a W
 * gets the new weights.
 */
static void session_knot_insert(Vector<double2> &P, Vector<double> &U, int p, double t, Vector<double> *W = nullptr)
{
  const int n = int(P.size());
  int k = p;
  while (k < n - 1 && t >= U[k + 1]) {
    k++;
  }
  const bool rational = W != nullptr && W->size() == n;
  Vector<double2> Q(n + 1);
  Vector<double> QW(rational ? n + 1 : 0);
  for (int i = 0; i <= n; i++) {
    if (i <= k - p) {
      Q[i] = P[i];
      if (rational) {
        QW[i] = (*W)[i];
      }
    }
    else if (i >= k + 1) {
      Q[i] = P[i - 1];
      if (rational) {
        QW[i] = (*W)[i - 1];
      }
    }
    else {
      const double den = U[i + p] - U[i];
      const double a = (den > 0.0) ? (t - U[i]) / den : 0.0;
      if (rational) {
        const double wa = (*W)[i - 1] * (1.0 - a), wb = (*W)[i] * a;
        QW[i] = wa + wb;
        Q[i] = (P[i - 1] * wa + P[i] * wb) / std::max(QW[i], 1.0e-300);
      }
      else {
        Q[i] = P[i - 1] * (1.0 - a) + P[i] * a;
      }
    }
  }
  U.insert(k + 1, t);
  P = Q;
  if (rational) {
    *W = QW;
  }
}

/** The weights of the controls of spline \a e, or empty when it is not rational (35.4). */
static Vector<double> session_spline_weights(const Sketch *sk, const SketchEntity &e)
{
  Vector<double> out;
  if (!BKE_sketch_spline_weighted(sk, e)) {
    return out;
  }
  for (int k = 0; k < e.p1; k++) {
    out.append(BKE_sketch_point_weight(sk->points[sk->extra_pts[e.p0 + k]]));
  }
  return out;
}

/** Point \a p weighs \a w as a control point. */
static void session_set_weight(Sketch *sk, const int p, const double w)
{
  if (p >= 0 && p < sk->points_num) {
    sk->points[p].weight = (std::fabs(w - 1.0) < 1.0e-9) ? 0.0f : float(w);
  }
}

/** Point \a p of the spline with weights \a W (empty: all 1) is \a i-th and weighs as it did. */
static bool session_same_weight(const Sketch *sk, const int p, Span<double> W, const int i)
{
  const double w = W.is_empty() ? 1.0 : W[i];
  return std::fabs(BKE_sketch_point_weight(sk->points[p]) - w) < 1.0e-9;
}

/** The controls \a items of a closed spline turned round to start at the \a r-th. */
template<typename T> static Vector<T> session_turned(Span<T> items, int r)
{
  const int n = int(items.size());
  Vector<T> out;
  for (int i = 0; i < n; i++) {
    out.append(items[((i + r) % n + n) % n]);
  }
  return out;
}

/** The period's knots \a u (one more than the controls, one period of 1 apart) from knot \a r, from 0. */
static Vector<double> session_turned_knots(Span<double> u, int r)
{
  const int n = int(u.size()) - 1;
  r = (r % n + n) % n;
  Vector<double> out;
  for (int i = 0; i <= n; i++) {
    out.append(((i + r <= n) ? u[i + r] : u[i + r - n] + 1.0) - u[r]);
  }
  return out;
}

/**
 * Knot \a t into the closed spline of controls \a P (their points \a ids) and the period's knots
 * \a u, with the same shape. The curve is turned round first so the knot goes in the middle of
 * the unwrapped controls, where the insertion leaves the wrapped ones alone: \a u then starts at
 * 0, and \a ids are the turned points, which line up with \a P up to the new knot. Needs at least
 * 2p controls. \return The new knot's index in \a u, or -1. \a r_start is the knot the curve used
 * to start at.
 */
static int session_cyclic_knot_insert(
    Vector<double2> &P, Vector<int> &ids, Vector<double> &u, int p, double t, int *r_start, Vector<double> *Wt = nullptr)
{
  const int n = int(P.size());
  if (n < 2 * p || n + 1 > 64) {
    return -1;
  }
  t = u[0] + (t - u[0]) - std::floor(t - u[0]);
  int span = 0;
  while (span < n - 1 && t >= u[span + 1]) {
    span++;
  }
  const int r = ((span - (p - 1)) % n + n) % n;
  const double start = r == 0 ? 0.0 : 1.0 - (u[r] - u[0]);
  double tr = t - u[r];
  tr -= std::floor(tr);
  Vector<double2> W = session_turned<double2>(P, r);
  ids = session_turned<int>(ids, r);
  const Vector<double> ru = session_turned_knots(u, r);
  const bool rational = Wt != nullptr && Wt->size() == n;
  Vector<double> WW = rational ? session_turned<double>(*Wt, r) : Vector<double>();
  /* The unwrapped periodic spline of the turned controls. */
  for (int i = 0; i < p; i++) {
    W.append(W[i]);
    if (rational) {
      WW.append(WW[i]);
    }
  }
  Vector<double> WU(n + 2 * p + 1);
  for (int i = 0; i <= n; i++) {
    WU[p + i] = ru[i];
  }
  for (int j = 1; j <= p; j++) {
    WU[p - j] = ru[n - j] - 1.0;
    WU[n + p + j] = ru[j] + 1.0;
  }
  session_knot_insert(W, WU, p, tr, rational ? &WW : nullptr);
  W.resize(n + 1);
  P = W;
  if (rational) {
    WW.resize(n + 1);
    *Wt = WW;
  }
  u.clear();
  int at = -1;
  for (int i = 0; i <= n + 1; i++) {
    u.append(WU[p + i]);
    if (at < 0 && i <= n && std::fabs(WU[p + i] - tr) < 1.0e-12) {
      at = i;
    }
  }
  *r_start = 0;
  for (int i = 0; i <= n; i++) {
    if (std::fabs(u[i] - start) < 1.0e-9) {
      *r_start = i;
      break;
    }
  }
  return at;
}

/**
 * Insert a point into the curve \a ent where \a xy is nearest. A through-point curve gets a new
 * through point there; a control-point curve a knot, so its shape does not change at all.
 * \return The new spline entity, or -1.
 */
static int session_curve_insert_point(Sketch *sk, int ent, const float xy[2])
{
  SketchCurve c;
  if (!session_curve(sk, ent, c) || sk->entities[ent].type != SKETCH_ENT_SPLINE) {
    return -1;
  }
  const SketchEntity e = sk->entities[ent];
  const bool closed = (e.flag & SKETCH_ENT_CYCLIC) != 0;
  double t = 0.0;
  BKE_sketch_curve_closest(c, double2(xy[0], xy[1]), false, &t);
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  if (e.flag & SKETCH_ENT_FIT) {
    Vector<int> fit = session_fit_points(sk, ent);
    const Vector<double> params = session_fit_params(sk, ent);
    if (closed) {
      t -= std::floor(t);
    }
    int at = 0;
    while (at < params.size() && params[at] < t) {
      at++;
    }
    if (!closed) {
      at = std::clamp(at, 1, int(fit.size()) - 1);
    }
    const double2 q = c.eval(t);
    const int np = session_add_point(sk, float(q.x), float(q.y), 0, z, as_3d);
    fit.insert(at, np);
    int h0 = -1, h1 = -1;
    if (!closed) {
      session_fit_handles(sk, ent, h0, h1);
    }
    const int made = session_build_fit(sk, fit, closed, h0, h1, z, as_3d);
    return (made < 0) ? -1 : session_replace_spline(sk, ent, made);
  }
  Vector<double> U;
  if (!BKE_sketch_spline_knots(sk, e, U)) {
    return -1;
  }
  const int p = BKE_sketch_spline_order(e) - 1;
  const int n = e.p1;
  if (n + 1 > 64) {
    return -1;
  }
  Vector<int> ids;
  Vector<double2> P;
  for (int k = 0; k < n; k++) {
    const int id = sk->extra_pts[e.p0 + k];
    ids.append(id);
    P.append(double2(sk->points[id].co[0], sk->points[id].co[1]));
  }
  Vector<float> own;
  Vector<double> u;
  Vector<double> W = session_spline_weights(sk, e);
  Vector<double> *Wp = W.is_empty() ? nullptr : &W;
  int start = 0;
  if (!closed) {
    if (!(t > U[p] && t < U[n])) {
      return -1;
    }
    session_knot_insert(P, U, p, t, Wp);
    for (const double v : U) {
      own.append(float(v));
    }
  }
  else {
    for (int i = 0; i <= n; i++) {
      u.append(U[p + i]);
    }
    if (session_cyclic_knot_insert(P, ids, u, p, t, &start, Wp) < 0) {
      return -1;
    }
  }
  /* The same points where the shape lets them be, new ones where it does not. */
  auto same_at = [&](const int i, const int j) {
    return j >= 0 && j < ids.size() && session_same_weight(sk, ids[j], W, i) &&
           math::distance(P[i], double2(sk->points[ids[j]].co[0], sk->points[ids[j]].co[1])) < 1.0e-12;
  };
  Vector<int> new_ids;
  for (int i = 0; i < P.size(); i++) {
    const int same = same_at(i, i) ? ids[i] : same_at(i, i - 1) ? ids[i - 1] : -1;
    if (same >= 0 && !new_ids.contains(same)) {
      new_ids.append(same);
      continue;
    }
    new_ids.append(session_add_point(sk, float(P[i].x), float(P[i].y), 0, z, as_3d));
    if (!W.is_empty()) {
      session_set_weight(sk, new_ids.last(), W[i]);
    }
  }
  if (closed) {
    /* Turned back, so the curve still starts where it did (its seam). */
    new_ids = session_turned<int>(new_ids, start);
    for (const double v : session_turned_knots(u, start)) {
      own.append(float(v));
    }
  }
  const int made = session_push_spline(sk, new_ids.data(), int(new_ids.size()), p + 1);
  sk->entities[made].flag |= e.flag & SKETCH_ENT_CYCLIC;
  sk->entities[made].p2 = session_push_knots(sk, int(own.size()), own.data());
  return session_replace_spline(sk, ent, made);
}

/**
 * Take \a point out of the curve it shapes: a through point out of a through-point curve, a
 * control out of a control-point curve (which then has even knots). The curve stays while it
 * has points enough. \return The new spline, -1 when \a point shapes no curve, -2 when too few
 * points would be left.
 */
static int session_curve_delete_point(Sketch *sk, int point)
{
  bool fit_curve = false;
  const int ent = session_curve_of_point(sk, point, &fit_curve);
  if (ent < 0) {
    return -1;
  }
  const SketchEntity e = sk->entities[ent];
  const bool closed = (e.flag & SKETCH_ENT_CYCLIC) != 0;
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  if (fit_curve) {
    const Vector<int> fit = session_fit_points(sk, ent);
    if (int(fit.size()) - 1 < (closed ? 3 : 2)) {
      return -2;
    }
    int h0 = -1, h1 = -1;
    if (!closed) {
      session_fit_handles(sk, ent, h0, h1);
      /* A removed end takes its handle with it. */
      if (fit.first() == point) {
        h0 = -1;
      }
      if (fit.last() == point) {
        h1 = -1;
      }
    }
    Vector<int> kept;
    for (const int p : fit) {
      if (p != point) {
        kept.append(p);
      }
    }
    const int made = session_build_fit(sk, kept, closed, h0, h1, z, as_3d);
    return (made < 0) ? -1 : session_replace_spline(sk, ent, made);
  }
  Vector<int> ids;
  for (int k = 0; k < e.p1; k++) {
    if (sk->extra_pts[e.p0 + k] != point) {
      ids.append(sk->extra_pts[e.p0 + k]);
    }
  }
  if (ids.size() < (closed ? 3 : 2)) {
    return -2;
  }
  const int order = std::min(BKE_sketch_spline_order(e), int(ids.size()) - (closed ? 1 : 0));
  const int made = session_push_spline(sk, ids.data(), int(ids.size()), std::max(order, 2));
  sk->entities[made].flag |= e.flag & SKETCH_ENT_CYCLIC;
  return session_replace_spline(sk, ent, made);
}

/**
 * A through-point curve as the control-point curve of the same shape (its controls and knots
 * as they are), or a control-point curve as a curve through points on it: as many points as it
 * has controls, less the two handles of an open one, at even parameters. The second is close
 * to the original, not the same. \return The spline entity, or -1.
 */
static int session_curve_convert(Sketch *sk, int ent, bool *r_exact)
{
  const SketchEntity e = sk->entities[ent];
  if (e.type != SKETCH_ENT_SPLINE || !session_spline_ok(sk, e)) {
    return -1;
  }
  const bool closed = (e.flag & SKETCH_ENT_CYCLIC) != 0;
  if (e.flag & SKETCH_ENT_FIT) {
    /* Same controls, same knots: the shape does not change. Its through points and handle
     * lines go; the knots no longer follow points. */
    Vector<int> gone;
    session_spline_extras(sk, ent, gone);
    for (int c = 0; c < sk->constraints_num; c++) {
      const SketchConstraint &con = sk->constraints[c];
      if (con.type == SKETCH_CONS_SPLINE_POINT && con.entity_a == ent) {
        gone.append(con.entity_b);
      }
    }
    sk->entities[ent].flag &= ~(SKETCH_ENT_FIT | SKETCH_ENT_CHORD);
    *r_exact = true;
    const Vector<int> keep = {ent};
    const Vector<int> now = session_delete_keeping(sk, gone, keep);
    return now.is_empty() ? -1 : now[0];
  }
  SketchCurve c;
  Vector<double> U;
  if (!session_curve(sk, ent, c) || !BKE_sketch_spline_knots(sk, e, U)) {
    return -1;
  }
  /* Through points at the curve's distinct knots, and an open curve keeps its second and
   * second-to-last controls as the handles: a cubic made through points comes back the same. */
  const int p = BKE_sketch_spline_order(e) - 1;
  const int n = e.p1;
  Vector<double> at;
  const int first = p, last = closed ? p + n : n;
  for (int i = first; i <= last; i++) {
    if (at.is_empty() || U[i] > at.last() + 1.0e-9) {
      at.append(U[i]);
    }
  }
  if (closed && at.size() > 1) {
    at.pop_last();
  }
  if (int(at.size()) < (closed ? 3 : 2)) {
    return -1;
  }
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  Vector<int> fit;
  for (int j = 0; j < at.size(); j++) {
    if (!closed && j == 0) {
      fit.append(sk->extra_pts[e.p0]);
      continue;
    }
    if (!closed && j == at.size() - 1) {
      fit.append(sk->extra_pts[e.p0 + n - 1]);
      continue;
    }
    const double2 q = c.eval(at[j]);
    fit.append(session_add_point(sk, float(q.x), float(q.y), 0, z, as_3d));
  }
  const bool cubic = p == 3;
  const int h0 = (!closed && cubic && n >= 4) ? sk->extra_pts[e.p0 + 1] : -1;
  const int h1 = (!closed && cubic && n >= 4) ? sk->extra_pts[e.p0 + n - 2] : -1;
  *r_exact = false;
  const int made = session_build_fit(sk, fit, closed, h0, h1, z, as_3d);
  return (made < 0) ? -1 : session_replace_spline(sk, ent, made);
}

/**
 * The knots of spline \a e at degree \a p_new, each distinct knot's multiplicity changed by the
 * change of degree (at least 1 inside): an elevated B-spline keeps its continuity at every knot,
 * so it holds the same curve exactly (Piegl & Tiller 5.5). Open: the full clamped vector. Closed:
 * the period's knots u[0..n] as #Sketch.knots keeps them. \return False when it cannot.
 */
static bool session_degree_knots(const Sketch *sk, const SketchEntity &e, int p_new, Vector<float> &r_knots)
{
  r_knots.clear();
  Vector<double> U;
  if (!BKE_sketch_spline_knots(sk, e, U)) {
    return false;
  }
  const int n = e.p1;
  const int p = BKE_sketch_spline_order(e) - 1;
  const int dp = p_new - p;
  const bool closed = (e.flag & SKETCH_ENT_CYCLIC) != 0;
  /* The knots of one run: the clamped domain, or one period. */
  Vector<double> run;
  for (int i = p; i <= (closed ? n + p : n); i++) {
    run.append(U[i]);
  }
  const double eps = 1.0e-9;
  Vector<std::pair<double, int>> distinct;
  for (int i = 0; i < run.size(); i++) {
    if (!distinct.is_empty() && run[i] - distinct.last().first < eps) {
      distinct.last().second++;
    }
    else {
      distinct.append({run[i], 1});
    }
  }
  if (closed) {
    /* The first knot of the next period is the first one again. */
    distinct.last().second--;
    if (distinct.last().second == 0) {
      distinct.remove_last();
    }
    for (const std::pair<double, int> &k : distinct) {
      for (int m = 0; m < std::max(k.second + dp, 1); m++) {
        r_knots.append(float(k.first));
      }
    }
    r_knots.append(float(distinct.first().first + 1.0));
    return true;
  }
  for (int i = 0; i < distinct.size(); i++) {
    const bool end = i == 0 || i == distinct.size() - 1;
    const int m = end ? p_new + 1 : std::max(distinct[i].second + dp, 1);
    for (int k = 0; k < m; k++) {
      r_knots.append(float(distinct[i].first));
    }
  }
  return true;
}

/**
 * Least squares control points of a spline of order \a order and knots \a knots (as
 * #session_degree_knots gives them) for the points of curve \a c: exact when the curve lies in
 * that spline space. \return The largest distance from \a c, or a negative value on failure.
 */
static double session_fit_controls(
    const SketchCurve &c, bool closed, int order, Span<float> knots, Vector<double2> &r_ctrl)
{
  const int n = closed ? int(knots.size()) - 1 : int(knots.size()) - order;
  if (n < order || n > 64) {
    return -1.0;
  }
  Sketch dummy{};
  dummy.knots = const_cast<float *>(knots.data());
  dummy.knots_num = int(knots.size());
  SketchEntity e{};
  e.type = SKETCH_ENT_SPLINE;
  e.p1 = n;
  e.p2 = 0;
  e._pad = order;
  e.flag = closed ? SKETCH_ENT_CYCLIC : 0;
  const double t0 = c.t0, t1 = closed ? c.t0 + c.period : c.t1;
  const int m = 4 * n + 16;
  std::vector<double> A(size_t(n) * size_t(n), 0.0), bx(size_t(n), 0.0), by(size_t(n), 0.0);
  double basis[64];
  for (int r = 0; r <= m; r++) {
    const double t = t0 + (t1 - t0) * double(r) / double(m);
    if (!BKE_sketch_spline_basis_at(&dummy, e, t, basis, nullptr)) {
      return -1.0;
    }
    const double2 q = c.eval(t);
    for (int i = 0; i < n; i++) {
      if (basis[i] == 0.0) {
        continue;
      }
      bx[size_t(i)] += basis[i] * q.x;
      by[size_t(i)] += basis[i] * q.y;
      for (int j = 0; j < n; j++) {
        A[size_t(i) * size_t(n) + size_t(j)] += basis[i] * basis[j];
      }
    }
  }
  /* Gaussian elimination with partial pivots, both right-hand sides together. */
  for (int col = 0; col < n; col++) {
    int piv = col;
    for (int r = col + 1; r < n; r++) {
      if (std::fabs(A[size_t(r) * size_t(n) + size_t(col)]) > std::fabs(A[size_t(piv) * size_t(n) + size_t(col)])) {
        piv = r;
      }
    }
    if (std::fabs(A[size_t(piv) * size_t(n) + size_t(col)]) < 1.0e-14) {
      return -1.0;
    }
    if (piv != col) {
      for (int j = 0; j < n; j++) {
        std::swap(A[size_t(piv) * size_t(n) + size_t(j)], A[size_t(col) * size_t(n) + size_t(j)]);
      }
      std::swap(bx[size_t(piv)], bx[size_t(col)]);
      std::swap(by[size_t(piv)], by[size_t(col)]);
    }
    for (int r = col + 1; r < n; r++) {
      const double f = A[size_t(r) * size_t(n) + size_t(col)] / A[size_t(col) * size_t(n) + size_t(col)];
      if (f == 0.0) {
        continue;
      }
      for (int j = col; j < n; j++) {
        A[size_t(r) * size_t(n) + size_t(j)] -= f * A[size_t(col) * size_t(n) + size_t(j)];
      }
      bx[size_t(r)] -= f * bx[size_t(col)];
      by[size_t(r)] -= f * by[size_t(col)];
    }
  }
  r_ctrl.resize(n);
  for (int r = n - 1; r >= 0; r--) {
    double sx = bx[size_t(r)], sy = by[size_t(r)];
    for (int j = r + 1; j < n; j++) {
      sx -= A[size_t(r) * size_t(n) + size_t(j)] * r_ctrl[j].x;
      sy -= A[size_t(r) * size_t(n) + size_t(j)] * r_ctrl[j].y;
    }
    const double d = A[size_t(r) * size_t(n) + size_t(r)];
    r_ctrl[r] = double2(sx / d, sy / d);
  }
  /* How far the new spline is from the curve, between the fitted samples too. */
  double worst = 0.0;
  for (int r = 0; r <= 2 * m; r++) {
    const double t = t0 + (t1 - t0) * (double(r) + 0.5) / double(2 * m + 1);
    BKE_sketch_spline_basis_at(&dummy, e, t, basis, nullptr);
    double2 s(0.0, 0.0);
    for (int i = 0; i < n; i++) {
      s += r_ctrl[i] * basis[i];
    }
    worst = std::max(worst, math::distance(s, c.eval(t)));
  }
  return worst;
}

/**
 * Switch a control-point curve between cubic and quintic. Cubic to
 * quintic is exact: the shape stays, with more control points (each knot twice more). Quintic to
 * cubic takes the knots twice less and fits: exact for a quintic that was a cubic, else as near as
 * a cubic gets (\a r_err, the largest distance; 0 when exact). The ends keep their points.
 * \return The new spline entity, or -1.
 */
static int session_curve_set_degree(Sketch *sk, int ent, int order, double *r_err);

static int session_curve_toggle_degree(Sketch *sk, int ent, int *r_order, double *r_err)
{
  const SketchEntity &e = sk->entities[ent];
  if (e.type != SKETCH_ENT_SPLINE) {
    return -1;
  }
  *r_order = BKE_sketch_spline_order(e) == 6 ? 4 : 6;
  return session_curve_set_degree(sk, ent, *r_order, r_err);
}

/**
 * A control-point curve at another degree (round 4, 35.3: 2 to 7). Up is exact: the shape stays,
 * each knot once more. Down takes each knot once less and fits: exact for a curve that was
 * raised from that degree, else as near as the lower degree gets (\a r_err, the largest distance;
 * 0 when exact). The ends keep their points. \return The new spline entity, or -1.
 */
static int session_curve_set_degree(Sketch *sk, int ent, int order, double *r_err)
{
  const SketchEntity e = sk->entities[ent];
  SketchCurve c;
  if (e.type != SKETCH_ENT_SPLINE || (e.flag & SKETCH_ENT_FIT) || !session_spline_ok(sk, e) ||
      !session_curve(sk, ent, c) || order < 3 || order > 8 || order == BKE_sketch_spline_order(e))
  {
    return -1;
  }
  /* A rational spline (35.4) keeps its degree: the fit below is of plain controls. */
  if (BKE_sketch_spline_weighted(sk, e)) {
    return -1;
  }
  const bool up = order > BKE_sketch_spline_order(e);
  const bool closed = (e.flag & SKETCH_ENT_CYCLIC) != 0;
  Vector<float> knots;
  Vector<double2> ctrl;
  if (!session_degree_knots(sk, e, order - 1, knots)) {
    return -1;
  }
  const double worst = session_fit_controls(c, closed, order, knots, ctrl);
  if (worst < 0.0) {
    return -1;
  }
  double2 lo, hi;
  BKE_sketch_curve_bounds(c, lo, hi);
  const double size = std::max(math::distance(lo, hi), 1.0e-9);
  *r_err = (worst < 1.0e-5 * size) ? 0.0 : worst;
  if (up && *r_err > 0.0) {
    /* Elevation is exact; anything else is a failure of the fit. */
    return -1;
  }
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  const int first = sk->extra_pts[e.p0];
  const int last = sk->extra_pts[e.p0 + e.p1 - 1];
  Vector<int> ids;
  for (int i = 0; i < ctrl.size(); i++) {
    /* The ends of an open curve keep their points, so what is joined there stays joined. */
    if (!closed && i == 0) {
      ids.append(first);
    }
    else if (!closed && i == ctrl.size() - 1) {
      ids.append(last);
    }
    else {
      ids.append(session_add_point(sk, float(ctrl[i].x), float(ctrl[i].y), 0, z, as_3d));
    }
  }
  const int made = session_push_spline(sk, ids.data(), int(ids.size()), order);
  sk->entities[made].flag |= e.flag & (SKETCH_ENT_CYCLIC | SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_REVERSED |
                                       SKETCH_ENT_SEAM);
  sk->entities[made].p2 = session_push_knots(sk, int(knots.size()), knots.data());
  /* The same curve with the same parameter: what held the old one holds the new one, and the
   * surface history finds it by the same number. */
  for (int i = 0; i < sk->constraints_num; i++) {
    SketchConstraint &con = sk->constraints[i];
    con.entity_a = (con.entity_a == ent) ? made : con.entity_a;
    con.entity_b = (con.entity_b == ent) ? made : con.entity_b;
  }
  session_pass_uid(sk, e.uid, made);
  return session_replace_spline(sk, ent, made);
}

/**
 * Show a handle at inner through point \a point of an open through-point curve: the curve becomes
 * two through-point curves that share the point, each with its own handle there; the two handle
 * lines are held on one line, so the curve stays smooth and the handle sets its direction there,
 * \return True when the curve was split.
 */
static bool session_curve_show_handle(Sketch *sk, int point)
{
  bool fit_curve = false;
  const int ent = session_curve_of_point(sk, point, &fit_curve);
  if (ent < 0 || !fit_curve || (sk->entities[ent].flag & SKETCH_ENT_CYCLIC)) {
    return false;
  }
  const Vector<int> fit = session_fit_points(sk, ent);
  const int j = int(fit.first_index_of_try(point));
  if (j <= 0 || j >= fit.size() - 1) {
    return false;
  }
  SketchCurve c;
  if (!session_curve(sk, ent, c)) {
    return false;
  }
  const Vector<double> params = session_fit_params(sk, ent);
  const double2 at(sk->points[point].co[0], sk->points[point].co[1]);
  const double2 tg = c.tangent(params[j]);
  const double back = math::distance(at, double2(sk->points[fit[j - 1]].co[0], sk->points[fit[j - 1]].co[1])) / 3.0;
  const double ahead = math::distance(at, double2(sk->points[fit[j + 1]].co[0], sk->points[fit[j + 1]].co[1])) / 3.0;
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  int h0 = -1, h1 = -1;
  session_fit_handles(sk, ent, h0, h1);
  const double2 qa = at - tg * back;
  const double2 qb = at + tg * ahead;
  const int ha = session_add_point(sk, float(qa.x), float(qa.y), 0, z, as_3d);
  const int hb = session_add_point(sk, float(qb.x), float(qb.y), 0, z, as_3d);
  Vector<int> left, right;
  for (int k = 0; k <= j; k++) {
    left.append(fit[k]);
  }
  for (int k = j; k < fit.size(); k++) {
    right.append(fit[k]);
  }
  const int a = session_build_fit(sk, left, false, h0, ha, z, as_3d);
  const int b = session_build_fit(sk, right, false, hb, h1, z, as_3d);
  if (a < 0 || b < 0) {
    return false;
  }
  /* The two handle lines at the shared point, held on one line. */
  int la = -1, lb = -1;
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &o = sk->entities[i];
    if (o.type == SKETCH_ENT_LINE && (o.flag & SKETCH_ENT_CONSTRUCTION) && o.p0 == point) {
      la = (o.p1 == ha) ? i : la;
      lb = (o.p1 == hb) ? i : lb;
    }
  }
  if (la >= 0 && lb >= 0) {
    session_add_constraint(sk, SKETCH_CONS_COLLINEAR, la, lb, 0, 0, 0.0f, nullptr);
  }
  Vector<int> gone = {ent};
  session_spline_extras(sk, ent, gone);
  session_delete_entities(sk, gone);
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Fillets on any curves
 * \{ */

/**
 * A fillet of \a radius where curves \a a and \a b meet, when one of them is an ellipse, a conic
 * or a spline: the center is where the two curves offset by the radius cross, nearest the corner;
 * each curve is cut back to the foot of the center on it, and the fillet arc is held tangent to
 * both with contact constraints. \return False when the corner has no room for the radius.
 */
static bool session_fillet_curves(Sketch *sk, int a, int b, float radius)
{
  SketchCurve ca, cb;
  if (!session_curve(sk, a, ca) || !session_curve(sk, b, cb) || ca.closed() || cb.closed()) {
    return false;
  }
  bool end_a = true, end_b = true;
  session_near_ends(sk, a, b, end_a, end_b);
  const int pa = session_curve_end_point(sk, a, end_a);
  const int pb = session_curve_end_point(sk, b, end_b);
  if (pa < 0 || pb < 0 || len_v2v2(sk->points[pa].co, sk->points[pb].co) > 1.0e-4f * std::max(1.0f, float(ca.length))) {
    return false;
  }
  const double2 corner(sk->points[pa].co[0], sk->points[pa].co[1]);
  const double r = double(radius);
  /* Sample both curves near the corner; the center is the point at distance r from both, on the
   * inside of the corner, found from the offset polylines. */
  auto offset_poly = [&](const SketchCurve &c, bool at_end, double side, Vector<double2> &r_pts, Vector<double> &r_ts) {
    r_pts.clear();
    r_ts.clear();
    const int n = 400;
    for (int s = 0; s <= n; s++) {
      const double f = at_end ? 1.0 - double(s) / double(n) : double(s) / double(n);
      const double t = c.at_frac(f);
      const double2 tg = c.tangent(t);
      r_pts.append(c.eval(t) + double2(-tg.y, tg.x) * (side * r));
      r_ts.append(t);
    }
  };
  /* The inside of the corner: the side of each curve the other curve leaves towards. */
  const double2 ta = ca.tangent(end_a ? ca.t1 : ca.t0) * (end_a ? -1.0 : 1.0);
  const double2 tb = cb.tangent(end_b ? cb.t1 : cb.t0) * (end_b ? -1.0 : 1.0);
  const double turn = ta.x * tb.y - ta.y * tb.x;
  if (std::fabs(turn) < 1.0e-6) {
    return false;
  }
  /* Leaving the corner along a, the inside is to the left when b turns left from a. */
  const double side_a = ((turn > 0.0) ? 1.0 : -1.0) * (end_a ? -1.0 : 1.0);
  const double side_b = ((turn > 0.0) ? -1.0 : 1.0) * (end_b ? -1.0 : 1.0);
  Vector<double2> oa, ob;
  Vector<double> tsa, tsb;
  offset_poly(ca, end_a, side_a, oa, tsa);
  offset_poly(cb, end_b, side_b, ob, tsb);
  /* The first crossing of the two offset polylines, walking away from the corner on a. */
  bool found = false;
  double2 center;
  double best = 1.0e300;
  for (int i = 0; i + 1 < oa.size() && !found; i++) {
    for (int j = 0; j + 1 < ob.size(); j++) {
      const double2 d1 = oa[i + 1] - oa[i], d2 = ob[j + 1] - ob[j];
      const double den = d1.x * d2.y - d1.y * d2.x;
      if (std::fabs(den) < 1.0e-300) {
        continue;
      }
      const double2 w = ob[j] - oa[i];
      const double s = (w.x * d2.y - w.y * d2.x) / den;
      const double u = (w.x * d1.y - w.y * d1.x) / den;
      if (s < 0.0 || s > 1.0 || u < 0.0 || u > 1.0) {
        continue;
      }
      const double2 q = oa[i] + d1 * s;
      const double d = math::distance(q, corner);
      if (d < best) {
        best = d;
        center = q;
        found = true;
      }
    }
  }
  if (!found) {
    return false;
  }
  double t_a = 0.0, t_b = 0.0;
  BKE_sketch_curve_closest(ca, center, false, &t_a);
  BKE_sketch_curve_closest(cb, center, false, &t_b);
  const double fa = ca.span_frac(t_a), fb = cb.span_frac(t_b);
  if (fa <= 1.0e-6 || fa >= 1.0 - 1.0e-6 || fb <= 1.0e-6 || fb >= 1.0 - 1.0e-6) {
    return false;
  }
  const double2 qa = ca.eval(t_a), qb = cb.eval(t_b);
  /* Cut both curves back; then find them again: cutting renumbers the entities. */
  const float2 keep_a = session_f2(end_a ? ca.start() : ca.end());
  const float2 keep_b = session_f2(end_b ? cb.start() : cb.end());
  auto cut = [&](int ent, double f, bool at_end) {
    const SketchEntity &e = sk->entities[ent];
    if (e.type == SKETCH_ENT_LINE) {
      const int end_pt = at_end ? e.p1 : e.p0;
      SketchCurve c;
      session_curve(sk, ent, c);
      const double2 q = c.eval(c.at_frac(f));
      const int np = session_add_point(sk, float(q.x), float(q.y), 0, session_point_local_z(sk->points[end_pt]));
      (at_end ? sk->entities[ent].p1 : sk->entities[ent].p0) = np;
      session_sync_line_length(sk, ent);
      return;
    }
    if (e.type == SKETCH_ENT_ARC) {
      SketchCurve c;
      session_curve(sk, ent, c);
      const double2 q = c.eval(c.at_frac(f));
      const int np = session_add_point(sk, float(q.x), float(q.y), 0, session_point_local_z(sk->points[e.p0]));
      SketchEntity &m = sk->entities[ent];
      (at_end ? m.p2 : m.p1) = np;
      m.sweep = float((at_end ? f : 1.0 - f) * double(m.sweep));
      return;
    }
    const std::pair<double, double> part = at_end ? std::pair<double, double>(0.0, f) :
                                                    std::pair<double, double>(f, 1.0);
    session_curve_keep_parts(sk, ent, Span(&part, 1));
  };
  /* Cut the curve with the larger index first, so the other's index still holds. */
  if (a > b) {
    cut(a, fa, end_a);
    cut(b, fb, end_b);
  }
  else {
    cut(b, fb, end_b);
    cut(a, fa, end_a);
  }
  /* The two cut curves are the curves that now end at the feet. */
  auto curve_at = [&](const double2 &foot, const float2 &other_end) {
    for (int i = 0; i < sk->entities_num; i++) {
      SketchCurve c;
      if (sk->entities[i].type == SKETCH_ENT_POINT || !session_curve(sk, i, c) || c.closed()) {
        continue;
      }
      const double2 s = c.start(), e = c.end();
      const bool feet = math::distance(s, foot) < 1.0e-4 || math::distance(e, foot) < 1.0e-4;
      const bool far = math::distance(session_f2(s), other_end) < 1.0e-4f || math::distance(session_f2(e), other_end) < 1.0e-4f;
      if (feet && far) {
        return i;
      }
    }
    return -1;
  };
  const int na = curve_at(qa, keep_a);
  const int nb = curve_at(qb, keep_b);
  if (na < 0 || nb < 0) {
    return false;
  }
  const int ia = session_nearest_point(sk, session_f2(qa), 1.0e-4f);
  const int ib = session_nearest_point(sk, session_f2(qb), 1.0e-4f);
  if (ia < 0 || ib < 0) {
    return false;
  }
  const float lift = session_point_local_z(sk->points[ia]);
  const int pc = session_add_point(sk, float(center.x), float(center.y), 0, lift);
  /* The arc runs from the foot on a to the foot on b the short way round. */
  const double a0 = std::atan2(qa.y - center.y, qa.x - center.x);
  double sweep = std::atan2(qb.y - center.y, qb.x - center.x) - a0;
  while (sweep > 3.14159265358979) {
    sweep -= 6.28318530717959;
  }
  while (sweep < -3.14159265358979) {
    sweep += 6.28318530717959;
  }
  const int arc = session_add_entity(sk, SKETCH_ENT_ARC, pc, ia, ib, radius, float(sweep));
  char name[32];
  SNPRINTF(name, "fillet%d", arc);
  session_add_constraint(sk, SKETCH_CONS_DISTANCE, arc, arc, SKETCH_SUB_P0, SKETCH_SUB_P1, radius, name);
  for (const int other : {na, nb}) {
    /* At the curve's end, where the fillet meets it. */
    const SketchEntity &o = sk->entities[other];
    const int sub = (o.type == SKETCH_ENT_SPLINE) ? (session_curve_end_point(sk, other, true) == ia ||
                                                     session_curve_end_point(sk, other, true) == ib ?
                                                         SKETCH_SUB_P1 :
                                                         SKETCH_SUB_P0) :
                                                    0;
    session_add_constraint(sk, SKETCH_CONS_TANGENT, other, arc, sub, 0, 0.0f, nullptr);
  }
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Curvature comb and blend curves
 * \{ */

/**
 * The curvature comb of the picked curves, or of every curve when none is picked: a tooth along
 * the normal at each sample, as long as the curvature there, on the outer side, and the line
 * through the tooth tips. The longest tooth is a sixth of the size of the curves shown.
 */
static void session_draw_comb(const bContext *C, const SketchSession *session, const Sketch *sk, uint pos)
{
  auto curved = [&](int i) {
    const SketchEntity &e = sk->entities[i];
    return ELEM(e.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC, SKETCH_ENT_SPLINE) &&
           !(e.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_REFERENCE));
  };
  Vector<int> ents;
  for (const int i : session->sel) {
    if (i >= 0 && i < sk->entities_num && curved(i)) {
      ents.append_non_duplicates(i);
    }
  }
  if (ents.is_empty()) {
    for (int i = 0; i < sk->entities_num; i++) {
      if (curved(i)) {
        ents.append(i);
      }
    }
  }
  struct Comb {
    Vector<double2> base;
    Vector<double2> dir;
    float z;
  };
  Vector<Comb> combs;
  double max_k = 0.0;
  double size = 0.0;
  for (const int i : ents) {
    SketchCurve c;
    if (!session_curve(sk, i, c)) {
      continue;
    }
    double2 lo, hi;
    BKE_sketch_curve_bounds(c, lo, hi);
    size = std::max(size, math::distance(lo, hi));
    const int base_count = c.type == SKETCH_CURVE_SPLINE ?
                               std::clamp(int(c.pieces.size()) * 24, 48, 400) :
                               96;
    const int n = std::clamp(int(std::ceil(base_count * session->comb_density)), 8, 3200);
    Comb comb;
    bool as_3d = false;
    session_curve_lift(sk, i, comb.z, as_3d);
    for (int s = 0; s <= n; s++) {
      const double t = c.at_frac(double(s) / double(n));
      const double k = c.curvature(t);
      const double2 tg = c.tangent(t);
      /* Outward: away from the center of curvature, which is to the left when k > 0. */
      comb.base.append(c.eval(t));
      comb.dir.append(double2(tg.y, -tg.x) * k);
      max_k = std::max(max_k, std::fabs(k));
    }
    combs.append(std::move(comb));
  }
  if (combs.is_empty() || !(max_k > 1.0e-12)) {
    return;
  }
  const double scale = size / 6.0 / max_k * session->comb_scale;
  int drawn_teeth = 0;
  float longest_tooth = 0.0f;
  GPU_line_width(1.0f);
  immUniformColor3f(0.55f, 0.6f, 0.75f);
  for (const Comb &comb : combs) {
    immBegin(GPU_PRIM_LINES, uint(comb.base.size() * 2));
    for (int s = 0; s < comb.base.size(); s++) {
      const double2 a = comb.base[s], b = a + comb.dir[s] * scale;
      float wa[3], wb[3];
      session_local_to_world(sk, float(a.x), float(a.y), comb.z, wa);
      session_local_to_world(sk, float(b.x), float(b.y), comb.z, wb);
      drawn_teeth++;
      longest_tooth = std::max(longest_tooth, len_v3v3(wa, wb));
      immVertex3fv(pos, wa);
      immVertex3fv(pos, wb);
    }
    immEnd();
  }
  immUniformColor3f(0.95f, 0.55f, 0.15f);
  for (const Comb &comb : combs) {
    immBegin(GPU_PRIM_LINE_STRIP, uint(comb.base.size()));
    for (int s = 0; s < comb.base.size(); s++) {
      const double2 b = comb.base[s] + comb.dir[s] * scale;
      float wb[3];
      session_local_to_world(sk, float(b.x), float(b.y), comb.z, wb);
      immVertex3fv(pos, wb);
    }
    immEnd();
  }
  GPU_line_width(2.0f);
  /* Report the geometry actually sent to the GPU, so GUI tests can verify wheel interaction. */
  wmWindowManager *wm = CTX_wm_manager(C);
  IDProperty *props = wm ? wm->id.properties : nullptr;
  const IDProperty *report = props ? IDP_GetPropertyFromGroup(props, "sketch_marks_report") : nullptr;
  if (report != nullptr && report->type == IDP_INT && IDP_int_get(report) != 0) {
    IDPropertyTemplate value{};
    value.array.len = 2;
    value.array.type = IDP_FLOAT;
    IDProperty *drawn = IDP_New(IDP_ARRAY, &value, "sketch_comb_draw");
    float *data = static_cast<float *>(IDP_array_voidp_get(drawn));
    data[0] = float(drawn_teeth);
    data[1] = longest_tooth;
    IDP_ReplaceInGroup(props, drawn);
  }
}

/** The point at the start or the end of a curve, when the curve has one there. */
static int session_curve_end_point(const Sketch *sk, int ent, bool at_end)
{
  const SketchEntity &e = sk->entities[ent];
  int p = -1;
  switch (e.type) {
    case SKETCH_ENT_LINE:
      p = at_end ? e.p1 : e.p0;
      break;
    case SKETCH_ENT_ARC:
    case SKETCH_ENT_ELLIPSE:
      p = at_end ? e.p2 : e.p1;
      break;
    case SKETCH_ENT_CONIC:
      p = at_end ? e.p1 : e.p0;
      break;
    case SKETCH_ENT_SPLINE:
      if (session_spline_ok(sk, e) && !(e.flag & SKETCH_ENT_CYCLIC)) {
        p = sk->extra_pts[e.p0 + (at_end ? e.p1 - 1 : 0)];
      }
      break;
  }
  return session_idx_ok(sk, p) ? p : -1;
}

/**
 * The derivatives of curve \a c at one end, for a curve that leaves from there: the parameter runs
 * outward, away from the curve, so a curve that continues it with matching derivatives
 * continues it smoothly. Third and fourth derivatives from small steps on the second, taken
 * inward so they stay on the end piece.
 */
static void session_end_jet(const SketchCurve &c, bool at_end, double2 r_d[5])
{
  const double t = at_end ? c.t1 : c.t0;
  const double sgn = at_end ? 1.0 : -1.0;
  const double run = (c.t1 - c.t0) >= 0.0 ? 1.0 : -1.0;
  const double h = 1.0e-4 * std::fabs(c.t1 - c.t0);
  const double h4 = 1.0e-3 * std::fabs(c.t1 - c.t0);
  double2 p, d1, d2, q, e1, e2, f1, f2;
  c.derivs(t, p, d1, d2);
  c.derivs(t - sgn * run * h, q, e1, e2);
  const double2 d3 = (d2 - e2) / (sgn * run * h);
  c.derivs(t - sgn * run * h4, q, e1, e2);
  c.derivs(t - 2.0 * sgn * run * h4, q, f1, f2);
  const double2 d4 = (d2 - e2 * 2.0 + f2) / (h4 * h4);
  /* Outward is along the parameter at the end, against it at the start. */
  const double s = sgn * run;
  r_d[0] = p;
  r_d[1] = d1 * s;
  r_d[2] = d2;
  r_d[3] = d3 * s;
  r_d[4] = d4;
}

/**
 * A curve from the end \a end_a of curve \a a to the end \a end_b of curve \a b, continuing both
 * with continuity \a level: G0 a straight cubic, G1 a cubic along both end tangents, G2 a quintic
 * with the curvature of both, G3 a curve of degree seven with its change as well,
 * Bridge Curve, G4 one of degree nine. Each end has its own level (\a level_b, or \a level when -1); the degree is what
 * the higher one needs. The ends are the curves' own end points, held tangent from G1 on.
 * \return The new control-point spline, or -1.
 */
static int session_bridge_curves(Sketch *sk,
                                 int a,
                                 bool end_a,
                                 int b,
                                 bool end_b,
                                 int level,
                                 int level_b = -1,
                                 float bulge_a = 1.0f,
                                 float bulge_b = 1.0f)
{
  SketchCurve ca, cb;
  if (!session_curve(sk, a, ca) || !session_curve(sk, b, cb) || ca.closed() || cb.closed()) {
    return -1;
  }
  const int pa = session_curve_end_point(sk, a, end_a);
  const int pb = session_curve_end_point(sk, b, end_b);
  if (pa < 0 || pb < 0 || pa == pb) {
    return -1;
  }
  double2 ja[5], jb[5];
  session_end_jet(ca, end_a, ja);
  session_end_jet(cb, end_b, jb);
  ja[0] = double2(sk->points[pa].co[0], sk->points[pa].co[1]);
  jb[0] = double2(sk->points[pb].co[0], sk->points[pb].co[1]);
  const double chord = math::distance(ja[0], jb[0]);
  if (!(chord > 1.0e-9)) {
    return -1;
  }
  const int ka = std::clamp(level, 0, 4);
  const int kb = std::clamp(level_b < 0 ? level : level_b, 0, 4);
  const int k = std::max(ka, kb);
  const int p = (k <= 1) ? 3 : 2 * k + 1;
  Vector<double2> P(p + 1);
  /* A straight start: what an end at G0 keeps. */
  for (int i = 0; i <= p; i++) {
    P[i] = ja[0] + (jb[0] - ja[0]) * (double(i) / double(p));
  }
  if (k > 0) {
    /* Leaving each end with the end's own derivatives, scaled so the first leg is the chord over p:
     * B'(0) = p (P1 - P0), B''(0) = p (p - 1) (P2 - 2 P1 + P0), B'''(0) = p (p - 1) (p - 2) (...),
     * and the fourth difference for the fourth derivative. */
    auto side = [&](const double2 j[5], int dir_index, int levels) {
      const double l = std::max(math::length(j[1]), 1.0e-300);
      const double bulge = std::clamp(double(dir_index > 0 ? bulge_a : bulge_b), 0.05, 8.0);
      const double lam = chord / l * bulge;
      const double f1 = double(p), f2 = double(p) * (p - 1), f3 = double(p) * (p - 1) * (p - 2);
      const double f4 = f3 * double(p - 3);
      double2 q[5];
      q[0] = j[0];
      q[1] = q[0] + j[1] * (lam / f1);
      q[2] = q[1] * 2.0 - q[0] + j[2] * (lam * lam / f2);
      q[3] = q[2] * 3.0 - q[1] * 3.0 + q[0] + j[3] * (lam * lam * lam / f3);
      q[4] = q[3] * 4.0 - q[2] * 6.0 + q[1] * 4.0 - q[0] + j[4] * (lam * lam * lam * lam / f4);
      for (int i = 0; i <= levels; i++) {
        P[dir_index > 0 ? i : p - i] = q[i];
      }
    };
    side(ja, 1, ka);
    side(jb, -1, kb);
  }
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, a, z, as_3d);
  Vector<int> ids;
  ids.append(pa);
  for (int i = 1; i < p; i++) {
    ids.append(session_add_point(sk, float(P[i].x), float(P[i].y), 0, z, as_3d));
  }
  ids.append(pb);
  const int spline = session_push_spline(sk, ids.data(), int(ids.size()), p + 1);
  /* A spline on the other side is held by its end, without a contact parameter. */
  if (ka >= 1) {
    const int sub_a = (sk->entities[a].type == SKETCH_ENT_SPLINE) ? (end_a ? SKETCH_SUB_P1 : SKETCH_SUB_P0) : 0;
    session_add_constraint(sk, SKETCH_CONS_TANGENT, spline, a, SKETCH_SUB_P0, sub_a, 0.0f, nullptr);
  }
  if (kb >= 1) {
    const int sub_b = (sk->entities[b].type == SKETCH_ENT_SPLINE) ? (end_b ? SKETCH_SUB_P1 : SKETCH_SUB_P0) : 0;
    session_add_constraint(sk, SKETCH_CONS_TANGENT, spline, b, SKETCH_SUB_P1, sub_b, 0.0f, nullptr);
  }
  return spline;
}

/** The two ends of curves \a a and \a b that are nearest each other. */
static void session_near_ends(const Sketch *sk, int a, int b, bool &r_end_a, bool &r_end_b)
{
  double best = 1.0e300;
  r_end_a = r_end_b = true;
  for (const bool ea : {false, true}) {
    for (const bool eb : {false, true}) {
      const int pa = session_curve_end_point(sk, a, ea);
      const int pb = session_curve_end_point(sk, b, eb);
      if (pa < 0 || pb < 0) {
        continue;
      }
      const double d = len_v2v2(sk->points[pa].co, sk->points[pb].co);
      if (d < best) {
        best = d;
        r_end_a = ea;
        r_end_b = eb;
      }
    }
  }
}

/** \} */
