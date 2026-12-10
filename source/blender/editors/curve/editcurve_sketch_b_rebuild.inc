/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, 39.5 and 39.6: rebuild and fit keep the kinks of a spline, and a symmetric rebuild pairs the control points across an axis.
 *
 * A kink is where two Bezier pieces of the spline meet at more than #SESSION_KINK_DEG. The whole
 * curve is one least squares fit with even knots in which each kink is one point stacked as three
 * control points, as 35.2 makes a sharp point, so the sharp-or-smooth command still works on it.
 * The spans between kinks get their parameters from their own chord lengths, so a kink lands on
 * the knot its stacked points make. The ends of an open curve stay its old end points, so what is
 * joined there stays joined. Included in editcurve_sketch_round4b.inc.
 */

static constexpr double SESSION_KINK_DEG = 20.0;

/** Kinks of spline \a c: where its pieces meet, parameter and point, in order along the curve. */
static void session_spline_kinks(const SketchCurve &c, Vector<double> &r_t, Vector<double2> &r_p)
{
  r_t.clear();
  r_p.clear();
  const int n = int(c.pieces.size());
  if (c.type != SKETCH_CURVE_SPLINE || n < 2) {
    return;
  }
  const double cos_max = std::cos(SESSION_KINK_DEG * M_PI / 180.0);
  auto out_dir = [](const SketchBezier &b) {
    for (int i = 1; i <= b.degree; i++) {
      if (math::distance(b.p[i], b.p[0]) > 1.0e-9) {
        return math::normalize(b.p[i] - b.p[0]);
      }
    }
    return double2(0.0);
  };
  auto in_dir = [](const SketchBezier &b) {
    for (int i = b.degree - 1; i >= 0; i--) {
      if (math::distance(b.p[b.degree], b.p[i]) > 1.0e-9) {
        return math::normalize(b.p[b.degree] - b.p[i]);
      }
    }
    return double2(0.0);
  };
  const bool closed = c.closed();
  for (int k = 0; k < (closed ? n : n - 1); k++) {
    const SketchBezier &a = c.pieces[k];
    const SketchBezier &b = c.pieces[(k + 1) % n];
    const double2 u = in_dir(a), v = out_dir(b);
    if (math::length(u) < 0.5 || math::length(v) < 0.5 || math::dot(u, v) > cos_max) {
      continue;
    }
    r_t.append(a.tb);
    r_p.append(a.p[a.degree]);
  }
}

/**
 * Least squares cubic with even knots (clamped, or periodic when \a closed) through \a pts at
 * \a ts, with \a n control points of which those with \a fixed set are \a fixed_at.
 */
static bool session_fit_spline_fixed(Span<double2> pts,
                                     Span<double> ts,
                                     const int n,
                                     const bool closed,
                                     Span<bool> fixed,
                                     Span<double2> fixed_at,
                                     Vector<double2> &r_ctrl)
{
  Vector<int> unknown(n, -1);
  int u = 0;
  for (int i = 0; i < n; i++) {
    if (!fixed[i]) {
      unknown[i] = u++;
    }
  }
  if (n < 4 || u == 0 || int(pts.size()) < u) {
    return false;
  }
  SketchEntity e{};
  e.type = SKETCH_ENT_SPLINE;
  e.p1 = n;
  e.p2 = -1;
  e._pad = 4;
  e.flag = closed ? SKETCH_ENT_CYCLIC : 0;
  Sketch dummy{};
  std::vector<double> A(size_t(u) * size_t(u), 0.0);
  std::vector<double2> b(size_t(u), double2(0.0));
  double basis[64];
  for (int r = 0; r < pts.size(); r++) {
    if (n > 64 || !BKE_sketch_spline_basis_at(&dummy, e, ts[r], basis, nullptr)) {
      return false;
    }
    double2 rhs = pts[r];
    for (int i = 0; i < n; i++) {
      if (fixed[i]) {
        rhs -= fixed_at[i] * basis[i];
      }
    }
    for (int i = 0; i < n; i++) {
      if (fixed[i] || basis[i] == 0.0) {
        continue;
      }
      const int ri = unknown[i];
      b[size_t(ri)] += rhs * basis[i];
      for (int j = 0; j < n; j++) {
        if (!fixed[j] && basis[j] != 0.0) {
          A[size_t(ri) * size_t(u) + size_t(unknown[j])] += basis[i] * basis[j];
        }
      }
    }
  }
  /* Gaussian elimination with partial pivots. */
  for (int col = 0; col < u; col++) {
    int piv = col;
    for (int r = col + 1; r < u; r++) {
      if (std::fabs(A[size_t(r) * size_t(u) + size_t(col)]) > std::fabs(A[size_t(piv) * size_t(u) + size_t(col)])) {
        piv = r;
      }
    }
    if (std::fabs(A[size_t(piv) * size_t(u) + size_t(col)]) < 1.0e-14) {
      return false;
    }
    if (piv != col) {
      for (int j = 0; j < u; j++) {
        std::swap(A[size_t(piv) * size_t(u) + size_t(j)], A[size_t(col) * size_t(u) + size_t(j)]);
      }
      std::swap(b[size_t(piv)], b[size_t(col)]);
    }
    for (int r = col + 1; r < u; r++) {
      const double f = A[size_t(r) * size_t(u) + size_t(col)] / A[size_t(col) * size_t(u) + size_t(col)];
      if (f == 0.0) {
        continue;
      }
      for (int j = col; j < u; j++) {
        A[size_t(r) * size_t(u) + size_t(j)] -= f * A[size_t(col) * size_t(u) + size_t(j)];
      }
      b[size_t(r)] -= b[size_t(col)] * f;
    }
  }
  std::vector<double2> sol(size_t(u), double2(0.0));
  for (int r = u - 1; r >= 0; r--) {
    double2 s = b[size_t(r)];
    for (int j = r + 1; j < u; j++) {
      s -= sol[size_t(j)] * A[size_t(r) * size_t(u) + size_t(j)];
    }
    sol[size_t(r)] = s / A[size_t(r) * size_t(u) + size_t(r)];
  }
  r_ctrl.clear();
  for (int i = 0; i < n; i++) {
    r_ctrl.append(fixed[i] ? fixed_at[i] : sol[size_t(unknown[i])]);
  }
  return true;
}

/** A cubic of \a ctrl with even knots, for measuring a fit. */
static SketchCurve session_even_cubic(Span<double2> ctrl, const bool closed)
{
  SketchCurve fit;
  const int n = int(ctrl.size());
  fit.type = SKETCH_CURVE_SPLINE;
  fit.degree = 3;
  fit.cp = Vector<double2>(ctrl);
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
  return fit;
}

/**
 * The fit with its parameters corrected: after each fit every sample takes the parameter of its
 * nearest point on the fit, inside [\a lo, \a hi], and the fit is made again. Chord lengths are a
 * poor start next to a stacked kink, where the fitted curve slows to a stop. \return The worst gap
 * from a sample to the fit, negative when the fit failed.
 */
static double session_fit_corrected(Span<double2> pts,
                                    MutableSpan<double> ts,
                                    Span<double> lo,
                                    Span<double> hi,
                                    const int n,
                                    const bool closed,
                                    Span<bool> fixed,
                                    Span<double2> fixed_at,
                                    Vector<double2> &r_ctrl)
{
  double worst = -1.0;
  for (int iter = 0; iter < 6; iter++) {
    if (!session_fit_spline_fixed(pts, ts, n, closed, fixed, fixed_at, r_ctrl)) {
      return -1.0;
    }
    const SketchCurve fit = session_even_cubic(r_ctrl, closed);
    worst = 0.0;
    for (int i = 0; i < pts.size(); i++) {
      double t = ts[i];
      double gap = math::distance(fit.eval(t), pts[i]);
      /* Gauss-Newton steps that are kept only when they bring the point nearer: next to a stacked
       * kink the curve's speed goes to zero and a full Newton step overshoots onto the kink. */
      for (int k = 0; k < 6 && hi[i] > lo[i]; k++) {
        double2 q, d1, d2;
        fit.derivs(t, q, d1, d2);
        const double den = math::dot(d1, d1);
        if (!(den > 1.0e-24)) {
          break;
        }
        double step = -math::dot(q - pts[i], d1) / den;
        bool better = false;
        for (int half = 0; half < 6 && !better; half++, step *= 0.5) {
          const double tn = std::clamp(t + step, lo[i], hi[i]);
          const double gn = math::distance(fit.eval(tn), pts[i]);
          if (gn < gap) {
            t = tn;
            gap = gn;
            better = true;
          }
        }
        if (!better) {
          break;
        }
      }
      ts[i] = t;
      worst = std::max(worst, gap);
    }
  }
  return worst;
}

/** One span of the curve between two kinks (or an end): its parameters and its length. */
struct SessionSpan {
  double ta = 0.0, tb = 0.0;
  double length = 0.0;
  int free = 2;
};

/**
 * Samples of the span from \a ta to \a tb (round the period of a closed curve), at even steps of
 * the curve's own parameter, and that parameter as a fraction of the span. The curve's parameter,
 * not chord length, is where the fit starts: next to a stacked kink both the old curve and the fit
 * slow down as the cube of the parameter, and chord lengths would crowd those samples onto the
 * kink.
 */
static void session_span_samples(const SketchCurve &c, double ta, double tb, const int m, Vector<double2> &r_pts, Vector<double> &r_frac)
{
  r_pts.clear();
  r_frac.clear();
  if (c.closed() && tb <= ta) {
    tb += (c.t1 > c.t0) ? c.period : -c.period;
  }
  for (int i = 0; i <= m; i++) {
    const double f = double(i) / double(m);
    r_pts.append(c.eval(ta + (tb - ta) * f));
    r_frac.append(f);
  }
}

/**
 * Fit spline curve \a c with its kinks \a kink_t / \a kink_p kept, \a free_total control points
 * that are not ends or kinks. \return The worst gap, or a negative number when it failed.
 */
static double session_fit_kinked(const SketchCurve &c,
                                 Span<double> kink_t,
                                 Span<double2> kink_p,
                                 const int free_total,
                                 Vector<double2> &r_ctrl,
                                 Vector<int> &r_corner_of)
{
  const bool closed = c.closed();
  const int S = int(kink_t.size());
  Vector<SessionSpan> spans;
  if (closed) {
    for (int s = 0; s < S; s++) {
      SessionSpan sp;
      sp.ta = kink_t[s];
      sp.tb = kink_t[(s + 1) % S];
      spans.append(sp);
    }
  }
  else {
    double prev = c.t0;
    for (int s = 0; s <= S; s++) {
      SessionSpan sp;
      sp.ta = prev;
      sp.tb = (s < S) ? kink_t[s] : c.t1;
      prev = sp.tb;
      spans.append(sp);
    }
  }
  double total = 0.0;
  for (SessionSpan &sp : spans) {
    Vector<double2> pts;
    Vector<double> fr;
    session_span_samples(c, sp.ta, sp.tb, 32, pts, fr);
    for (int i = 1; i < pts.size(); i++) {
      sp.length += math::distance(pts[i - 1], pts[i]);
    }
    total += sp.length;
  }
  if (!(total > 0.0)) {
    return -1.0;
  }
  /* Free points by length, at least one a span. */
  int given = 0;
  for (SessionSpan &sp : spans) {
    sp.free = std::max(1, int(std::lround(double(free_total) * sp.length / total)));
    given += sp.free;
  }
  while (given > std::max(free_total, int(spans.size()))) {
    SessionSpan *most = &spans[0];
    for (SessionSpan &sp : spans) {
      if (sp.free > most->free) {
        most = &sp;
      }
    }
    most->free--;
    given--;
  }
  while (given < free_total) {
    SessionSpan *most = &spans[0];
    for (SessionSpan &sp : spans) {
      if (sp.length / double(sp.free + 1) > most->length / double(most->free + 1)) {
        most = &sp;
      }
    }
    most->free++;
    given++;
  }
  /* The layout: [start] free [kink x3] free ... [end], or round: [kink x3] free [kink x3] free ... */
  Vector<bool> fixed;
  Vector<double2> fixed_at;
  Vector<int> corner_start;
  r_corner_of.clear();
  auto put_fixed = [&](const double2 &p, const int corner) {
    fixed.append(true);
    fixed_at.append(p);
    r_corner_of.append(corner);
  };
  auto put_free = [&]() {
    fixed.append(false);
    fixed_at.append(double2(0.0));
    r_corner_of.append(-1);
  };
  if (!closed) {
    put_fixed(c.start(), -2);
  }
  for (int s = 0; s < spans.size(); s++) {
    if (closed || s > 0) {
      const int k = closed ? s : s - 1;
      corner_start.append(int(fixed.size()));
      for (int r = 0; r < 3; r++) {
        put_fixed(kink_p[k], k);
      }
    }
    for (int f = 0; f < spans[s].free; f++) {
      put_free();
    }
  }
  if (!closed) {
    put_fixed(c.end(), -3);
  }
  const int n = int(fixed.size());
  if (n < 4 || n > 64) {
    return -1.0;
  }
  /* Where each span starts and ends in the even knots: at the knot of its kinks' stacked points. */
  auto u_of_corner = [&](const int j) { return closed ? double(j) / double(n) : double(j) / double(n - 3); };
  Vector<double2> pts;
  Vector<double> ts, lo, hi;
  for (int s = 0; s < spans.size(); s++) {
    double ua, ub;
    if (closed) {
      ua = u_of_corner(corner_start[s]);
      ub = (s + 1 < spans.size()) ? u_of_corner(corner_start[s + 1]) : 1.0;
    }
    else {
      ua = (s == 0) ? 0.0 : u_of_corner(corner_start[s - 1]);
      ub = (s < S) ? u_of_corner(corner_start[s]) : 1.0;
    }
    Vector<double2> sp_pts;
    Vector<double> fr;
    session_span_samples(c, spans[s].ta, spans[s].tb, std::max(24, 12 * (spans[s].free + 3)), sp_pts, fr);
    for (int i = 0; i < sp_pts.size(); i++) {
      if (i == sp_pts.size() - 1 && (closed || s < S)) {
        continue;
      }
      pts.append(sp_pts[i]);
      ts.append(ua + (ub - ua) * fr[i]);
      /* The first sample of a span is its kink or the start: it stays where it is. */
      lo.append(i == 0 ? ts.last() : ua);
      hi.append(i == 0 ? ts.last() : ub);
    }
  }
  if (!closed) {
    pts.append(c.end());
    ts.append(1.0);
    lo.append(1.0);
    hi.append(1.0);
  }
  return session_fit_corrected(pts, ts, lo, hi, n, closed, fixed, fixed_at, r_ctrl);
}

/** The new control points written as a spline in place of \a ent: a stacked kink is one point. */
static int session_write_rebuilt(Sketch *sk, const int ent, Span<double2> ctrl, Span<int> corner_of, const bool closed)
{
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  const int p_start = closed ? -1 : session_curve_end_point(sk, ent, false);
  const int p_end = closed ? -1 : session_curve_end_point(sk, ent, true);
  Map<int, int> corner_pt;
  Vector<int> ids;
  for (int i = 0; i < ctrl.size(); i++) {
    const int corner = corner_of.is_empty() ? -1 : corner_of[i];
    if (corner == -2 && p_start >= 0) {
      ids.append(p_start);
    }
    else if (corner == -3 && p_end >= 0) {
      ids.append(p_end);
    }
    else if (corner >= 0) {
      ids.append(corner_pt.lookup_or_add_cb(
          corner, [&]() { return session_add_point(sk, float(ctrl[i].x), float(ctrl[i].y), 0, z, as_3d); }));
    }
    else {
      ids.append(session_add_point(sk, float(ctrl[i].x), float(ctrl[i].y), 0, z, as_3d));
    }
  }
  /* The old ends stay: they may be joined to other curves. */
  if (!closed && corner_of.is_empty()) {
    if (p_start >= 0) {
      ids.first() = p_start;
    }
    if (p_end >= 0) {
      ids.last() = p_end;
    }
  }
  const int made = session_push_spline(sk, ids.data(), int(ids.size()), 4);
  if (made < 0) {
    return -1;
  }
  if (closed) {
    sk->entities[made].flag |= SKETCH_ENT_CYCLIC;
  }
  const int uid = session_uid(sk, made);
  const Vector<int> gone = {ent};
  session_delete_entities(sk, gone);
  return session_ent_of_uid(sk, uid);
}

/**
 * 39.5: spline \a ent fitted again with its kinks kept: \a want_n control points in all (0: the
 * fewest within \a tol). \return The new spline or -1; \a r_err the worst gap, \a r_kinks how many
 * kinks were kept.
 */
static int session_rebuild_spline(Sketch *sk, const int ent, const int want_n, const float tol, double *r_err, int *r_kinks)
{
  SketchCurve c;
  if (!session_curve(sk, ent, c) || sk->entities[ent].type != SKETCH_ENT_SPLINE) {
    return -1;
  }
  const bool closed = c.closed();
  Vector<double> kink_t;
  Vector<double2> kink_p;
  session_spline_kinks(c, kink_t, kink_p);
  /* A closed curve with one kink: that kink is the seam of the stacked points. */
  const int S = int(kink_t.size());
  if (r_kinks != nullptr) {
    *r_kinks = S;
  }
  const int fixed_n = closed ? 3 * S : 2 + 3 * S;
  const int spans = closed ? std::max(S, 1) : S + 1;
  Vector<double2> ctrl, best_ctrl;
  Vector<int> corner_of, best_corner;
  double err = -1.0;
  if (S == 0) {
    /* No kink: one span, nothing stacked. */
    corner_of.clear();
  }
  auto fit_with = [&](const int free_total) -> double {
    if (S > 0) {
      return session_fit_kinked(c, kink_t, kink_p, free_total, ctrl, corner_of);
    }
    const int n = closed ? free_total : free_total + 2;
    Vector<double2> pts;
    Vector<double> fr;
    session_span_samples(c, c.t0, closed ? c.t0 + (c.t1 - c.t0) : c.t1, std::max(64, 12 * n), pts, fr);
    if (closed) {
      pts.remove_last();
      fr.remove_last();
    }
    Vector<bool> fixed(n, false);
    Vector<double2> at(n, double2(0.0));
    if (!closed) {
      fixed.first() = fixed.last() = true;
      at.first() = c.start();
      at.last() = c.end();
    }
    corner_of.clear();
    /* The first sample (and the last of an open curve) keeps its parameter. */
    Vector<double> lo(fr.size(), 0.0), hi(fr.size(), 1.0);
    lo.first() = hi.first() = fr.first();
    if (!closed) {
      lo.last() = hi.last() = fr.last();
    }
    return session_fit_corrected(pts, fr, lo, hi, n, closed, fixed, at, ctrl);
  };
  if (want_n > 0) {
    const int free_total = std::max(want_n - fixed_n, std::max(spans, closed && S == 0 ? 4 : 2));
    err = fit_with(free_total);
    best_ctrl = ctrl;
    best_corner = corner_of;
  }
  else {
    for (int free_total = std::max(spans, closed && S == 0 ? 4 : 2); free_total + fixed_n <= 60; free_total++) {
      const double e = fit_with(free_total);
      if (e < 0.0) {
        continue;
      }
      err = e;
      best_ctrl = ctrl;
      best_corner = corner_of;
      if (e <= double(tol)) {
        break;
      }
    }
  }
  if (err < 0.0 || best_ctrl.is_empty()) {
    return -1;
  }
  if (r_err != nullptr) {
    *r_err = err;
  }
  return session_write_rebuilt(sk, ent, best_ctrl, best_corner, closed);
}

/** Reflection across the line through \a o along unit \a d. */
static double2 session_reflect(const double2 &p, const double2 &o, const double2 &d)
{
  const double2 w = p - o;
  return o + d * (2.0 * math::dot(w, d)) - w;
}

/**
 * 39.6: open spline \a ent fitted again with its control points in mirror pairs across \a axis
 * (a line), or across the perpendicular bisector of its ends when \a axis is -1. With a line the
 * pairs are held symmetric and the middle point on the line. \return The new spline or -1.
 */
static int session_rebuild_symmetric(Sketch *sk, const int ent, const int axis, const int want_n, const float tol, double *r_err)
{
  SketchCurve c;
  if (!session_curve(sk, ent, c) || sk->entities[ent].type != SKETCH_ENT_SPLINE || c.closed()) {
    return -1;
  }
  double2 o, d;
  if (axis >= 0) {
    const SketchEntity &l = sk->entities[axis];
    if (l.type != SKETCH_ENT_LINE || !session_idx_ok(sk, l.p0) || !session_idx_ok(sk, l.p1)) {
      return -1;
    }
    o = double2(sk->points[l.p0].co[0], sk->points[l.p0].co[1]);
    d = double2(sk->points[l.p1].co[0], sk->points[l.p1].co[1]) - o;
  }
  else {
    const double2 a = c.start(), b = c.end();
    o = (a + b) * 0.5;
    d = double2(-(b - a).y, (b - a).x);
  }
  if (!(math::length(d) > 1.0e-9)) {
    return -1;
  }
  d = math::normalize(d);
  /* The curve and its mirror image run the same way; their mean is symmetric. */
  const int m = 400;
  /* Even in length, so sample i and sample m - i pair up. */
  Vector<double2> pts;
  Vector<double> ts;
  SessionArcTable tab;
  session_arc_table(c, tab);
  for (int i = 0; i <= m; i++) {
    const double f = double(i) / double(m);
    const double2 p = c.eval(session_arc_param(tab, f * tab.total));
    const double2 q = session_reflect(c.eval(session_arc_param(tab, (1.0 - f) * tab.total)), o, d);
    pts.append((p + q) * 0.5);
    ts.append(f);
  }
  double run = 0.0;
  Vector<double> chord(pts.size(), 0.0);
  for (int i = 1; i < pts.size(); i++) {
    run += math::distance(pts[i - 1], pts[i]);
    chord[i] = run;
  }
  for (int i = 0; i < pts.size(); i++) {
    ts[i] = (run > 0.0) ? chord[i] / run : ts[i];
  }
  /* Exactly mirrored parameters. */
  for (int i = 0; i <= m / 2; i++) {
    const double t = 0.5 * (ts[i] + 1.0 - ts[m - i]);
    ts[i] = t;
    ts[m - i] = 1.0 - t;
  }
  Vector<double2> ctrl, best;
  double err = -1.0;
  auto fit = [&](const int n) -> double {
    Vector<bool> fixed(n, false);
    Vector<double2> at(n, double2(0.0));
    fixed.first() = fixed.last() = true;
    at.first() = pts.first();
    at.last() = pts.last();
    if (!session_fit_spline_fixed(pts, ts, n, false, fixed, at, ctrl)) {
      return -1.0;
    }
    /* Pairs exactly mirrored, the middle one on the axis. */
    for (int i = 0; i < n / 2; i++) {
      const double2 a = (ctrl[i] + session_reflect(ctrl[n - 1 - i], o, d)) * 0.5;
      ctrl[i] = a;
      ctrl[n - 1 - i] = session_reflect(a, o, d);
    }
    if (n % 2 == 1) {
      const double2 w = ctrl[n / 2] - o;
      ctrl[n / 2] = o + d * math::dot(w, d);
    }
    const SketchCurve f = session_even_cubic(ctrl, false);
    double worst = 0.0;
    SketchCurve src = c;
    for (int i = 0; i < pts.size(); i += 2) {
      double t = 0.0;
      worst = std::max(worst, BKE_sketch_curve_closest(src, f.eval(ts[i]), false, &t));
    }
    return worst;
  };
  if (want_n > 0) {
    err = fit(std::clamp(want_n, 4, 60));
    best = ctrl;
  }
  else {
    for (int n = 4; n <= 60; n++) {
      const double e = fit(n);
      if (e < 0.0) {
        continue;
      }
      err = e;
      best = ctrl;
      if (e <= double(tol)) {
        break;
      }
    }
  }
  if (err < 0.0 || best.is_empty()) {
    return -1;
  }
  if (r_err != nullptr) {
    *r_err = err;
  }
  /* The ends move onto the mirror pair: new points, not the old ends. */
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  Vector<int> ids;
  for (const double2 &q : best) {
    ids.append(session_add_point(sk, float(q.x), float(q.y), 0, z, as_3d));
  }
  const int n = int(ids.size());
  const int made = session_push_spline(sk, ids.data(), n, 4);
  if (made < 0) {
    return -1;
  }
  const int uid = session_uid(sk, made);
  if (axis >= 0) {
    const int axis_uid = session_uid(sk, axis);
    for (int i = 0; i < n / 2; i++) {
      const int id = session_add_constraint(sk,
                                            SKETCH_CONS_SYMMETRIC,
                                            session_point_carrier(sk, ids[i]),
                                            session_point_carrier(sk, ids[n - 1 - i]),
                                            SKETCH_SUB_P0,
                                            SKETCH_SUB_P0,
                                            0.0f,
                                            nullptr);
      sk->constraints[id]._pad = session_ent_of_uid(sk, axis_uid);
      sk->constraints[id].flag |= SKETCH_CONS_HIDDEN;
    }
    if (n % 2 == 1) {
      session_add_constraint(sk,
                             SKETCH_CONS_COINCIDENT,
                             session_point_carrier(sk, ids[n / 2]),
                             session_ent_of_uid(sk, axis_uid),
                             SKETCH_SUB_P0,
                             SKETCH_SUB_BODY,
                             0.0f,
                             nullptr);
    }
  }
  const Vector<int> gone = {ent};
  session_delete_entities(sk, gone);
  return session_ent_of_uid(sk, uid);
}

static bool session_sample_deviation(const SketchCurve &a, const SketchCurve &b, double &r_worst)
{
  r_worst = 0.0;
  if (!a.valid() || !b.valid()) {
    return false;
  }
  for (int i = 0; i <= 32; i++) {
    const double f = double(i) / 32.0;
    r_worst = std::max(r_worst, math::distance(a.eval(a.at_frac(f)), b.eval(b.at_frac(f))));
  }
  return true;
}

/** Inner control points that are not stacked on a neighbour: what fairing may move. A stacked
 * point is a kink (35.2), and fairing it would round the kink off. */
static bool session_fair_movable(const Sketch *sk, const SketchEntity &e, const int i)
{
  const int p = sk->extra_pts[e.p0 + i];
  for (int j = 0; j < e.p1; j++) {
    if (j != i && sk->extra_pts[e.p0 + j] == p) {
      return false;
    }
  }
  return true;
}

/** Inner control points pulled toward their neighbours while the curve stays within \a tol. */
static bool session_fair_spline(Sketch *sk, int ent, float tol, double *r_err)
{
  SketchEntity &e = sk->entities[ent];
  if (e.type != SKETCH_ENT_SPLINE || e.p1 < 5 || (e.flag & SKETCH_ENT_CYCLIC)) {
    return false;
  }
  SketchCurve before;
  if (!session_curve(sk, ent, before)) {
    return false;
  }
  Vector<float2> orig;
  for (int i = 0; i < e.p1; i++) {
    const int p = sk->extra_pts[e.p0 + i];
    orig.append(float2(sk->points[p].co));
  }
  for (int iter = 0; iter < 8; iter++) {
    Vector<float2> next = orig;
    for (int i = 0; i < e.p1; i++) {
      next[i] = float2(sk->points[sk->extra_pts[e.p0 + i]].co);
    }
    for (int i = 1; i < e.p1 - 1; i++) {
      if (!session_fair_movable(sk, e, i)) {
        continue;
      }
      const float2 avg = (next[i - 1] + next[i] * 2.0f + next[i + 1]) * 0.25f;
      const int p = sk->extra_pts[e.p0 + i];
      sk->points[p].co[0] = avg.x;
      sk->points[p].co[1] = avg.y;
    }
    SketchCurve after;
    double worst = 0.0;
    if (!session_curve(sk, ent, after) || !session_sample_deviation(before, after, worst) || worst > double(tol)) {
      for (int i = 0; i < e.p1; i++) {
        const int p = sk->extra_pts[e.p0 + i];
        sk->points[p].co[0] = next[i].x;
        sk->points[p].co[1] = next[i].y;
      }
      if (r_err != nullptr) {
        *r_err = worst;
      }
      return iter > 0;
    }
    if (r_err != nullptr) {
      *r_err = worst;
    }
  }
  return true;
}

static bool session_pts_are_line(Span<double2> pts, double tol)
{
  if (pts.size() < 2) {
    return false;
  }
  const double2 a = pts.first();
  const double2 b = pts.last();
  const double len = math::distance(a, b);
  if (!(len > 1.0e-8)) {
    return false;
  }
  const double2 d = (b - a) / len;
  for (const double2 &p : pts) {
    const double2 w = p - a;
    const double cross = w.x * d.y - w.y * d.x;
    if (std::fabs(cross) > tol) {
      return false;
    }
  }
  return true;
}

static bool session_pts_are_arc(Span<double2> pts, double tol, double2 &r_c, double &r_r)
{
  if (pts.size() < 5) {
    return false;
  }
  double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, sxz = 0, syz = 0;
  for (const double2 &p : pts) {
    const double z = p.x * p.x + p.y * p.y;
    sx += p.x;
    sy += p.y;
    sxx += p.x * p.x;
    syy += p.y * p.y;
    sxy += p.x * p.y;
    sxz += p.x * z;
    syz += p.y * z;
  }
  const double n = double(pts.size());
  const double a11 = sxx, a12 = sxy, a13 = sx;
  const double a21 = sxy, a22 = syy, a23 = sy;
  const double a31 = sx, a32 = sy, a33 = n;
  const double b1 = sxz, b2 = syz, b3 = sxx + syy;
  const double det = a11 * (a22 * a33 - a23 * a32) - a12 * (a21 * a33 - a23 * a31) +
                     a13 * (a21 * a32 - a22 * a31);
  if (std::fabs(det) < 1.0e-12) {
    return false;
  }
  const double cx = (b1 * (a22 * a33 - a23 * a32) - a12 * (b2 * a33 - a23 * b3) + a13 * (b2 * a32 - a22 * b3)) / det;
  const double cy = (a11 * (b2 * a33 - a23 * b3) - b1 * (a21 * a33 - a23 * a31) + a13 * (a21 * b3 - b2 * a31)) / det;
  const double cr = (a11 * (a22 * b3 - b2 * a32) - a12 * (a21 * b3 - b2 * a31) + b1 * (a21 * a32 - a22 * a31)) / det;
  r_c = double2(cx * 0.5, cy * 0.5);
  const double r2 = cr + r_c.x * r_c.x + r_c.y * r_c.y;
  if (!(r2 > 0.0)) {
    return false;
  }
  r_r = std::sqrt(r2);
  for (const double2 &p : pts) {
    if (std::fabs(math::distance(p, r_c) - r_r) > tol) {
      return false;
    }
  }
  return true;
}

static int session_simplify_spline(Sketch *sk, int ent, float tol)
{
  SketchCurve c;
  if (!session_curve(sk, ent, c) || c.closed()) {
    return -1;
  }
  const int samples = 48;
  Vector<double2> pts;
  for (int i = 0; i <= samples; i++) {
    pts.append(c.eval(c.at_frac(double(i) / double(samples))));
  }
  const int pa = session_curve_end_point(sk, ent, false);
  const int pb = session_curve_end_point(sk, ent, true);
  if (pa < 0 || pb < 0) {
    return -1;
  }
  if (session_pts_are_line(pts, tol)) {
    const int line = session_add_entity(sk, SKETCH_ENT_LINE, pa, pb, -1, 0.0f, 0.0f);
    const Vector<int> gone = {ent};
    session_delete_entities(sk, gone);
    return line;
  }
  double2 center;
  double radius = 0.0;
  if (session_pts_are_arc(pts, tol, center, radius)) {
    const int cp = session_add_point(sk, float(center.x), float(center.y), 0);
    const double2 mid = pts[pts.size() / 2];
    const float center_f[2] = {float(center.x), float(center.y)};
    const float mid_f[2] = {float(mid.x), float(mid.y)};
    const float sweep = session_sweep_via(center_f, sk->points[pa].co, sk->points[pb].co, mid_f);
    const int arc = session_add_entity(sk, SKETCH_ENT_ARC, cp, pa, pb, float(radius), sweep);
    const Vector<int> gone = {ent};
    session_delete_entities(sk, gone);
    return arc;
  }
  return -1;
}
static bool session_run_b_rebuild(bContext *C, SketchSession *session, Sketch *sk, const int cmd, const float xy[2], const float tol)
{
  if (!ELEM(cmd, SKETCH_KM_REBUILD, SKETCH_KM_FIT_CRV, SKETCH_KM_REBUILD_SYM, SKETCH_KM_FAIR, SKETCH_KM_SIMPLIFY)) {
    return false;
  }
  auto finish = [&](const char *text, const int active) {
    session_forget_picks(session);
    if (active >= 0) {
      session->sel = {active};
    }
    session->active_line = active;
    session_publish(C, session, sk);
    session_solve(C, session, sk, true);
    if (!session->keep_status) {
      session_note(session, text);
    }
  };
  const Vector<int> picks = session_picks(session, sk);
  int ent = -1, axis = -1;
  for (const int e : picks) {
    if (sk->entities[e].type == SKETCH_ENT_SPLINE && ent < 0) {
      ent = e;
    }
    else if (sk->entities[e].type == SKETCH_ENT_LINE) {
      axis = e;
    }
  }
  if (ent < 0) {
    const int near = session_nearest_curve(sk, xy, tol);
    ent = (near >= 0 && sk->entities[near].type == SKETCH_ENT_SPLINE) ? near : -1;
  }
  if (ent < 0) {
    session_note(session, "先选一条样条");
    return true;
  }
  const float fit_tol = (session->offset_tol > 0.0f) ? session->offset_tol : 1.0e-3f;
 /* Rebuild keeps the count of control points unless one is typed. */
  const bool typed = hasNumInput(&session->num) && session->num.val[0] >= 4.0;
  const int want = typed ? int(std::lround(session->num.val[0])) : sk->entities[ent].p1;
  session_num_reset(session);
  double err = 0.0;
  int kinks = 0;
  int made = -1;
  char note[160];
  if (cmd == SKETCH_KM_FAIR) {
    if (!session_fair_spline(sk, ent, fit_tol, &err)) {
      session_note(session, "光顺没有改这条曲线（再光就会超出公差，或控制点太少）");
      return true;
    }
    SNPRINTF(note, "已光顺，离原曲线最多 %.4g（折点不动）", err);
    finish(note, ent);
    return true;
  }
  if (cmd == SKETCH_KM_SIMPLIFY) {
    made = session_simplify_spline(sk, ent, fit_tol);
    if (made < 0) {
      session_note(session, "没有一段足够接近直线或圆弧");
      return true;
    }
    finish(sk->entities[std::min(made, sk->entities_num - 1)].type == SKETCH_ENT_LINE ? "已收成直线，交给求解器" :
                                                                                         "已收成圆弧，交给求解器",
           -1);
    return true;
  }
  if (cmd == SKETCH_KM_REBUILD_SYM) {
    if (sk->entities[ent].flag & SKETCH_ENT_CYCLIC) {
      session_note(session, "对称重建：只做开放曲线");
      return true;
    }
    made = session_rebuild_symmetric(sk, ent, axis, want, fit_tol, &err);
    if (made < 0) {
      session_note(session, "对称重建没有做成");
      return true;
    }
    SNPRINTF(note,
             axis >= 0 ? "已对称重建：控制点成对，对称约束挂在选中的线上，离原曲线最多 %.4g" :
                         "已对称重建（对两端连线的中垂线；没选对称轴，不加约束），离原曲线最多 %.4g",
             err);
  }
  else {
    made = session_rebuild_spline(sk, ent, (cmd == SKETCH_KM_REBUILD) ? std::max(want, 4) : 0, fit_tol, &err, &kinks);
    if (made < 0) {
      session_note(session, "重建没有做成");
      return true;
    }
    if (kinks > 0) {
      SNPRINTF(note, cmd == SKETCH_KM_FIT_CRV ? "已按公差拟合，保住 %d 个折点，偏差 %.4g" : "已重建，保住 %d 个折点，偏差 %.4g",
               kinks, err);
    }
    else {
      SNPRINTF(note, cmd == SKETCH_KM_FIT_CRV ? "已按公差拟合，偏差 %.4g" : "已重建，偏差 %.4g", err);
    }
  }
  finish(note, made);
  return true;
}
