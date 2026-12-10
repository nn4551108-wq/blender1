/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * One evaluator for every kind of sketch curve and one intersector for every pair of them.
 * Splines and conics are rational B-splines, kept as their Bezier pieces (The NURBS Book A5.6), so
 * evaluation, bounds, subdivision and extension all work on Bezier pieces of any degree.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "BLI_math_vector.hh"

#include "BKE_sketch_geom.hh"

namespace blender {

static constexpr double GEOM_PI = 3.14159265358979323846;
static constexpr double GEOM_TAU = 2.0 * GEOM_PI;
static constexpr int GEOM_MAX_DEGREE = 9;

static double cross2(const double2 &a, const double2 &b)
{
  return a.x * b.y - a.y * b.x;
}

static double dot2(const double2 &a, const double2 &b)
{
  return a.x * b.x + a.y * b.y;
}

static double len2(const double2 &a)
{
  return std::sqrt(a.x * a.x + a.y * a.y);
}

/* -------------------------------------------------------------------- */
/** \name Sources
 * \{ */

double2 SketchGeomSrc::co(int point) const
{
  if (point_override_index != nullptr) {
    const int *found = std::lower_bound(
        point_override_index, point_override_index + point_override_num, point);
    if (found != point_override_index + point_override_num && *found == point) {
      return point_override_co[found - point_override_index];
    }
  }
  if (x != nullptr) {
    return {x[point], y[point]};
  }
  return {double(sk->points[point].co[0]), double(sk->points[point].co[1])};
}

double SketchGeomSrc::radius(int ent) const
{
  if (entity_override_index != nullptr) {
    const int *found = std::lower_bound(
        entity_override_index, entity_override_index + entity_override_num, ent);
    if (found != entity_override_index + entity_override_num && *found == ent) {
      return entity_override_radius[found - entity_override_index];
    }
  }
  return rad != nullptr ? rad[ent] : double(sk->entities[ent].radius);
}

double SketchGeomSrc::radius_y(int ent) const
{
  if (entity_override_index != nullptr) {
    const int *found = std::lower_bound(
        entity_override_index, entity_override_index + entity_override_num, ent);
    if (found != entity_override_index + entity_override_num && *found == ent) {
      return entity_override_radius_y[found - entity_override_index];
    }
  }
  return this->ry != nullptr ? this->ry[ent] : double(sk->entities[ent].sweep);
}

double SketchGeomSrc::rotation(int ent) const
{
  if (entity_override_index != nullptr) {
    const int *found = std::lower_bound(
        entity_override_index, entity_override_index + entity_override_num, ent);
    if (found != entity_override_index + entity_override_num && *found == ent) {
      return entity_override_rotation[found - entity_override_index];
    }
  }
  if (rot != nullptr) {
    return rot[ent];
  }
  float r = 0.0f;
  std::memcpy(&r, &sk->entities[ent]._pad, sizeof(r));
  return std::isfinite(r) ? double(r) : 0.0;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Rational Bezier pieces
 * \{ */

struct H3 {
  double x = 0.0, y = 0.0, w = 1.0;
};

static H3 h_lerp(const H3 &a, const H3 &b, double t)
{
  return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.w + (b.w - a.w) * t};
}

static H3 piece_h(const SketchBezier &bz, int i)
{
  return {bz.p[i].x * bz.w[i], bz.p[i].y * bz.w[i], bz.w[i]};
}

static void piece_set_h(SketchBezier &bz, int i, const H3 &h)
{
  const double w = (std::fabs(h.w) > 1.0e-300) ? h.w : 1.0e-300;
  bz.p[i] = {h.x / w, h.y / w};
  bz.w[i] = h.w;
}

/** De Casteljau on homogeneous points of one piece: value and two derivatives in u. */
static void piece_eval_h(const SketchBezier &bz, double u, H3 &r_v, H3 &r_d1, H3 &r_d2)
{
  const int n = bz.degree;
  H3 q[GEOM_MAX_DEGREE + 1];
  for (int i = 0; i <= n; i++) {
    q[i] = piece_h(bz, i);
  }
  /* Reduce to the last three points, which give the second derivative. */
  for (int r = 1; r <= n - 2; r++) {
    for (int i = 0; i <= n - r; i++) {
      q[i] = h_lerp(q[i], q[i + 1], u);
    }
  }
  if (n >= 2) {
    const H3 a = q[0], b = q[1], c = q[2];
    const double k2 = double(n) * double(n - 1);
    r_d2 = {k2 * (a.x - 2.0 * b.x + c.x), k2 * (a.y - 2.0 * b.y + c.y), k2 * (a.w - 2.0 * b.w + c.w)};
    const H3 ab = h_lerp(a, b, u), bc = h_lerp(b, c, u);
    r_d1 = {double(n) * (bc.x - ab.x), double(n) * (bc.y - ab.y), double(n) * (bc.w - ab.w)};
    r_v = h_lerp(ab, bc, u);
  }
  else {
    r_d2 = {0.0, 0.0, 0.0};
    r_d1 = {q[1].x - q[0].x, q[1].y - q[0].y, q[1].w - q[0].w};
    r_v = h_lerp(q[0], q[1], u);
  }
}

static void piece_derivs(const SketchBezier &bz, double u, double2 &r_p, double2 &r_d1, double2 &r_d2)
{
  H3 v, d1, d2;
  piece_eval_h(bz, u, v, d1, d2);
  const double w = (std::fabs(v.w) > 1.0e-300) ? v.w : 1.0e-300;
  r_p = {v.x / w, v.y / w};
  r_d1 = {(d1.x - d1.w * r_p.x) / w, (d1.y - d1.w * r_p.y) / w};
  r_d2 = {(d2.x - 2.0 * d1.w * r_d1.x - d2.w * r_p.x) / w, (d2.y - 2.0 * d1.w * r_d1.y - d2.w * r_p.y) / w};
}

double2 SketchBezier::eval(double u) const
{
  double2 p, d1, d2;
  piece_derivs(*this, u, p, d1, d2);
  return p;
}

/** Split at \a u: the part from 0 to u and the part from u to 1. Any u, so also extrapolates. */
static void piece_split(const SketchBezier &bz, double u, SketchBezier &r_left, SketchBezier &r_right)
{
  const int n = bz.degree;
  H3 q[GEOM_MAX_DEGREE + 1];
  for (int i = 0; i <= n; i++) {
    q[i] = piece_h(bz, i);
  }
  r_left = bz;
  r_right = bz;
  piece_set_h(r_left, 0, q[0]);
  piece_set_h(r_right, n, q[n]);
  for (int r = 1; r <= n; r++) {
    for (int i = 0; i <= n - r; i++) {
      q[i] = h_lerp(q[i], q[i + 1], u);
    }
    piece_set_h(r_left, r, q[0]);
    piece_set_h(r_right, n - r, q[n - r]);
  }
  const double tm = bz.ta + (bz.tb - bz.ta) * u;
  r_left.tb = tm;
  r_right.ta = tm;
}

/** The part of a piece from u0 to u1, either of which may lie outside 0..1. */
static SketchBezier piece_sub(const SketchBezier &bz, double u0, double u1)
{
  SketchBezier l, r, l2, r2;
  piece_split(bz, u1, l, r);
  if (std::fabs(u1) < 1.0e-300) {
    return bz;
  }
  piece_split(l, u0 / u1, l2, r2);
  return r2;
}

SketchBezier BKE_sketch_bezier_elevate(const SketchBezier &bz)
{
  const int n = bz.degree;
  if (n >= GEOM_MAX_DEGREE) {
    return bz;
  }
  SketchBezier out = bz;
  out.degree = n + 1;
  piece_set_h(out, 0, piece_h(bz, 0));
  piece_set_h(out, n + 1, piece_h(bz, n));
  for (int i = 1; i <= n; i++) {
    const double a = double(i) / double(n + 1);
    const H3 lo = piece_h(bz, i - 1), hi = piece_h(bz, i);
    piece_set_h(out, i, {a * lo.x + (1.0 - a) * hi.x, a * lo.y + (1.0 - a) * hi.y, a * lo.w + (1.0 - a) * hi.w});
  }
  return out;
}

static void piece_bounds(const SketchBezier &bz, double2 &r_min, double2 &r_max)
{
  r_min = r_max = bz.p[0];
  for (int i = 1; i <= bz.degree; i++) {
    r_min = math::min(r_min, bz.p[i]);
    r_max = math::max(r_max, bz.p[i]);
  }
}

/** Largest distance of the inner control points from the chord. */
static double piece_flatness(const SketchBezier &bz)
{
  const double2 a = bz.p[0], b = bz.p[bz.degree];
  const double2 d = b - a;
  const double l = len2(d);
  double m = 0.0;
  for (int i = 1; i < bz.degree; i++) {
    const double2 v = bz.p[i] - a;
    m = std::max(m, (l > 1.0e-300) ? std::fabs(cross2(d, v)) / l : len2(v));
  }
  return m;
}

/**
 * The Bezier pieces of a B-spline with any knots, clamped or not, in homogeneous form. Control
 * point i of the piece over knot span [a, b] is the blossom f(a, .., a, b, .., b) with i copies of b,
 * evaluated by de Boor's recursion with a different argument at each level.
 */
static void bspline_pieces(int degree,
                           const Span<double2> cp,
                           const Span<double> w,
                           const Span<double> knots,
                           Vector<SketchBezier> &r_pieces)
{
  const int p = degree;
  const int n = int(cp.size());
  if (p < 1 || p > GEOM_MAX_DEGREE || n < p + 1 || int(knots.size()) != n + p + 1) {
    return;
  }
  auto h = [&](int i) -> H3 {
    const double wi = w.is_empty() ? 1.0 : w[i];
    return {cp[i].x * wi, cp[i].y * wi, wi};
  };
  for (int k = p; k < n; k++) {
    const double a = knots[k], b = knots[k + 1];
    if (!(b > a)) {
      continue;
    }
    SketchBezier bz;
    bz.degree = p;
    bz.ta = a;
    bz.tb = b;
    for (int i = 0; i <= p; i++) {
      H3 d[GEOM_MAX_DEGREE + 1];
      for (int j = 0; j <= p; j++) {
        d[j] = h(k - p + j);
      }
      for (int r = 1; r <= p; r++) {
        const double t = (r <= i) ? b : a;
        for (int j = p; j >= r; j--) {
          const int ki = k - p + j;
          const double den = knots[ki + p + 1 - r] - knots[ki];
          const double alpha = (den != 0.0) ? (t - knots[ki]) / den : 0.0;
          d[j] = h_lerp(d[j - 1], d[j], alpha);
        }
      }
      piece_set_h(bz, i, d[p]);
    }
    r_pieces.append(bz);
  }
}

/** Rational quadratic pieces of a circle or ellipse from angle \a a0 over \a sweep. */
static void conic_arc_pieces(const SketchCurve &c, double a0, double sweep, Vector<SketchBezier> &r_pieces)
{
  const int spans = std::max(1, int(std::ceil(std::fabs(sweep) / (GEOM_PI * 0.5) - 1.0e-9)));
  const double cr = std::cos(c.rot), sr = std::sin(c.rot);
  const double ry = (c.type == SKETCH_CURVE_ELLIPSE) ? c.ry : c.rx;
  auto place = [&](double ang, double scale) -> double2 {
    const double u = std::cos(ang) * c.rx * scale, v = std::sin(ang) * ry * scale;
    return {c.c.x + u * cr - v * sr, c.c.y + u * sr + v * cr};
  };
  for (int s = 0; s < spans; s++) {
    const double t0 = a0 + sweep * double(s) / double(spans);
    const double t1 = a0 + sweep * double(s + 1) / double(spans);
    const double half = 0.5 * (t1 - t0);
    const double cw = std::cos(half);
    SketchBezier bz;
    bz.degree = 2;
    bz.p[0] = place(t0, 1.0);
    bz.p[1] = place(0.5 * (t0 + t1), 1.0 / cw);
    bz.p[2] = place(t1, 1.0);
    bz.w[0] = 1.0;
    bz.w[1] = cw;
    bz.w[2] = 1.0;
    bz.ta = t0;
    bz.tb = t1;
    r_pieces.append(bz);
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Spline knots and basis
 * \{ */

int BKE_sketch_spline_order(const SketchEntity &e)
{
  return std::clamp(e._pad >= 2 ? e._pad : 4, 2, std::max(e.p1, 2));
}

bool BKE_sketch_spline_knots(const ::Sketch *sk, const SketchEntity &e, Vector<double> &r_knots)
{
  r_knots.clear();
  const int n = e.p1;
  const int order = BKE_sketch_spline_order(e);
  const int p = order - 1;
  if (e.type != SKETCH_ENT_SPLINE || n < 2 || p < 1) {
    return false;
  }
  const bool cyclic = (e.flag & SKETCH_ENT_CYCLIC) != 0;
  const bool own = e.p2 >= 0 && sk->knots != nullptr &&
                   e.p2 + (cyclic ? n + 1 : n + order) <= sk->knots_num;
  if (!cyclic) {
    if (own) {
      for (int i = 0; i < n + order; i++) {
        r_knots.append(double(sk->knots[e.p2 + i]));
      }
    }
    else {
      const double span = double(n - order + 1);
      for (int i = 0; i < n + order; i++) {
        r_knots.append((i < order) ? 0.0 : (i < n) ? double(i - order + 1) / span : 1.0);
      }
    }
    return true;
  }
  if (n < order) {
    return false;
  }
  Vector<double> u(n + 1);
  for (int i = 0; i <= n; i++) {
    u[i] = own ? double(sk->knots[e.p2 + i]) : double(i) / double(n);
  }
  r_knots.resize(n + 2 * p + 1);
  for (int i = 0; i <= n; i++) {
    r_knots[p + i] = u[i];
  }
  /* The period's knot gaps repeat on both sides (p < n, since the order is at most n). */
  for (int j = 1; j <= p; j++) {
    r_knots[p - j] = u[n - j] - 1.0;
    r_knots[n + p + j] = u[j] + 1.0;
  }
  return true;
}

/** Nonzero basis functions of degree p at u in span k, and their first derivatives (A2.3). */
static void basis_funs(int k, double u, int p, const Span<double> U, double *r_N, double *r_dN)
{
  double ndu[GEOM_MAX_DEGREE + 1][GEOM_MAX_DEGREE + 1];
  double left[GEOM_MAX_DEGREE + 1], right[GEOM_MAX_DEGREE + 1];
  ndu[0][0] = 1.0;
  for (int j = 1; j <= p; j++) {
    left[j] = u - U[k + 1 - j];
    right[j] = U[k + j] - u;
    double saved = 0.0;
    for (int r = 0; r < j; r++) {
      ndu[j][r] = right[r + 1] + left[j - r];
      const double temp = (ndu[j][r] != 0.0) ? ndu[r][j - 1] / ndu[j][r] : 0.0;
      ndu[r][j] = saved + right[r + 1] * temp;
      saved = left[j - r] * temp;
    }
    ndu[j][j] = saved;
  }
  for (int j = 0; j <= p; j++) {
    r_N[j] = ndu[j][p];
  }
  if (r_dN == nullptr) {
    return;
  }
  for (int r = 0; r <= p; r++) {
    double d = 0.0;
    if (r >= 1) {
      d += (ndu[p][r - 1] != 0.0) ? ndu[r - 1][p - 1] / ndu[p][r - 1] : 0.0;
    }
    if (r <= p - 1) {
      d -= (ndu[p][r] != 0.0) ? ndu[r][p - 1] / ndu[p][r] : 0.0;
    }
    r_dN[r] = d * double(p);
  }
}

bool BKE_sketch_spline_basis_at(
    const ::Sketch *sk, const SketchEntity &e, double t, double *r_basis, double *r_basis_d1)
{
  Vector<double> U;
  if (!BKE_sketch_spline_knots(sk, e, U)) {
    return false;
  }
  const int n = e.p1;
  const int p = BKE_sketch_spline_order(e) - 1;
  const bool cyclic = (e.flag & SKETCH_ENT_CYCLIC) != 0;
  const int ncp = cyclic ? n + p : n;
  if (cyclic) {
    t -= std::floor(t);
  }
  const double lo = U[p], hi = U[ncp];
  const double u = std::clamp(t, lo, hi);
  int k = p;
  while (k < ncp - 1 && u >= U[k + 1]) {
    k++;
  }
  double N[GEOM_MAX_DEGREE + 1], dN[GEOM_MAX_DEGREE + 1];
  basis_funs(k, u, p, U, N, r_basis_d1 ? dN : nullptr);
  for (int i = 0; i < n; i++) {
    r_basis[i] = 0.0;
    if (r_basis_d1) {
      r_basis_d1[i] = 0.0;
    }
  }
  if (BKE_sketch_spline_weighted(sk, e)) {
    /* R_i = w_i N_i / W, R_i' = (w_i N_i' W - w_i N_i W') / W^2 with W = sum w_j N_j. */
    double wr[GEOM_MAX_DEGREE + 1];
    double W = 0.0, dW = 0.0;
    for (int r = 0; r <= p; r++) {
      const int i = (k - p + r) % n;
      wr[r] = BKE_sketch_point_weight(sk->points[sk->extra_pts[e.p0 + i]]);
      W += wr[r] * N[r];
      if (r_basis_d1) {
        dW += wr[r] * dN[r];
      }
    }
    if (!(W > 1.0e-300)) {
      return false;
    }
    for (int r = 0; r <= p; r++) {
      const double nr = N[r];
      N[r] = wr[r] * nr / W;
      if (r_basis_d1) {
        dN[r] = wr[r] * (dN[r] * W - nr * dW) / (W * W);
      }
    }
  }
  for (int r = 0; r <= p; r++) {
    const int i = (k - p + r) % n;
    r_basis[i] += N[r];
    if (r_basis_d1) {
      r_basis_d1[i] += dN[r];
    }
  }
  return true;
}

bool BKE_sketch_spline_weighted(const ::Sketch *sk, const SketchEntity &e)
{
  if (sk == nullptr || e.type != SKETCH_ENT_SPLINE || e.p0 < 0 || sk->extra_pts == nullptr ||
      e.p0 + e.p1 > sk->extra_pts_num)
  {
    return false;
  }
  for (int k = 0; k < e.p1; k++) {
    const int p = sk->extra_pts[e.p0 + k];
    if (p >= 0 && p < sk->points_num && BKE_sketch_point_weight(sk->points[p]) != 1.0) {
      return true;
    }
  }
  return false;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Building curves
 * \{ */

static double ellipse_angle_of(const SketchCurve &c, const double2 &p)
{
  const double cr = std::cos(c.rot), sr = std::sin(c.rot);
  const double2 d = p - c.c;
  const double u = d.x * cr + d.y * sr, v = -d.x * sr + d.y * cr;
  const double ry = (c.type == SKETCH_CURVE_ELLIPSE) ? c.ry : c.rx;
  return std::atan2(v / std::max(ry, 1.0e-300), u / std::max(c.rx, 1.0e-300));
}

void SketchCurve::update()
{
  pieces.clear();
  if (type != SKETCH_CURVE_SPLINE) {
    return;
  }
  bspline_pieces(degree, cp, w, knots, pieces);
  if (pieces.is_empty()) {
    return;
  }
  t0 = pieces.first().ta;
  t1 = pieces.last().tb;
  if (periodic) {
    period = t1 - t0;
  }
  /* Chord lengths of the pieces, a little under the arc length. */
  double l = 0.0;
  for (const SketchBezier &bz : pieces) {
    double2 prev = bz.p[0];
    for (int s = 1; s <= 8; s++) {
      const double2 q = bz.eval(double(s) / 8.0);
      l += len2(q - prev);
      prev = q;
    }
  }
  length = l;
}

bool BKE_sketch_curve_build(const SketchGeomSrc &src, int ent, SketchCurve &r_curve)
{
  r_curve = SketchCurve();
  const ::Sketch *sk = src.sk;
  if (sk == nullptr || ent < 0 || ent >= sk->entities_num) {
    return false;
  }
  const SketchEntity &e = sk->entities[ent];
  auto ok = [&](int p) { return p >= 0 && p < sk->points_num; };
  SketchCurve &c = r_curve;
  c.entity = ent;
  if (e.type == SKETCH_ENT_LINE) {
    if (!ok(e.p0) || !ok(e.p1)) {
      return false;
    }
    c.type = SKETCH_CURVE_LINE;
    c.a = src.co(e.p0);
    c.b = src.co(e.p1);
    c.t0 = 0.0;
    c.t1 = 1.0;
    c.length = len2(c.b - c.a);
    return c.length > 1.0e-12;
  }
  if (e.type == SKETCH_ENT_ARC || e.type == SKETCH_ENT_ELLIPSE) {
    if (!ok(e.p0)) {
      return false;
    }
    const bool ell = e.type == SKETCH_ENT_ELLIPSE;
    c.type = ell ? SKETCH_CURVE_ELLIPSE : SKETCH_CURVE_CIRCLE;
    c.c = src.co(e.p0);
    c.rx = src.radius(ent);
    c.ry = ell ? src.radius_y(ent) : c.rx;
    c.rot = ell ? src.rotation(ent) : 0.0;
    if (!(c.rx > 1.0e-12) || !(c.ry > 1.0e-12)) {
      return false;
    }
    c.periodic = true;
    c.period = GEOM_TAU;
    const bool whole = e.p1 < 0 || e.p2 < 0;
    if (whole) {
      c.t0 = 0.0;
      c.t1 = GEOM_TAU;
    }
    else {
      if (!ok(e.p1) || !ok(e.p2)) {
        return false;
      }
      c.t0 = ellipse_angle_of(c, src.co(e.p1));
      if (ell) {
        double t1 = ellipse_angle_of(c, src.co(e.p2));
        while (t1 <= c.t0 + 1.0e-12) {
          t1 += GEOM_TAU;
        }
        c.t1 = t1;
      }
      else {
        c.t1 = c.t0 + src.radius_y(ent);
      }
    }
    /* Ramanujan's perimeter, by the fraction of a turn drawn. */
    const double h = (c.rx - c.ry) * (c.rx - c.ry) / ((c.rx + c.ry) * (c.rx + c.ry));
    const double perim = GEOM_PI * (c.rx + c.ry) * (1.0 + 3.0 * h / (10.0 + std::sqrt(4.0 - 3.0 * h)));
    c.length = perim * std::fabs(c.t1 - c.t0) / GEOM_TAU;
    return true;
  }
  if (e.type == SKETCH_ENT_CONIC) {
    if (!ok(e.p0) || !ok(e.p1) || !ok(e.p2)) {
      return false;
    }
    c.type = SKETCH_CURVE_SPLINE;
    c.degree = 2;
    c.cp = {src.co(e.p0), src.co(e.p2), src.co(e.p1)};
    c.w = {1.0, std::max(src.radius(ent), 1.0e-6), 1.0};
    c.knots = {0.0, 0.0, 0.0, 1.0, 1.0, 1.0};
  }
  else if (e.type == SKETCH_ENT_SPLINE) {
    const int n = e.p1;
    if (n < 2 || n > 1024 || e.p0 < 0 || sk->extra_pts == nullptr || e.p0 + n > sk->extra_pts_num) {
      return false;
    }
    for (int k = 0; k < n; k++) {
      if (!ok(sk->extra_pts[e.p0 + k])) {
        return false;
      }
    }
    if (!BKE_sketch_spline_knots(sk, e, c.knots)) {
      return false;
    }
    c.type = SKETCH_CURVE_SPLINE;
    c.degree = BKE_sketch_spline_order(e) - 1;
    if (c.degree > GEOM_MAX_DEGREE) {
      c = SketchCurve();
      return false;
    }
    for (int k = 0; k < n; k++) {
      c.cp.append(src.co(sk->extra_pts[e.p0 + k]));
    }
    /* Weights only for a rational spline: empty means all 1. */
    if (BKE_sketch_spline_weighted(sk, e)) {
      for (int k = 0; k < n; k++) {
        c.w.append(BKE_sketch_point_weight(sk->points[sk->extra_pts[e.p0 + k]]));
      }
    }
    if (e.flag & SKETCH_ENT_CYCLIC) {
      for (int k = 0; k < c.degree; k++) {
        c.cp.append(c.cp[k % n]);
        if (!c.w.is_empty()) {
          c.w.append(c.w[k % n]);
        }
      }
      c.periodic = true;
      c.period = 1.0;
    }
  }
  else {
    return false;
  }
  c.entity = ent;
  c.update();
  if (c.pieces.is_empty()) {
    c = SketchCurve();
    return false;
  }
  return c.length > 1.0e-12;
}

bool BKE_sketch_curve_build(const ::Sketch *sk, int ent, SketchCurve &r_curve)
{
  SketchGeomSrc src;
  src.sk = sk;
  return BKE_sketch_curve_build(src, ent, r_curve);
}


bool SketchCurve::closed() const
{
  return periodic && std::fabs(std::fabs(t1 - t0) - period) < 1.0e-9 * std::max(period, 1.0);
}

void SketchCurve::derivs(double t, double2 &r_p, double2 &r_d1, double2 &r_d2) const
{
  switch (type) {
    case SKETCH_CURVE_LINE:
      r_p = a + (b - a) * t;
      r_d1 = b - a;
      r_d2 = {0.0, 0.0};
      return;
    case SKETCH_CURVE_CIRCLE:
    case SKETCH_CURVE_ELLIPSE: {
      const double cr = std::cos(rot), sr = std::sin(rot);
      const double ct = std::cos(t), st = std::sin(t);
      const double ryy = (type == SKETCH_CURVE_ELLIPSE) ? ry : rx;
      auto map = [&](double u, double v) -> double2 { return {u * cr - v * sr, u * sr + v * cr}; };
      r_p = c + map(rx * ct, ryy * st);
      r_d1 = map(-rx * st, ryy * ct);
      r_d2 = map(-rx * ct, -ryy * st);
      return;
    }
    case SKETCH_CURVE_SPLINE: {
      const Vector<SketchBezier> &pieces = this->pieces;
      if (pieces.is_empty()) {
        r_p = r_d1 = r_d2 = {0.0, 0.0};
        return;
      }
      double tt = t;
      if (periodic) {
        tt = t0 + std::fmod(t - t0, period);
        if (tt < t0) {
          tt += period;
        }
      }
      int i = 0;
      while (i < int(pieces.size()) - 1 && tt >= pieces[i].tb) {
        i++;
      }
      const SketchBezier &bz = pieces[i];
      const double h = bz.tb - bz.ta;
      double2 d1, d2;
      piece_derivs(bz, (tt - bz.ta) / h, r_p, d1, d2);
      r_d1 = d1 / h;
      r_d2 = d2 / (h * h);
      return;
    }
    default:
      r_p = r_d1 = r_d2 = {0.0, 0.0};
  }
}

double2 SketchCurve::eval(double t) const
{
  double2 p, d1, d2;
  derivs(t, p, d1, d2);
  return p;
}

double2 SketchCurve::tangent(double t) const
{
  double2 p, d1, d2;
  derivs(t, p, d1, d2);
  const double l = len2(d1);
  return (l > 1.0e-300) ? d1 / l : double2(0.0, 0.0);
}

double SketchCurve::curvature(double t) const
{
  double2 p, d1, d2;
  derivs(t, p, d1, d2);
  const double l = len2(d1);
  return (l > 1.0e-300) ? cross2(d1, d2) / (l * l * l) : 0.0;
}

double SketchCurve::span_frac(double t) const
{
  const double d = t1 - t0;
  if (std::fabs(d) < 1.0e-300) {
    return 0.0;
  }
  if (!periodic) {
    return (t - t0) / d;
  }
  const double ad = std::fabs(d);
  double s = std::fmod((t - t0) * (d >= 0.0 ? 1.0 : -1.0), period);
  if (s < 0.0) {
    s += period;
  }
  if (s <= ad + 1.0e-12 || ad >= period - 1.0e-12) {
    return s / ad;
  }
  /* Off the span: count from the nearer end. */
  return (s - ad < period - s) ? s / ad : -(period - s) / ad;
}

double SketchCurve::at_frac(double f) const
{
  return t0 + (t1 - t0) * f;
}

bool SketchCurve::on_span(double t, double tol) const
{
  if (closed()) {
    return true;
  }
  const double f = span_frac(t);
  const double slack = (length > 1.0e-300) ? tol / length : 0.0;
  return f >= -slack && f <= 1.0 + slack;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Pieces, samples, bounds
 * \{ */

void BKE_sketch_curve_beziers(const SketchCurve &c, double extend_len, Vector<SketchBezier> &r_pieces)
{
  r_pieces.clear();
  switch (c.type) {
    case SKETCH_CURVE_LINE: {
      SketchBezier bz;
      bz.degree = 1;
      const double l = std::max(c.length, 1.0e-300);
      const double e = extend_len / l;
      bz.p[0] = c.a + (c.b - c.a) * (-e);
      bz.p[1] = c.a + (c.b - c.a) * (1.0 + e);
      bz.ta = -e;
      bz.tb = 1.0 + e;
      r_pieces.append(bz);
      return;
    }
    case SKETCH_CURVE_CIRCLE:
    case SKETCH_CURVE_ELLIPSE:
      if (extend_len > 0.0 || c.closed()) {
        conic_arc_pieces(c, c.t0, GEOM_TAU, r_pieces);
      }
      else {
        conic_arc_pieces(c, c.t0, c.t1 - c.t0, r_pieces);
      }
      return;
    case SKETCH_CURVE_SPLINE: {
      r_pieces = c.pieces;
      if (r_pieces.is_empty() || extend_len <= 0.0 || c.closed()) {
        return;
      }
      /* Stretch the end pieces along their own polynomials, by about \a extend_len. Rational ends
       * are stretched less, since their weights can turn negative. */
      const double cap = c.w.is_empty() ? 2.0 : 0.5;
      auto stretch = [&](const SketchBezier &bz, double u) {
        double2 p, d1, d2;
        piece_derivs(bz, u, p, d1, d2);
        return std::min(extend_len / std::max(len2(d1), 1.0e-300), cap);
      };
      const SketchBezier first = r_pieces.first();
      const SketchBezier last = r_pieces.last();
      const double du0 = stretch(first, 0.0);
      const double du1 = stretch(last, 1.0);
      auto stretched = [&](const SketchBezier &bz, double u0, double u1) {
        const double h = bz.tb - bz.ta;
        SketchBezier out = piece_sub(bz, u0, u1);
        out.ta = bz.ta + h * u0;
        out.tb = bz.ta + h * u1;
        return out;
      };
      if (r_pieces.size() == 1) {
        r_pieces.first() = stretched(first, -du0, 1.0 + du1);
      }
      else {
        r_pieces.first() = stretched(first, -du0, 1.0);
        r_pieces.last() = stretched(last, 0.0, 1.0 + du1);
      }
      return;
    }
    default:
      return;
  }
}

static SketchBezier piece_reversed(const SketchBezier &bz)
{
  SketchBezier out = bz;
  for (int i = 0; i <= bz.degree; i++) {
    out.p[i] = bz.p[bz.degree - i];
    out.w[i] = bz.w[bz.degree - i];
  }
  out.ta = bz.tb;
  out.tb = bz.ta;
  return out;
}

void BKE_sketch_curve_range_beziers(const SketchCurve &c, double ta, double tb, Vector<SketchBezier> &r_pieces)
{
  r_pieces.clear();
  if (!c.valid() || ta == tb) {
    return;
  }
  const bool rev = tb < ta;
  const double lo = rev ? tb : ta, hi = rev ? ta : tb;
  switch (c.type) {
    case SKETCH_CURVE_LINE: {
      SketchBezier bz;
      bz.degree = 1;
      bz.p[0] = c.eval(lo);
      bz.p[1] = c.eval(hi);
      bz.ta = lo;
      bz.tb = hi;
      r_pieces.append(bz);
      break;
    }
    case SKETCH_CURVE_CIRCLE:
    case SKETCH_CURVE_ELLIPSE:
      conic_arc_pieces(c, lo, hi - lo, r_pieces);
      break;
    case SKETCH_CURVE_SPLINE: {
      if (c.pieces.is_empty()) {
        return;
      }
      /* Shift the range by whole periods so it starts on the knot domain. */
      double shift = 0.0;
      if (c.periodic && c.period > 0.0) {
        shift = std::floor((lo - c.t0) / c.period) * c.period;
      }
      double a = lo - shift, b = hi - shift;
      const double eps = 1.0e-12 * std::max(1.0, std::fabs(c.t1 - c.t0));
      for (int turn = 0; turn < 64 && a < b - eps; turn++) {
        for (int k = 0; k < c.pieces.size(); k++) {
          const SketchBezier &bz = c.pieces[k];
          const bool first = k == 0 && !c.periodic, last = k == c.pieces.size() - 1 && !c.periodic;
          /* Open splines run on along their end pieces past the knot domain. */
          const double pa = first ? std::min(bz.ta, a) : bz.ta;
          const double pb = last ? std::max(bz.tb, b) : bz.tb;
          const double s0 = std::max(a, pa), s1 = std::min(b, pb);
          if (s1 <= s0 + eps) {
            continue;
          }
          const double h = bz.tb - bz.ta;
          SketchBezier sub = piece_sub(bz, (s0 - bz.ta) / h, (s1 - bz.ta) / h);
          sub.ta = s0 + shift;
          sub.tb = s1 + shift;
          r_pieces.append(sub);
        }
        if (!c.periodic) {
          break;
        }
        a -= c.period;
        b -= c.period;
        shift += c.period;
        a = std::max(a, c.t0);
      }
      break;
    }
    default:
      return;
  }
  if (rev) {
    std::reverse(r_pieces.begin(), r_pieces.end());
    for (SketchBezier &bz : r_pieces) {
      bz = piece_reversed(bz);
    }
  }
}

/** The pieces of just the drawn span, with linear parameters for splines. */
static void curve_span_pieces(const SketchCurve &c, Vector<SketchBezier> &r_pieces)
{
  BKE_sketch_curve_beziers(c, 0.0, r_pieces);
}

void BKE_sketch_curve_sample(const SketchCurve &c,
                             double max_err,
                             Vector<double2> &r_points,
                             Vector<double> *r_params)
{
  r_points.clear();
  if (r_params) {
    r_params->clear();
  }
  if (!c.valid()) {
    return;
  }
  auto add = [&](double t) {
    r_points.append(c.eval(t));
    if (r_params) {
      r_params->append(t);
    }
  };
  if (c.type == SKETCH_CURVE_LINE) {
    add(c.t0);
    add(c.t1);
    return;
  }
  max_err = std::max(max_err, 1.0e-9 * std::max(c.length, 1.0));
  if (c.type != SKETCH_CURVE_SPLINE) {
    /* Chord error of an arc of radius r over angle a: r (1 - cos(a / 2)). */
    const double r = std::max(c.rx, c.ry);
    const double step = 2.0 * std::acos(std::clamp(1.0 - max_err / r, -1.0, 1.0));
    const int n = std::clamp(int(std::ceil(std::fabs(c.t1 - c.t0) / std::max(step, 1.0e-4))), 4, 4096);
    for (int i = 0; i <= n; i++) {
      add(c.at_frac(double(i) / double(n)));
    }
    return;
  }
  const Vector<SketchBezier> &pieces = c.pieces;
  add(c.t0);
  for (const SketchBezier &bz : pieces) {
    /* Recursive halving until the middle of each part is near its chord. */
    struct Part {
      double u0, u1;
      int depth;
    };
    Vector<Part> stack = {{0.5, 1.0, 0}, {0.0, 0.5, 0}};
    Vector<double> us;
    while (!stack.is_empty()) {
      const Part part = stack.pop_last();
      const double2 a = bz.eval(part.u0), b = bz.eval(part.u1), m = bz.eval(0.5 * (part.u0 + part.u1));
      const double2 q1 = bz.eval(0.75 * part.u0 + 0.25 * part.u1);
      const double2 d = b - a;
      const double l = len2(d);
      auto off = [&](const double2 &v) {
        return (l > 1.0e-300) ? std::fabs(cross2(d, v - a)) / l : len2(v - a);
      };
      if (part.depth < 12 && (off(m) > max_err || off(q1) > max_err)) {
        const double mid = 0.5 * (part.u0 + part.u1);
        /* Push the right part first so the left part comes out first. */
        stack.append({mid, part.u1, part.depth + 1});
        stack.append({part.u0, mid, part.depth + 1});
      }
      else {
        us.append(part.u1);
      }
    }
    for (const double u : us) {
      add(bz.ta + (bz.tb - bz.ta) * u);
    }
  }
}

void BKE_sketch_curve_bounds(const SketchCurve &c, double2 &r_min, double2 &r_max)
{
  Vector<SketchBezier> pieces;
  curve_span_pieces(c, pieces);
  if (pieces.is_empty()) {
    r_min = r_max = {0.0, 0.0};
    return;
  }
  piece_bounds(pieces[0], r_min, r_max);
  for (const SketchBezier &bz : pieces) {
    double2 lo, hi;
    piece_bounds(bz, lo, hi);
    r_min = math::min(r_min, lo);
    r_max = math::max(r_max, hi);
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Closest points, tangent and normal points
 * \{ */

/** A parameter from a point that lies on the curve (or its extension). */
static double curve_param_of_point(const SketchCurve &c, const double2 &p, double guess)
{
  switch (c.type) {
    case SKETCH_CURVE_LINE: {
      const double2 d = c.b - c.a;
      const double l2 = dot2(d, d);
      return (l2 > 1.0e-300) ? dot2(p - c.a, d) / l2 : 0.0;
    }
    case SKETCH_CURVE_CIRCLE:
    case SKETCH_CURVE_ELLIPSE: {
      double t = ellipse_angle_of(c, p);
      /* The representative nearest the guess. */
      t += GEOM_TAU * std::round((guess - t) / GEOM_TAU);
      return t;
    }
    default:
      return guess;
  }
}

/** Newton steps on f(t) = (C(t) - p) . C'(t) from \a t, kept within [lo, hi]. */
static double closest_newton(const SketchCurve &c, const double2 &p, double t, double lo, double hi)
{
  for (int it = 0; it < 30; it++) {
    double2 q, d1, d2;
    c.derivs(t, q, d1, d2);
    const double2 v = q - p;
    const double f = dot2(v, d1);
    const double df = dot2(d1, d1) + dot2(v, d2);
    if (std::fabs(df) < 1.0e-300) {
      break;
    }
    double step = f / df;
    if (df < 0.0) {
      /* Away from a minimum: step down the gradient instead. */
      step = f / std::max(dot2(d1, d1), 1.0e-300);
    }
    const double nt = std::clamp(t - step, lo, hi);
    if (std::fabs(nt - t) < 1.0e-14 * std::max(1.0, std::fabs(t))) {
      t = nt;
      break;
    }
    t = nt;
  }
  return t;
}

double BKE_sketch_curve_closest(const SketchCurve &c, const double2 &p, bool extend, double *r_t)
{
  if (!c.valid()) {
    if (r_t) {
      *r_t = 0.0;
    }
    return 1.0e300;
  }
  double best_t = c.t0;
  if (c.type == SKETCH_CURVE_LINE) {
    double t = curve_param_of_point(c, p, 0.0);
    if (!extend) {
      t = std::clamp(t, 0.0, 1.0);
    }
    best_t = t;
  }
  else if (c.type == SKETCH_CURVE_CIRCLE) {
    double t = curve_param_of_point(c, p, 0.5 * (c.t0 + c.t1));
    if (!extend && !c.on_span(t, 0.0)) {
      t = (len2(c.eval(c.t0) - p) < len2(c.eval(c.t1) - p)) ? c.t0 : c.t1;
    }
    best_t = t;
  }
  else {
    /* Coarse samples, then Newton from the best. */
    const bool whole = (extend && c.periodic) || c.closed();
    const double lo = whole ? c.t0 : std::min(c.t0, c.t1);
    const double hi = whole ? c.t0 + c.period : std::max(c.t0, c.t1);
    int n = 64;
    if (c.type == SKETCH_CURVE_SPLINE) {
      n = std::max(64, int(c.pieces.size()) * 16);
    }
    double best = 1.0e300;
    for (int i = 0; i <= n; i++) {
      const double t = lo + (hi - lo) * double(i) / double(n);
      const double d = len2(c.eval(t) - p);
      if (d < best) {
        best = d;
        best_t = t;
      }
    }
    const double step = (hi - lo) / double(n);
    double nlo = std::max(lo, best_t - step), nhi = std::min(hi, best_t + step);
    if (whole) {
      nlo = best_t - step;
      nhi = best_t + step;
    }
    best_t = closest_newton(c, p, best_t, nlo, nhi);
    if (whole) {
      best_t = c.at_frac(std::clamp(c.span_frac(best_t), 0.0, 1.0));
    }
    if (extend && !c.periodic && c.type == SKETCH_CURVE_SPLINE) {
      /* Past the ends along the end polynomials. */
      for (const double end : {c.t0, c.t1}) {
        if (std::fabs(best_t - end) < 1.0e-12) {
          const double span = std::fabs(c.t1 - c.t0);
          const double t = closest_newton(c, p, end, c.t0 - span, c.t1 + span);
          if (len2(c.eval(t) - p) < len2(c.eval(best_t) - p)) {
            best_t = t;
          }
        }
      }
    }
  }
  if (r_t) {
    *r_t = best_t;
  }
  return len2(c.eval(best_t) - p);
}

/** Roots of g on the drawn span: sign changes on samples, then bisection and secant steps. */
template<typename Fn> static void span_roots(const SketchCurve &c, Fn g, Vector<double> &r_ts)
{
  int n = 96;
  if (c.type == SKETCH_CURVE_SPLINE) {
    n = std::max(96, int(c.pieces.size()) * 24);
  }
  const double lo = c.t0, hi = c.t1;
  double tp = lo, gp = g(lo);
  auto add = [&](double t) {
    for (const double h : r_ts) {
      if (std::fabs(h - t) < 1.0e-9 * std::max(1.0, std::fabs(hi - lo))) {
        return;
      }
    }
    r_ts.append(t);
  };
  if (gp == 0.0) {
    add(lo);
  }
  for (int i = 1; i <= n; i++) {
    const double t = lo + (hi - lo) * double(i) / double(n);
    const double gt = g(t);
    if (gt == 0.0) {
      add(t);
    }
    else if ((gp < 0.0) != (gt < 0.0) && gp != 0.0) {
      double a = tp, b = t, ga = gp;
      for (int it = 0; it < 80; it++) {
        const double m = 0.5 * (a + b);
        const double gm = g(m);
        if ((ga < 0.0) == (gm < 0.0)) {
          a = m;
          ga = gm;
        }
        else {
          b = m;
        }
        if (std::fabs(b - a) < 1.0e-15 * std::max(1.0, std::fabs(a))) {
          break;
        }
      }
      add(0.5 * (a + b));
    }
    tp = t;
    gp = gt;
  }
}

void BKE_sketch_curve_tangent_points(const SketchCurve &c, const double2 &p, Vector<double> &r_ts)
{
  r_ts.clear();
  if (c.type == SKETCH_CURVE_LINE || !c.valid()) {
    return;
  }
  if (c.type == SKETCH_CURVE_CIRCLE) {
    const double2 d = p - c.c;
    const double l = len2(d);
    if (l <= c.rx * (1.0 + 1.0e-12)) {
      return;
    }
    const double base = std::atan2(d.y, d.x), off = std::acos(c.rx / l);
    for (const double t : {base + off, base - off}) {
      const double tt = curve_param_of_point(c, c.eval(t), 0.5 * (c.t0 + c.t1));
      if (c.on_span(tt, 0.0)) {
        r_ts.append(tt);
      }
    }
    return;
  }
  span_roots(
      c,
      [&](double t) {
        double2 q, d1, d2;
        c.derivs(t, q, d1, d2);
        const double l = len2(d1) * std::max(len2(q - p), 1.0e-300);
        return cross2(q - p, d1) / std::max(l, 1.0e-300);
      },
      r_ts);
  /* A sign change of the normalized cross product also happens where the curve passes through p
   * itself; those are not tangent points. */
  r_ts.remove_if([&](double t) { return len2(c.eval(t) - p) < 1.0e-9 * std::max(c.length, 1.0); });
}

void BKE_sketch_curve_normal_points(const SketchCurve &c, const double2 &p, Vector<double> &r_ts)
{
  r_ts.clear();
  if (!c.valid()) {
    return;
  }
  if (c.type == SKETCH_CURVE_LINE) {
    const double t = curve_param_of_point(c, p, 0.0);
    if (t >= 0.0 && t <= 1.0) {
      r_ts.append(t);
    }
    return;
  }
  if (c.type == SKETCH_CURVE_CIRCLE) {
    const double2 d = p - c.c;
    if (len2(d) < 1.0e-12 * c.rx) {
      return;
    }
    const double base = std::atan2(d.y, d.x);
    for (const double t : {base, base + GEOM_PI}) {
      const double tt = curve_param_of_point(c, c.eval(t), 0.5 * (c.t0 + c.t1));
      if (c.on_span(tt, 0.0)) {
        r_ts.append(tt);
      }
    }
    return;
  }
  span_roots(
      c,
      [&](double t) {
        double2 q, d1, d2;
        c.derivs(t, q, d1, d2);
        return dot2(q - p, d1) / std::max(len2(d1), 1.0e-300);
      },
      r_ts);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Intersections
 * \{ */

/** Newton on A(ta) = B(tb). True when it lands within \a tol. */
static bool isect_newton(const SketchCurve &A, const SketchCurve &B, double &ta, double &tb, double tol)
{
  for (int it = 0; it < 40; it++) {
    double2 pa, da, a2, pb, db, b2;
    A.derivs(ta, pa, da, a2);
    B.derivs(tb, pb, db, b2);
    const double2 f = pa - pb;
    if (len2(f) < tol * 1.0e-6) {
      return true;
    }
    /* [da, -db] [dta, dtb]^T = -f */
    const double det = -da.x * db.y + db.x * da.y;
    if (std::fabs(det) < 1.0e-300) {
      break;
    }
    const double dta = (-f.x * -db.y - (-f.y) * -db.x) / det;
    const double dtb = (da.x * -f.y - da.y * -f.x) / det;
    /* Damp steps that leave the neighborhood: a near-tangent pair throws Newton far off. */
    double s = 1.0;
    const double move = len2(da * dta) + len2(db * dtb);
    const double cap = std::max(A.length, B.length) * 0.25;
    if (move > cap && move > 0.0) {
      s = cap / move;
    }
    ta += s * dta;
    tb += s * dtb;
  }
  return len2(A.eval(ta) - B.eval(tb)) < tol;
}

/** Alternating closest points from (ta, tb): a local minimum of the distance between curves. */
static double isect_closest_pair(const SketchCurve &A, const SketchCurve &B, double &ta, double &tb)
{
  for (int it = 0; it < 60; it++) {
    const double2 pa = A.eval(ta);
    const double ntb = closest_newton(B, pa, tb, tb - 1.0e3, tb + 1.0e3);
    const double2 pb = B.eval(ntb);
    const double nta = closest_newton(A, pb, ta, ta - 1.0e3, ta + 1.0e3);
    const bool done = std::fabs(nta - ta) < 1.0e-15 * std::max(1.0, std::fabs(ta)) &&
                      std::fabs(ntb - tb) < 1.0e-15 * std::max(1.0, std::fabs(tb));
    ta = nta;
    tb = ntb;
    if (done) {
      break;
    }
  }
  return len2(A.eval(ta) - B.eval(tb));
}

static void hits_add(Vector<SketchCurveHit> &hits, const SketchCurve &A, const SketchCurve &B, double ta, double tb, double merge)
{
  SketchCurveHit h;
  h.ta = ta;
  h.tb = tb;
  h.co = (A.eval(ta) + B.eval(tb)) * 0.5;
  for (SketchCurveHit &have : hits) {
    if (len2(have.co - h.co) <= merge) {
      return;
    }
  }
  h.tangent = std::fabs(cross2(A.tangent(ta), B.tangent(tb))) < 1.0e-5;
  hits.append(h);
}

static void isect_line_line(const SketchCurve &A, const SketchCurve &B, double tol, Vector<SketchCurveHit> &r_hits)
{
  const double2 da = A.b - A.a, db = B.b - B.a;
  const double den = cross2(da, db);
  const double la = len2(da), lb = len2(db);
  if (std::fabs(den) <= 1.0e-12 * la * lb) {
    /* Parallel: collinear lines overlap; the overlap's ends are the hits. */
    if (std::fabs(cross2(da, B.a - A.a)) / la > tol) {
      return;
    }
    for (const double2 &q : {B.a, B.b}) {
      const double ta = dot2(q - A.a, da) / (la * la);
      hits_add(r_hits, A, B, ta, dot2(q - B.a, db) / (lb * lb), tol);
    }
    for (const double2 &q : {A.a, A.b}) {
      const double ta = dot2(q - A.a, da) / (la * la);
      hits_add(r_hits, A, B, ta, dot2(q - B.a, db) / (lb * lb), tol);
    }
    for (SketchCurveHit &h : r_hits) {
      h.tangent = true;
    }
    return;
  }
  const double ta = cross2(B.a - A.a, db) / den;
  const double tb = cross2(B.a - A.a, da) / den;
  hits_add(r_hits, A, B, ta, tb, tol);
}

static void isect_line_circle(const SketchCurve &L, const SketchCurve &C, double tol, bool swap, Vector<SketchCurveHit> &r_hits)
{
  const double2 d = L.b - L.a, f = L.a - C.c;
  const double aa = dot2(d, d), bb = 2.0 * dot2(f, d), cc = dot2(f, f) - C.rx * C.rx;
  double disc = bb * bb - 4.0 * aa * cc;
  /* Tolerance on the distance of the line from the circle, turned into the discriminant. */
  const double dist = std::fabs(cross2(d, C.c - L.a)) / std::sqrt(aa);
  if (dist > C.rx + tol) {
    return;
  }
  if (disc < 0.0) {
    disc = 0.0;
  }
  const double root = std::sqrt(disc);
  const bool touch = dist > C.rx - tol;
  for (int k = 0; k < (touch ? 1 : 2); k++) {
    const double t = touch ? -bb / (2.0 * aa) : (-bb + (k == 0 ? -root : root)) / (2.0 * aa);
    const double2 p = L.a + d * t;
    const double tc = curve_param_of_point(C, p, 0.5 * (C.t0 + C.t1));
    if (swap) {
      hits_add(r_hits, C, L, tc, t, tol);
    }
    else {
      hits_add(r_hits, L, C, t, tc, tol);
    }
  }
}

static void isect_circle_circle(const SketchCurve &A, const SketchCurve &B, double tol, Vector<SketchCurveHit> &r_hits)
{
  const double2 dv = B.c - A.c;
  const double d = len2(dv);
  if (d <= tol) {
    if (std::fabs(A.rx - B.rx) > tol) {
      return;
    }
    /* One circle: arcs of it overlap; the ends of each on the other are the hits. */
    for (const SketchCurve *s : {&A, &B}) {
      if (s->closed()) {
        continue;
      }
      for (const double t : {s->t0, s->t1}) {
        const double2 p = s->eval(t);
        hits_add(r_hits, A, B, curve_param_of_point(A, p, 0.5 * (A.t0 + A.t1)),
                 curve_param_of_point(B, p, 0.5 * (B.t0 + B.t1)), tol);
      }
    }
    for (SketchCurveHit &h : r_hits) {
      h.tangent = true;
    }
    return;
  }
  if (d > A.rx + B.rx + tol || d < std::fabs(A.rx - B.rx) - tol) {
    return;
  }
  const double along = (d * d + A.rx * A.rx - B.rx * B.rx) / (2.0 * d);
  const double h2 = A.rx * A.rx - along * along;
  const double h = (h2 > 0.0) ? std::sqrt(h2) : 0.0;
  const double2 u = dv / d;
  const bool touch = h <= tol;
  for (int k = 0; k < (touch ? 1 : 2); k++) {
    const double side = (k == 0) ? 1.0 : -1.0;
    const double2 p = A.c + u * along + double2(-u.y, u.x) * (h * side);
    hits_add(r_hits, A, B, curve_param_of_point(A, p, 0.5 * (A.t0 + A.t1)),
             curve_param_of_point(B, p, 0.5 * (B.t0 + B.t1)), tol);
  }
}

/** A piece's parameter at u, as a parameter of its curve. */
static double piece_param(const SketchCurve &c, const SketchBezier &bz, double u)
{
  if (c.type == SKETCH_CURVE_SPLINE || c.type == SKETCH_CURVE_LINE) {
    return bz.ta + (bz.tb - bz.ta) * u;
  }
  return curve_param_of_point(c, bz.eval(u), bz.ta + (bz.tb - bz.ta) * u);
}

struct IsectCand {
  double ta, tb;
};

/** Subdivide two pieces while their control boxes overlap, collecting candidate pairs. */
static void isect_subdivide(const SketchCurve &A,
                            const SketchCurve &B,
                            const SketchBezier &pa,
                            const SketchBezier &pb,
                            double ua0,
                            double ua1,
                            double ub0,
                            double ub1,
                            double tol,
                            int depth,
                            const SketchBezier &oa,
                            const SketchBezier &ob,
                            Vector<IsectCand> &r_cands)
{
  if (r_cands.size() > 512) {
    return;
  }
  double2 amin, amax, bmin, bmax;
  piece_bounds(pa, amin, amax);
  piece_bounds(pb, bmin, bmax);
  if (amin.x > bmax.x + tol || bmin.x > amax.x + tol || amin.y > bmax.y + tol || bmin.y > amax.y + tol) {
    return;
  }
  const double fa = piece_flatness(pa), fb = piece_flatness(pb);
  const double sa = len2(amax - amin), sb = len2(bmax - bmin);
  if ((fa < tol * 0.01 && fb < tol * 0.01) || depth > 48 || (sa < tol && sb < tol)) {
    /* Both nearly straight: intersect the chords, or take the closest ends of them. */
    const double2 a0 = pa.p[0], a1 = pa.p[pa.degree], b0 = pb.p[0], b1 = pb.p[pb.degree];
    const double2 da = a1 - a0, db = b1 - b0;
    const double den = cross2(da, db);
    double s = 0.5, t = 0.5;
    if (std::fabs(den) > 1.0e-300) {
      s = std::clamp(cross2(b0 - a0, db) / den, 0.0, 1.0);
      t = std::clamp(cross2(b0 - a0, da) / den, 0.0, 1.0);
    }
    const double2 pa_s = a0 + da * s, pb_t = b0 + db * t;
    if (len2(pa_s - pb_t) > 4.0 * tol + fa + fb) {
      return;
    }
    const double ua = ua0 + (ua1 - ua0) * s, ub = ub0 + (ub1 - ub0) * t;
    r_cands.append({piece_param(A, oa, ua), piece_param(B, ob, ub)});
    return;
  }
  /* Split the larger piece. */
  SketchBezier l, r;
  if (sa >= sb) {
    piece_split(pa, 0.5, l, r);
    const double um = 0.5 * (ua0 + ua1);
    isect_subdivide(A, B, l, pb, ua0, um, ub0, ub1, tol, depth + 1, oa, ob, r_cands);
    isect_subdivide(A, B, r, pb, um, ua1, ub0, ub1, tol, depth + 1, oa, ob, r_cands);
  }
  else {
    piece_split(pb, 0.5, l, r);
    const double um = 0.5 * (ub0 + ub1);
    isect_subdivide(A, B, pa, l, ua0, ua1, ub0, um, tol, depth + 1, oa, ob, r_cands);
    isect_subdivide(A, B, pa, r, ua0, ua1, um, ub1, tol, depth + 1, oa, ob, r_cands);
  }
}

static double isect_extend_len(const SketchCurve &a, const SketchCurve &b)
{
  double2 lo, hi, lo2, hi2;
  BKE_sketch_curve_bounds(a, lo, hi);
  BKE_sketch_curve_bounds(b, lo2, hi2);
  return 4.0 * len2(math::max(hi, hi2) - math::min(lo, lo2)) + 1.0e-6;
}

/** Keep hits on both drawn spans (or extended curves) and sort them along the first curve. */
static void hits_filter(const SketchCurve &A, const SketchCurve &B, double tol, int flag, Vector<SketchCurveHit> &hits)
{
  hits.remove_if([&](const SketchCurveHit &h) {
    if (!(flag & SKETCH_ISECT_EXTEND_A) && !A.on_span(h.ta, tol)) {
      return true;
    }
    if (!(flag & SKETCH_ISECT_EXTEND_B) && !B.on_span(h.tb, tol)) {
      return true;
    }
    return false;
  });
  for (SketchCurveHit &h : hits) {
    /* Parameters on the drawn spans where the hits are there. */
    if (A.periodic && A.on_span(h.ta, tol)) {
      const double f = std::clamp(A.span_frac(h.ta), 0.0, 1.0);
      h.ta = A.at_frac(f);
    }
    if (B.periodic && B.on_span(h.tb, tol)) {
      const double f = std::clamp(B.span_frac(h.tb), 0.0, 1.0);
      h.tb = B.at_frac(f);
    }
  }
  std::sort(hits.begin(), hits.end(), [&](const SketchCurveHit &x, const SketchCurveHit &y) {
    return A.span_frac(x.ta) < A.span_frac(y.ta);
  });
}

void BKE_sketch_curve_intersect(const SketchCurve &A,
                                const SketchCurve &B,
                                double tol,
                                int flag,
                                Vector<SketchCurveHit> &r_hits)
{
  r_hits.clear();
  if (!A.valid() || !B.valid()) {
    return;
  }
  tol = std::max(tol, 1.0e-12);
  const int ta = A.type, tb = B.type;
  if (ta == SKETCH_CURVE_LINE && tb == SKETCH_CURVE_LINE) {
    isect_line_line(A, B, tol, r_hits);
  }
  else if (ta == SKETCH_CURVE_LINE && tb == SKETCH_CURVE_CIRCLE) {
    isect_line_circle(A, B, tol, false, r_hits);
  }
  else if (ta == SKETCH_CURVE_CIRCLE && tb == SKETCH_CURVE_LINE) {
    isect_line_circle(B, A, tol, true, r_hits);
  }
  else if (ta == SKETCH_CURVE_CIRCLE && tb == SKETCH_CURVE_CIRCLE) {
    isect_circle_circle(A, B, tol, r_hits);
  }
  else {
    const double ext = isect_extend_len(A, B);
    Vector<SketchBezier> pa, pb;
    BKE_sketch_curve_beziers(A, (flag & SKETCH_ISECT_EXTEND_A) ? ext : 0.0, pa);
    BKE_sketch_curve_beziers(B, (flag & SKETCH_ISECT_EXTEND_B) ? ext : 0.0, pb);
    Vector<IsectCand> cands;
    for (const SketchBezier &a : pa) {
      for (const SketchBezier &b : pb) {
        isect_subdivide(A, B, a, b, 0.0, 1.0, 0.0, 1.0, tol, 0, a, b, cands);
      }
    }
    const double merge = std::max(tol * 10.0, 1.0e-6 * std::min(A.length, B.length));
    for (IsectCand cand : cands) {
      double ua = cand.ta, ub = cand.tb;
      if (isect_newton(A, B, ua, ub, tol)) {
        hits_add(r_hits, A, B, ua, ub, merge);
        continue;
      }
      ua = cand.ta;
      ub = cand.tb;
      if (isect_closest_pair(A, B, ua, ub) < tol) {
        hits_add(r_hits, A, B, ua, ub, std::max(merge, std::sqrt(tol * std::min(A.length, B.length))));
      }
    }
  }
  hits_filter(A, B, tol, flag, r_hits);
}

void BKE_sketch_curve_self_intersect(const SketchCurve &c, double tol, Vector<SketchCurveHit> &r_hits)
{
  r_hits.clear();
  if (c.type != SKETCH_CURVE_SPLINE) {
    return;
  }
  Vector<SketchBezier> pieces;
  curve_span_pieces(c, pieces);
  /* Each piece split in two, so a loop inside one piece is found as well. */
  Vector<SketchBezier> halves;
  for (const SketchBezier &bz : pieces) {
    SketchBezier l, r;
    piece_split(bz, 0.5, l, r);
    halves.append(l);
    halves.append(r);
  }
  const int n = int(halves.size());
  const double gap = 1.0e-6 * std::max(std::fabs(c.t1 - c.t0), 1.0e-300);
  for (int i = 0; i < n; i++) {
    for (int j = i + 1; j < n; j++) {
      Vector<IsectCand> cands;
      isect_subdivide(c, c, halves[i], halves[j], 0.0, 1.0, 0.0, 1.0, tol, 0, halves[i], halves[j], cands);
      for (IsectCand cand : cands) {
        double ua = cand.ta, ub = cand.tb;
        if (!isect_newton(c, c, ua, ub, tol)) {
          continue;
        }
        if (std::fabs(ua - ub) < gap * 1.0e3) {
          continue;
        }
        /* The seam of a closed spline is not a crossing. */
        if (c.closed() && std::fabs(std::fabs(ua - ub) - c.period) < gap * 1.0e3) {
          continue;
        }
        if (ua > ub) {
          std::swap(ua, ub);
        }
        hits_add(r_hits, c, c, ua, ub, tol * 10.0);
      }
    }
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Self-test
 * \{ */

bool BKE_sketch_geom_selftest(char *err, size_t err_len)
{
  auto fail = [&](const char *what) {
    std::snprintf(err, err_len, "geom: %s", what);
    return false;
  };
  auto near = [](double a, double b, double eps) { return std::fabs(a - b) <= eps; };
  const double tol = 1.0e-7;

  SketchCurve line;
  line.type = SKETCH_CURVE_LINE;
  line.a = {-2.0, 0.5};
  line.b = {2.0, 0.5};
  line.t1 = 1.0;
  line.length = 4.0;

  SketchCurve circle;
  circle.type = SKETCH_CURVE_CIRCLE;
  circle.c = {0.0, 0.0};
  circle.rx = circle.ry = 1.0;
  circle.periodic = true;
  circle.period = GEOM_TAU;
  circle.t0 = 0.0;
  circle.t1 = GEOM_TAU;
  circle.length = GEOM_TAU;

  SketchCurve ellipse = circle;
  ellipse.type = SKETCH_CURVE_ELLIPSE;
  ellipse.rx = 2.0;
  ellipse.ry = 1.0;
  ellipse.rot = 0.3;
  ellipse.length = 9.69;

  Vector<SketchCurveHit> hits;
  BKE_sketch_curve_intersect(line, circle, tol, 0, hits);
  if (hits.size() != 2 || !near(hits[0].co.x, -std::sqrt(0.75), 1.0e-9) || !near(hits[0].co.y, 0.5, 1.0e-9)) {
    return fail("line x circle");
  }
  /* Line and ellipse: every hit is on both curves. */
  BKE_sketch_curve_intersect(line, ellipse, tol, 0, hits);
  if (hits.size() != 2) {
    return fail("line x ellipse count");
  }
  for (const SketchCurveHit &h : hits) {
    if (len2(ellipse.eval(h.tb) - h.co) > 1.0e-7 || !near(h.co.y, 0.5, 1.0e-7)) {
      return fail("line x ellipse point");
    }
  }
  /* Circle and ellipse cross four times. */
  SketchCurve circle2 = circle;
  circle2.rx = circle2.ry = 1.5;
  BKE_sketch_curve_intersect(circle2, ellipse, tol, 0, hits);
  if (hits.size() != 4) {
    return fail("circle x ellipse count");
  }
  for (const SketchCurveHit &h : hits) {
    if (!near(len2(h.co), 1.5, 1.0e-7) || len2(ellipse.eval(h.tb) - h.co) > 1.0e-7) {
      return fail("circle x ellipse point");
    }
  }
  /* A tangent line touches the circle once. */
  SketchCurve touch = line;
  touch.a = {-2.0, 1.0};
  touch.b = {2.0, 1.0};
  BKE_sketch_curve_intersect(touch, circle, tol, 0, hits);
  if (hits.size() != 1 || !hits[0].tangent) {
    return fail("tangent line x circle");
  }
  /* A cubic spline across the circle, and the same spline as a closed curve. */
  SketchCurve sp;
  sp.type = SKETCH_CURVE_SPLINE;
  sp.degree = 3;
  sp.cp = {{-2.0, -0.2}, {-0.7, 1.5}, {0.7, -1.5}, {2.0, 0.2}};
  sp.knots = {0, 0, 0, 0, 1, 1, 1, 1};
  sp.t0 = 0.0;
  sp.t1 = 1.0;
  sp.update();
  BKE_sketch_curve_intersect(sp, circle, tol, 0, hits);
  if (hits.size() != 2) {
    return fail("spline x circle count");
  }
  for (const SketchCurveHit &h : hits) {
    if (!near(len2(h.co), 1.0, 1.0e-7) || len2(sp.eval(h.ta) - h.co) > 1.0e-7) {
      return fail("spline x circle point");
    }
  }
  BKE_sketch_curve_intersect(sp, ellipse, tol, 0, hits);
  for (const SketchCurveHit &h : hits) {
    if (len2(sp.eval(h.ta) - ellipse.eval(h.tb)) > 1.0e-7) {
      return fail("spline x ellipse point");
    }
  }
  if (hits.size() < 2) {
    return fail("spline x ellipse count");
  }
  /* Extended: the spline's end polynomial reaches a far line. */
  SketchCurve far_line = line;
  far_line.a = {2.6, -5.0};
  far_line.b = {2.6, 5.0};
  BKE_sketch_curve_intersect(sp, far_line, tol, 0, hits);
  if (!hits.is_empty()) {
    return fail("spline should miss the far line");
  }
  BKE_sketch_curve_intersect(sp, far_line, tol, SKETCH_ISECT_EXTEND_A, hits);
  if (hits.size() != 1 || !near(hits[0].co.x, 2.6, 1.0e-7) || hits[0].ta <= 1.0) {
    return fail("extended spline x line");
  }
  /* Closest point and tangent points. */
  double t = 0.0;
  const double d = BKE_sketch_curve_closest(ellipse, {3.0, 0.0}, false, &t);
  {
    const double2 q = ellipse.eval(t);
    const double2 tg = ellipse.tangent(t);
    if (std::fabs(dot2(q - double2(3.0, 0.0), tg)) > 1.0e-9 || d > 1.5) {
      return fail("closest on ellipse");
    }
  }
  Vector<double> ts;
  BKE_sketch_curve_tangent_points(ellipse, {0.0, 4.0}, ts);
  if (ts.size() != 2) {
    return fail("tangent points of ellipse");
  }
  for (const double tt : ts) {
    if (std::fabs(cross2(ellipse.eval(tt) - double2(0.0, 4.0), ellipse.tangent(tt))) > 1.0e-9) {
      return fail("tangent point of ellipse");
    }
  }
  BKE_sketch_curve_normal_points(sp, {0.0, 3.0}, ts);
  if (ts.is_empty()) {
    return fail("normal points of spline");
  }
  for (const double tt : ts) {
    if (std::fabs(dot2(sp.eval(tt) - double2(0.0, 3.0), sp.tangent(tt))) > 1.0e-9) {
      return fail("normal point of spline");
    }
  }
  /* A clamped cubic with uneven knots: its pieces match direct de Boor evaluation. */
  {
    SketchCurve u;
    u.type = SKETCH_CURVE_SPLINE;
    u.degree = 3;
    u.cp = {{0, 0}, {1, 2}, {2, -1}, {3, 3}, {4, 0}, {5, 1}};
    u.knots = {0, 0, 0, 0, 0.1, 0.6, 1, 1, 1, 1};
    u.t1 = 1.0;
    u.update();
    const double2 a = u.eval(0.35);
    /* De Boor by hand at u = 0.35 (span 4). */
    double2 dpts[4] = {u.cp[1], u.cp[2], u.cp[3], u.cp[4]};
    const int k = 4, p = 3;
    for (int r = 1; r <= p; r++) {
      for (int j = p; j >= r; j--) {
        const int i = k - p + j;
        const double al = (0.35 - u.knots[i]) / (u.knots[i + p - r + 1] - u.knots[i]);
        dpts[j] = dpts[j - 1] * (1.0 - al) + dpts[j] * al;
      }
    }
    if (len2(a - dpts[3]) > 1.0e-12) {
      return fail("uneven knots");
    }
  }
  /* A closed cubic: periodic, so start and end meet with matching tangents. */
  {
    SketchCurve cl;
    cl.type = SKETCH_CURVE_SPLINE;
    cl.degree = 3;
    const int n = 5;
    for (int i = 0; i < n; i++) {
      cl.cp.append({std::cos(GEOM_TAU * i / n), std::sin(GEOM_TAU * i / n)});
    }
    for (int i = 0; i < 3; i++) {
      cl.cp.append(cl.cp[i]);
    }
    for (int i = 0; i < n + 2 * 3 + 1; i++) {
      cl.knots.append(double(i - 3) / double(n));
    }
    cl.periodic = true;
    cl.period = 1.0;
    cl.t0 = 0.0;
    cl.t1 = 1.0;
    cl.update();
    if (len2(cl.eval(0.0) - cl.eval(1.0 - 1.0e-12)) > 1.0e-9 ||
        len2(cl.tangent(0.0) - cl.tangent(1.0 - 1.0e-12)) > 1.0e-6)
    {
      return fail("closed spline seam");
    }
    BKE_sketch_curve_intersect(cl, line, tol, 0, hits);
    if (hits.size() != 2) {
      return fail("closed spline x line");
    }
  }
  /* A figure-eight crosses itself once. */
  {
    SketchCurve f8;
    f8.type = SKETCH_CURVE_SPLINE;
    f8.degree = 3;
    f8.cp = {{0, 0}, {2, 2}, {2, -2}, {-2, 2}, {-2, -2}, {0.1, 0.1}};
    f8.knots = {0, 0, 0, 0, 1.0 / 3.0, 2.0 / 3.0, 1, 1, 1, 1};
    f8.t1 = 1.0;
    f8.update();
    BKE_sketch_curve_self_intersect(f8, tol, hits);
    if (hits.is_empty()) {
      return fail("self intersection");
    }
    for (const SketchCurveHit &h : hits) {
      if (len2(f8.eval(h.ta) - f8.eval(h.tb)) > 1.0e-7) {
        return fail("self intersection point");
      }
    }
  }
  return true;
}

/** \} */

}  // namespace blender
