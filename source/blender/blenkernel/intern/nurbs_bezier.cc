/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <algorithm>
#include <cmath>

#include "BLI_math_vector.hh"
#include "BLI_span.hh"

#include "BKE_curve.hh"
#include "BKE_nurbs_bezier.hh"

#include "DNA_curve_types.h"

namespace blender::bke::nurbs_bezier {

namespace {

constexpr int max_degree = 9;

double knot_scale(const Span<double> knots)
{
  double scale = 1.0;
  for (const double k : knots) {
    scale = std::max(scale, std::abs(k));
  }
  return scale;
}

bool near_knot(const double a, const double b, const double scale)
{
  return std::abs(a - b) <= 1.0e-9 * scale;
}

int find_span(const int n, const int degree, const double u, const Span<double> knots)
{
  if (u >= knots[n + 1]) {
    return n;
  }
  if (u <= knots[degree]) {
    return degree;
  }
  int low = degree;
  int high = n + 1;
  int mid = (low + high) / 2;
  while (u < knots[mid] || u >= knots[mid + 1]) {
    if (u < knots[mid]) {
      high = mid;
    }
    else {
      low = mid;
    }
    mid = (low + high) / 2;
    if (mid <= low || mid >= high) {
      break;
    }
  }
  return mid;
}

int multiplicity(const Span<double> knots, const double u, const double scale)
{
  int count = 0;
  for (const double k : knots) {
    if (near_knot(k, u, scale)) {
      count++;
    }
  }
  return count;
}

/** Insert knot \a u once. Boehm, homogeneous control points. */
bool insert_knot(Vector<double> &knots,
                 Vector<double4> &points,
                 const int degree,
                 const double u,
                 const bool exact_knots = false)
{
  const int n = int(points.size()) - 1;
  const int p = degree;
  if (n < p || int(knots.size()) != n + p + 2) {
    return false;
  }
  const int k = find_span(n, p, u, knots);
  Vector<double4> next_p(points.size() + 1);
  Vector<double> next_u(knots.size() + 1);
  for (int i = 0; i <= k - p; i++) {
    next_p[i] = points[i];
  }
  for (int i = k - p + 1; i <= k; i++) {
    const double denom = knots[i + p] - knots[i];
    const double alpha = (exact_knots ? denom == 0.0 : std::abs(denom) < 1.0e-15) ?
                             0.0 :
                             (u - knots[i]) / denom;
    next_p[i] = points[i - 1] * (1.0 - alpha) + points[i] * alpha;
  }
  for (int i = k + 1; i <= n + 1; i++) {
    next_p[i] = points[i - 1];
  }
  for (int i = 0; i <= k; i++) {
    next_u[i] = knots[i];
  }
  next_u[k + 1] = u;
  for (int i = k + 2; i <= n + p + 2; i++) {
    next_u[i] = knots[i - 1];
  }
  points = std::move(next_p);
  knots = std::move(next_u);
  return true;
}

bool raise_multiplicity(Vector<double> &knots,
                        Vector<double4> &points,
                        const int degree,
                        const double u,
                        const int target,
                        const bool exact_knots = false)
{
  const double scale = exact_knots ? 0.0 : knot_scale(knots);
  for (int guard = 0; guard < degree + 2; guard++) {
    if (multiplicity(knots, u, scale) >= target) {
      return true;
    }
    if (!insert_knot(knots, points, degree, u, exact_knots)) {
      return false;
    }
  }
  return multiplicity(knots, u, scale) >= target;
}

using Segment = CurveSegment;

/**
 * \a points are the unique control points of one direction (Euclidean * weight).
 * A cyclic direction is unwrapped by repeating the first \a degree points; its knot vector is
 * already the unwrapped one #KNOTSU stores.
 */
bool decompose_curve(Vector<double4> points,
                     Vector<double> knots,
                     const int degree,
                     const bool cyclic,
                     Vector<Segment> &r_segs,
                     const bool exact_knots = false)
{
  r_segs.clear();
  if (degree < 1 || degree > max_degree || points.size() < degree + 1) {
    return false;
  }
  if (cyclic) {
    const int unique = int(points.size());
    for (int i = 0; i < degree; i++) {
      points.append(points[i]);
    }
    if (int(points.size()) != unique + degree) {
      return false;
    }
  }
  const int expect = int(points.size()) + degree + 1;
  if (int(knots.size()) != expect) {
    return false;
  }
  const double scale = exact_knots ? 0.0 : knot_scale(knots);
  const int n0 = int(points.size()) - 1;
  const double domain_lo = knots[degree];
  const double domain_hi = knots[n0 + 1];
  if (!(domain_hi > domain_lo)) {
    return false;
  }
  if (!raise_multiplicity(knots, points, degree, domain_lo, degree + 1, exact_knots) ||
      !raise_multiplicity(knots, points, degree, domain_hi, degree + 1, exact_knots))
  {
    return false;
  }
  Vector<double> internal;
  {
    const int n = int(points.size()) - 1;
    const double eps = 1.0e-9 * scale;
    for (int i = degree + 1; i <= n; i++) {
      const double u = knots[i];
      if (u <= domain_lo + eps || u >= domain_hi - eps) {
        continue;
      }
      if (internal.is_empty() || !near_knot(internal.last(), u, scale)) {
        internal.append(u);
      }
    }
  }
  for (const double u : internal) {
    if (!raise_multiplicity(knots, points, degree, u, degree, exact_knots)) {
      return false;
    }
  }

  const int n = int(points.size()) - 1;
  const int p = degree;
  const double eps = 1.0e-9 * scale;
  for (int i = p; i <= n; i++) {
    if (!(knots[i + 1] > knots[i] + eps)) {
      continue;
    }
    /* Spans that only touch the domain from the outside are the clamped end caps. */
    if (knots[i] < domain_lo - eps || knots[i + 1] > domain_hi + eps) {
      continue;
    }
    Segment seg;
    seg.t0 = knots[i];
    seg.t1 = knots[i + 1];
    seg.cp.resize(p + 1);
    for (int k = 0; k <= p; k++) {
      seg.cp[k] = points[i - p + k];
    }
    r_segs.append(std::move(seg));
  }
  return !r_segs.is_empty();
}

void bezier_deriv(const Span<double4> cp,
                  const int degree,
                  const double t,
                  double4 &r_p,
                  double4 &r_d1,
                  double4 &r_d2)
{
  double4 pyr[max_degree + 1];
  for (int i = 0; i <= degree; i++) {
    pyr[i] = cp[i];
  }
  double4 lv1a(0.0), lv1b(0.0), lv2a(0.0), lv2b(0.0), lv2c(0.0);
  bool have1 = false;
  bool have2 = false;
  for (int r = 1; r <= degree; r++) {
    if (degree >= 2 && r == degree - 1) {
      lv2a = pyr[0];
      lv2b = pyr[1];
      lv2c = pyr[2];
      have2 = true;
    }
    if (r == degree) {
      lv1a = pyr[0];
      lv1b = pyr[1];
      have1 = true;
    }
    const double s = 1.0 - t;
    for (int i = 0; i <= degree - r; i++) {
      pyr[i] = pyr[i] * s + pyr[i + 1] * t;
    }
  }
  r_p = pyr[0];
  r_d1 = have1 ? (lv1b - lv1a) * double(degree) : double4(0.0);
  r_d2 = have2 ? (lv2c - lv2b * 2.0 + lv2a) * double(degree * (degree - 1)) : double4(0.0);
}

double wrap_param(double t, const double lo, const double hi, const bool cyclic)
{
  if (!(hi > lo)) {
    return lo;
  }
  if (!cyclic) {
    return std::clamp(t, lo, hi);
  }
  const double span = hi - lo;
  double x = std::fmod(t - lo, span);
  if (x < 0.0) {
    x += span;
  }
  /* fmod can land on the end, which is the same point as the start. */
  if (x >= span) {
    x = 0.0;
  }
  return lo + x;
}

float3 to_float3(const double3 &v)
{
  return float3(float(v.x), float(v.y), float(v.z));
}

/** Homogeneous H and dH/du, dH/dv already in knot units, to the rational point. */
void rationalize(const double4 &H,
                 const double4 &Hu,
                 const double4 &Hv,
                 const double4 &Huu,
                 const double4 &Huv,
                 const double4 &Hvv,
                 Eval &r)
{
  if (!(std::abs(H.w) > 1.0e-14) || !std::isfinite(H.w)) {
    r.ok = false;
    return;
  }
  const double inv = 1.0 / H.w;
  const double3 C = double3(H.x, H.y, H.z) * inv;
  const double3 Cu = (double3(Hu.x, Hu.y, Hu.z) - C * Hu.w) * inv;
  const double3 Cv = (double3(Hv.x, Hv.y, Hv.z) - C * Hv.w) * inv;
  const double3 Cuu = (double3(Huu.x, Huu.y, Huu.z) - Cu * (2.0 * Hu.w) - C * Huu.w) * inv;
  const double3 Cuv = (double3(Huv.x, Huv.y, Huv.z) - Cu * Hv.w - Cv * Hu.w - C * Huv.w) * inv;
  const double3 Cvv = (double3(Hvv.x, Hvv.y, Hvv.z) - Cv * (2.0 * Hv.w) - C * Hvv.w) * inv;
  const double3 nraw = math::cross(Cu, Cv);
  const double nlen = math::length(nraw);
  if (!(nlen > 1.0e-14) || !std::isfinite(C.x) || !std::isfinite(Cu.x) || !std::isfinite(Cuu.x)) {
    r.ok = false;
    return;
  }
  r.p = to_float3(C);
  r.du = to_float3(Cu);
  r.dv = to_float3(Cv);
  r.duu = to_float3(Cuu);
  r.duv = to_float3(Cuv);
  r.dvv = to_float3(Cvv);
  r.n = to_float3(nraw / nlen);
  r.ok = true;
}

int find_patch(const Surface &surf, double u, double v)
{
  u = wrap_param(u, surf.u0, surf.u1, surf.cyclic_u);
  v = wrap_param(v, surf.v0, surf.v1, surf.cyclic_v);
  int iu = surf.spans_u - 1;
  for (int i = 0; i < surf.spans_u; i++) {
    const Patch &patch = surf.patches[i * surf.spans_v];
    if (u < patch.u1 || i == surf.spans_u - 1) {
      iu = i;
      break;
    }
  }
  int iv = surf.spans_v - 1;
  for (int j = 0; j < surf.spans_v; j++) {
    const Patch &patch = surf.patches[iu * surf.spans_v + j];
    if (v < patch.v1 || j == surf.spans_v - 1) {
      iv = j;
      break;
    }
  }
  return iu * surf.spans_v + iv;
}

}  // namespace

bool build_curve(const Nurb &nu, Vector<CurveSegment> &r_segments)
{
  r_segments.clear();
  const int degree = nu.orderu - 1;
  if (nu.type != CU_NURBS || !nu.bp || !nu.knotsu || nu.pntsv > 1 || degree < 1 ||
      degree > max_degree || nu.pntsu < nu.orderu)
  {
    return false;
  }
  Vector<double4> points(nu.pntsu);
  for (const int i : points.index_range()) {
    const BPoint &bp = nu.bp[i];
    const double w = bp.vec[3];
    if (!(w > 0.0) || !std::isfinite(w)) {
      return false;
    }
    for (int axis = 0; axis < 3; axis++) {
      if (!std::isfinite(bp.vec[axis])) {
        return false;
      }
    }
    points[i] = double4(double3(bp.vec) * w, w);
  }
  Vector<double> knots(KNOTSU(&nu));
  const double lo = nu.knotsu[degree];
  const double hi = nu.knotsu[KNOTSU(&nu) - nu.orderu];
  if (!(hi > lo)) {
    return false;
  }
  int run = 0;
  for (const int i : knots.index_range()) {
    knots[i] = nu.knotsu[i];
    if (!std::isfinite(knots[i]) || (i > 0 && knots[i] < knots[i - 1])) {
      return false;
    }
    run = i > 0 && knots[i] == knots[i - 1] ? run + 1 : 1;
    /* A discontinuous spline has unattained one-sided limits at a knot. Require separate
     * splines rather than returning a parameter that evaluates on the other component. */
    if (knots[i] > lo && knots[i] < hi && run > degree) {
      return false;
    }
  }
  Vector<CurveSegment> segments;
  if (!decompose_curve(std::move(points),
                       std::move(knots),
                       degree,
                       (nu.flagu & CU_NURB_CYCLIC) != 0,
                       segments,
                       true))
  {
    return false;
  }
  r_segments = std::move(segments);
  return true;
}

bool build(const Nurb &nu, Surface &r_surf)
{
  r_surf = Surface{};
  if (nu.type != CU_NURBS || nu.bp == nullptr || nu.knotsu == nullptr || nu.knotsv == nullptr ||
      nu.pntsu < 2 || nu.pntsv < 2 || nu.orderu < 2 || nu.orderv < 2 ||
      nu.orderu > NURBS_MAX_ORDER || nu.orderv > NURBS_MAX_ORDER)
  {
    return false;
  }
  const int degree_u = nu.orderu - 1;
  const int degree_v = nu.orderv - 1;
  if (degree_u > max_degree || degree_v > max_degree) {
    return false;
  }
  const bool cyclic_u = (nu.flagu & CU_NURB_CYCLIC) != 0;
  const bool cyclic_v = (nu.flagv & CU_NURB_CYCLIC) != 0;
  float umin = 0.0f, umax = 0.0f, vmin = 0.0f, vmax = 0.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(&nu), &umin, &umax, &vmin, &vmax);
  if (!(umax > umin) || !(vmax > vmin)) {
    return false;
  }

  Vector<Vector<Segment>> rows;
  rows.reserve(nu.pntsv);
  for (int row = 0; row < nu.pntsv; row++) {
    Vector<double4> points(nu.pntsu);
    for (int col = 0; col < nu.pntsu; col++) {
      const BPoint &bp = nu.bp[row * nu.pntsu + col];
      const double w = double(bp.vec[3]);
      points[col] = double4(double(bp.vec[0]) * w, double(bp.vec[1]) * w, double(bp.vec[2]) * w, w);
    }
    Vector<double> knots(KNOTSU(&nu));
    for (int i = 0; i < KNOTSU(&nu); i++) {
      knots[i] = double(nu.knotsu[i]);
    }
    Vector<Segment> segs;
    if (!decompose_curve(std::move(points), std::move(knots), degree_u, cyclic_u, segs)) {
      return false;
    }
    if (!rows.is_empty() && segs.size() != rows[0].size()) {
      return false;
    }
    rows.append(std::move(segs));
  }
  if (rows.is_empty()) {
    return false;
  }
  const int spans_u = int(rows[0].size());
  /* Decompose one column of every U-segment to learn the V spans, then fill every column. */
  Vector<Segment> vref;
  {
    Vector<double4> column(nu.pntsv);
    for (int row = 0; row < nu.pntsv; row++) {
      column[row] = rows[row][0].cp[0];
    }
    Vector<double> knots(KNOTSV(&nu));
    for (int i = 0; i < KNOTSV(&nu); i++) {
      knots[i] = double(nu.knotsv[i]);
    }
    if (!decompose_curve(std::move(column), std::move(knots), degree_v, cyclic_v, vref)) {
      return false;
    }
  }
  const int spans_v = int(vref.size());
  if (spans_u > 128 || spans_v > 128) {
    return false;
  }
  const int nu_cp = degree_u + 1;
  const int nv_cp = degree_v + 1;
  const int64_t patch_count = int64_t(spans_u) * int64_t(spans_v);
  if (patch_count <= 0 || patch_count > 16384) {
    return false;
  }
  if (patch_count * nu_cp * nv_cp > 2000000) {
    return false;
  }

  r_surf.ok = true;
  r_surf.cyclic_u = cyclic_u;
  r_surf.cyclic_v = cyclic_v;
  r_surf.spans_u = spans_u;
  r_surf.spans_v = spans_v;
  r_surf.u0 = double(umin);
  r_surf.u1 = double(umax);
  r_surf.v0 = double(vmin);
  r_surf.v1 = double(vmax);
  r_surf.patches.resize(int(patch_count));
  r_surf.cp.resize(int(patch_count) * nu_cp * nv_cp);

  const double scale_u = std::max(std::abs(r_surf.u1), 1.0);
  const double scale_v = std::max(std::abs(r_surf.v1), 1.0);
  for (int iu = 0; iu < spans_u; iu++) {
    for (int iv = 0; iv < spans_v; iv++) {
      Patch &patch = r_surf.patches[iu * spans_v + iv];
      patch.u0 = rows[0][iu].t0;
      patch.u1 = rows[0][iu].t1;
      patch.v0 = vref[iv].t0;
      patch.v1 = vref[iv].t1;
      patch.degree_u = degree_u;
      patch.degree_v = degree_v;
      patch.cp_offset = (iu * spans_v + iv) * nu_cp * nv_cp;
      if (!(patch.u1 > patch.u0) || !(patch.v1 > patch.v0)) {
        r_surf.ok = false;
        return false;
      }
    }
  }

  for (int iu = 0; iu < spans_u; iu++) {
    for (int a = 0; a < nu_cp; a++) {
      Vector<double4> column(nu.pntsv);
      for (int row = 0; row < nu.pntsv; row++) {
        if (int(rows[row][iu].cp.size()) != nu_cp) {
          r_surf.ok = false;
          return false;
        }
        if (!near_knot(rows[row][iu].t0, rows[0][iu].t0, scale_u) ||
            !near_knot(rows[row][iu].t1, rows[0][iu].t1, scale_u))
        {
          r_surf.ok = false;
          return false;
        }
        column[row] = rows[row][iu].cp[a];
      }
      Vector<double> knots(KNOTSV(&nu));
      for (int i = 0; i < KNOTSV(&nu); i++) {
        knots[i] = double(nu.knotsv[i]);
      }
      Vector<Segment> vsegs;
      if (!decompose_curve(std::move(column), std::move(knots), degree_v, cyclic_v, vsegs) ||
          int(vsegs.size()) != spans_v)
      {
        r_surf.ok = false;
        return false;
      }
      for (int iv = 0; iv < spans_v; iv++) {
        if (!near_knot(vsegs[iv].t0, vref[iv].t0, scale_v) ||
            !near_knot(vsegs[iv].t1, vref[iv].t1, scale_v) || int(vsegs[iv].cp.size()) != nv_cp)
        {
          r_surf.ok = false;
          return false;
        }
        const Patch &patch = r_surf.patches[iu * spans_v + iv];
        for (int b = 0; b < nv_cp; b++) {
          r_surf.cp[patch.cp_offset + b * nu_cp + a] = vsegs[iv].cp[b];
        }
      }
    }
  }
  return true;
}

Eval evaluate(const Surface &surf, const double u, const double v)
{
  Eval r{};
  if (!surf.ok || surf.patches.is_empty()) {
    return r;
  }
  const int index = find_patch(surf, u, v);
  const Patch &patch = surf.patches[index];
  const double su = patch.u1 - patch.u0;
  const double sv = patch.v1 - patch.v0;
  if (!(su > 0.0) || !(sv > 0.0)) {
    return r;
  }
  const double uu = wrap_param(u, surf.u0, surf.u1, surf.cyclic_u);
  const double vv = wrap_param(v, surf.v0, surf.v1, surf.cyclic_v);
  const double lu = std::clamp((uu - patch.u0) / su, 0.0, 1.0);
  const double lv = std::clamp((vv - patch.v0) / sv, 0.0, 1.0);
  const int nu_cp = patch.degree_u + 1;
  const int nv_cp = patch.degree_v + 1;

  double4 along_p[max_degree + 1];
  double4 along_du[max_degree + 1];
  double4 along_duu[max_degree + 1];
  for (int b = 0; b < nv_cp; b++) {
    double4 row[max_degree + 1];
    for (int a = 0; a < nu_cp; a++) {
      row[a] = surf.cp[patch.cp_offset + b * nu_cp + a];
    }
    double4 p, d1, d2;
    bezier_deriv(Span<double4>(row, nu_cp), patch.degree_u, lu, p, d1, d2);
    along_p[b] = p;
    along_du[b] = d1;
    along_duu[b] = d2;
  }
  double4 H, Hv, Hvv, Hu, Huv, Huu_unused, Huu, unused1, unused2;
  bezier_deriv(Span<double4>(along_p, nv_cp), patch.degree_v, lv, H, Hv, Hvv);
  bezier_deriv(Span<double4>(along_du, nv_cp), patch.degree_v, lv, Hu, Huv, Huu_unused);
  bezier_deriv(Span<double4>(along_duu, nv_cp), patch.degree_v, lv, Huu, unused1, unused2);
  /* Local parameter t = (u - u0) / span, so d/du = d/dt / span. */
  const double inv_u = 1.0 / su;
  const double inv_v = 1.0 / sv;
  Hu = Hu * inv_u;
  Huu = Huu * (inv_u * inv_u);
  Hv = Hv * inv_v;
  Hvv = Hvv * (inv_v * inv_v);
  Huv = Huv * (inv_u * inv_v);
  rationalize(H, Hu, Hv, Huu, Huv, Hvv, r);
  return r;
}

}  // namespace blender::bke::nurbs_bezier
