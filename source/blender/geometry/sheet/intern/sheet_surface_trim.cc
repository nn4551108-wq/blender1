/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "BKE_curve.hh"
#include "BKE_nurbs_fit.hh"
#include "BLI_listbase.hh"
#include "BLI_math_base.hh"
#include "BLI_math_base_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "DNA_curve_types.h"
#include "GEO_sheet_surface_trim.hh"
#include "MEM_guardedalloc.h"
#include <algorithm>
#include <cmath>
#include <cstring>
namespace blender::surface_trim {
/**
 * Curve parameters for exact samples of `nu`: every distinct knot in the domain, so
 * polyline vertices and C0 corners are samples, plus `per_span` steps inside each knot
 * span. Zero or less means #bke::nurbs_fit::dense_sample_count over the spans. Open
 * curves end on the last knot, cyclic curves stop before it.
 */
Vector<float> curve_sample_params(const Nurb *nu, int per_span)
{
  float umin, umax;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, nullptr, nullptr);
  const float eps = 1.0e-6f * max_ff(umax - umin, 1.0e-6f);
  Vector<float> breaks;
  breaks.append(umin);
  const int knots = KNOTSU(nu);
  for (int k = 0; k < knots; k++) {
    const float t = nu->knotsu[k];
    if (t > breaks.last() + eps && t < umax - eps) {
      breaks.append(t);
    }
  }
  breaks.append(umax);
  const int spans = int(breaks.size()) - 1;
  if (per_span <= 0) {
    per_span = (bke::nurbs_fit::dense_sample_count(spans) - 1) / spans;
  }
  per_span = max_ii(per_span, 1);
  Vector<float> params;
  for (int s = 0; s < spans; s++) {
    for (int j = 0; j < per_span; j++) {
      params.append(breaks[s] + (breaks[s + 1] - breaks[s]) * (float(j) / float(per_span)));
    }
  }
  if ((nu->flagu & CU_NURB_CYCLIC) == 0) {
    params.append(umax);
  }
  return params;
}

/** Points of the curve `nu` at `params`. A cyclic curve wraps its first `orderu - 1` points. */
Vector<float3> curve_eval_points(const Nurb *nu, const Span<float> params)
{
  const int cycl = (nu->flagu & CU_NURB_CYCLIC) ? nu->orderu - 1 : 0;
  Vector<BPoint> ext(nu->pntsu + cycl);
  for (int k = 0; k < ext.size(); k++) {
    ext[k] = nu->bp[k % nu->pntsu];
  }
  Vector<float3> pts;
  pts.reserve(params.size());
  for (const float u : params) {
    BPoint out;
    memset(&out, 0, sizeof(out));
    BKE_nurbs_curve_eval(u, nu->knotsu, int(ext.size()), nu->orderu, ext.data(), 1, 0, &out);
    pts.append(float3(out.vec[0], out.vec[1], out.vec[2]));
  }
  return pts;
}

/**
 * Samples of a UV curve (trim or curve on surface): the control points of a polyline,
 * else `resolu` (at least 4) steps per knot span.
 */
void uv_curve_samples(const Nurb *nu, Vector<float3> &pts)
{
  if (nu->bp == nullptr || nu->pntsu < 1) {
    return;
  }
  if (nu->orderu <= 2 || nu->knotsu == nullptr) {
    for (int i = 0; i < nu->pntsu; i++) {
      pts.append(float3(nu->bp[i].vec[0], nu->bp[i].vec[1], 0.0f));
    }
    return;
  }
  pts.extend(curve_eval_points(nu, curve_sample_params(nu, max_ii(nu->resolu, 4))));
}

/** True when every inner sample turns by more than the fit's corner angle (a polygon). */
bool uv_all_corners(const Span<float3> pts, const bool cyclic)
{
  const int n = int(pts.size());
  const float cos_limit = cosf(bke::nurbs_fit::default_corner_angle);
  for (int i = cyclic ? 0 : 1; i < (cyclic ? n : n - 1); i++) {
    const float3 d0 = pts[i] - pts[(i + n - 1) % n];
    const float3 d1 = pts[(i + 1) % n] - pts[i];
    const float l0 = len_v3(d0);
    const float l1 = len_v3(d1);
    if (l0 > 1.0e-12f && l1 > 1.0e-12f && dot_v3v3(d0, d1) / (l0 * l1) >= cos_limit) {
      return false;
    }
  }
  return true;
}

/**
 * Cubic fit of dense UV samples, within the tolerance of the unit UV domain. Sharp
 * samples stay exact C0 corners. Returns null when the samples are all corners (a
 * polygon such as a parameter band, which stays an exact order 2 polyline) or when
 * no fit follows them.
 */
Nurb *fit_uv_curve(const Span<float3> pts, const bool cyclic)
{
  namespace fit = bke::nurbs_fit;
  const int n = int(pts.size());
  if (n < 3 || uv_all_corners(pts, cyclic)) {
    return nullptr;
  }
  /* Loops spliced with the domain boundary, or closed by a chord, have long straight
   * edges between dense curve samples. Fill those edges (exact, they are straight) so
   * the fit cannot bow between two far samples. */
  const int edges = cyclic ? n : n - 1;
  Vector<float> lengths(edges);
  for (int i = 0; i < edges; i++) {
    lengths[i] = len_v3v3(pts[i], pts[(i + 1) % n]);
  }
  Vector<float> sorted = lengths;
  std::nth_element(sorted.begin(), sorted.begin() + edges / 2, sorted.end());
  const float spacing = sorted[edges / 2];
  const int max_fill = fit::dense_sample_count(1) - 1;
  Vector<float3> dense;
  for (int i = 0; i < n; i++) {
    dense.append(pts[i]);
    if (i == edges || spacing < 1.0e-6f || lengths[i] <= 2.0f * spacing) {
      continue;
    }
    const int steps = std::min(int(ceilf(lengths[i] / spacing)), max_fill);
    for (int j = 1; j < steps; j++) {
      dense.append(math::interpolate(pts[i], pts[(i + 1) % n], float(j) / float(steps)));
    }
  }
  fit::FitStats stats;
  return fit::fit_curve(dense,
                        cyclic,
                        {},
                        fit::default_order,
                        fit::tolerance_from_size(1.0f),
                        fit::max_fit_rows,
                        &stats);
}

/**
 * UV curve (trim loop or curve on surface) through the dense samples `pts`: the
 * #fit_uv_curve cubic, or the exact order 2 polyline when the samples are all corners
 * or the fit gives up. The fitted curve may carry custom knots, so no knot recompute
 * may follow.
 */
Nurb *uv_curve_nurb(const Span<float3> pts, const bool cyclic, const short resolu)
{
  Nurb *nu = fit_uv_curve(pts, cyclic);
  if (nu == nullptr) {
    nu = bke::nurbs_fit::polyline_curve(pts, cyclic);
    if (nu != nullptr) {
      nu->resolu = (resolu > 0) ? resolu : 8;
    }
  }
  return nu;
}

float uv_area(const Vector<UV2> &p)
{
  float a = 0.0f;
  const int n = int(p.size());
  for (int i = 0; i < n; i++) {
    const UV2 &q = p[(i + 1) % n];
    a += p[i].x * q.y - q.x * p[i].y;
  }
  return 0.5f * a;
}

void uv_orient_ccw(Vector<UV2> &p)
{
  if (uv_area(p) < 0.0f) {
    for (int i = 0, j = int(p.size()) - 1; i < j; i++, j--) {
      std::swap(p[i], p[j]);
    }
  }
}

bool uv_inside(const Vector<UV2> &p, float x, float y)
{
  bool in = false;
  const int n = int(p.size());
  for (int i = 0, j = n - 1; i < n; j = i++) {
    const bool hit = ((p[i].y > y) != (p[j].y > y)) &&
                     (x <
                      (p[j].x - p[i].x) * (y - p[i].y) / (p[j].y - p[i].y + 1.0e-20f) + p[i].x);
    if (hit) {
      in = !in;
    }
  }
  return in;
}

/** Cyclic trim curve through the dense, CCW UV loop `pts` (#uv_curve_nurb). */
Nurb *uv_loop_nurb(const Vector<UV2> &pts, short resolu)
{
  const int n = int(pts.size());
  if (n < 3) {
    return nullptr;
  }
  Vector<float3> co(n);
  for (int i = 0; i < n; i++) {
    co[i] = float3(pts[i].x, pts[i].y, 0.0f);
  }
  Nurb *nu = uv_curve_nurb(co, true, resolu);
  if (nu == nullptr) {
    return nullptr;
  }
  if (nu->knotsu == nullptr) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

bool sample_trim_uv(const NurbTrim *nt, Vector<UV2> &pts)
{
  pts.clear();
  for (Nurb &cnu_ref : listbase_typed<Nurb>(nt->nurb_list)) {
    Nurb *cnu = &cnu_ref;
    /* Cubic trims are sampled per knot span, so the merge, hole and inside tests see
     * the curve and its corners, not the control polygon. */
    Vector<float3> co;
    uv_curve_samples(cnu, co);
    for (const float3 &c : co) {
      pts.append(UV2{c.x, c.y});
    }
  }
  if (pts.size() >= 2 && len_v2v2(&pts.first().x, &pts.last().x) < 1.0e-4f) {
    pts.remove_last();
  }
  return pts.size() >= 3;
}

NurbTrim *exterior_trim(Nurb *nu)
{
  for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(nu->trims)) {
    NurbTrim *nt = &nt_ref;
    if (nt->type == CU_TRIM_EXTERIOR) {
      return nt;
    }
  }
  return nullptr;
}

Vector<UV2> uv_from_xy(const float *uv_xy, int count)
{
  Vector<UV2> pts;
  for (int i = 0; i < count; i++) {
    UV2 p{uv_xy[i * 2 + 0], uv_xy[i * 2 + 1]};
    if (!pts.is_empty() && len_v2v2(&pts.last().x, &p.x) < 1.0e-5f) {
      continue;
    }
    pts.append(p);
  }
  if (pts.size() >= 2 && len_v2v2(&pts.first().x, &pts.last().x) < 1.0e-4f) {
    pts.remove_last();
  }
  return pts;
}

void square_boundary(Vector<UV2> &b)
{
  b.clear();
  b.append({0.0f, 0.0f});
  b.append({1.0f, 0.0f});
  b.append({1.0f, 1.0f});
  b.append({0.0f, 1.0f});
}

void boundary_of(Nurb *nu, Vector<UV2> &b)
{
  NurbTrim *ext = exterior_trim(nu);
  if (ext == nullptr || !sample_trim_uv(ext, b)) {
    square_boundary(b);
  }
  uv_orient_ccw(b);
}

bool nearest_boundary(const Vector<UV2> &boundary, float x, float y, int &edge, float &t, UV2 &hit)
{
  const int n = int(boundary.size());
  float best = 1.0e20f;
  bool found = false;
  for (int i = 0; i < n; i++) {
    const UV2 &a = boundary[i];
    const UV2 &c = boundary[(i + 1) % n];
    float ab[2] = {c.x - a.x, c.y - a.y};
    const float len2 = ab[0] * ab[0] + ab[1] * ab[1];
    float tt = 0.0f;
    if (len2 > 1.0e-12f) {
      tt = clamp_f(((x - a.x) * ab[0] + (y - a.y) * ab[1]) / len2, 0.0f, 1.0f);
    }
    UV2 p{a.x + ab[0] * tt, a.y + ab[1] * tt};
    UV2 q{x, y};
    const float d = len_v2v2(&p.x, &q.x);
    if (d < best) {
      best = d;
      edge = i;
      t = tt;
      hit = p;
      found = true;
    }
  }
  return found;
}

void walk_boundary(const Vector<UV2> &boundary,
                   int edge_a,
                   float /*ta*/,
                   int edge_b,
                   float tb,
                   bool forward,
                   Vector<UV2> &out)
{
  const int n = int(boundary.size());
  int e = edge_a;
  for (int guard = 0; guard <= n + 1; guard++) {
    if (e == edge_b) {
      const UV2 &a = boundary[e];
      const UV2 &c = boundary[(e + 1) % n];
      UV2 p{a.x + (c.x - a.x) * tb, a.y + (c.y - a.y) * tb};
      out.append(p);
      return;
    }
    const int corner = forward ? ((e + 1) % n) : e;
    out.append(boundary[corner]);
    e = forward ? ((e + 1) % n) : ((e - 1 + n) % n);
  }
}

bool kept_loop(Nurb *nu,
               const float *open_xy,
               int count,
               const float test_uv[2],
               bool keep_containing,
               bool domain_boundary,
               float **r_xy,
               int *r_count,
               const char **r_err)
{
  Vector<UV2> open_curve = uv_from_xy(open_xy, count);
  Vector<UV2> boundary;
  if (domain_boundary) {
    square_boundary(boundary);
  }
  else {
    boundary_of(nu, boundary);
  }
  int ea = 0, eb = 0;
  float ta = 0.0f, tb = 0.0f;
  UV2 ha, hb;
  if (open_curve.size() < 2 ||
      !nearest_boundary(boundary, open_curve.first().x, open_curve.first().y, ea, ta, ha) ||
      !nearest_boundary(boundary, open_curve.last().x, open_curve.last().y, eb, tb, hb))
  {
    *r_err = "The contact curve does not meet the surface boundary";
    return false;
  }
  /* Keep the parameter-projected contact ends. Snapping them onto the boundary
   * (ha/hb) only closes the loop; it must not replace those samples. walk_boundary
   * starts at the end edge and writes the start projection when it arrives, so the
   * end projection has to be stored before that walk. */
  const UV2 raw_first = open_curve.first();
  const UV2 raw_last = open_curve.last();
  Vector<UV2> curve = open_curve;
  curve.first() = ha;
  curve.last() = hb;
  auto separated = [](const UV2 &a, const UV2 &b) { return len_v2v2(&a.x, &b.x) > 1.0e-5f; };
  auto build = [&](bool forward, Vector<UV2> &out) {
    out.clear();
    out.append(ha);
    if (separated(raw_first, ha)) {
      out.append(raw_first);
    }
    for (int i = 1; i + 1 < int(curve.size()); i++) {
      if (separated(curve[i], out.last())) {
        out.append(curve[i]);
      }
    }
    if (separated(raw_last, hb) && separated(raw_last, out.last())) {
      out.append(raw_last);
    }
    if (separated(hb, out.last())) {
      out.append(hb);
    }
    if (ea == eb && !forward) {
      /* Same boundary edge: one side is the short chord, the other walks the
       * whole boundary. The shared walk stops immediately when the edges match,
       * so it cannot build the long side. */
      const int n = int(boundary.size());
      int e = eb;
      for (int k = 0; k < n; k++) {
        if (separated(boundary[e], out.last())) {
          out.append(boundary[e]);
        }
        e = (e - 1 + n) % n;
      }
    }
    else {
      walk_boundary(boundary, eb, tb, ea, ta, forward, out);
    }
    uv_orient_ccw(out);
  };
  Vector<UV2> fwd, back;
  build(true, fwd);
  build(false, back);
  const bool in_fwd = uv_inside(fwd, test_uv[0], test_uv[1]);
  Vector<UV2> &kept = (in_fwd == keep_containing) ? fwd : back;
  if (kept.size() < 3) {
    *r_err = "Could not close the contact curve into a trim loop";
    return false;
  }
  *r_count = int(kept.size());
  *r_xy = MEM_malloc_arrayN<float>(size_t(kept.size()) * 2, __func__);
  for (int i = 0; i < int(kept.size()); i++) {
    (*r_xy)[i * 2 + 0] = kept[i].x;
    (*r_xy)[i * 2 + 1] = kept[i].y;
  }
  return true;
}
}  // namespace blender::surface_trim
