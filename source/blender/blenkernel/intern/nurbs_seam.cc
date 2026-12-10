/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <algorithm>
#include <cfloat>
#include <cmath>

#include "DNA_curve_types.h"

#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_vector.hh"

#include "BKE_curve.hh"
#include "BKE_nurbs_deriv.hh"
#include "BKE_nurbs_quality.hh"
#include "BKE_nurbs_seam.hh"

namespace blender::bke::nurbs_seam {

using D3 = nurbs_deriv::Deriv3<double>;

/** One side of a seam, ready to evaluate in world space. */
struct Surf {
  const Nurb *nu = nullptr;
  double4x4 m = double4x4::identity();
  double3x3 lin = double3x3::identity();
  double lo[2] = {0.0, 0.0};
  double hi[2] = {1.0, 1.0};
  bool cyclic[2] = {false, false};
  /** The distinct interior knots of each direction. */
  Vector<double> knots[2];

  double period(const int dir) const
  {
    return hi[dir] - lo[dir];
  }
};

static void interior_knots(const float *knots,
                           const int count,
                           const double lo,
                           const double hi,
                           Vector<double> &r_knots)
{
  r_knots.clear();
  const double eps = (hi - lo) * 1.0e-6;
  for (int i = 0; i < count; i++) {
    const double k = knots[i];
    if (k > lo + eps && k < hi - eps && (r_knots.is_empty() || k > r_knots.last() + eps)) {
      r_knots.append(k);
    }
  }
}

static bool surf_init(const Side &side, Surf &s)
{
  const Nurb *nu = side.nu;
  if (nu == nullptr || nu->bp == nullptr || nu->knotsu == nullptr || nu->knotsv == nullptr ||
      nu->pntsu < 2 || nu->pntsv < 2)
  {
    return false;
  }
  s.nu = nu;
  s.m = side.to_world;
  s.lin = double3x3(side.to_world);
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  s.lo[0] = umin;
  s.hi[0] = umax;
  s.lo[1] = vmin;
  s.hi[1] = vmax;
  s.cyclic[0] = (nu->flagu & CU_NURB_CYCLIC) != 0;
  s.cyclic[1] = (nu->flagv & CU_NURB_CYCLIC) != 0;
  if (!(s.hi[0] > s.lo[0]) || !(s.hi[1] > s.lo[1])) {
    return false;
  }
  interior_knots(nu->knotsu, KNOTSU(nu), s.lo[0], s.hi[0], s.knots[0]);
  interior_knots(nu->knotsv, KNOTSV(nu), s.lo[1], s.hi[1], s.knots[1]);
  return true;
}

/** A parameter in the domain: wrapped in a cyclic direction, clamped in an open one. */
static double domain_param(const Surf &s, const int dir, const double x)
{
  if (s.cyclic[dir]) {
    const double p = s.period(dir);
    double t = std::fmod(x - s.lo[dir], p);
    if (t < 0.0) {
      t += p;
    }
    return s.lo[dir] + t;
  }
  return std::clamp(x, s.lo[dir], s.hi[dir]);
}

/** Point and derivatives at \a uv in world space; an affine map keeps the derivatives exact. */
static bool surf_eval(const Surf &s, const double2 &uv, D3 &d)
{
  D3 l;
  if (!nurbs_deriv::eval_surface<double>(
          s.nu, domain_param(s, 0, uv.x), domain_param(s, 1, uv.y), l))
  {
    return false;
  }
  d.point = math::transform_point(s.m, l.point);
  d.du = s.lin * l.du;
  d.dv = s.lin * l.dv;
  d.duu = s.lin * l.duu;
  d.duv = s.lin * l.duv;
  d.dvv = s.lin * l.dvv;
  d.duuu = s.lin * l.duuu;
  d.duuv = s.lin * l.duuv;
  d.duvv = s.lin * l.duvv;
  d.dvvv = s.lin * l.dvvv;
  return std::isfinite(d.point.x) && std::isfinite(d.point.y) && std::isfinite(d.point.z);
}

/** Keep \a uv where the projection may move it: open directions stay in the domain. */
static void clamp_open(const Surf &s, double2 &uv)
{
  for (int dir = 0; dir < 2; dir++) {
    if (!s.cyclic[dir]) {
      uv[dir] = std::clamp(uv[dir], s.lo[dir], s.hi[dir]);
    }
  }
}

/**
 * Closest point of \a s to \a p, by Newton on the squared distance (Gauss-Newton where its
 * Hessian is not positive), from \a uv or from a grid. Cyclic parameters stay unwrapped, so a
 * march along a seam stays continuous. \return The distance, DBL_MAX on failure.
 */
static double surf_project(const Surf &s, const double3 &p, double2 &uv, const bool from_grid)
{
  D3 d;
  if (from_grid) {
    constexpr int grid = 16;
    double best = DBL_MAX;
    for (int j = 0; j < grid; j++) {
      for (int i = 0; i < grid; i++) {
        const double2 g(s.lo[0] + s.period(0) * double(i) / double(grid - 1),
                        s.lo[1] + s.period(1) * double(j) / double(grid - 1));
        if (surf_eval(s, g, d) && math::distance_squared(d.point, p) < best) {
          best = math::distance_squared(d.point, p);
          uv = g;
        }
      }
    }
    if (best == DBL_MAX) {
      return DBL_MAX;
    }
  }
  clamp_open(s, uv);
  if (!surf_eval(s, uv, d)) {
    return DBL_MAX;
  }
  double dist2 = math::distance_squared(d.point, p);
  for (int iter = 0; iter < 40; iter++) {
    const double3 r = d.point - p;
    const double gu = math::dot(r, d.du), gv = math::dot(r, d.dv);
    double a = math::dot(d.du, d.du) + math::dot(r, d.duu);
    double b = math::dot(d.du, d.dv) + math::dot(r, d.duv);
    double c = math::dot(d.dv, d.dv) + math::dot(r, d.dvv);
    double det = a * c - b * b;
    if (!(a > 0.0) || !(det > 0.0)) {
      a = math::dot(d.du, d.du);
      b = math::dot(d.du, d.dv);
      c = math::dot(d.dv, d.dv);
      det = a * c - b * b;
    }
    if (!(det > 1.0e-300)) {
      break;
    }
    double2 step(-(gu * c - gv * b) / det, -(a * gv - b * gu) / det);
    /* No step longer than a quarter of the domain; halve it until the distance drops. */
    const double lim = 0.25 * std::max(s.period(0), s.period(1));
    const double step_len = math::length(step);
    if (step_len > lim) {
      step *= lim / step_len;
    }
    bool moved = false;
    for (int halve = 0; halve < 12; halve++) {
      double2 next = uv + step;
      clamp_open(s, next);
      D3 dn;
      if (surf_eval(s, next, dn) && math::distance_squared(dn.point, p) <= dist2) {
        moved = (next != uv);
        uv = next;
        d = dn;
        dist2 = math::distance_squared(dn.point, p);
        break;
      }
      step *= 0.5;
    }
    if (!moved ||
        std::abs(step.x) / s.period(0) + std::abs(step.y) / s.period(1) < 1.0e-15)
    {
      break;
    }
  }
  return std::sqrt(dist2);
}

/**
 * Normal curvature at \a d along unit tangent direction \a w, and the rate of the curvature of
 * the section by the plane of \a n and \a w, by arc length along \a w. With c(s) = S(u(s), v(s))
 * that section: c'' = k n, so the tangential part of S_uu u'^2 + 2 S_uv u'v' + S_vv v'^2 fixes
 * (u'', v''), and dk/ds = c''' . n, to which (u''', v''') add nothing.
 */
static bool section(const D3 &d, const double3 &n, const double3 &w, double &r_kappa, double &r_rate)
{
  const double E = math::dot(d.du, d.du), F = math::dot(d.du, d.dv), G = math::dot(d.dv, d.dv);
  const double det = E * G - F * F;
  if (!(det > 1.0e-24 * E * G) || !(det > 0.0)) {
    return false;
  }
  const double bu = math::dot(w, d.du), bv = math::dot(w, d.dv);
  double up = (bu * G - bv * F) / det;
  double vp = (E * bv - F * bu) / det;
  const double tlen = math::length(d.du * up + d.dv * vp);
  if (!(tlen > 0.0)) {
    return false;
  }
  up /= tlen;
  vp /= tlen;
  const double3 q2 = d.duu * (up * up) + d.duv * (2.0 * up * vp) + d.dvv * (vp * vp);
  r_kappa = math::dot(q2, n);
  const double cu = -math::dot(q2, d.du), cv = -math::dot(q2, d.dv);
  const double upp = (cu * G - cv * F) / det;
  const double vpp = (E * cv - F * cu) / det;
  const double3 q3 = d.duuu * (up * up * up) + d.duuv * (3.0 * up * up * vp) +
                     d.duvv * (3.0 * up * vp * vp) + d.dvvv * (vp * vp * vp);
  const double3 mixed = (d.duu * (up * upp) + d.duv * (up * vpp + upp * vp) + d.dvv * (vp * vpp)) *
                        3.0;
  r_rate = math::dot(q3 + mixed, n);
  return std::isfinite(r_kappa) && std::isfinite(r_rate);
}

/** One place along the seam and what it measured there; -1 where a measure could not be taken. */
struct Sample {
  double f = 0.0;
  double v[4] = {-1.0, -1.0, -1.0, -1.0};
  double3 co = double3(0.0);
};

/** The path, with arc-length fractions along it on the first side. */
struct Path {
  Vector<UVPair> uv;
  Vector<double> f;
  double length = 0.0;
};

/** Shift each cyclic parameter by whole periods so it is within half of one of the last. */
static void unwrap(const Surf &s, Vector<UVPair> &path, const bool side_b)
{
  for (int dir = 0; dir < 2; dir++) {
    if (!s.cyclic[dir]) {
      continue;
    }
    const double p = s.period(dir);
    for (int i = 1; i < path.size(); i++) {
      double &x = side_b ? path[i].b[dir] : path[i].a[dir];
      const double prev = side_b ? path[i - 1].b[dir] : path[i - 1].a[dir];
      x -= p * std::round((x - prev) / p);
    }
  }
}

/** The arc-length fractions of `r.uv`, measured on the first side. */
static bool path_init(const Surf &sa, Path &r)
{
  r.f = Vector<double>(r.uv.size(), 0.0);
  D3 d;
  double3 last(0.0);
  for (int i = 0; i < r.uv.size(); i++) {
    if (!surf_eval(sa, r.uv[i].a, d)) {
      return false;
    }
    if (i > 0) {
      r.f[i] = r.f[i - 1] + math::distance(last, d.point);
    }
    last = d.point;
  }
  r.length = r.f.last();
  if (!(r.length > 0.0)) {
    return false;
  }
  for (double &f : r.f) {
    f /= r.length;
  }
  return true;
}

/** The segment of \a path at fraction \a f and where in it. */
static int path_locate(const Path &path, const double f, double &r_t)
{
  const int n = int(path.f.size());
  int i = int(std::upper_bound(path.f.begin(), path.f.end(), f) - path.f.begin()) - 1;
  i = std::clamp(i, 0, n - 2);
  const double span = path.f[i + 1] - path.f[i];
  r_t = span > 0.0 ? std::clamp((f - path.f[i]) / span, 0.0, 1.0) : 0.0;
  return i;
}

static double3 seam_tangent(const Path &path, const int seg, const D3 &da)
{
  /* The direction of the first side's parameter path, here or at the next segment that moves. */
  for (int k = 0; k < path.uv.size(); k++) {
    for (const int s : {seg + k, seg - k}) {
      if (s < 0 || s + 1 >= path.uv.size()) {
        continue;
      }
      const double2 duv = path.uv[s + 1].a - path.uv[s].a;
      const double3 t = da.du * duv.x + da.dv * duv.y;
      if (math::length_squared(t) > 0.0) {
        return math::normalize(t);
      }
    }
  }
  return double3(0.0);
}

static void measure_at(const Surf &sa, const Surf &sb, const Path &path, Sample &smp)
{
  double t = 0.0;
  const int seg = path_locate(path, smp.f, t);
  const double2 uva = math::interpolate(path.uv[seg].a, path.uv[seg + 1].a, t);
  double2 uvb = math::interpolate(path.uv[seg].b, path.uv[seg + 1].b, t);
  D3 da, db;
  if (!surf_eval(sa, uva, da)) {
    return;
  }
  const double dist = surf_project(sb, da.point, uvb, false);
  if (dist == DBL_MAX || !surf_eval(sb, uvb, db)) {
    return;
  }
  smp.co = da.point;
  smp.v[0] = dist;
  double3 na = math::cross(da.du, da.dv), nb = math::cross(db.du, db.dv);
  if (!(math::length_squared(na) > 0.0) || !(math::length_squared(nb) > 0.0)) {
    return;
  }
  na = math::normalize(na);
  nb = math::normalize(nb);
  if (math::dot(na, nb) < 0.0) {
    nb = -nb;
  }
  smp.v[1] = std::atan2(math::length(math::cross(na, nb)), math::dot(na, nb));
  const double3 tang = seam_tangent(path, seg, da);
  double3 w = math::cross(na, tang);
  if (!(math::length_squared(w) > 1.0e-20)) {
    return;
  }
  w = math::normalize(w);
  double3 wb = w - nb * math::dot(w, nb);
  if (!(math::length_squared(wb) > 1.0e-20)) {
    return;
  }
  wb = math::normalize(wb);
  double ka, ra, kb, rb;
  if (!section(da, na, w, ka, ra) || !section(db, nb, wb, kb, rb)) {
    return;
  }
  smp.v[2] = std::abs(ka - kb);
  smp.v[3] = std::abs(ra - rb);
}

static void sort_samples(Vector<Sample> &samples)
{
  std::sort(samples.begin(), samples.end(), [](const Sample &x, const Sample &y) { return x.f < y.f; });
}

/** Add \a f to \a fs, in [0, 1]. Duplicates go when the fractions are sorted. */
static void add_fraction(Vector<double> &fs, const double f)
{
  fs.append(std::clamp(f, 0.0, 1.0));
}

/** Fractions just before and after every interior knot line a side's parameter path crosses. */
static void knot_fractions(const Surf &s, const Path &path, const bool side_b, Vector<double> &fs)
{
  constexpr double offset = 1.0e-5;
  for (int dir = 0; dir < 2; dir++) {
    if (s.knots[dir].is_empty()) {
      continue;
    }
    for (int i = 0; i + 1 < path.uv.size(); i++) {
      double x0 = side_b ? path.uv[i].b[dir] : path.uv[i].a[dir];
      double x1 = side_b ? path.uv[i + 1].b[dir] : path.uv[i + 1].a[dir];
      if (x0 == x1) {
        continue;
      }
      /* Unwrapped cyclic parameters: compare against every period the segment reaches. */
      const double p = s.period(dir);
      const double shift_lo = s.cyclic[dir] ? std::floor((std::min(x0, x1) - s.lo[dir]) / p) : 0.0;
      const double shift_hi = s.cyclic[dir] ? std::floor((std::max(x0, x1) - s.lo[dir]) / p) : 0.0;
      for (double shift = shift_lo; shift <= shift_hi; shift += 1.0) {
        for (const double k0 : s.knots[dir]) {
          const double k = k0 + shift * p;
          if ((k - x0) * (k - x1) < 0.0) {
            const double f = path.f[i] + (path.f[i + 1] - path.f[i]) * (k - x0) / (x1 - x0);
            add_fraction(fs, f - offset);
            add_fraction(fs, f + offset);
          }
        }
      }
    }
  }
}

/** Whether sample \a i counts for the cross measures: out of the corner zones. */
struct Zone {
  double lo = 0.0, hi = 1.0;
  bool contains(const double f) const
  {
    return f >= lo && f <= hi;
  }
};

static Zone corner_zone(const Span<Sample> samples, const Options &opt)
{
  Zone zone;
  if (!opt.corner_zones) {
    return zone;
  }
  /* The samples where the angle was measured, in order. */
  Vector<int> idx;
  for (const int i : samples.index_range()) {
    if (samples[i].v[1] >= 0.0) {
      idx.append(i);
    }
  }
  if (idx.is_empty()) {
    return zone;
  }
  const int n = int(idx.size());
  int lo = 0, hi = n - 1;
  auto angle = [&](const int k) { return samples[idx[k]].v[1]; };
  auto frac = [&](const int k) { return samples[idx[k]].f; };
  if (angle(0) > opt.corner_angle) {
    while (lo < n - 1 && angle(lo) > opt.corner_angle && frac(lo) < 1.0 / 3.0) {
      lo++;
    }
  }
  if (angle(n - 1) > opt.corner_angle) {
    while (hi > lo && angle(hi) > opt.corner_angle && frac(hi) > 2.0 / 3.0) {
      hi--;
    }
  }
  zone.lo = frac(lo);
  zone.hi = frac(hi);
  return zone;
}

static int peak_index(const Span<Sample> samples, const int k, const Zone &zone)
{
  int best = -1;
  for (const int i : samples.index_range()) {
    if (samples[i].v[k] < 0.0 || (k > 0 && !zone.contains(samples[i].f))) {
      continue;
    }
    if (best < 0 || samples[i].v[k] > samples[best].v[k]) {
      best = i;
    }
  }
  return best;
}

static double floor_of(const Surf &s)
{
  return quantisation_floor(s.nu, s.m);
}

/** The float ulp of the largest translation of \a m: the world offset of an object is a float. */
static double translation_floor(const double4x4 &m)
{
  const float t = float(std::max({std::abs(m[3][0]), std::abs(m[3][1]), std::abs(m[3][2])}));
  return double(std::nextafter(t, FLT_MAX)) - double(t);
}

static bool same_matrix(const double4x4 &a, const double4x4 &b)
{
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      if (a[i][j] != b[i][j]) {
        return false;
      }
    }
  }
  return true;
}

bool measure_uv(const Side &a, const Side &b, const Span<UVPair> uv, const Options &opt, Measure &r)
{
  r = Measure();
  Surf sa, sb;
  if (uv.size() < 2 || !surf_init(a, sa) || !surf_init(b, sb)) {
    return false;
  }
  Path path;
  path.uv = Vector<UVPair>(uv);
  unwrap(sa, path.uv, false);
  unwrap(sb, path.uv, true);
  if (!path_init(sa, path)) {
    return false;
  }
  r.length = path.length;
  r.floor = floor_of(sa) + floor_of(sb);
  if (!same_matrix(a.to_world, b.to_world)) {
    r.floor += translation_floor(a.to_world) + translation_floor(b.to_world);
  }

  /* Evenly spaced, the given places, the ends geometrically closer, and either side of every
   * knot line either side's path crosses. */
  Vector<double> fs;
  const int even = std::max(opt.samples, 2);
  for (int i = 0; i <= even; i++) {
    fs.append(double(i) / double(even));
  }
  if (path.f.size() <= 4 * even) {
    for (const double f : path.f) {
      add_fraction(fs, f);
    }
  }
  for (const double e : {1.0e-4, 1.0e-3, 5.0e-3, 2.0e-2}) {
    add_fraction(fs, e);
    add_fraction(fs, 1.0 - e);
  }
  knot_fractions(sa, path, false, fs);
  knot_fractions(sb, path, true, fs);
  std::sort(fs.begin(), fs.end());

  Vector<Sample> samples;
  for (const double f : fs) {
    if (!samples.is_empty() && f - samples.last().f < 1.0e-9) {
      continue;
    }
    Sample smp;
    smp.f = f;
    measure_at(sa, sb, path, smp);
    samples.append(smp);
  }
  Zone zone = corner_zone(samples, opt);

  /* Halve the gaps beside each peak a few times. */
  for (int k = 0; k < 4; k++) {
    for (int round = 0; round < 4; round++) {
      const int p = peak_index(samples, k, zone);
      if (p < 0) {
        break;
      }
      Vector<double> more;
      if (p > 0 && samples[p].f - samples[p - 1].f > 2.0e-7) {
        more.append(0.5 * (samples[p - 1].f + samples[p].f));
      }
      if (p + 1 < samples.size() && samples[p + 1].f - samples[p].f > 2.0e-7) {
        more.append(0.5 * (samples[p].f + samples[p + 1].f));
      }
      if (more.is_empty()) {
        break;
      }
      for (const double f : more) {
        Sample smp;
        smp.f = f;
        measure_at(sa, sb, path, smp);
        samples.append(smp);
      }
      sort_samples(samples);
    }
  }

  r.samples = int(samples.size());
  for (int k = 0; k < 4; k++) {
    const int p = peak_index(samples, k, zone);
    if (p >= 0) {
      r.g[k].value = samples[p].v[k];
      r.g[k].at = samples[p].f;
      r.g[k].co = samples[p].co;
    }
  }
  for (const Sample &smp : samples) {
    if (smp.v[1] >= 0.0 && !zone.contains(smp.f)) {
      r.corner = std::max(r.corner, smp.v[1]);
    }
  }
  return r.g[0].value >= 0.0;
}

/** March \a pts onto \a s: from a grid at the start and wherever the distance jumps. */
static bool march(const Surf &s, const Span<double3> pts, const double len, Vector<double2> &r_uv)
{
  r_uv.clear();
  double2 uv(s.lo[0], s.lo[1]);
  double last = 0.0;
  for (const int i : pts.index_range()) {
    double dist = surf_project(s, pts[i], uv, i == 0);
    if (i > 0 && dist > 4.0 * last + 1.0e-3 * len) {
      double2 again = uv;
      const double dist_grid = surf_project(s, pts[i], again, true);
      if (dist_grid < dist) {
        dist = dist_grid;
        uv = again;
      }
    }
    if (dist == DBL_MAX) {
      return false;
    }
    last = dist;
    r_uv.append(uv);
  }
  return true;
}

bool measure_points(
    const Side *a, const Side &b, const Span<double3> pts, const Options &opt, Measure &r)
{
  r = Measure();
  Surf sb;
  if (pts.size() < 2 || !surf_init(b, sb)) {
    return false;
  }
  double len = 0.0;
  Vector<double> along(pts.size(), 0.0);
  for (int i = 1; i < pts.size(); i++) {
    along[i] = along[i - 1] + math::distance(pts[i - 1], pts[i]);
  }
  len = along.last();
  if (!(len > 0.0)) {
    return false;
  }
  Surf sa;
  if (a == nullptr || !surf_init(*a, sa)) {
    if (a != nullptr) {
      return false;
    }
    /* A curve edge: only how far its points are from the surface. */
    Vector<double2> uv_b;
    if (!march(sb, pts, len, uv_b)) {
      return false;
    }
    r.length = len;
    r.floor = floor_of(sb);
    D3 d;
    for (const int i : pts.index_range()) {
      if (!surf_eval(sb, uv_b[i], d)) {
        continue;
      }
      const double dist = math::distance(d.point, pts[i]);
      if (dist > r.g[0].value) {
        r.g[0].value = dist;
        r.g[0].at = along[i] / len;
        r.g[0].co = pts[i];
      }
    }
    r.samples = int(pts.size());
    return r.g[0].value >= 0.0;
  }
  Vector<double2> uv_a, uv_b;
  if (!march(sa, pts, len, uv_a)) {
    return false;
  }
  Vector<double3> on_a(pts.size());
  D3 d;
  for (const int i : pts.index_range()) {
    if (!surf_eval(sa, uv_a[i], d)) {
      return false;
    }
    on_a[i] = d.point;
  }
  if (!march(sb, on_a, len, uv_b)) {
    return false;
  }
  /* The points need not be on the seam itself: a side sampler may keep inside its edge. Project
   * back and forth until both sides settle on the closest pair, which is on the seam. */
  for (const int i : pts.index_range()) {
    for (int round = 0; round < 4; round++) {
      D3 db;
      if (!surf_eval(sb, uv_b[i], db) || surf_project(sa, db.point, uv_a[i], false) == DBL_MAX ||
          !surf_eval(sa, uv_a[i], d) || surf_project(sb, d.point, uv_b[i], false) == DBL_MAX)
      {
        return false;
      }
    }
  }
  Vector<UVPair> path(pts.size());
  for (const int i : pts.index_range()) {
    path[i] = {uv_a[i], uv_b[i]};
  }
  return measure_uv(*a, b, path, opt, r);
}

int level(const Measure &m, const Tolerance &tol)
{
  if (m.g[0].value < 0.0 || m.g[0].value > tol.of(0, m.floor)) {
    return -1;
  }
  int got = 0;
  for (int k = 1; k < 4; k++) {
    if (m.g[k].value < 0.0 || m.g[k].value > tol.of(k, m.floor)) {
      break;
    }
    got = k;
  }
  return got;
}

double quantisation_floor(const Nurb *nu, const double4x4 &to_world)
{
  if (nu == nullptr || nu->bp == nullptr) {
    return 0.0;
  }
  float largest = 0.0f;
  const int count = nu->pntsu * std::max(int(nu->pntsv), 1);
  for (int i = 0; i < count; i++) {
    for (int c = 0; c < 3; c++) {
      largest = std::max(largest, std::abs(nu->bp[i].vec[c]));
    }
  }
  const double ulp = double(std::nextafter(largest, FLT_MAX)) - double(largest);
  double scale = 0.0;
  for (int c = 0; c < 3; c++) {
    scale = std::max(scale, math::length(double3(to_world[c][0], to_world[c][1], to_world[c][2])));
  }
  return ulp * scale;
}

double mm_to_units(const double mm, const double unit_scale)
{
  return mm * 0.001 / (unit_scale > 0.0 ? unit_scale : 1.0);
}

double default_distance(const double unit_scale)
{
  return mm_to_units(0.001, unit_scale);
}

double default_angle()
{
  return 8.726646259971648e-4;
}

Tolerance seam_tolerance(const Curve *cu_a,
                         const Curve *cu_b,
                         const int role_a,
                         const int role_b,
                         const double unit_scale)
{
  auto distance = [&](const Curve *cu) {
    return (cu != nullptr && cu->seam_tol > 0.0f) ? double(cu->seam_tol) :
                                                    default_distance(unit_scale);
  };
  auto angle = [&](const Curve *cu) {
    return (cu != nullptr && cu->seam_tol_angle > 0.0f) ? double(cu->seam_tol_angle) :
                                                          default_angle();
  };
  Tolerance tol;
  tol.distance = std::min(distance(cu_a), distance(cu_b));
  tol.angle = std::min(angle(cu_a), angle(cu_b));
  double mm = 0.0;
  for (const int role : {role_a, role_b}) {
    const double l = nurbs_quality::role_ref_length(role);
    if (l > 0.0) {
      mm = (mm > 0.0) ? std::min(mm, l) : l;
    }
  }
  if (!(mm > 0.0)) {
    mm = nurbs_quality::role_ref_length(CU_SURF_ROLE_MAIN);
  }
  tol.ref_length = mm_to_units(mm, unit_scale);
  return tol;
}

int required_level(const int role_a, const int role_b, const int raise, const int cap)
{
  if (role_a == CU_SURF_ROLE_UNSET || role_b == CU_SURF_ROLE_UNSET) {
    return -1;
  }
  int need;
  if (role_a == CU_SURF_ROLE_FLANGE || role_b == CU_SURF_ROLE_FLANGE) {
    need = 0;
  }
  else if (role_a == CU_SURF_ROLE_FILLET || role_b == CU_SURF_ROLE_FILLET) {
    need = 1;
  }
  else {
    need = std::max(nurbs_quality::role_required(role_a), nurbs_quality::role_required(role_b));
    /* Every edge starts at continuity 1, so only a level asked above that is a request. */
    if (raise > 1) {
      need = std::max(need, raise);
    }
  }
  return std::min(need, cap);
}

}  // namespace blender::bke::nurbs_seam
