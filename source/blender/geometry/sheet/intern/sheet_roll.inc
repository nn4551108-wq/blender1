/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Rolling ball fillet on any two faces. Included by sheet_kernel.cc before
 * sheet_chain.inc, whose chain fillet uses it where the faces or the edge have no
 * analytic section.
 *
 * A ball of the fillet radius rolls along the edge touching both faces. At each station `s`
 * of the edge it lies in the plane through the edge point `P(s)` across the edge tangent
 * `T(s)`; its center and the two points where it touches are found by Newton on the exact
 * surfaces, in double. The section there is the exact rational arc between the two touching
 * points, or for a chamfer the line between the points of each face at the radius from
 * `P(s)` in that plane. The fillet face is fitted through those sections, so only the fit
 * departs from the exact rolling surface, within its tolerance.
 * \{ */

/* sheet_kind.inc. */
static void circle_frame(const float3 &axis, float3 &r_x, float3 &r_y);

static double3 d3(const float v[3])
{
  return double3(double(v[0]), double(v[1]), double(v[2]));
}

float3 f3(const double3 &v)
{
  return float3(float(v.x), float(v.y), float(v.z));
}

static bool roll_cyclic(const Nurb *nu, const int axis)
{
  return ((axis == 0 ? nu->flagu : nu->flagv) & CU_NURB_CYCLIC) != 0;
}

static bool roll_linear(const Nurb *nu, const int axis)
{
  return (axis == 0) ? (nu->pntsu == 2 && nu->orderu == 2) : (nu->pntsv == 2 && nu->orderv == 2);
}

/**
 * Wrap a cyclic direction. An open one may run past its ends by half the domain, where
 * #roll_jet extrapolates.
 */
static void roll_wrap(const Nurb *nu, double2 &uv)
{
  for (int axis = 0; axis < 2; axis++) {
    double &x = (axis == 0) ? uv.x : uv.y;
    if (roll_cyclic(nu, axis)) {
      x -= floor(x);
    }
    else {
      x = std::clamp(x, -0.5, 1.5);
    }
  }
}

bool roll_jet(const Nurb *nu, const double2 &uv, RollJet &r)
{
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  const double ku = double(umax - umin), kv = double(vmax - vmin);
  double2 at = uv;
  for (int axis = 0; axis < 2; axis++) {
    if (!roll_cyclic(nu, axis)) {
      double &x = (axis == 0) ? at.x : at.y;
      x = std::clamp(x, 0.0, 1.0);
    }
  }
  /* In double: away from the origin a float evaluation is off by more than the Newton steps
   * below are asked to reach, and the ball is never found. Near it the two agree to the float. */
  bke::nurbs_deriv::Deriv3<double> jet;
  if (bke::nurbs_deriv::eval_surface<double>(
          nu, double(umin) + ku * at.x, double(vmin) + kv * at.y, jet))
  {
    r.p = jet.point;
    r.su = jet.du * ku;
    r.sv = jet.dv * kv;
    r.suu = jet.duu * (ku * ku);
    r.suv = jet.duv * (ku * kv);
    r.svv = jet.dvv * (kv * kv);
  }
  else {
    float p[3], du[3], dv[3], duu[3], duv[3], dvv[3];
    BKE_nurb_eval_surface(const_cast<Nurb *>(nu),
                          float(double(umin) + ku * at.x),
                          float(double(vmin) + kv * at.y),
                          p,
                          du,
                          dv,
                          duu,
                          duv,
                          dvv);
    r.p = d3(p);
    r.su = d3(du) * ku;
    r.sv = d3(dv) * kv;
    r.suu = d3(duu) * (ku * ku);
    r.suv = d3(duv) * (ku * kv);
    r.svv = d3(dvv) * (kv * kv);
  }
  r.out = 0.0;
  const double2 d = uv - at;
  if (d.x != 0.0 || d.y != 0.0) {
    /* Past the end of the domain: run on with the second order Taylor expansion, exact in a
     * linear direction. */
    r.p += r.su * d.x + r.sv * d.y +
           (r.suu * (d.x * d.x) + r.suv * (2.0 * d.x * d.y) + r.svv * (d.y * d.y)) * 0.5;
    r.su += r.suu * d.x + r.suv * d.y;
    r.sv += r.suv * d.x + r.svv * d.y;
    for (int axis = 0; axis < 2; axis++) {
      if (!roll_linear(nu, axis)) {
        r.out += math::length((axis == 0) ? r.su * d.x : r.sv * d.y);
      }
    }
  }
  const double3 N = math::cross(r.su, r.sv);
  const double len = math::length(N);
  if (!(len > 1.0e-14)) {
    return false;
  }
  r.n = N / len;
  /* d(N / |N|) = (dN - n (n . dN)) / |N|. */
  const double3 dnu = math::cross(r.suu, r.sv) + math::cross(r.su, r.suv);
  const double3 dnv = math::cross(r.suv, r.sv) + math::cross(r.su, r.svv);
  r.nu = (dnu - r.n * math::dot(r.n, dnu)) / len;
  r.nv = (dnv - r.n * math::dot(r.n, dnv)) / len;
  return true;
}

/** Gauss elimination with partial pivoting on an `n` x `n` system, `n` <= 4. */
static bool roll_solve(const int n, double a[4][4], double b[4], double x[4])
{
  int perm[4] = {0, 1, 2, 3};
  for (int c = 0; c < n; c++) {
    int best = c;
    for (int r = c + 1; r < n; r++) {
      if (fabs(a[perm[r]][c]) > fabs(a[perm[best]][c])) {
        best = r;
      }
    }
    std::swap(perm[c], perm[best]);
    const double piv = a[perm[c]][c];
    if (fabs(piv) < 1.0e-30) {
      return false;
    }
    for (int r = c + 1; r < n; r++) {
      const double f = a[perm[r]][c] / piv;
      for (int k = c; k < n; k++) {
        a[perm[r]][k] -= f * a[perm[c]][k];
      }
      b[perm[r]] -= f * b[perm[c]];
    }
  }
  for (int c = n - 1; c >= 0; c--) {
    double s = b[perm[c]];
    for (int k = c + 1; k < n; k++) {
      s -= a[perm[c]][k] * x[k];
    }
    x[c] = s / a[perm[c]][c];
  }
  return true;
}

/** Closest point of `nu` to `q` from `uv`, Gauss-Newton on the exact surface. */
static double roll_project(const Nurb *nu, const double3 &q, double2 &uv)
{
  RollJet j;
  double dist = 1.0e30;
  for (int iter = 0; iter < 24; iter++) {
    if (!roll_jet(nu, uv, j)) {
      break;
    }
    const double3 d = q - j.p;
    dist = math::length(d);
    double a[4][4] = {{math::dot(j.su, j.su), math::dot(j.su, j.sv)},
                      {math::dot(j.su, j.sv), math::dot(j.sv, j.sv)}};
    double b[4] = {math::dot(j.su, d), math::dot(j.sv, d)};
    double x[4];
    if (!roll_solve(2, a, b, x)) {
      break;
    }
    uv += double2(x[0], x[1]);
    roll_wrap(nu, uv);
    if (fabs(x[0]) + fabs(x[1]) < 1.0e-12) {
      break;
    }
  }
  if (roll_jet(nu, uv, j)) {
    dist = math::distance(q, j.p);
  }
  return dist;
}

/**
 * Largest normal curvature of the surface toward `side` (a unit normal, either way round): the
 * largest eigenvalue of the shape operator seen from that side.
 */
static double roll_max_curvature(const RollJet &j, const double3 &side)
{
  const double E = math::dot(j.su, j.su), F = math::dot(j.su, j.sv), G = math::dot(j.sv, j.sv);
  const double L = math::dot(side, j.suu), M = math::dot(side, j.suv), N = math::dot(side, j.svv);
  /* Eigenvalues of I^-1 II: det(II - k I) = 0. */
  const double a = E * G - F * F;
  const double b = -(E * N + G * L - 2.0 * F * M);
  const double c = L * N - M * M;
  if (fabs(a) < 1.0e-30) {
    return 0.0;
  }
  const double disc = std::max(b * b - 4.0 * a * c, 0.0);
  return (-b + sqrt(disc)) / (2.0 * a);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name The spine
 * \{ */

/**
 * The edge as the curve the stations run along, by arc length from the start of the coedge
 * on side A. A line or a circle is the exact curve. Any other edge runs through its samples,
 * each put on both faces with its tangent where their tangent planes meet: a cubic Hermite
 * curve through them, so the planes across it turn smoothly from one station to the next.
 * Past its ends it runs on with its curvature there.
 */
struct RollSpine {
  enum Mode { LINE, CIRCLE, SAMPLED } mode = SAMPLED;
  bool closed = false;
  double length = 0.0;
  /* LINE. */
  double3 o, d;
  /* CIRCLE: around `c`, turning positively around `axis`, `phi0` at the start. */
  double3 c, axis, x, y;
  double radius = 0.0, phi0 = 0.0;
  /* SAMPLED: the samples on both faces, their unit tangents, arc length, and their UV on
   * each face. */
  Vector<double3> pts, tan;
  Vector<double> cum;
  Vector<double2> uv_a, uv_b;
  const Nurb *na = nullptr;
  const Nurb *nb = nullptr;

  /** Point, unit tangent, and seeds of the UV on each face at station `s`. */
  bool eval(double s, double3 &r_p, double3 &r_t, double2 *r_ua = nullptr, double2 *r_ub = nullptr) const;
};

/** `b - a` the short way round a cyclic direction. */
static double2 roll_uv_delta(const Nurb *nu, const double2 &a, const double2 &b)
{
  double2 d = b - a;
  for (int axis = 0; axis < 2; axis++) {
    double &x = (axis == 0) ? d.x : d.y;
    if (roll_cyclic(nu, axis)) {
      x -= floor(x + 0.5);
    }
  }
  return d;
}

static double2 roll_lerp_uv(const Nurb *nu, const double2 &a, const double2 &b, const double f)
{
  double2 r = a + roll_uv_delta(nu, a, b) * f;
  roll_wrap(nu, r);
  return r;
}

/**
 * Put `q` on both faces: where their tangent planes meet the plane through `q` across `t0`,
 * again until it stays. The tangent there is where the tangent planes meet, the way `t0`
 * runs.
 */
static bool roll_on_both(const Nurb *na,
                         const Nurb *nb,
                         double3 &q,
                         const double3 &t0,
                         double2 &ua,
                         double2 &ub,
                         double3 &r_t,
                         const double scale)
{
  const double3 q0 = q;
  RollJet ja, jb;
  bool ok = false;
  for (int iter = 0; iter < 16; iter++) {
    roll_project(na, q, ua);
    roll_project(nb, q, ub);
    if (!roll_jet(na, ua, ja) || !roll_jet(nb, ub, jb)) {
      return false;
    }
    double a[4][4] = {{ja.n.x, ja.n.y, ja.n.z}, {jb.n.x, jb.n.y, jb.n.z}, {t0.x, t0.y, t0.z}};
    double b[4] = {math::dot(ja.n, ja.p), math::dot(jb.n, jb.p), math::dot(t0, q0)};
    double xs[4];
    if (!roll_solve(3, a, b, xs)) {
      return false;
    }
    const double3 next(xs[0], xs[1], xs[2]);
    const double step = math::distance(next, q);
    q = next;
    /* The control points are floats: closer than that the steps only wander. */
    ok = step < 1.0e-6 * scale;
    if (step < 1.0e-9 * scale) {
      break;
    }
  }
  double3 t = math::cross(ja.n, jb.n);
  if (!ok || math::length(t) < 1.0e-9) {
    return false;
  }
  t = math::normalize(t);
  r_t = (math::dot(t, t0) < 0.0) ? -t : t;
  return true;
}

bool RollSpine::eval(double s, double3 &r_p, double3 &r_t, double2 *r_ua, double2 *r_ub) const
{
  if (closed && length > 0.0) {
    s -= floor(s / length) * length;
  }
  if (mode == LINE) {
    r_p = o + d * s;
    r_t = d;
    return true;
  }
  if (mode == CIRCLE) {
    const double phi = phi0 + s / radius;
    r_p = c + (x * cos(phi) + y * sin(phi)) * radius;
    r_t = y * cos(phi) - x * sin(phi);
    return true;
  }
  const int n = int(pts.size());
  const double sc = std::clamp(s, 0.0, length);
  int k = 0;
  while (k + 2 < n && cum[k + 1] < sc) {
    k++;
  }
  const double h = cum[k + 1] - cum[k];
  if (!(h > 0.0)) {
    return false;
  }
  /* Cubic Hermite on the segment: value and first and second derivative by `s`. */
  const double t = (sc - cum[k]) / h;
  const double t2 = t * t, t3 = t2 * t;
  const double3 &p0 = pts[k], &p1 = pts[k + 1];
  const double3 m0 = tan[k] * h, m1 = tan[k + 1] * h;
  double3 p = p0 * (2 * t3 - 3 * t2 + 1) + m0 * (t3 - 2 * t2 + t) + p1 * (-2 * t3 + 3 * t2) +
              m1 * (t3 - t2);
  double3 dp = (p0 * (6 * t2 - 6 * t) + m0 * (3 * t2 - 4 * t + 1) + p1 * (-6 * t2 + 6 * t) +
                m1 * (3 * t2 - 2 * t)) /
               h;
  if (s != sc) {
    /* Past an end: on with the curvature there. */
    const double3 ddp = (p0 * (12 * t - 6) + m0 * (6 * t - 4) + p1 * (-12 * t + 6) +
                         m1 * (6 * t - 2)) /
                        (h * h);
    const double e = s - sc;
    p += dp * e + ddp * (0.5 * e * e);
    dp += ddp * e;
  }
  if (math::length(dp) < 1.0e-12) {
    return false;
  }
  r_p = p;
  r_t = math::normalize(dp);
  if (r_ua) {
    *r_ua = roll_lerp_uv(na, uv_a[k], uv_a[k + 1], t);
  }
  if (r_ub) {
    *r_ub = roll_lerp_uv(nb, uv_b[k], uv_b[k + 1], t);
  }
  return true;
}

/**
 * The spine of the edge of coedge `ea`, `pts` its samples the way `ea` runs with its ends on
 * the vertices.
 */
static bool roll_spine_init(Curve *cu,
                            const CurveSheetEdge *ea,
                            const CurveSheetEdge *eb,
                            const Nurb *na,
                            const Nurb *nb,
                            const Span<float3> pts,
                            RollSpine &r)
{
  const CurveSheetCurve *curve = curve_by_id(cu, ea->curve_id);
  if (curve == nullptr || pts.size() < 2) {
    return false;
  }
  r.na = na;
  r.nb = nb;
  r.closed = ea->vert_a_id == ea->vert_b_id;
  const double sign = ea->reversed ? -1.0 : 1.0;
  if (curve->curve_kind == CU_SHEET_CURVE_KIND_LINE && !r.closed) {
    r.mode = RollSpine::LINE;
    r.o = d3(pts.first());
    const double3 e = d3(pts.last()) - r.o;
    r.length = math::length(e);
    if (!(r.length > 0.0)) {
      return false;
    }
    r.d = e / r.length;
    return true;
  }
  if (curve->curve_kind == CU_SHEET_CURVE_KIND_CIRCLE) {
    r.mode = RollSpine::CIRCLE;
    r.c = double3(curve->curve_origin[0], curve->curve_origin[1], curve->curve_origin[2]);
    r.axis = double3(curve->curve_dir[0], curve->curve_dir[1], curve->curve_dir[2]) * sign;
    r.radius = curve->curve_radius;
    float3 fx, fy;
    circle_frame(f3(r.axis), fx, fy);
    r.x = d3(fx);
    r.y = math::cross(r.axis, r.x);
    const double3 a = d3(pts.first()) - r.c;
    r.phi0 = atan2(math::dot(a, r.y), math::dot(a, r.x));
    if (r.closed) {
      r.length = 2.0 * M_PI * r.radius;
    }
    else {
      const double3 b = d3(pts.last()) - r.c;
      double phi1 = atan2(math::dot(b, r.y), math::dot(b, r.x));
      while (phi1 <= r.phi0) {
        phi1 += 2.0 * M_PI;
      }
      r.length = (phi1 - r.phi0) * r.radius;
    }
    return r.radius > 0.0;
  }
  r.mode = RollSpine::SAMPLED;
  Vector<float2> ua, ub;
  if (!coedge_uv(cu, ea, ua) || !coedge_uv(cu, eb, ub) || ua.size() != pts.size() ||
      ub.size() != pts.size())
  {
    return false;
  }
  std::reverse(ub.begin(), ub.end());
  Vector<double3> raw;
  Vector<double2> raw_a, raw_b;
  for (int i = 0; i < pts.size(); i++) {
    /* A split leaves a sample on top of the one at the cut: drop it. */
    if (!raw.is_empty() && math::distance(raw.last(), d3(pts[i])) < 1.0e-9) {
      continue;
    }
    raw.append(d3(pts[i]));
    raw_a.append(double2(ua[i].x, ua[i].y));
    raw_b.append(double2(ub[i].x, ub[i].y));
  }
  const int n = int(raw.size());
  if (n < 2) {
    return false;
  }
  double size = 0.0;
  for (int i = 0; i + 1 < n; i++) {
    size += math::distance(raw[i], raw[i + 1]);
  }
  /* Each sample on both faces. The ends stay on the vertices, which the faces share. */
  for (int i = 0; i < n; i++) {
    const int prev = (i > 0) ? i - 1 : (r.closed ? n - 2 : 0);
    const int next = (i + 1 < n) ? i + 1 : (r.closed ? 1 : n - 1);
    double3 t0 = raw[next] - raw[prev];
    if (math::length(t0) < 1.0e-12) {
      return false;
    }
    t0 = math::normalize(t0);
    double3 q = raw[i];
    double2 a = raw_a[i], b = raw_b[i];
    double3 t;
    if (!roll_on_both(na, nb, q, t0, a, b, t, std::max(size, 1.0))) {
      /* Where the faces turn tangent to each other, as at the end of a crease that runs out
       * into a face tangent to both, their tangent planes meet in no line. The sample is on
       * both faces already: it stays, along the samples around it. */
      q = raw[i];
      a = raw_a[i];
      b = raw_b[i];
      const double near = 0.1 * double(sheet_sample_tol(cu));
      RollJet ja, jb;
      if (roll_project(na, q, a) > near || roll_project(nb, q, b) > near ||
          !roll_jet(na, a, ja) || !roll_jet(nb, b, jb) ||
          fabs(math::dot(ja.n, jb.n)) < cos(DEG2RAD(5.0)))
      {
        return false;
      }
      t = t0;
    }
    if (i == 0 || i + 1 == n) {
      q = raw[i];
    }
    r.pts.append(q);
    r.tan.append(t);
    r.uv_a.append(a);
    r.uv_b.append(b);
  }
  if (r.closed) {
    /* One point and tangent at the seam. */
    r.pts.last() = r.pts.first();
    r.tan.last() = r.tan.first();
  }
  r.cum.append(0.0);
  for (int i = 0; i + 1 < n; i++) {
    r.cum.append(r.cum.last() + math::distance(r.pts[i], r.pts[i + 1]));
  }
  r.length = r.cum.last();
  return r.length > 0.0;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name The rolling ball
 * \{ */

/** The ball at one station: where it touches each face, its center, and the section. */
struct RollSection {
  double s = 0.0;
  double2 uv_a, uv_b;
  double3 ta, tb, c;
  /** Middle control point of the rational arc and its weight; the middle of a chamfer. */
  double3 mid;
  double w = 1.0;

  /** Point of the section at `v`, 0 on face A, 1 on face B. */
  double3 at(const double v) const
  {
    const double b0 = (1.0 - v) * (1.0 - v);
    const double b1 = 2.0 * v * (1.0 - v) * w;
    const double b2 = v * v;
    return (ta * b0 + mid * b1 + tb * b2) / (b0 + b1 + b2);
  }
};

/** A fillet rolled along one edge. */
struct RollRail {
  RollSpine spine;
  const Nurb *na = nullptr;
  const Nurb *nb = nullptr;
  double radius = 0.0;
  bool chamfer = false;
  /** Which way round each normal points to the center of the ball. */
  double sigma_a = 1.0, sigma_b = 1.0;
  /** Residual Newton has to reach, and how close the sections have to follow each other. */
  double eps = 1.0e-9;
  double fit_tol = 1.0e-4;
  /** How far a section may lie from the average of its neighbors, which spaces the stations. */
  double march_tol = 1.0e-4;
  /** How far past the end of a curved surface the ball may touch it. */
  double out_tol = 1.0e-5;
  /** Stations solved, sorted by `s`. */
  Vector<RollSection> sec;
  /** Stations where the ball touches both faces; past them the face runs on straight. */
  double exact_lo = 0.0, exact_hi = 0.0;
  /** Why the last #solve failed. */
  enum Fail { FAIL_NONE, FAIL_CONVERGE, FAIL_OFF_FACE, FAIL_CURVATURE };
  mutable Fail fail = FAIL_NONE;
  /** How the points of the section move with the station at either end of the exact range. */
  RollSection vel_lo, vel_hi;
  /** And how that motion changes, so the face runs on with the curvature it has there. */
  RollSection acc_lo, acc_hi;
  /** Directions in which the faces leave the edge at the first station. */
  double3 da, db;
  /**
   * The start and the end of an open edge where its faces turn tangent to each other: the
   * ball shrinks onto the edge there, and the fillet runs out to the point at that end. Close
   * to it the ball is lost in the flat valley; between the last section it was found at and
   * the end, the sections close in on the end point.
   */
  bool vanish[2] = {false, false};

  /** The exact section at `s` from the seed in `io`. */
  bool solve(double s, RollSection &io) const;
  /** The section at `s` between the exact range and an end where the fillet runs out. */
  bool run_out(double s, RollSection &r) const;
  /** The section at `s`, solved from the closest station, run on with the motion at its ends
   * past the exact range. */
  bool section(double s, RollSection &r) const;
  float3 point(const float v, const float s) const
  {
    RollSection r;
    if (!section(double(s), r)) {
      return float3(0.0f);
    }
    return f3(r.at(double(v)));
  }
};

/** The rational arc or the chamfer line of a section from its touching points. */
static bool roll_finish_section(const RollRail &rail, RollSection &r)
{
  if (rail.chamfer) {
    r.mid = (r.ta + r.tb) * 0.5;
    r.w = 1.0;
    return true;
  }
  const double3 ua = r.ta - r.c, ub = r.tb - r.c;
  const double la = math::length(ua), lb = math::length(ub);
  if (la < 1.0e-12 || lb < 1.0e-12) {
    return false;
  }
  const double cs = std::clamp(math::dot(ua, ub) / (la * lb), -1.0, 1.0);
  const double w = cos(0.5 * acos(cs));
  if (w < 0.05) {
    return false;
  }
  const double3 bis = ua / la + ub / lb;
  if (math::length(bis) < 1.0e-12) {
    return false;
  }
  r.mid = r.c + math::normalize(bis) * (rail.radius / w);
  r.w = w;
  return true;
}

bool RollRail::solve(const double s, RollSection &io) const
{
  double3 P, T;
  if (!spine.eval(s, P, T)) {
    return false;
  }
  io.s = s;
  const double r = radius;
  if (chamfer) {
    /* Each face on its own: the point of the plane across the edge at `r` from `P`. */
    for (int side = 0; side < 2; side++) {
      const Nurb *nu = (side == 0) ? na : nb;
      double2 &uv = (side == 0) ? io.uv_a : io.uv_b;
      bool done = false;
      for (int iter = 0; iter < 40 && !done; iter++) {
        RollJet j;
        if (!roll_jet(nu, uv, j)) {
          return false;
        }
        const double3 q = j.p - P;
        double b[4] = {-math::dot(T, q), -(math::dot(q, q) - r * r)};
        if (fabs(b[0]) + fabs(b[1]) / std::max(r, 1.0e-12) < eps) {
          done = true;
          break;
        }
        double a[4][4] = {{math::dot(T, j.su), math::dot(T, j.sv)},
                          {2.0 * math::dot(q, j.su), 2.0 * math::dot(q, j.sv)}};
        double x[4];
        if (!roll_solve(2, a, b, x)) {
          return false;
        }
        uv += double2(x[0], x[1]);
        roll_wrap(nu, uv);
      }
      if (!done) {
        return false;
      }
      RollJet j;
      if (!roll_jet(nu, uv, j) || j.out > out_tol) {
        fail = FAIL_OFF_FACE;
        return false;
      }
      ((side == 0) ? io.ta : io.tb) = j.p;
    }
    io.c = P;
    return roll_finish_section(*this, io);
  }
  /* The center at `r` off both faces, in the plane across the edge. */
  auto residual = [&](const RollJet &ja, const RollJet &jb, double f[4]) {
    const double3 ca = ja.p + ja.n * (r * sigma_a);
    const double3 cb = jb.p + jb.n * (r * sigma_b);
    const double3 d = ca - cb;
    f[0] = d.x;
    f[1] = d.y;
    f[2] = d.z;
    f[3] = math::dot(T, ca - P);
    return sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2] + f[3] * f[3]);
  };
  RollJet ja, jb;
  if (!roll_jet(na, io.uv_a, ja) || !roll_jet(nb, io.uv_b, jb)) {
    return false;
  }
  double f[4];
  double norm = residual(ja, jb, f);
  bool done = norm < eps;
  for (int iter = 0; iter < 30 && !done; iter++) {
    const double3 a_u = ja.su + ja.nu * (r * sigma_a);
    const double3 a_v = ja.sv + ja.nv * (r * sigma_a);
    const double3 b_u = jb.su + jb.nu * (r * sigma_b);
    const double3 b_v = jb.sv + jb.nv * (r * sigma_b);
    double m[4][4] = {{a_u.x, a_v.x, -b_u.x, -b_v.x},
                      {a_u.y, a_v.y, -b_u.y, -b_v.y},
                      {a_u.z, a_v.z, -b_u.z, -b_v.z},
                      {math::dot(T, a_u), math::dot(T, a_v), 0.0, 0.0}};
    double rhs[4] = {-f[0], -f[1], -f[2], -f[3]};
    double x[4];
    if (!roll_solve(4, m, rhs, x)) {
      /* A residual of a thousandth of a millimetre is the rational surface
       * standing still, not a ball that missed the faces. */
      if (norm < std::max(eps, 2.0e-3)) {
        done = true;
        break;
      }
      if (fillet_why_on()) {
        fprintf(stderr,
                "FILLET_NEWTON singular norm=%.6g uv=(%.4f,%.4f)/(%.4f,%.4f)\n",
                norm,
                io.uv_a.x,
                io.uv_a.y,
                io.uv_b.x,
                io.uv_b.y);
      }
      return false;
    }
    /* Damped: halve the step until the residual drops. */
    double step = 1.0;
    bool better = false;
    for (int k = 0; k < 8; k++) {
      double2 ua = io.uv_a + double2(x[0], x[1]) * step;
      double2 ub = io.uv_b + double2(x[2], x[3]) * step;
      roll_wrap(na, ua);
      roll_wrap(nb, ub);
      RollJet ta, tb;
      if (roll_jet(na, ua, ta) && roll_jet(nb, ub, tb)) {
        double g[4];
        const double n2 = residual(ta, tb, g);
        if (n2 < norm || n2 < eps) {
          io.uv_a = ua;
          io.uv_b = ub;
          ja = ta;
          jb = tb;
          std::copy_n(g, 4, f);
          norm = n2;
          better = true;
          break;
        }
      }
      step *= 0.5;
    }
    if (!better) {
      if (norm < std::max(eps, 2.0e-3)) {
        done = true;
        break;
      }
      if (fillet_why_on()) {
        fprintf(stderr,
                "FILLET_NEWTON stuck norm=%.6g uv=(%.4f,%.4f)/(%.4f,%.4f)\n",
                norm,
                io.uv_a.x,
                io.uv_a.y,
                io.uv_b.x,
                io.uv_b.y);
      }
      return false;
    }
    done = norm < eps;
  }
  /* A ball that touches a face only past the end of its surface leaves the face there. */
  if (!done) {
    fail = FAIL_CONVERGE;
    return false;
  }
  if (ja.out > out_tol || jb.out > out_tol) {
    fail = FAIL_OFF_FACE;
    return false;
  }
  /* A face that bends toward the center more than the ball cuts into it. */
  if (roll_max_curvature(ja, ja.n * sigma_a) * r > 1.0 - 1.0e-6 ||
      roll_max_curvature(jb, jb.n * sigma_b) * r > 1.0 - 1.0e-6)
  {
    fail = FAIL_CURVATURE;
    return false;
  }
  io.ta = ja.p;
  io.tb = jb.p;
  io.c = (ja.p + ja.n * (r * sigma_a) + jb.p + jb.n * (r * sigma_b)) * 0.5;
  return roll_finish_section(*this, io);
}

bool RollRail::run_out(const double s, RollSection &r) const
{
  const bool at_lo = s < exact_lo;
  const RollSection &e = at_lo ? sec.first() : sec.last();
  const double s_end = at_lo ? 0.0 : spine.length;
  const double sc = at_lo ? std::max(s, s_end) : std::min(s, s_end);
  double3 P, T, Pe, Te;
  if (!spine.eval(sc, P, T) || !spine.eval(e.s, Pe, Te)) {
    return false;
  }
  /* The angle between the faces closes about linearly toward the end, and the width of the
   * section with it: the touching points close in on the edge in step with the station. */
  const double f = (e.s != s_end) ? (sc - s_end) / (e.s - s_end) : 0.0;
  r = e;
  r.s = s;
  RollJet ja, jb;
  roll_project(na, P + (e.ta - Pe) * f, r.uv_a);
  roll_project(nb, P + (e.tb - Pe) * f, r.uv_b);
  if (!roll_jet(na, r.uv_a, ja) || !roll_jet(nb, r.uv_b, jb)) {
    return false;
  }
  r.ta = ja.p;
  r.tb = jb.p;
  r.c = (ja.p + ja.n * (radius * sigma_a) + jb.p + jb.n * (radius * sigma_b)) * 0.5;
  return roll_finish_section(*this, r);
}

bool RollRail::section(const double s, RollSection &r) const
{
  if (sec.is_empty()) {
    return false;
  }
  const bool closed = spine.closed;
  if (!closed && ((vanish[0] && s < exact_lo) || (vanish[1] && s > exact_hi))) {
    return run_out(s, r);
  }
  double sc = s;
  if (!closed) {
    sc = std::clamp(s, exact_lo, exact_hi);
  }
  else {
    sc -= floor((sc - sec.first().s) / spine.length) * spine.length;
  }
  /* The closest station seeds Newton. */
  int best = 0;
  for (int i = 1; i < sec.size(); i++) {
    if (fabs(sec[i].s - sc) < fabs(sec[best].s - sc)) {
      best = i;
    }
  }
  r = sec[best];
  if (fabs(r.s - sc) > 0.0 && !solve(sc, r)) {
    return false;
  }
  if (sc != s) {
    /* Past the exact range the face runs on straight, the way its sections move there. */
    /* Past the exact range: on with the motion of the sections there, to second order, so a
     * fit across the end of the range sees no bend. */
    const RollSection &v = (s < sc) ? vel_lo : vel_hi;
    const RollSection &a = (s < sc) ? acc_lo : acc_hi;
    const double e = s - sc;
    const double h = 0.5 * e * e;
    r.ta += v.ta * e + a.ta * h;
    r.tb += v.tb * e + a.tb * h;
    r.c += v.c * e + a.c * h;
    r.mid += v.mid * e + a.mid * h;
    r.s = s;
  }
  return true;
}

static const char *roll_fail_message(const RollRail &rail);

/** Station `s` lies where the ball touches both faces. */
static bool roll_covers(const RollRail &rail, const double s)
{
  const double eps = 1.0e-6 * rail.spine.length;
  if (rail.spine.closed) {
    return true;
  }
  /* Up to an end where the fillet runs out, the sections close in on it. */
  const double lo = rail.vanish[0] ? 0.0 : rail.exact_lo;
  const double hi = rail.vanish[1] ? rail.spine.length : rail.exact_hi;
  return s >= lo - eps && s <= hi + eps;
}

/**
 * The first station, in the middle of the edge: the ball the tangent planes of the faces
 * there would take, then Newton. Decides which side of each face the ball is on.
 */
static bool roll_rail_init(Curve *cu,
                           const CurveSheetFace *fa,
                           const CurveSheetFace *fb,
                           RollRail &rail,
                           const char **r_err)
{
  const float tol = sheet_tol_of(cu);
  const float stol = sheet_sample_tol(cu);
  rail.eps = std::max(1.0e-3 * double(stol), 1.0e-8);
  rail.fit_tol = std::max(0.05 * double(stol), 2.0e-6);
  rail.march_tol = std::max(0.05 * double(stol), 2.0e-6);
  rail.out_tol = 0.1 * double(stol);
  /* Half way along, also around a closed edge: its start sits on the seam of a closed carrier,
   * where a probe of the side a face leaves to can land on either end of its parameters. */
  const double s = 0.5 * rail.spine.length;
  double3 P, T;
  double2 ua(0.5), ub(0.5);
  if (!rail.spine.eval(s, P, T, &ua, &ub)) {
    *r_err = "Could not follow the edge on its faces";
    return false;
  }
  if (rail.spine.mode != RollSpine::SAMPLED) {
    float2 fa_uv, fb_uv;
    project_point(rail.na, f3(P), nullptr, stol, fa_uv);
    project_point(rail.nb, f3(P), nullptr, stol, fb_uv);
    ua = double2(fa_uv.x, fa_uv.y);
    ub = double2(fb_uv.x, fb_uv.y);
    roll_project(rail.na, P, ua);
    roll_project(rail.nb, P, ub);
  }
  RollJet ja, jb;
  if (!roll_jet(rail.na, ua, ja) || !roll_jet(rail.nb, ub, jb)) {
    *r_err = "Could not follow the edge on its faces";
    return false;
  }
  FilletFaceSection sa, sb;
  sa.round = sb.round = false;
  sa.normal = f3(ja.n);
  sb.normal = f3(jb.n);
  float3 da, db;
  const float len = float(rail.spine.length);
  if (!face_inward_dir(cu, fa, rail.na, sa.normal, f3(T), f3(P), len, da) ||
      !face_inward_dir(cu, fb, rail.nb, sb.normal, f3(T), f3(P), len, db))
  {
    *r_err = "Could not tell which side of the edge its faces lie on";
    return false;
  }
  rail.da = d3(da);
  rail.db = d3(db);
  FilletSection guess;
  if (!fillet_solve_section(sa, sb, da, db, float(rail.radius), rail.chamfer, guess, r_err)) {
    return false;
  }
  RollSection first;
  const double3 ga = P + d3(guess.off[0]);
  const double3 gb = P + d3(guess.off[guess.count - 1]);
  if (!rail.chamfer) {
    const double3 c = P + d3(guess.center);
    rail.sigma_a = (math::dot(ja.n, c - ga) < 0.0) ? -1.0 : 1.0;
    rail.sigma_b = (math::dot(jb.n, c - gb) < 0.0) ? -1.0 : 1.0;
  }
  first.uv_a = ua;
  first.uv_b = ub;
  roll_project(rail.na, ga, first.uv_a);
  roll_project(rail.nb, gb, first.uv_b);
  rail.fail = RollRail::FAIL_NONE;
  if (!rail.solve(s, first)) {
    *r_err = (rail.fail == RollRail::FAIL_CURVATURE) ? roll_fail_message(rail) :
                                                       "The fillet ball does not fit between "
                                                       "the faces of the edge";
    return false;
  }
  /* The ball touches each face on the side the face leaves the edge to. */
  if (math::dot(first.ta - P, rail.da) <= 0.0 || math::dot(first.tb - P, rail.db) <= 0.0) {
    *r_err = "No fillet of this radius fits between the faces of the edge";
    return false;
  }
  (void)tol;
  rail.sec = {first};
  rail.exact_lo = rail.exact_hi = s;
  return true;
}

/**
 * Stations from the first one out to `lo` and `hi`, closer where the sections turn: the
 * middle of two stations has to lie within a few fit tolerances of their average. Past the
 * ends of an open edge the ball may leave a face; there the march stops, and the face runs
 * on straight from the last station. Inside the edge that is an error. A closed edge runs
 * once around.
 */
static const char *roll_fail_message(const RollRail &rail)
{
  switch (rail.fail) {
    case RollRail::FAIL_OFF_FACE:
      return "The fillet ball runs off a face next to the edge, onto a face beyond it";
    case RollRail::FAIL_CURVATURE:
      return "The radius is too large for the curvature of a face next to the edge";
    default:
      return "The fillet ball does not fit between the faces along the edge";
  }
}

static bool roll_march(RollRail &rail, const double lo, const double hi, const char **r_err)
{
  const double L = rail.spine.length;
  const bool closed = rail.spine.closed;
  const double h_min = 1.0e-5 * L;
  const double h0 = std::min(L / 8.0, std::max(rail.radius, L / 64.0));
  const double dev_max = 8.0 * rail.march_tol;
  const double inside = 1.0e-6 * L;
  const RollSection start = rail.sec.first();
  Vector<RollSection> fwd, back;
  auto dev = [&](const RollSection &a, const RollSection &b, const RollSection &m) {
    double d = 0.0;
    for (const double v : {0.0, 0.5, 1.0}) {
      d = std::max(d, math::distance(m.at(v), (a.at(v) + b.at(v)) * 0.5));
    }
    return d;
  };
  for (int dir = 1; dir >= -1; dir -= 2) {
    if (closed && dir < 0) {
      break;
    }
    Vector<RollSection> &out = (dir > 0) ? fwd : back;
    /* Toward an end where the fillet runs out, the march stops at that end, or where the ball
     * is lost before it. */
    const bool vanish = !closed && rail.vanish[(dir > 0) ? 1 : 0];
    const double end = closed ? start.s + L : (vanish ? ((dir > 0) ? L : 0.0) : ((dir > 0) ? hi : lo));
    RollSection cur = start;
    double2 dua(0.0), dub(0.0);
    double h = h0;
    double h_prev = h0;
    int held = 0;
    while ((end - cur.s) * dir > 1.0e-12 * L) {
      if (fwd.size() + back.size() > 2048) {
        *r_err = "The fillet needs too many sections along the edge";
        return false;
      }
      const double step = std::min(h, fabs(end - cur.s));
      RollSection next = cur;
      next.uv_a = cur.uv_a + dua * (step / h_prev);
      next.uv_b = cur.uv_b + dub * (step / h_prev);
      roll_wrap(rail.na, next.uv_a);
      roll_wrap(rail.nb, next.uv_b);
      RollSection mid = cur;
      mid.uv_a = cur.uv_a + dua * (0.5 * step / h_prev);
      mid.uv_b = cur.uv_b + dub * (0.5 * step / h_prev);
      roll_wrap(rail.na, mid.uv_a);
      roll_wrap(rail.nb, mid.uv_b);
      const double s_next = cur.s + step * dir;
      bool solved = rail.solve(s_next, next) && rail.solve(cur.s + 0.5 * step * dir, mid);
      /* One sample on a rational seam can stick a couple of microns off. The
       * ball from the previous sample is already on both faces; carry it across
       * that tiny step instead of aborting the whole edge. */
      if (!solved && step <= h_min * 2.0 && held < 64) {
        next = cur;
        next.s = s_next;
        mid = cur;
        mid.s = cur.s + 0.5 * step * dir;
        solved = true;
        held++;
      }
      else if (solved) {
        held = 0;
      }
      const double sag = solved ? dev(cur, next, mid) : 1.0e9;
      /* Shrink while the step can still get shorter. A wiggle of a few hundredths
       * of a millimetre that remains at the shortest step is the rational seam,
       * not a corner the ball cannot turn. */
      const double sag_cap = std::max(dev_max, std::min(0.03, 0.15 * rail.radius));
      const bool fine = step <= h_min * 2.0;
      const bool smooth = solved && (sag <= dev_max || (fine && sag <= sag_cap));
      if (!smooth) {
        if (step > h_min) {
          h = 0.5 * step;
          continue;
        }
        const bool past_end = !closed && (s_next < -inside || s_next > L + inside);
        /* Where the ball leaves a face onto the face beyond it, the march stops: the edge
         * may end before, at an end face the fillet meets there. Whether the stations the
         * fillet needs stay inside is up to the caller. */
        if (!solved && (past_end || (!closed && rail.fail == RollRail::FAIL_OFF_FACE))) {
          break;
        }
        if (vanish) {
          break;
        }
        if (fillet_why_on() && step <= h_min * 2.0) {
          fprintf(stderr,
                  "FILLET_SAG s=%.4f step=%.6g sag=%.5f limit=%.5f ok=%d fail=%d "
                  "c=(%.3f,%.3f,%.3f)\n",
                  cur.s,
                  step,
                  sag,
                  dev_max,
                  solved ? 1 : 0,
                  int(rail.fail),
                  cur.c.x,
                  cur.c.y,
                  cur.c.z);
        }
        *r_err = solved ? "The fillet turns too sharply along the edge" :
                      roll_fail_message(rail);
        return false;
      }
      /* The next step starts from where this one went. */
      dua = roll_uv_delta(rail.na, cur.uv_a, next.uv_a);
      dub = roll_uv_delta(rail.nb, cur.uv_b, next.uv_b);
      h_prev = step;
      const bool easy = dev(cur, next, mid) < 0.25 * dev_max;
      out.append(mid);
      out.append(next);
      cur = next;
      if (easy) {
        h = std::min(step * 1.5, L / 4.0);
      }
    }
  }
  /* The end of the edge has to be inside the exact range. */
  const double reach_hi = fwd.is_empty() ? start.s : fwd.last().s;
  if (closed && reach_hi < start.s + L - inside) {
    *r_err = "The fillet ball does not fit between the faces along the edge";
    return false;
  }
  Vector<RollSection> all;
  for (int i = int(back.size()) - 1; i >= 0; i--) {
    all.append(back[i]);
  }
  all.append(start);
  all.extend(fwd);
  if (closed) {
    /* The last station is the first one again, a turn on. */
    all.remove_last();
  }
  rail.sec = std::move(all);
  rail.exact_lo = rail.sec.first().s;
  rail.exact_hi = rail.sec.last().s;
  if (getenv("CORNER_DEBUG")) {
    fprintf(stderr,
            "MARCH L=%g lo=%g hi=%g exact=[%g, %g] vanish=%d%d n=%d width_lo=%g width_hi=%g\n",
            L,
            lo,
            hi,
            rail.exact_lo,
            rail.exact_hi,
            int(rail.vanish[0]),
            int(rail.vanish[1]),
            int(rail.sec.size()),
            math::distance(rail.sec.first().ta, rail.sec.first().tb),
            math::distance(rail.sec.last().ta, rail.sec.last().tb));
  }
  if (!closed) {
    /* How the sections move at the ends, from two stations just inside each. */
    for (const int end : {0, 1}) {
      if (rail.vanish[end]) {
        /* Past the exact range the sections close in on the end instead. */
        continue;
      }
      const RollSection &at = (end == 0) ? rail.sec.first() : rail.sec.last();
      const double delta = ((end == 0) ? 1.0 : -1.0) * 2.0e-3 * L;
      RollSection in1 = at, in2 = at;
      RollSection &v = (end == 0) ? rail.vel_lo : rail.vel_hi;
      RollSection &a = (end == 0) ? rail.acc_lo : rail.acc_hi;
      if (!rail.solve(at.s + delta, in1) || !(in2 = in1, rail.solve(at.s + 2.0 * delta, in2))) {
        *r_err = "The fillet ball does not fit between the faces along the edge";
        return false;
      }
      /* One sided differences of second order at the end. */
      auto diff = [&](const double3 &p0, const double3 &p1, const double3 &p2, double3 &r_v, double3 &r_a) {
        r_v = (p1 * 4.0 - p0 * 3.0 - p2) / (2.0 * delta);
        r_a = (p0 - p1 * 2.0 + p2) / (delta * delta);
      };
      diff(at.ta, in1.ta, in2.ta, v.ta, a.ta);
      diff(at.tb, in1.tb, in2.tb, v.tb, a.tb);
      diff(at.c, in1.c, in2.c, v.c, a.c);
      diff(at.mid, in1.mid, in2.mid, v.mid, a.mid);
    }
  }
  /* The center of the ball must not turn around a point closer than the radius: the face
   * would fold there. The turn is measured over stations some way apart, so that the error
   * of the centers does not show as a turn. */
  if (!rail.chamfer) {
    const double apart = std::max(0.05 * rail.radius, 100.0 * rail.fit_tol);
    const int count = int(rail.sec.size());
    for (int i = 1; i + 1 < count; i++) {
      int ia = i - 1, ic = i + 1;
      while (ia > 0 && math::distance(rail.sec[ia].c, rail.sec[i].c) < apart) {
        ia--;
      }
      while (ic + 1 < count && math::distance(rail.sec[ic].c, rail.sec[i].c) < apart) {
        ic++;
      }
      const double3 a = rail.sec[ia].c, b = rail.sec[i].c, c = rail.sec[ic].c;
      if (math::distance(a, b) < apart || math::distance(b, c) < apart) {
        /* Too close to an end of the stations to measure the turn there. */
        continue;
      }
      const double3 e1 = b - a, e2 = c - b;
      const double l1 = math::length(e1), l2 = math::length(e2);
      if (l1 < 1.0e-12 || l2 < 1.0e-12) {
        continue;
      }
      const double3 bend = math::cross(e1 / l1, e2 / l2);
      const double curv = 2.0 * math::length(bend) / (l1 + l2);
      if (curv < 1.0e-12) {
        continue;
      }
      /* The direction the center path turns to, in the plane of the section. */
      const double3 to = math::normalize(e2 / l2 - e1 / l1);
      double reach = 0.0;
      for (const double v : {0.0, 0.25, 0.5, 0.75, 1.0}) {
        reach = std::max(reach, math::dot(rail.sec[i].at(v) - b, to));
      }
      if (reach * curv >= 1.0 - 1.0e-4) {
        *r_err = "The radius is too large for the curvature of the edge";
        return false;
      }
    }
  }
  return true;
}

/**
 * The fillet face over the stations `lo` to `hi`: the exact sections there, fitted along the
 * edge. Its parameter along the edge is `(s - lo) / (hi - lo)`. Around a closed edge it is
 * `(s - s0) / L` from the first station `s0`, or with `reverse` `1 - (s - s0) / L`.
 * `r_error` is the largest distance of the fit from the sections.
 */
static Nurb *roll_fillet_nurb(const RollRail &rail,
                              const double lo,
                              const double hi,
                              float &r_error,
                              const char **r_err,
                              const bool reverse = false)
{
  const bool closed = rail.spine.closed;
  const double L = rail.spine.length;
  /* The stations inside [lo, hi], and the ends themselves. */
  Vector<RollSection> rows;
  if (closed) {
    rows = rail.sec;
    if (reverse) {
      std::reverse(rows.begin() + 1, rows.end());
    }
  }
  else {
    RollSection a, b;
    if (!rail.section(lo, a) || !rail.section(hi, b)) {
      *r_err = "Could not make the fillet face";
      return nullptr;
    }
    rows.append(a);
    for (const RollSection &r : rail.sec) {
      if (r.s > lo + 1.0e-9 * L && r.s < hi - 1.0e-9 * L) {
        rows.append(r);
      }
    }
    /* Straight on past the exact range, as #RollRail::section runs. */
    const int extra = 4;
    for (int k = 1; k < extra; k++) {
      for (const double end : {lo, hi}) {
        const double edge = (end == lo) ? rail.exact_lo : rail.exact_hi;
        if ((end == lo) ? lo >= edge : hi <= edge) {
          continue;
        }
        RollSection r;
        rail.section(edge + (end - edge) * double(k) / extra, r);
        rows.append(r);
      }
    }
    rows.append(b);
    std::sort(rows.begin(), rows.end(), [](const RollSection &x, const RollSection &y) {
      return x.s < y.s;
    });
  }
  const int count = rail.chamfer ? 2 : 3;
  const int m = int(rows.size());
  if (m < (closed ? 4 : 2)) {
    *r_err = "Could not make the fillet face";
    return nullptr;
  }
  Nurb *samples = ed_nurb_new_surface(m,
                                      count,
                                      2,
                                      short(count),
                                      closed ? CU_NURB_CYCLIC : CU_NURB_ENDPOINT,
                                      CU_NURB_ENDPOINT);
  if (samples == nullptr) {
    *r_err = "Could not make the fillet face";
    return nullptr;
  }
  /* Around a closed edge the parameter follows the sections themselves: the stations go by
   * arc length of the edge samples, which can bunch up near where the edge curve closes,
   * and the fit then misses a kink that is not in the fillet. Nothing maps a station to the
   * parameter of a whole ring. */
  Vector<double> chord;
  if (closed) {
    double total = 0.0;
    for (int i = 0; i < m; i++) {
      chord.append(total);
      const RollSection &a = rows[i];
      const RollSection &b = rows[(i + 1) % m];
      total += math::distance(a.ta, b.ta) + math::distance(a.mid, b.mid) +
               math::distance(a.tb, b.tb);
    }
    if (total <= 0.0) {
      chord.clear();
    }
    for (double &c : chord) {
      c /= total;
    }
  }
  Vector<float> params;
  for (int i = 0; i < m; i++) {
    const RollSection &r = rows[i];
    const double3 ctrl[3] = {r.ta, r.mid, r.tb};
    const double weight[3] = {1.0, r.w, 1.0};
    for (int j = 0; j < count; j++) {
      const int k = rail.chamfer ? (j == 0 ? 0 : 2) : j;
      BPoint &bp = samples->bp[j * m + i];
      copy_v3_v3(bp.vec, f3(ctrl[k]));
      bp.vec[3] = float(weight[k]);
    }
    double u = closed ? (r.s - rows.first().s) / L : (r.s - lo) / (hi - lo);
    if (closed && reverse && i > 0) {
      u = 1.0 - u;
    }
    if (!chord.is_empty()) {
      u = chord[i];
    }
    params.append(float(u));
  }
  bke::nurbs_fit::FitStats stats;
  Nurb *fit = nullptr;
  for (const int max_rows : {bke::nurbs_fit::max_fit_rows, 4 * bke::nurbs_fit::max_fit_rows}) {
    fit = bke::nurbs_fit::fit_rows_u(
        *samples, params, 4, float(rail.fit_tol), max_rows, &stats, -1.0f);
    if (fit != nullptr) {
      break;
    }
  }
  if (fit == nullptr) {
    /* The ball is already on the faces. A fit within 0.05 mm still takes the
     * sharp corner off; the rational seam leaves a wiggle smaller than that. */
    fit = bke::nurbs_fit::fit_rows_u(*samples,
                                     params,
                                     4,
                                     std::max(float(rail.fit_tol), 0.05f),
                                     4 * bke::nurbs_fit::max_fit_rows,
                                     &stats,
                                     -1.0f);
  }
  BKE_nurb_free(samples);
  if (fit == nullptr) {
    *r_err = "Could not fit the fillet face to the rolling ball";
    return nullptr;
  }
  r_error = stats.max_error;
  return fit;
}

/** \} */

/** Samples for a curve along the rail from station `a` to `b`: a station apart, at least 9. */
static int roll_samples(const RollRail &rail, const float a, const float b)
{
  const double lo = std::min(a, b), hi = std::max(a, b);
  int inside = 0;
  for (const RollSection &r : rail.sec) {
    inside += r.s > lo && r.s < hi;
  }
  return std::clamp(inside + 2, 9, 257);
}
