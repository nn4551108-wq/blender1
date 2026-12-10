/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Rolling a section along one chain edge: its sweep, the section across an edge, and the Newton solve that puts the section face on a carrier.
 * Part of sheet_chain.inc; included there in the order the code ran in.
 */
/**
 * The sweep of one chain edge from the samples of its curve, `pts` running the way the
 * chain does: a straight edge or a circular arc. Its origin is the middle of the edge.
 */
static bool fillet_sweep_of(const Span<float3> pts_in, FilletSweep &r_sw)
{
  /* A split puts a sample on top of the one at the cut: those say nothing about the way the
   * edge turns. */
  Vector<float3> pts;
  for (const float3 &p : pts_in) {
    if (pts.is_empty() || math::distance(pts.last(), p) > 1.0e-7f) {
      pts.append(p);
    }
  }
  if (pts.size() >= 2 && math::distance(pts.last(), pts_in.last()) > 0.0f) {
    pts.last() = pts_in.last();
  }
  const int n = int(pts.size());
  if (n < 2) {
    return false;
  }
  float len = 0.0f;
  for (int i = 0; i + 1 < n; i++) {
    len += math::distance(pts[i], pts[i + 1]);
  }
  const float3 a = pts.first();
  const float3 b = pts.last();
  const float chord = math::distance(a, b);
  if (chord < 1.0e-6f * std::max(len, 1.0f)) {
    /* A closed curve: one edge around a whole circle. */
    return false;
  }
  const float3 t = (b - a) / chord;
  float dev = 0.0f;
  int far = 0;
  for (int i = 0; i < n; i++) {
    const float3 q = pts[i] - a;
    const float d = math::length(q - t * math::dot(q, t));
    if (d > dev) {
      dev = d;
      far = i;
    }
  }
  if (dev <= std::max(1.0e-4f * len, 1.0e-6f)) {
    r_sw.turn = false;
    r_sw.dir = t;
    r_sw.origin = (a + b) * 0.5f;
    r_sw.center = float3(0.0f);
    return true;
  }
  /* A circle through both ends and the sample farthest from the chord. */
  const float3 e1 = pts[far] - a;
  const float3 e2 = b - a;
  const float3 w = math::cross(e1, e2);
  if (math::length_squared(w) < 1.0e-20f) {
    return false;
  }
  const float3 center = a + math::cross(e2 * math::length_squared(e1) -
                                            e1 * math::length_squared(e2),
                                        w) /
                                (2.0f * math::length_squared(w));
  const float radius = math::distance(a, center);
  float3 axis = math::cross(a - center, pts[1] - center);
  if (math::length_squared(axis) < 1.0e-20f) {
    axis = w;
  }
  axis = math::normalize(axis);
  const float circ_tol = std::max(2.0e-4f * len, 2.0e-6f);
  for (const float3 &p : pts) {
    if (fabsf(math::distance(p, center) - radius) > circ_tol ||
        fabsf(math::dot(p - center, axis)) > circ_tol)
    {
      return false;
    }
  }
  FilletSweep sw;
  sw.turn = true;
  sw.dir = axis;
  sw.center = center;
  sw.origin = a;
  float span = sw.station(b);
  if (span <= 0.0f) {
    span += 2.0f * float(M_PI);
  }
  /* The samples have to turn one way, from the start to the end. */
  float last = 0.0f;
  for (int i = 1; i < n; i++) {
    float s = sw.station(pts[i]);
    if (s < -1.0e-4f) {
      s += 2.0f * float(M_PI);
    }
    if (s < last - 1.0e-3f || s > span + 1.0e-3f) {
      return false;
    }
    last = s;
  }
  sw.origin = sw.carry(a, 0.5f * span);
  r_sw = sw;
  return true;
}

/**
 * A face of a circular edge, seen in the plane through the axis and the origin of the sweep:
 * a line when it is a plane across the axis, or a cylinder or a cone around it, a circle when
 * it is a sphere or a torus around it. Offsets are from the origin, as for
 * #fillet_face_section.
 */
static bool fillet_face_section_turn(const Nurb *nu,
                                     const FilletSweep &sw,
                                     const float tol,
                                     FilletFaceSection &r_fs)
{
  const float3 ro = sw.origin - sw.center;
  const float ho = math::dot(ro, sw.dir);
  const float3 radial = ro - sw.dir * ho;
  const float ro_len = math::length(radial);
  if (ro_len < 1.0e-9f) {
    return false;
  }
  const float3 er = radial / ro_len;
  /* Each sample turned into the plane through the axis and the origin. */
  constexpr int N = 8;
  Vector<float3> q;
  for (int j = 0; j <= N; j++) {
    for (int i = 0; i <= N; i++) {
      float3 p;
      sheet_face_point(nu, float(i) / N, float(j) / N, p);
      const float3 r = p - sw.center;
      const float h = math::dot(r, sw.dir);
      const float rr = math::length(r - sw.dir * h);
      q.append(er * (rr - ro_len) + sw.dir * (h - ho));
    }
  }
  int i1 = 0;
  for (int i = 1; i < q.size(); i++) {
    if (math::distance(q[i], q[0]) > math::distance(q[i1], q[0])) {
      i1 = i;
    }
  }
  if (math::distance(q[i1], q[0]) < 1.0e-9f) {
    return false;
  }
  const float3 l = math::normalize(q[i1] - q[0]);
  float dev = 0.0f;
  for (const float3 &p : q) {
    const float3 d = p - q[0];
    dev = std::max(dev, math::length(d - l * math::dot(d, l)));
  }
  if (dev <= tol) {
    /* The line has to pass through the origin, as the edge lies on the face. */
    const float3 d0 = -q[0];
    if (math::length(d0 - l * math::dot(d0, l)) > tol) {
      return false;
    }
    r_fs.round = false;
    r_fs.normal = math::normalize(math::cross(math::cross(sw.dir, er), l));
    return true;
  }
  int i2 = 0;
  float best = 0.0f;
  for (int i = 1; i < q.size(); i++) {
    const float area = math::length(math::cross(q[i1] - q[0], q[i] - q[0]));
    if (area > best) {
      best = area;
      i2 = i;
    }
  }
  const float3 a = q[i1] - q[0];
  const float3 b = q[i2] - q[0];
  const float3 axb = math::cross(a, b);
  if (math::length_squared(axb) < 1.0e-14f) {
    return false;
  }
  const float3 center = q[0] + math::cross(b * math::length_squared(a) -
                                               a * math::length_squared(b),
                                           axb) /
                                   (2.0f * math::length_squared(axb));
  const float radius = math::distance(q[0], center);
  for (const float3 &p : q) {
    if (fabsf(math::distance(p, center) - radius) > tol) {
      return false;
    }
  }
  if (fabsf(math::length(center) - radius) > tol) {
    return false;
  }
  r_fs.round = true;
  r_fs.center = center;
  r_fs.radius = radius;
  r_fs.normal = math::normalize(-center);
  return true;
}

/** Unit normal of a carrier at normalized `uv`, either way round. */
bool carrier_normal_uv(const Nurb *nu, const float2 &uv, float3 &r_n)
{
  float3 p, du, dv;
  if (!(face_exact_ok(nu) && face_eval(nu, uv.x, uv.y, p, du, dv))) {
    const float h = 1.0e-3f;
    float3 a, b;
    sheet_face_point(nu, std::min(uv.x + h, 1.0f), uv.y, b);
    sheet_face_point(nu, std::max(uv.x - h, 0.0f), uv.y, a);
    du = b - a;
    sheet_face_point(nu, uv.x, std::min(uv.y + h, 1.0f), b);
    sheet_face_point(nu, uv.x, std::max(uv.y - h, 0.0f), a);
    dv = b - a;
  }
  const float3 n = math::cross(du, dv);
  if (math::length_squared(n) < 1.0e-24f) {
    return false;
  }
  r_n = math::normalize(n);
  return true;
}

/** Unit normal of a carrier where it is closest to `p`, either way round. */
static bool carrier_normal_at(const Nurb *nu, const float3 &p, const float stol, float3 &r_n)
{
  float2 uv;
  project_point(nu, p, nullptr, stol, uv);
  return carrier_normal_uv(nu, uv, r_n);
}

/**
 * A point of a fillet section carried along the edge: by the analytic sweep, or with the
 * rolling ball.
 */
struct FilletPath {
  /** Analytic: the sweep and the point it carries. */
  const FilletSweep *sw = nullptr;
  float3 p = float3(0.0f);
  /** Rolling ball: the rail and the parameter of the point in its section. */
  const RollRail *roll = nullptr;
  float v = 0.0f;

  float3 at(const float s) const
  {
    return (roll != nullptr) ? roll->point(v, s) : sw->carry(p, s);
  }

  /** Derivative of #at by the station. */
  float3 speed(const float s) const
  {
    if (roll == nullptr) {
      return sw->speed(sw->carry(p, s));
    }
    const float h = std::max(1.0e-4f * float(roll->spine.length), 1.0e-6f);
    return (roll->point(v, s + h) - roll->point(v, s - h)) / (2.0f * h);
  }
};

/** Newton on `S(u, v) = path.at(s)` from the given start. UV is normalized. */
static bool sweep_face_newton(const Nurb *nu, const FilletPath &path, float &s, float2 &uv)
{
  if (path.roll == nullptr && !path.sw->turn) {
    float lambda = s;
    const bool ok = line_face_newton(nu, path.p, path.sw->dir, lambda, uv);
    s = lambda;
    return ok;
  }
  const bool cyc[2] = {(nu->flagu & CU_NURB_CYCLIC) != 0, (nu->flagv & CU_NURB_CYCLIC) != 0};
  auto point = [&](const float2 &st) {
    float3 q;
    sheet_face_point(nu, st.x, st.y, q);
    return q;
  };
  auto deriv = [&](const float2 &st, const int axis) {
    const float h = 1.0e-4f;
    float lo = st[axis] - h, hi = st[axis] + h;
    if (!cyc[axis]) {
      lo = std::max(lo, 0.0f);
      hi = std::min(hi, 1.0f);
    }
    float2 a = st, b = st;
    a[axis] = wrap_or_clamp(lo, cyc[axis]);
    b[axis] = wrap_or_clamp(hi, cyc[axis]);
    return (point(b) - point(a)) / (hi - lo);
  };
  for (int iter = 0; iter < 32; iter++) {
    const float3 q = path.at(s);
    const float3 g = point(uv) - q;
    if (math::length(g) <= 1.0e-6f) {
      return true;
    }
    float m[3][3], inv[3][3];
    copy_v3_v3(m[0], deriv(uv, 0));
    copy_v3_v3(m[1], deriv(uv, 1));
    negate_v3_v3(m[2], path.speed(s));
    if (!invert_m3_m3(inv, m)) {
      return false;
    }
    float ng[3], step[3];
    negate_v3_v3(ng, g);
    mul_v3_m3v3(step, inv, ng);
    uv.x = wrap_or_clamp(uv.x + step[0], cyc[0]);
    uv.y = wrap_or_clamp(uv.y + step[1], cyc[1]);
    s += step[2];
  }
  return math::length(point(uv) - path.at(s)) <= 1.0e-5f;
}

/**
 * Where `path` meets the carrier `nu`, from the sign of its
 * distance to the carrier along the path, so a path that only touches the carrier, as it
 * does where the carrier is tangent to the face the path runs on, is found too. Of the
 * meetings within `window` of `want`, the closest one wins; one on the side `prefer` points
 * to (+1 or -1, 0 for neither) counts as half as far. Accepts a touch within `near`.
 */
static bool sweep_face_scan_once(const Nurb *nu,
                                 const FilletPath &path,
                                 const float want,
                                 const float window,
                                 const int prefer,
                                 const float near,
                                 const float stol,
                                 float &r_s,
                                 float2 &r_uv);

/**
 * #sweep_face_scan_once over `window`, then over narrower windows around `want`: where the end
 * face starts on the face the path runs along, tangent to it, the meeting lies right past the
 * end of the end face's carrier, and the carrier boundary and the meeting can fall into one
 * step of the wide scan.
 */
static bool sweep_face_scan(const Nurb *nu,
                            const FilletPath &path,
                            const float want,
                            const float window,
                            const int prefer,
                            const float near,
                            const float stol,
                            float &r_s,
                            float2 &r_uv)
{
  for (const float w : {window, window * 0.125f, window * 0.015625f}) {
    if (sweep_face_scan_once(nu, path, want, w, prefer, near, stol, r_s, r_uv)) {
      return true;
    }
  }
  return false;
}

static bool sweep_face_scan_once(const Nurb *nu,
                                 const FilletPath &path,
                                 const float want,
                                 const float window,
                                 const int prefer,
                                 const float near,
                                 const float stol,
                                 float &r_s,
                                 float2 &r_uv)
{
  constexpr int N = 96;
  auto signed_dist = [&](const float s, float2 &uv, const bool seeded) {
    const float3 q = path.at(s);
    /* Only the side of the face is asked for here, not the point on it: the projection is
     * accepted at `stol`, as everywhere else, and a foot that lands on the neighbouring part
     * of a carrier still gives the right sign. Asking for a hundredth of that made the seeded
     * Newton miss and pay the global search at nearly every station. */
    const float d = project_point(nu, q, seeded ? &uv : nullptr, stol, uv, seeded);
    float3 on, n;
    sheet_face_point(nu, uv.x, uv.y, on);
    if (!carrier_normal_uv(nu, uv, n)) {
      return d;
    }
    return (math::dot(q - on, n) < 0.0f) ? -d : d;
  };
  Array<float> ss(N + 1), ds(N + 1);
  Array<float2> uvs(N + 1);
  float2 uv(0.5f);
  for (int k = 0; k <= N; k++) {
    ss[k] = want - window + 2.0f * window * float(k) / float(N);
    ds[k] = signed_dist(ss[k], uv, k > 0);
    uvs[k] = uv;
  }
  bool found = false;
  float best_score = 1.0e30f;
  auto consider = [&](const float s, const float2 &at) {
    float score = fabsf(s - want);
    if (prefer != 0 && (s - want) * float(prefer) < 0.0f) {
      score *= 2.0f;
    }
    if (score < best_score) {
      best_score = score;
      r_s = s;
      r_uv = at;
      found = true;
    }
  };
  const float step = 2.0f * window / float(N);
  for (int k = 0; k < N; k++) {
    if ((ds[k] < 0.0f) == (ds[k + 1] < 0.0f)) {
      continue;
    }
    /* A jump of the projection to another part of the carrier is no crossing. */
    const float reach = math::length(path.speed(ss[k])) * step * 2.0f + near;
    if (fabsf(ds[k]) + fabsf(ds[k + 1]) > reach) {
      continue;
    }
    float a = ss[k], b = ss[k + 1], da = ds[k];
    float2 at = uvs[k];
    for (int iter = 0; iter < 30; iter++) {
      const float m = 0.5f * (a + b);
      const float dm = signed_dist(m, at, true);
      if ((dm < 0.0f) == (da < 0.0f)) {
        a = m;
        da = dm;
      }
      else {
        b = m;
      }
    }
    const float s = 0.5f * (a + b);
    if (fabsf(signed_dist(s, at, true)) <= near) {
      consider(s, at);
    }
  }
  /* Touches: a dip of the distance that does not change its sign. */
  for (int k = 1; k < N; k++) {
    if (!(fabsf(ds[k]) <= fabsf(ds[k - 1]) && fabsf(ds[k]) <= fabsf(ds[k + 1]))) {
      continue;
    }
    float a = ss[k - 1], b = ss[k + 1];
    float2 at = uvs[k];
    for (int iter = 0; iter < 40; iter++) {
      const float m1 = a + (b - a) / 3.0f;
      const float m2 = b - (b - a) / 3.0f;
      float2 u1 = at, u2 = at;
      if (fabsf(signed_dist(m1, u1, true)) < fabsf(signed_dist(m2, u2, true))) {
        b = m2;
        at = u1;
      }
      else {
        a = m1;
        at = u2;
      }
    }
    const float s = 0.5f * (a + b);
    if (fabsf(signed_dist(s, at, true)) <= near) {
      consider(s, at);
    }
  }
  return found;
}
static void curve_set_roll_section(Curve *cu,
                                   CurveSheetCurve *curve,
                                   const RollSection &rs,
                                   bool chamfer);
static bool coedge_sweep(Curve *cu,
                         const CurveSheetEdge *edge,
                         FilletSweep &r_sw,
                         Span<float3> pts = {});
static bool coedge_ring_sweep(
    Curve *cu, const CurveSheetEdge *edge, const float3 &origin, float tol, FilletSweep &r_sw);

