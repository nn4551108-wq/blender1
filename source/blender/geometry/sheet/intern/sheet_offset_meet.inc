/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Where carriers meet: three planes, two planes and a cylinder or cone, a cylinder or cone and a
 * plane at one azimuth, a cylinder or cone and a free surface.
 * Part of sheet_offset.inc; included there in the order the code runs.
 */

static bool k_solve3(float a[3][3], float b[3], float3 &r)
{
  for (int col = 0; col < 3; col++) {
    int pivot = col;
    for (int row = col + 1; row < 3; row++) {
      if (fabsf(a[row][col]) > fabsf(a[pivot][col])) {
        pivot = row;
      }
    }
    if (fabsf(a[pivot][col]) < 1.0e-10f) {
      return false;
    }
    if (pivot != col) {
      for (int k = 0; k < 3; k++) {
        std::swap(a[col][k], a[pivot][k]);
      }
      std::swap(b[col], b[pivot]);
    }
    const float div = a[col][col];
    for (int k = col; k < 3; k++) {
      a[col][k] /= div;
    }
    b[col] /= div;
    for (int row = 0; row < 3; row++) {
      if (row == col) {
        continue;
      }
      const float factor = a[row][col];
      for (int k = col; k < 3; k++) {
        a[row][k] -= factor * a[col][k];
      }
      b[row] -= factor * b[col];
    }
  }
  r = float3(b[0], b[1], b[2]);
  return true;
}

static bool k_planes_meet(const KPlane &a, const KPlane &b, const KPlane &c, float3 &r)
{
  if (a.cylinder || b.cylinder || c.cylinder) {
    return false;
  }
  float m[3][3] = {{a.n.x, a.n.y, a.n.z}, {b.n.x, b.n.y, b.n.z}, {c.n.x, c.n.y, c.n.z}};
  float rhs[3] = {math::dot(a.n, a.o), math::dot(b.n, b.o), math::dot(c.n, c.o)};
  return k_solve3(m, rhs, r);
}

/** How far a line tangent to a fillet may miss it and still touch it: a rounding error. */
constexpr float k_tangent_miss = 1.0e-3f;

/**
 * Every point where the line of planes `a` and `b` meets a cylinder or a cone: none, one where
 * the line is tangent or runs along a line of the cone, or two. On a cone only the half where
 * the radius is positive counts. A line tangent to a fillet misses it by a rounding error; that
 * is one point. `r_gap`, when given, is how far the line passes from the surface when it misses.
 */
static void k_two_planes_axial_roots(const KPlane &a,
                                     const KPlane &b,
                                     const KPlane &cyl,
                                     Vector<float3> &r_points,
                                     float *r_gap = nullptr)
{
  r_points.clear();
  if (r_gap != nullptr) {
    *r_gap = 1.0e30f;
  }
  const float3 dir = math::cross(a.n, b.n);
  if (math::length_squared(dir) < 1.0e-12f) {
    return;
  }
  const float3 dn = math::normalize(dir);
  /* A point on both planes: drop the smaller component of the direction and solve 2x2. */
  int drop = 0;
  if (fabsf(dn.y) > fabsf(dn.x)) {
    drop = 1;
  }
  if (fabsf(dn.z) > fabsf(dn[drop])) {
    drop = 2;
  }
  const int u = (drop + 1) % 3;
  const int v = (drop + 2) % 3;
  float m[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
  float rhs[3] = {math::dot(a.n, a.o), math::dot(b.n, b.o), 0.0f};
  m[0][0] = a.n[u];
  m[0][1] = a.n[v];
  m[0][2] = 0.0f;
  m[1][0] = b.n[u];
  m[1][1] = b.n[v];
  m[1][2] = 0.0f;
  m[2][2] = 1.0f;
  float3 uv;
  if (!k_solve3(m, rhs, uv)) {
    return;
  }
  float3 origin(0.0f);
  origin[u] = uv.x;
  origin[v] = uv.y;
  const float3 axis = math::normalize(cyl.axis);
  const float3 rel = origin - cyl.o;
  const float3 rel_d = dn;
  const float3 rel_r = rel - axis * math::dot(rel, axis);
  const float3 dir_r = rel_d - axis * math::dot(rel_d, axis);
  /* The radius along the line is `ra + rb * t`. Without a slope this is the cylinder's
   * quadratic; on a cone the leading term can vanish or turn negative. */
  const float ra = cyl.radius_at(math::dot(rel, axis));
  const float rb = cyl.slope * math::dot(rel_d, axis);
  const float aa = math::length_squared(dir_r) - rb * rb;
  const float bb = 2.0f * math::dot(rel_r, dir_r) - 2.0f * ra * rb;
  const float cc = math::length_squared(rel_r) - ra * ra;
  const float disc = bb * bb - 4.0f * aa * cc;
  auto on_cone_half = [&](const float3 &p) {
    return cyl.radius_at(math::dot(p - cyl.o, axis)) >= 0.0f;
  };
  if (fabsf(aa) < 1.0e-12f) {
    /* Parallel to a line of the cone: one crossing. A cylinder has none. */
    if (cyl.slope == 0.0f || fabsf(bb) < 1.0e-12f) {
      return;
    }
    const float3 p = origin + dn * (-cc / bb);
    if (on_cone_half(p)) {
      r_points.append(p);
    }
    return;
  }
  if (disc < 0.0f) {
    const float t = -bb / (2.0f * aa);
    const float3 p = origin + dn * t;
    const float3 rel_p = p - cyl.o;
    const float3 radial = rel_p - axis * math::dot(rel_p, axis);
    const float rd = math::length(radial);
    const float r_at = cyl.radius_at(math::dot(rel_p, axis));
    if (r_gap != nullptr) {
      *r_gap = fabsf(rd - r_at) / sqrtf(1.0f + cyl.slope * cyl.slope);
    }
    if (rd < 1.0e-8f || fabsf(rd - r_at) > k_tangent_miss) {
      return;
    }
    r_points.append(cyl.o + axis * math::dot(rel_p, axis) + radial * (r_at / rd));
    return;
  }
  const float root = sqrtf(std::max(disc, 0.0f));
  for (const float t : {(-bb - root) / (2.0f * aa), (-bb + root) / (2.0f * aa)}) {
    const float3 p = origin + dn * t;
    if (on_cone_half(p)) {
      r_points.append(p);
    }
  }
  if (r_gap != nullptr) {
    *r_gap = 0.0f;
  }
}

/**
 * The line where two planes meet, then the point of that line on a cylinder or a cone nearest
 * `near` (#k_two_planes_axial_roots). Of two at the same distance, the first.
 */
static bool k_two_planes_cylinder(const KPlane &a, const KPlane &b, const KPlane &cyl, const float3 &near, float3 &r)
{
  Vector<float3> points;
  k_two_planes_axial_roots(a, b, cyl, points);
  for (int i = 0; i < points.size(); i++) {
    if (i == 0 || math::distance_squared(points[i], near) < math::distance_squared(r, near)) {
      r = points[i];
    }
  }
  return !points.is_empty();
}

/**
 * The point of a cylinder or a cone at the same azimuth as `from`, lying on `plane`: where the
 * line of the surface at that azimuth, `o + axis * h + e * radius_at(h)`, crosses the plane.
 */
static bool k_on_cylinder_plane(const KPlane &cyl, const KPlane &plane, const float3 &from, float3 &r)
{
  const float3 axis = math::normalize(cyl.axis);
  const float3 rel = from - cyl.o;
  const float height = math::dot(rel, axis);
  const float3 radial = rel - axis * height;
  const float rd = math::length(radial);
  if (rd < 1.0e-8f || (cyl.slope == 0.0f && cyl.radius <= 1.0e-8f)) {
    return false;
  }
  const float3 e = radial / rd;
  const float nd = math::dot(plane.n, axis) + cyl.slope * math::dot(plane.n, e);
  if (fabsf(nd) < 1.0e-4f) {
    r = cyl.o + axis * height + e * cyl.radius_at(height);
    r -= plane.n * math::dot(plane.n, r - plane.o);
    return true;
  }
  const float h = (math::dot(plane.n, plane.o - cyl.o) - cyl.radius * math::dot(plane.n, e)) / nd;
  r = cyl.o + axis * h + e * cyl.radius_at(h);
  return math::distance(r, from) < 1.0e6f && cyl.radius_at(h) >= 0.0f;
}

/**
 * The direction in which `nu` is ruled: two rows of one weight each, order two, open. Along it, at
 * one parameter across, the patch and its run-on are a straight line. 1 for V, 0 for U, -1 for
 * neither; V first when both are.
 */
static int k_ruled_axis(const Nurb *nu)
{
  if (!is_face_nurb(nu) || nu->bp == nullptr) {
    return -1;
  }
  for (const int axis : {1, 0}) {
    const int pnts = (axis == 0) ? nu->pntsu : nu->pntsv;
    const int order = (axis == 0) ? nu->orderu : nu->orderv;
    const int flag = (axis == 0) ? nu->flagu : nu->flagv;
    if (pnts != 2 || order != 2 || (flag & CU_NURB_CYCLIC) != 0) {
      continue;
    }
    const int pairs = (axis == 0) ? nu->pntsv : nu->pntsu;
    bool same = true;
    for (int k = 0; k < pairs && same; k++) {
      const BPoint &a = (axis == 0) ? nu->bp[k * 2] : nu->bp[k];
      const BPoint &b = (axis == 0) ? nu->bp[k * 2 + 1] : nu->bp[nu->pntsu + k];
      same = a.vec[3] == b.vec[3];
    }
    if (same) {
      return axis;
    }
  }
  return -1;
}

/** The two ends of the line of the ruled `nu` at `across`, its parameter on the other axis. */
static void k_ruled_line(const Nurb *nu, const int axis, const float across, float3 &r_p0, float3 &r_p1)
{
  float p0[3], p1[3];
  if (axis == 1) {
    sheet_face_point(nu, across, 0.0f, p0);
    sheet_face_point(nu, across, 1.0f, p1);
  }
  else {
    sheet_face_point(nu, 0.0f, across, p0);
    sheet_face_point(nu, 1.0f, across, p1);
  }
  r_p0 = float3(p0);
  r_p1 = float3(p1);
}

/**
 * Where the line `p0 + t (p1 - p0)` meets the cylinder or cone `cyl`: the root of
 * |radial(t)|^2 = radius(t)^2 nearest `t_near`, on the half of a cone where the radius is not
 * negative. False when the line misses it.
 */
static bool k_line_on_axial(
    const KPlane &cyl, const float3 &p0, const float3 &p1, const float t_near, float &r_t)
{
  const double3 a(math::normalize(cyl.axis));
  const double3 q = double3(p0) - double3(cyl.o);
  const double3 d = double3(p1) - double3(p0);
  const double h0 = math::dot(q, a);
  const double hd = math::dot(d, a);
  const double3 r0 = q - a * h0;
  const double3 rd = d - a * hd;
  const double s = double(cyl.slope);
  const double R = double(cyl.radius) + s * h0;
  const double A = math::dot(rd, rd) - s * s * hd * hd;
  const double B = 2.0 * (math::dot(r0, rd) - s * hd * R);
  const double C = math::dot(r0, r0) - R * R;
  double roots[2];
  int count = 0;
  if (fabs(A) < 1.0e-14 * std::max(1.0, math::dot(d, d))) {
    if (fabs(B) > 1.0e-20) {
      roots[count++] = -C / B;
    }
  }
  else {
    const double disc = B * B - 4.0 * A * C;
    if (disc >= 0.0) {
      const double sq = sqrt(disc);
      roots[count++] = (-B - sq) / (2.0 * A);
      roots[count++] = (-B + sq) / (2.0 * A);
    }
  }
  bool found = false;
  for (int i = 0; i < count; i++) {
    if (R + s * hd * roots[i] < 0.0) {
      continue;
    }
    if (!found || fabs(roots[i] - t_near) < fabs(double(r_t) - t_near)) {
      r_t = float(roots[i]);
      found = true;
    }
  }
  return found;
}

/**
 * A point of `nu` on the cylinder or cone, nearest `from`. On a ruled patch (the chamfer of a
 * bore rim) the point is where the line of the patch through `from` meets the surface, exactly,
 * and also past the side of the patch, where the line runs on. Otherwise a few projections are
 * enough for a transversal cut.
 */
static bool k_on_cylinder_nurb(const KPlane &cyl, const Nurb *nu, const float3 &from, const float tol, float3 &r)
{
  if (nu == nullptr || !is_face_nurb(nu) || (cyl.slope == 0.0f && cyl.radius <= 1.0e-8f)) {
    return false;
  }
  if (const int axis = k_ruled_axis(nu); axis >= 0) {
    float2 uv;
    project_point(nu, from, nullptr, tol, uv);
    float3 p0, p1;
    k_ruled_line(nu, axis, (axis == 1) ? uv.x : uv.y, p0, p1);
    float t;
    if (!k_line_on_axial(cyl, p0, p1, (axis == 1) ? uv.y : uv.x, t)) {
      return false;
    }
    r = p0 + (p1 - p0) * t;
    return true;
  }
  const float3 axis = math::normalize(cyl.axis);
  float3 p = from;
  float2 seed(0.5f);
  bool have = false;
  for (int iter = 0; iter < 12; iter++) {
    const float3 rel = p - cyl.o;
    const float height = math::dot(rel, axis);
    const float3 radial = rel - axis * height;
    const float rd = math::length(radial);
    /* The nearest point of the line of the surface at this azimuth. */
    const float h_on = (height + cyl.slope * (rd - cyl.radius)) / (1.0f + cyl.slope * cyl.slope);
    if (rd < 1.0e-8f || cyl.radius_at(h_on) < 0.0f) {
      return false;
    }
    const float3 on_cyl = cyl.o + axis * h_on + radial * (cyl.radius_at(h_on) / rd);
    float2 uv;
    project_point(nu, on_cyl, have ? &seed : nullptr, std::max(tol, 1.0e-3f), uv);
    float landed[3];
    sheet_face_point(nu, uv.x, uv.y, landed);
    seed = uv;
    have = true;
    p = float3(landed);
    if (math::distance(p, on_cyl) <= std::max(tol * 10.0f, 1.0e-3f)) {
      r = on_cyl;
      return true;
    }
  }
  return false;
}

/**
 * A plane or a cylinder. A cone is not read: the operators written for cylinders would take its
 * radius at the origin for the radius everywhere. #k_read_law reads it.
 */
bool k_read_plane(const CurveSheetCarrier *carrier, KPlane &r)
{
  if (carrier == nullptr) {
    return false;
  }
  r = {};
  r.carrier_id = carrier->carrier_id;
  r.nu_index = carrier->nu_index;
  r.o = d3f(carrier->origin);
  if (carrier->kind == CU_SHEET_CARRIER_PLANE) {
    r.n = d3f(carrier->normal);
    if (math::length_squared(r.n) < 1.0e-12f) {
      return false;
    }
    r.n = math::normalize(r.n);
    return true;
  }
  if (carrier->kind == CU_SHEET_CARRIER_CYLINDER) {
    r.cylinder = true;
    r.axis = d3f(carrier->axis);
    if (math::length_squared(r.axis) < 1.0e-12f) {
      return false;
    }
    r.axis = math::normalize(r.axis);
    r.radius = float(carrier->radius);
    r.n = r.axis;
    return r.radius > 1.0e-8f;
  }
  return false;
}

static bool k_meet_at(const KPlane &a, const KPlane &b, const KPlane &c, const float3 &near, float3 &r)
{
  const KPlane *planes[3] = {&a, &b, &c};
  const KPlane *cyl = nullptr;
  const KPlane *flat[2] = {nullptr, nullptr};
  int nflat = 0;
  for (const KPlane *plane : planes) {
    if (plane->cylinder) {
      if (cyl != nullptr) {
        return false;
      }
      cyl = plane;
    }
    else if (nflat < 2) {
      flat[nflat++] = plane;
    }
  }
  if (cyl == nullptr) {
    return k_planes_meet(a, b, c, r);
  }
  if (nflat != 2) {
    return false;
  }
  return k_two_planes_cylinder(*flat[0], *flat[1], *cyl, near, r);
}
