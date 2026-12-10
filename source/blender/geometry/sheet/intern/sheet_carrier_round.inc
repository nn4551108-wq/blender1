/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Recognizing a sphere from its surface (L5.1 of memo/local_edit_core_plan.md). A NURBS sphere,
 * the primitive or a rational patch cut from one, carries UNKNOWN when it was sewn into a sheet.
 * A step that needs its kind asks once, the way a pull asks for a plane (#carrier_guess_plane).
 *
 * The test is exact to the stored floats: a sphere through four points of the patch, then every
 * point of a grid with six points in each span of each direction within float noise of it. Six
 * per span is more than the degree of the squared distance of a rational quadratic patch from a
 * point, so a patch that passes is the sphere, not only near it at the samples.
 * Part of sheet_kind.inc; included there after the carrier setters.
 */

/** Center and radius of the sphere through four points, or false when they lie in one plane. */
static bool k_sphere_through(const float3 p[4], float3 &r_center, float &r_radius)
{
  double m[3][3], b[3];
  for (int i = 0; i < 3; i++) {
    const double3 d = double3(p[i + 1]) - double3(p[0]);
    m[i][0] = 2.0 * d.x;
    m[i][1] = 2.0 * d.y;
    m[i][2] = 2.0 * d.z;
    b[i] = math::length_squared(double3(p[i + 1])) - math::length_squared(double3(p[0]));
  }
  const double det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
                     m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
                     m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  const double scale = math::length_squared(double3(p[1]) - double3(p[0])) *
                       math::length(double3(p[2]) - double3(p[0])) * 8.0;
  if (!(fabs(det) > 1.0e-9 * std::max(scale, 1.0e-30))) {
    return false;
  }
  auto col = [&](const int c) {
    double t[3][3];
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        t[i][j] = (j == c) ? b[i] : m[i][j];
      }
    }
    return t[0][0] * (t[1][1] * t[2][2] - t[1][2] * t[2][1]) -
           t[0][1] * (t[1][0] * t[2][2] - t[1][2] * t[2][0]) +
           t[0][2] * (t[1][0] * t[2][1] - t[1][1] * t[2][0]);
  };
  const double3 c(col(0) / det, col(1) / det, col(2) / det);
  r_center = float3(c);
  r_radius = float(math::distance(c, double3(p[0])));
  return std::isfinite(r_radius) && r_radius > 0.0f;
}

/** Number of polynomial spans along U (`axis` 0) or V of `nu`, at least one. */
static int k_nurb_spans(const Nurb *nu, const int axis)
{
  const float *knots = (axis == 0) ? nu->knotsu : nu->knotsv;
  const int pnts = (axis == 0) ? nu->pntsu : nu->pntsv;
  const int order = (axis == 0) ? nu->orderu : nu->orderv;
  if (knots == nullptr) {
    return 1;
  }
  const bool cyclic = ((axis == 0 ? nu->flagu : nu->flagv) & CU_NURB_CYCLIC) != 0;
  const int last = cyclic ? pnts + order - 1 : pnts;
  int spans = 0;
  for (int k = order - 1; k < last; k++) {
    spans += int(knots[k + 1] > knots[k]);
  }
  return std::max(spans, 1);
}

/**
 * Write SPHERE on an UNKNOWN `carrier` whose patch is a sphere, with the GUESSED flag as for the
 * other kinds recognized from the surface. A carrier that has a kind is left alone.
 */
static void carrier_guess_sphere(Curve *cu, CurveSheetCarrier *carrier)
{
  if (carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_UNKNOWN) {
    return;
  }
  const Nurb *nu = nurb_at(cu, carrier->nu_index);
  if (!is_face_nurb(nu) || nu->bp == nullptr) {
    return;
  }
  auto at = [&](const float u, const float v) {
    float p[3];
    sheet_face_point(nu, u, v, p);
    return float3(p);
  };
  const float3 four[4] = {at(0.21f, 0.33f), at(0.77f, 0.18f), at(0.38f, 0.81f), at(0.86f, 0.64f)};
  float3 center;
  float radius;
  if (!k_sphere_through(four, center, radius)) {
    return;
  }
  /* A nearly flat patch fits a huge sphere badly conditioned; leave it to the plane test. */
  float3 lo(1.0e30f), hi(-1.0e30f);
  for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
    lo = math::min(lo, float3(nu->bp[i].vec));
    hi = math::max(hi, float3(nu->bp[i].vec));
  }
  if (radius > 1.0e3f * math::distance(lo, hi)) {
    return;
  }
  const float noise = sheet_float_noise(center + float3(radius)) + 1.0e-6f * radius;
  const int nu_n = 6 * k_nurb_spans(nu, 0);
  const int nv_n = 6 * k_nurb_spans(nu, 1);
  for (int j = 0; j <= nv_n; j++) {
    for (int i = 0; i <= nu_n; i++) {
      const float3 p = at(float(i) / nu_n, float(j) / nv_n);
      if (fabsf(math::distance(p, center) - radius) > noise) {
        return;
      }
    }
  }
  carrier_set_sphere(cu, carrier, center, radius, CU_SHEET_CARRIER_GUESSED);
}

/**
 * Write TORUS on an UNKNOWN `carrier` whose patch is a torus around one of its parameter
 * directions, with the GUESSED flag. The NURBS torus primitive turns its tube circle around the
 * axis along U; a patch cut from it does the same. The axis is the normal of the circle the patch
 * row at the middle of V draws; the center of that circle is on it. Each row along U is then a
 * circle around the axis, and each column along V a circle of the tube: checked on a grid as dense
 * as for the sphere, against float noise.
 */
static void carrier_guess_torus(Curve *cu, CurveSheetCarrier *carrier)
{
  if (carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_UNKNOWN) {
    return;
  }
  const Nurb *nu = nurb_at(cu, carrier->nu_index);
  if (!is_face_nurb(nu) || nu->bp == nullptr) {
    return;
  }
  auto at = [&](const float u, const float v) {
    float p[3];
    sheet_face_point(nu, u, v, p);
    return float3(p);
  };
  for (const int around : {0, 1}) {
    /* Three points of one row around the axis give its circle. */
    auto row = [&](const float t, const float s) {
      return (around == 0) ? at(s, t) : at(t, s);
    };
    const float3 a = row(0.5f, 0.1f), b = row(0.5f, 0.45f), c = row(0.5f, 0.8f);
    const float3 n = math::cross(b - a, c - a);
    if (math::length_squared(n) < 1.0e-20f) {
      continue;
    }
    const float3 axis = math::normalize(n);
    /* The circumcenter of a, b, c. */
    const float3 ab = b - a, ac = c - a;
    const float3 w = math::cross(ab, ac);
    const float3 center = a + (math::cross(w, ab) * math::length_squared(ac) +
                               math::cross(ac, w) * math::length_squared(ab)) /
                                  (2.0f * math::length_squared(w));
    /* The tube center at the middle row: the mean of the tube circle there. */
    const float3 p0 = row(0.0f, 0.3f), p1 = row(0.5f, 0.3f), p2 = row(0.25f, 0.3f);
    auto ring = [&](const float3 &p) {
      const float3 r = p - center;
      return std::pair<float, float>(math::length(r - axis * math::dot(r, axis)),
                                     math::dot(r, axis));
    };
    /* Major and minor radii from three points of one tube circle, in the (radial, axial) plane. */
    const auto [x0, y0] = ring(p0);
    const auto [x1, y1] = ring(p1);
    const auto [x2, y2] = ring(p2);
    const float d = 2.0f * (x0 * (y1 - y2) + x1 * (y2 - y0) + x2 * (y0 - y1));
    if (fabsf(d) < 1.0e-12f) {
      continue;
    }
    const float s0 = x0 * x0 + y0 * y0, s1 = x1 * x1 + y1 * y1, s2 = x2 * x2 + y2 * y2;
    const float major = (s0 * (y1 - y2) + s1 * (y2 - y0) + s2 * (y0 - y1)) / d;
    const float shift = (s0 * (x2 - x1) + s1 * (x0 - x2) + s2 * (x1 - x0)) / d;
    const float minor = std::hypot(x0 - major, y0 - shift);
    if (!(major > minor) || !(minor > 0.0f)) {
      continue;
    }
    const float3 origin = center + axis * shift;
    const float noise = sheet_float_noise(origin + float3(major)) + 1.0e-6f * major;
    const int nu_n = 6 * k_nurb_spans(nu, 0);
    const int nv_n = 6 * k_nurb_spans(nu, 1);
    bool on = true;
    for (int j = 0; j <= nv_n && on; j++) {
      for (int i = 0; i <= nu_n && on; i++) {
        const float3 r = at(float(i) / nu_n, float(j) / nv_n) - origin;
        const float h = math::dot(r, axis);
        const float rr = math::length(r - axis * h);
        on = fabsf(std::hypot(rr - major, h) - minor) <= noise;
      }
    }
    if (on) {
      carrier_set_torus(cu, carrier, origin, axis, major, minor, CU_SHEET_CARRIER_GUESSED);
      return;
    }
  }
}
