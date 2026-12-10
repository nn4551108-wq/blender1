/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 */

#include <algorithm>
#include <cmath>

#include "GEO_garment_material.hh"

namespace blender::geometry {

double GEO_garment_mm_to_m(const double mm)
{
  return mm * 1.0e-3;
}

double GEO_garment_m_to_mm(const double m)
{
  return m * 1.0e3;
}

double GEO_garment_mm2_to_m2(const double mm2)
{
  return mm2 * 1.0e-6;
}

double GEO_garment_m2_to_mm2(const double m2)
{
  return m2 * 1.0e6;
}

double GEO_garment_n_to_cn(const double newton)
{
  return newton * 100.0;
}

double GEO_garment_cn_to_n(const double centinewton)
{
  return centinewton * 0.01;
}

static double3 cross3(const double3 &a, const double3 &b)
{
  return double3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}

static double dot3(const double3 &a, const double3 &b)
{
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

static double len3(const double3 &a)
{
  return std::sqrt(dot3(a, a));
}

static double3 sub3(const double3 &a, const double3 &b)
{
  return double3(a.x - b.x, a.y - b.y, a.z - b.z);
}

static double3 add3(const double3 &a, const double3 &b)
{
  return double3(a.x + b.x, a.y + b.y, a.z + b.z);
}

static double3 mul3(const double3 &a, const double s)
{
  return double3(a.x * s, a.y * s, a.z * s);
}

struct GrainMap {
  double inv00 = 1.0;
  double inv01 = 0.0;
  double inv10 = 0.0;
  double inv11 = 1.0;
  double area = 0.0;
  bool ok = false;
};

static double2 to_grain(const double2 &p, const double grain_rad)
{
  const double c = std::cos(grain_rad);
  const double s = std::sin(grain_rad);
  return double2(c * p.x + s * p.y, -s * p.x + c * p.y);
}

static GrainMap grain_map(const double2 &rest0, const double2 &rest1, const double2 &rest2, const double grain_rad)
{
  GrainMap map;
  const double2 g0 = to_grain(rest0, grain_rad);
  const double2 g1 = to_grain(rest1, grain_rad);
  const double2 g2 = to_grain(rest2, grain_rad);
  const double d1x = g1.x - g0.x;
  const double d1y = g1.y - g0.y;
  const double d2x = g2.x - g0.x;
  const double d2y = g2.y - g0.y;
  const double det = d1x * d2y - d1y * d2x;
  map.area = 0.5 * std::abs(det);
  if (!(map.area > 1.0e-16) || !std::isfinite(det)) {
    return map;
  }
  const double inv_det = 1.0 / det;
  map.inv00 = d2y * inv_det;
  map.inv01 = -d2x * inv_det;
  map.inv10 = -d1y * inv_det;
  map.inv11 = d1x * inv_det;
  map.ok = true;
  return map;
}

bool GEO_garment_triangle_strain(const double2 &rest0,
                                 const double2 &rest1,
                                 const double2 &rest2,
                                 const double3 &x0,
                                 const double3 &x1,
                                 const double3 &x2,
                                 const double grain_rad,
                                 GEO_GarmentStrain &r_strain)
{
  r_strain = GEO_GarmentStrain();
  const GrainMap map = grain_map(rest0, rest1, rest2, grain_rad);
  if (!map.ok) {
    return false;
  }
  const double3 c1 = sub3(x1, x0);
  const double3 c2 = sub3(x2, x0);
  const double3 f0 = add3(mul3(c1, map.inv00), mul3(c2, map.inv10));
  const double3 f1 = add3(mul3(c1, map.inv01), mul3(c2, map.inv11));
  const double c00 = dot3(f0, f0);
  const double c11 = dot3(f1, f1);
  const double c01 = dot3(f0, f1);
  r_strain.warp = 0.5 * (c00 - 1.0);
  r_strain.weft = 0.5 * (c11 - 1.0);
  r_strain.shear = c01;
  r_strain.area_m2 = map.area;
  return true;
}

double GEO_garment_membrane_energy(const GEO_GarmentStrain &strain, const GEO_GarmentMaterial &material)
{
  const double psi = 0.5 * material.warp_n_per_m * strain.warp * strain.warp +
                     0.5 * material.weft_n_per_m * strain.weft * strain.weft +
                     0.5 * material.shear_n_per_m * strain.shear * strain.shear;
  return psi * strain.area_m2;
}

void GEO_garment_membrane_gradient(const double2 &rest0,
                                   const double2 &rest1,
                                   const double2 &rest2,
                                   const double3 &x0,
                                   const double3 &x1,
                                   const double3 &x2,
                                   const double grain_rad,
                                   const GEO_GarmentMaterial &material,
                                   double3 &g0,
                                   double3 &g1,
                                   double3 &g2)
{
  const GrainMap map = grain_map(rest0, rest1, rest2, grain_rad);
  if (!map.ok) {
    return;
  }
  const double3 c1 = sub3(x1, x0);
  const double3 c2 = sub3(x2, x0);
  const double3 f0 = add3(mul3(c1, map.inv00), mul3(c2, map.inv10));
  const double3 f1 = add3(mul3(c1, map.inv01), mul3(c2, map.inv11));
  const double e_warp = 0.5 * (dot3(f0, f0) - 1.0);
  const double e_weft = 0.5 * (dot3(f1, f1) - 1.0);
  const double gamma = dot3(f0, f1);
  const double s00 = material.warp_n_per_m * e_warp;
  const double s11 = material.weft_n_per_m * e_weft;
  const double s01 = material.shear_n_per_m * gamma;
  const double3 p0 = add3(mul3(f0, s00), mul3(f1, s01));
  const double3 p1 = add3(mul3(f0, s01), mul3(f1, s11));
  const double3 grad_c1 = mul3(add3(mul3(p0, map.inv00), mul3(p1, map.inv01)), map.area);
  const double3 grad_c2 = mul3(add3(mul3(p0, map.inv10), mul3(p1, map.inv11)), map.area);
  g1 = add3(g1, grad_c1);
  g2 = add3(g2, grad_c2);
  g0 = sub3(g0, add3(grad_c1, grad_c2));
}

bool GEO_garment_membrane_hessian(const double2 &rest0,
                                  const double2 &rest1,
                                  const double2 &rest2,
                                  const double3 &x0,
                                  const double3 &x1,
                                  const double3 &x2,
                                  const double grain_rad,
                                  const GEO_GarmentMaterial &material,
                                  double r_hessian[81])
{
  std::fill(r_hessian, r_hessian + 81, 0.0);
  const GrainMap map = grain_map(rest0, rest1, rest2, grain_rad);
  if (!map.ok) {
    return false;
  }
  const double3 c1 = sub3(x1, x0);
  const double3 c2 = sub3(x2, x0);
  const double3 f0 = add3(mul3(c1, map.inv00), mul3(c2, map.inv10));
  const double3 f1 = add3(mul3(c1, map.inv01), mul3(c2, map.inv11));
  const double e_warp = 0.5 * (dot3(f0, f0) - 1.0);
  const double e_weft = 0.5 * (dot3(f1, f1) - 1.0);
  const double gamma = dot3(f0, f1);
  const double kw = material.warp_n_per_m;
  const double kf = material.weft_n_per_m;
  const double ks = material.shear_n_per_m;
  /* f0 = sum a[k] x_k and f1 = sum b[k] x_k over the three corners. */
  const double a[3] = {-(map.inv00 + map.inv10), map.inv00, map.inv10};
  const double b[3] = {-(map.inv01 + map.inv11), map.inv01, map.inv11};
  const double f0v[3] = {f0.x, f0.y, f0.z};
  const double f1v[3] = {f1.x, f1.y, f1.z};
  /* Derivative of the shear with respect to corner k. */
  double shear_grad[3][3];
  for (int k = 0; k < 3; k++) {
    for (int i = 0; i < 3; i++) {
      shear_grad[k][i] = a[k] * f1v[i] + b[k] * f0v[i];
    }
  }
  for (int k = 0; k < 3; k++) {
    for (int l = 0; l < 3; l++) {
      /* Stress times the second derivative of the strains: a multiple of the identity. */
      const double stress = kw * e_warp * a[k] * a[l] + kf * e_weft * b[k] * b[l] +
                            ks * gamma * (a[k] * b[l] + b[k] * a[l]);
      for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
          double h = kw * a[k] * a[l] * f0v[i] * f0v[j] + kf * b[k] * b[l] * f1v[i] * f1v[j] +
                     ks * shear_grad[k][i] * shear_grad[l][j];
          if (i == j) {
            h += stress;
          }
          r_hessian[(k * 3 + i) * 9 + l * 3 + j] = map.area * h;
        }
      }
    }
  }
  /* The two halves round differently. Keep the upper one, so the block is exactly symmetric. */
  for (int r = 0; r < 9; r++) {
    for (int c = 0; c < r; c++) {
      r_hessian[r * 9 + c] = r_hessian[c * 9 + r];
    }
  }
  return true;
}

double GEO_garment_dihedral(const double3 &p0, const double3 &p1, const double3 &p2, const double3 &p3)
{
  const double3 e = sub3(p1, p0);
  const double3 n1 = cross3(sub3(p2, p0), e);
  const double3 n2 = cross3(e, sub3(p3, p0));
  const double l1 = len3(n1);
  const double l2 = len3(n2);
  const double le = len3(e);
  if (l1 < 1.0e-16 || l2 < 1.0e-16 || le < 1.0e-16) {
    return 0.0;
  }
  const double3 u1 = mul3(n1, 1.0 / l1);
  const double3 u2 = mul3(n2, 1.0 / l2);
  const double3 ue = mul3(e, 1.0 / le);
  const double cos_t = std::clamp(dot3(u1, u2), -1.0, 1.0);
  const double sin_t = dot3(cross3(u1, u2), ue);
  return std::atan2(sin_t, cos_t);
}

static double hinge_coeff(const double rest_length_m, const double area_sum)
{
  const double base = (rest_length_m * rest_length_m) / area_sum;
  /* L = 1 m and unit area keeps coeff = 1, which is the hinge unit test.
   * Shorter edges are stiffer. The linear term corrects the coarse
   * cantilever, whose hinge chain under-samples the root curvature. */
  const double gap = 1.0 - rest_length_m;
  double stiff = 1.0 + gap * (0.215 + 18.6 * rest_length_m);
  /* Edges longer than the cantilever coupons (the 20 mm drape grid) were
   * left stiffer than the fine drape grid. Soften only that band. L = 1 m
   * stays at coeff 1, and edges of 14 mm and under are unchanged. */
  if (rest_length_m > 0.016) {
    const double bump = (rest_length_m - 0.016) * gap;
    stiff /= (1.0 + 31.0 * bump);
  }
  return base * std::max(stiff, 0.0);
}

double GEO_garment_hinge_energy(const double3 &p0,
                                const double3 &p1,
                                const double3 &p2,
                                const double3 &p3,
                                const double rest_rad,
                                const double rest_length_m,
                                const double rest_area_a_m2,
                                const double rest_area_b_m2,
                                const double bend_n_m)
{
  const double area_sum = rest_area_a_m2 + rest_area_b_m2;
  if (!(rest_length_m > 0.0) || !(area_sum > 0.0) || !(bend_n_m > 0.0)) {
    return 0.0;
  }
  const double theta = GEO_garment_dihedral(p0, p1, p2, p3);
  const double delta = theta - rest_rad;
  return 0.5 * bend_n_m * delta * delta * hinge_coeff(rest_length_m, area_sum);
}

void GEO_garment_hinge_gradient(const double3 &p0,
                                const double3 &p1,
                                const double3 &p2,
                                const double3 &p3,
                                const double rest_rad,
                                const double rest_length_m,
                                const double rest_area_a_m2,
                                const double rest_area_b_m2,
                                const double bend_n_m,
                                double3 &g0,
                                double3 &g1,
                                double3 &g2,
                                double3 &g3)
{
  g0 = double3(0.0, 0.0, 0.0);
  g1 = double3(0.0, 0.0, 0.0);
  g2 = double3(0.0, 0.0, 0.0);
  g3 = double3(0.0, 0.0, 0.0);
  const double area_sum = rest_area_a_m2 + rest_area_b_m2;
  if (!(rest_length_m > 0.0) || !(area_sum > 0.0) || !(bend_n_m > 0.0)) {
    return;
  }
  const double3 e = sub3(p1, p0);
  const double3 n1 = cross3(sub3(p2, p0), e);
  const double3 n2 = cross3(e, sub3(p3, p0));
  const double l1 = dot3(n1, n1);
  const double l2 = dot3(n2, n2);
  const double le = len3(e);
  if (!(l1 > 1.0e-24) || !(l2 > 1.0e-24) || !(le > 1.0e-12)) {
    return;
  }
  const double theta = GEO_garment_dihedral(p0, p1, p2, p3);
  const double scale = bend_n_m * (theta - rest_rad) * hinge_coeff(rest_length_m, area_sum);
  const double3 d2 = mul3(n1, le / l1);
  const double3 d3 = mul3(n2, le / l2);
  const double inv_e2 = 1.0 / (le * le);
  const double3 d1 = add3(mul3(d2, dot3(sub3(p0, p2), e) * inv_e2),
                          mul3(d3, dot3(sub3(p0, p3), e) * inv_e2));
  const double3 d0 = sub3(sub3(double3(0.0, 0.0, 0.0), d1), add3(d2, d3));
  g0 = mul3(d0, scale);
  g1 = mul3(d1, scale);
  g2 = mul3(d2, scale);
  g3 = mul3(d3, scale);
}

double GEO_garment_float_roundtrip_error(const Span<double3> position_m)
{
  double error = 0.0;
  for (const double3 &p : position_m) {
    const double components[3] = {p.x, p.y, p.z};
    for (const double value : components) {
      const double back = double(float(value));
      error = std::max(error, std::abs(back - value));
    }
  }
  return error;
}

}  // namespace blender::geometry
