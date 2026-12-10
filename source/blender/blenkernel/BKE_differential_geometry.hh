/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** Local differential geometry from derivatives in the requested coordinate system.
 * No display mesh, parameter speed or finite-difference step enters these measurements. */

#include <cmath>

#include "BLI_math_vector.hh"

namespace blender::bke::differential_geometry {

inline bool finite(const double3 &v)
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

struct CurveGeometry {
  double3 tangent{0}, normal{0}, binormal{0};
  double speed = 0, curvature = 0, torsion = 0;
  bool regular = false, frame_defined = false;
};

inline CurveGeometry curve_geometry(const double3 &d1, const double3 &d2, const double3 &d3)
{
  CurveGeometry r;
  if (!finite(d1) || !finite(d2) || !finite(d3)) {
    return r;
  }
  r.speed = math::length(d1);
  if (!(r.speed > 1.0e-30)) {
    return r;
  }
  r.regular = true;
  r.tangent = d1 / r.speed;
  const double3 cross = math::cross(d1, d2);
  const double area = math::length(cross);
  r.curvature = area / (r.speed * r.speed * r.speed);
  if (!(area > 1.0e-12 * r.speed * math::length(d2))) {
    return r;
  }
  r.binormal = cross / area;
  r.normal = math::cross(r.binormal, r.tangent);
  r.torsion = math::dot(cross, d3) / (area * area);
  r.frame_defined = std::isfinite(r.curvature) && std::isfinite(r.torsion);
  return r;
}

struct SurfaceGeometry {
  double3 normal{0}, tangent_u{0}, tangent_v{0}, principal_1{0}, principal_2{0};
  double E = 0, F = 0, G = 0, e = 0, f = 0, g = 0;
  double gaussian = 0, mean = 0, k1 = 0, k2 = 0;
  bool regular = false, directions_defined = false;
};

/** II = n dot S_ij; shape operator -dn. An outward sphere has negative mean curvature. */
inline SurfaceGeometry surface_geometry(const double3 &du,
                                        const double3 &dv,
                                        const double3 &duu,
                                        const double3 &duv,
                                        const double3 &dvv,
                                        const bool reverse_normal = false)
{
  SurfaceGeometry r;
  if (!finite(du) || !finite(dv) || !finite(duu) || !finite(duv) || !finite(dvv)) {
    return r;
  }
  r.E = math::dot(du, du);
  r.F = math::dot(du, dv);
  r.G = math::dot(dv, dv);
  const double3 cross = math::cross(du, dv);
  const double area = math::length(cross);
  /* Relative independence alone accepts a numerically vanishing tangent paired with a normal
   * tangent. The Gram determinant must be resolved relative to the larger metric axis too. */
  const double metric_scale = std::max(r.E, r.G);
  if (!(r.E > 0 && r.G > 0 && area * area > 1.0e-20 * metric_scale * metric_scale)) {
    return r;
  }
  r.normal = cross / area * (reverse_normal ? -1.0 : 1.0);
  r.e = math::dot(r.normal, duu);
  r.f = math::dot(r.normal, duv);
  r.g = math::dot(r.normal, dvv);
  /* Orthonormalize I before solving II's eigenproblem. This also works for skew parameters. */
  const double a = std::sqrt(r.E);
  const double x = r.F / a;
  const double y = area / a;
  r.tangent_u = du / a;
  r.tangent_v = math::cross(r.normal, r.tangent_u);
  const double3 parameter_v = (dv - r.tangent_u * x) / y;
  const double A = r.e / r.E;
  const double B = (r.f - r.e * x / a) / (a * y);
  const double C = (r.g - 2 * r.f * x / a + r.e * x * x / r.E) / (y * y);
  r.mean = 0.5 * (A + C);
  const double delta = std::hypot(0.5 * (A - C), B);
  r.k1 = r.mean + delta;
  r.k2 = r.mean - delta;
  r.gaussian = A * C - B * B;
  r.regular = std::isfinite(r.gaussian) && std::isfinite(r.mean) && std::isfinite(r.k1) &&
              std::isfinite(r.k2);
  /* At an umbilic the eigenvalues exist, but choosing principal directions is arbitrary. */
  r.directions_defined = r.regular && delta > 1.0e-7 * std::max(std::abs(r.k1), std::abs(r.k2)) &&
                         delta > 0.0;
  if (r.directions_defined) {
    const double angle = 0.5 * std::atan2(2 * B, A - C);
    r.principal_1 = r.tangent_u * std::cos(angle) + parameter_v * std::sin(angle);
    r.principal_2 = math::cross(r.normal, r.principal_1);
  }
  return r;
}

}  // namespace blender::bke::differential_geometry
