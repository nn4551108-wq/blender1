/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 *
 * Rational Bézier form of one NURBS surface.
 *
 * Knot insertion (Boehm) raises every internal knot to the degree, so each
 * span becomes a Bézier patch. Evaluation uses de Casteljau on the
 * homogeneous control points and the same rational derivative quotient as
 * #bke::nurbs_deriv. The viewport analysis shader mirrors this evaluation;
 * curvature combs and sections call #evaluate directly, so every analysis
 * image comes from one surface.
 */

#include "BLI_math_vector_types.hh"
#include "BLI_vector.hh"

namespace blender {
struct Nurb;
}

namespace blender::bke::nurbs_bezier {

/** One rational Bezier curve span, with homogeneous points and native knot endpoints. */
struct CurveSegment {
  double t0 = 0.0, t1 = 0.0;
  Vector<double4> cp;
};

/** Positive-weight, continuous NURBS curves of degree 1 through 9. Unlike the viewport
 * surface adapter, this preserves every distinct float knot, including very short spans.
 * Cyclic curves are expanded for one complete traversal. Failure clears the output. */
bool build_curve(const Nurb &nu, Vector<CurveSegment> &r_segments);

struct Patch {
  double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
  int degree_u = 0, degree_v = 0;
  /** Index into #Surface::cp. `(degree_v + 1)` rows of `(degree_u + 1)`. */
  int cp_offset = 0;
};

struct Surface {
  bool ok = false;
  bool cyclic_u = false, cyclic_v = false;
  int spans_u = 0, spans_v = 0;
  double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
  Vector<Patch> patches;
  /** Homogeneous control points `(x*w, y*w, z*w, w)`, patch-major. */
  Vector<double4> cp;
};

struct Eval {
  float3 p, du, dv, duu, duv, dvv, n;
  bool ok = false;
};

/**
 * Split \a nu into Bézier patches covering #BKE_nurbs_domain.
 * \return False when the knots, weights or size cannot be converted. \a r_surf is then `!ok`.
 */
bool build(const Nurb &nu, Surface &r_surf);

/** Point and derivatives in the knot domain. Cyclic directions wrap; others clamp. */
Eval evaluate(const Surface &surf, double u, double v);

}  // namespace blender::bke::nurbs_bezier
