/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 *
 * Point and derivatives through order three of NURBS curves and surfaces, in float or double.
 * #BKE_nurb_eval_surface stops at order two and is left as it is.
 *
 * Basis derivatives follow Piegl & Tiller, Algorithm A2.3, with degree `order - 1`, and the
 * rational ones Algorithm A4.4. The float instance is what the match and blend constructors have
 * always used; the double one is the seam measure's, which must stay well below a float ulp.
 */

#include "BLI_math_vector_types.hh"

namespace blender {
struct Nurb;
}

namespace blender::bke::nurbs_deriv {

template<typename T> struct Deriv3 {
  using vec3 = VecBase<T, 3>;
  vec3 point;
  vec3 du, dv;
  vec3 duu, duv, dvv;
  vec3 duuu, duuv, duvv, dvvv;
};

/** Derivatives with respect to the curve's knot parameter (not arc length). */
template<typename T> struct CurveDeriv3 {
  VecBase<T, 3> point, d1, d2, d3;
};

/** Rational NURBS curve, including the full wrapped domain of a cyclic curve. */
template<typename T> bool eval_curve(const Nurb *nu, T u, CurveDeriv3<T> &r);

/**
 * Evaluate surface \a nu at (\a u, \a v) in its local space. A parameter outside the domain
 * extends the end span. \return False for a curve, bad knots or a zero weight.
 *
 * A cyclic direction spans its whole domain. With \a legacy_cyclic it stops `p` spans short of
 * that and extends the last one there instead, as the editors' evaluator always did: match,
 * blend and thicken keep their results until that is changed on its own, with its own gate run.
 */
template<typename T>
bool eval_surface(const Nurb *nu, T u, T v, Deriv3<T> &r, bool legacy_cyclic = false);

/**
 * Global basis of one direction at \a u: \a basis has \a npts entries, all but `order` of them
 * zero. \return False on bad knots.
 */
template<typename T>
bool curve_basis(T u, int npts, int order, const float *knots, T *basis);

/**
 * At a clamped end of one direction, the k-th derivative across it is a combination of the first
 * k + 1 control rows from that end: `S^(k) = sum_i r_w[k][i] P_i`, i counted from the end. For a
 * Bezier direction these are the binomial differences scaled by the degree. Up to the third
 * derivative, and no higher than the degree (the rest is zero). Non-rational only.
 * \return False when that end is not clamped (its first `order` knots differ) or cyclic.
 */
bool end_derivative_weights(
    const float *knots, int npts, int order, bool cyclic, bool at_end, double r_w[4][4]);

}  // namespace blender::bke::nurbs_deriv
