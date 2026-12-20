/* SPDX-FileCopyrightText: 2025 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 */

#pragma once

#include "BKE_curves.hh"

namespace blender::geometry {

enum class FitMethod {
  /**
   * Iteratively removes knots/control points with the least error starting with a dense curve.
   */
  Refit,
  /**
   * Uses a least squares solver to recursively find the control points.
   */
  Split
};

/**
 * Fit the selected curves to Bézier curves.
 *
 * \param src_curves: The input curves.
 * \param curve_selection: A selection of curves to fit. The selected curves will be replaced by
 * the fitted bézier curves and the unselected curves are copied to the output geometry.
 * \param thresholds: A error threshold (fit distance) for each input curve. The fitted curve
 * should be within this distance.
 * \param corners: Boolean value for each input point. When this is true, the point is treated as a
 * corner in the curve fitting. The resulting bézier curve will include this point and the handles
 * will be "free", resulting in a sharp corner.
 * \param method: The fitting algorithm to use. See #FitMethod.
 */
bke::CurvesGeometry fit_poly_to_bezier_curves(const bke::CurvesGeometry &src_curves,
                                              const IndexMask &curve_selection,
                                              const VArray<float> &thresholds,
                                              const VArray<bool> &corners,
                                              FitMethod method,
                                              const bke::AttributeFilter &attribute_filter);

/**
 * Detect corners of poly curves. Returns a true for every point that is a corner.
 *
 * \param positions: 3D position of every point.
 * \param points_by_curve: Points for every curve.
 * \param curve_selection: A selection of curves to check. The unselected curves corners will be
 * filled with false.
 * \param corner_radius_min: Corners on the curve between points below this radius are ignored.
 * \param corner_radius_max: Corners on the curve above this radius are ignored.
 * \param samples_max: Prevent testing corners beyond this many points
 * (prevents a large radius taking excessive time to compute).
 * \param corner_angles: Angles above this value are considered corners
 * (higher value for fewer corners).
 */
Array<bool> detect_corners_from_poly(Span<float3> positions,
                                     OffsetIndices<int> points_by_curve,
                                     const IndexMask &curve_selection,
                                     const VArray<float> &corner_radius_min,
                                     const VArray<float> &corner_radius_max,
                                     const VArray<int> &samples_max,
                                     const VArray<float> &corner_angles);

}  // namespace blender::geometry
