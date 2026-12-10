/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Pattern offset in millimetres. No Blender DNA. Lines meet at a miter, a
 * square join, or a concave intersection. A free spline is sampled and must
 * stay within the published tolerance.
 */

#pragma once

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

namespace blender::geometry {

/** Matches #GARMENT_CORNER_* in DNA. */
constexpr int GEO_GARMENT_CORNER_MITER = 0;
constexpr int GEO_GARMENT_CORNER_SQUARE = 1;
constexpr int GEO_GARMENT_CORNER_CONCAVE = 2;

constexpr double GEO_GARMENT_SPLINE_OFFSET_TOLERANCE_MM = 0.5;

enum eGEOGarmentOffsetStatus : int {
  GEO_GARMENT_OFFSET_OK = 0,
  GEO_GARMENT_OFFSET_SELF_INTERSECTION = 1,
  GEO_GARMENT_OFFSET_TOLERANCE = 2,
  GEO_GARMENT_OFFSET_DEGENERATE = 3,
};

/** One straight net edge, walked from #a to #b. Widths are millimetres. */
struct GEO_GarmentLineEdge {
  double ax = 0.0;
  double ay = 0.0;
  double bx = 0.0;
  double by = 0.0;
  double width_start = 0.0;
  double width_end = 0.0;
  /** Join used at #b, where this edge meets the next. */
  int corner_end = GEO_GARMENT_CORNER_MITER;
};

struct GEO_GarmentOffset {
  int status = GEO_GARMENT_OFFSET_DEGENERATE;
  double error = 0.0;
  double loc_x = 0.0;
  double loc_y = 0.0;
  Vector<double2> points;
};

/**
 * Closed loop of straight edges in walk order. Offset is to the right of each
 * edge, so a counter-clockwise net grows outward. One point per vertex.
 */
GEO_GarmentOffset GEO_garment_offset_lines(Span<GEO_GarmentLineEdge> edges);

/**
 * Circular arc offset. #width is added to the radius (positive grows away from
 * the center). #angle_start and #angle_end are radians.
 */
GEO_GarmentOffset GEO_garment_offset_arc(double cx,
                                         double cy,
                                         double radius,
                                         double angle_start,
                                         double angle_end,
                                         double width,
                                         int segments);

/**
 * Offset of samples already taken along a free spline. Normals are unit
 * vectors to the right of travel. Fails when the chord or the distance back
 * to the source exceeds #tolerance_mm. Does not return those points as a
 * successful cut.
 */
GEO_GarmentOffset GEO_garment_offset_spline(Span<double2> points,
                                            Span<double2> normals,
                                            double width,
                                            double tolerance_mm,
                                            bool closed);

/** Proper crossing of a closed or open polyline, excluding shared endpoints. */
bool GEO_garment_self_intersects(Span<double2> points, bool closed, double2 &r_hit);

}  // namespace blender::geometry
