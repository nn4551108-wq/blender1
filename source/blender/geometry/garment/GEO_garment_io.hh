/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Millimetre SVG and a narrow DXF. The DXF uses only the named layers. Each edge is one entity
 * that holds it exactly: LINE, ARC, CIRCLE, SPLINE (NURBS with its knots and weights), or an
 * LWPOLYLINE for sampled lines. What DXF has no entity for goes in TEXT records on the same layer
 * just before the entity they describe:
 *   PIECE <index> <name>, PART <body part>        a piece and its body part;
 *   EDGE <ordinal> <role> [<flip>]                the next entity is that edge, flip 1 when it is
 *                                                 written the other way round;
 *   RULE <ordinal> <type> <anchor> <value> <pair> [<direction>]   a notch;
 *   ANGLE <degrees>                               the grain;
 *   ALLOW <ordinal> <width start> <width end> <corner start> <corner end> <direction> [<hem>]
 *                                                 a seam allowance, or a hem fold when hem is 1;
 *                                                 no entity follows.
 */

#pragma once

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

namespace blender::geometry {

enum eGEOGarmentLayer : int {
  GEO_GARMENT_LAYER_NET = 0,
  GEO_GARMENT_LAYER_CUT = 1,
  GEO_GARMENT_LAYER_NOTCH = 2,
  GEO_GARMENT_LAYER_GRAIN = 3,
  GEO_GARMENT_LAYER_INTERNAL = 4,
  GEO_GARMENT_LAYER_DRILL = 5,
};

/** How an edge is written: the DXF entity that holds it exactly. */
enum eGEOGarmentCurve : int {
  /** #GEO_GarmentExportItem::points: a LINE for two points, an LWPOLYLINE for more. */
  GEO_GARMENT_CURVE_POINTS = 0,
  /** Counter-clockwise from #GEO_GarmentCurve::angle_start_deg to #angle_end_deg. */
  GEO_GARMENT_CURVE_ARC = 1,
  GEO_GARMENT_CURVE_CIRCLE = 2,
  /** NURBS: #degree, control points, weights (empty when all are 1), the full knot vector. */
  GEO_GARMENT_CURVE_SPLINE = 3,
};

struct GEO_GarmentCurve {
  int kind = GEO_GARMENT_CURVE_POINTS;
  double2 centre = double2(0.0);
  double radius = 0.0;
  double angle_start_deg = 0.0;
  double angle_end_deg = 0.0;
  int degree = 1;
  Vector<double2> cps;
  Vector<double> weights;
  Vector<double> knots;
};

/** One exported record. Lines use #points. Drills use a single point. */
struct GEO_GarmentExportItem {
  int layer = GEO_GARMENT_LAYER_NET;
  int piece_index = 0;
  int edge_ordinal = -1;
  int role = 0;
  bool closed = false;
  /** Samples of the edge: what the SVG draws, and the DXF entity unless #curve says else. */
  Vector<double2> points;
  GEO_GarmentCurve curve;
  /** The written curve runs against the edge it stands for, as an arc that turns clockwise is
   * written counter-clockwise. */
  bool flip = false;
  /** Notch rule text is written on the notch layer. It is not a geometric match. */
  bool has_rule = false;
  int notch_type = 0;
  int notch_anchor = 0;
  int notch_pair = 0;
  double notch_value = 0.0;
  /** 1 measures from the edge's start, -1 from its end. */
  int notch_direction = 1;
  char piece_name[64] = {};
  bool piece_header = false;
  /** On the header: the piece's body part. */
  int body_part = 0;
  double grain_angle_deg = 0.0;
  bool has_angle = false;
  /** A seam allowance record on net edge #edge_ordinal; no geometry. Widths and corners run in
   * #allow_direction over the edge. */
  bool has_allowance = false;
  double allow_width_start = 0.0;
  double allow_width_end = 0.0;
  int allow_corner_start = 0;
  int allow_corner_end = 0;
  int allow_direction = 1;
  /** A hem fold rather than a seam allowance: #allow_width_start is its depth. */
  bool allow_hem = false;
};

struct GEO_GarmentDxfItem {
  int layer = GEO_GARMENT_LAYER_NET;
  int piece_index = 0;
  int edge_ordinal = -1;
  int role = 0;
  bool has_line = false;
  double x0 = 0.0;
  double y0 = 0.0;
  double x1 = 0.0;
  double y1 = 0.0;
  /** An ARC, CIRCLE, SPLINE or LWPOLYLINE (its vertices in #curve.cps, #closed). */
  bool has_curve = false;
  GEO_GarmentCurve curve;
  bool closed = false;
  bool flip = false;
  bool has_point = false;
  double px = 0.0;
  double py = 0.0;
  bool has_rule = false;
  int notch_type = 0;
  int notch_anchor = 0;
  int notch_pair = 0;
  double notch_value = 0.0;
  int notch_direction = 1;
  bool piece_header = false;
  char piece_name[64] = {};
  int body_part = 0;
  bool has_angle = false;
  double grain_angle_deg = 0.0;
  bool has_allowance = false;
  double allow_width_start = 0.0;
  double allow_width_end = 0.0;
  int allow_corner_start = 0;
  int allow_corner_end = 0;
  int allow_direction = 1;
  bool allow_hem = false;
  char text[128] = {};
};

const char *GEO_garment_layer_name(int layer);

std::string GEO_garment_write_svg(Span<GEO_GarmentExportItem> items);
bool GEO_garment_svg_bounds(
    const std::string &svg, double &r_min_x, double &r_min_y, double &r_max_x, double &r_max_y);

std::string GEO_garment_write_dxf(Span<GEO_GarmentExportItem> items);
/** False when any LAYER or entity uses a name outside the six pattern layers. */
bool GEO_garment_dxf_layers_ok(const std::string &dxf);
bool GEO_garment_read_dxf(const std::string &dxf, Vector<GEO_GarmentDxfItem> &r_items);

}  // namespace blender::geometry
