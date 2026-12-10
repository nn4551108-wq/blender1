/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <array>
#include <utility>
#include <vector>

namespace blender::geometry::packaging {

using Point = std::array<double, 3>;

/** Immutable, outward oriented, closed convex geometry, in document millimeters. */
struct ConvexSolid {
  std::vector<Point> vertices;
  std::vector<std::pair<int, int>> edges;
  std::vector<std::pair<Point, double>> planes;
  std::vector<Point> normals;
  std::vector<Point> directions;
  std::array<std::pair<double, double>, 3> bounds;
};

enum class ContactKind { Separated, Touching, Penetration };

struct Contact {
  ContactKind kind = ContactKind::Separated;
  double depth_mm = 0.0;
  Point axis = {};
  std::vector<Point> points;
};

/** Reject invalid/open/nonconvex input; never replace it with a convex hull. */
ConvexSolid make_solid(const std::vector<Point> &vertices,
                       const std::vector<std::vector<int>> &faces,
                       double tolerance);

/** SAT with face and edge-cross axes, followed by convex edge clipping. */
Contact contact(const ConvexSolid &a, const ConvexSolid &b, double tolerance);

struct TranslationSweep {
  bool penetration = false;
  double interval_start = 0.0;
  double interval_end = 0.0;
};

/** Exact fixed-orientation SAT time interval for b(u)=b+u*displacement, u in [0,1].
 * Reports overlap greater than tolerance on every separating axis. Boundary-only
 * contact is not volume penetration. This is not a certificate for rotations. */
TranslationSweep translation_sweep(const ConvexSolid &a,
                                   const ConvexSolid &b,
                                   const Point &displacement,
                                   double tolerance);

/** Finite cylinder about the actual crease segment, not a whole-panel exemption. */
bool inside_hinge_band(const std::vector<Point> &points,
                       const Point &start,
                       const Point &end,
                       double radius_mm,
                       double tolerance);

}  // namespace blender::geometry::packaging
