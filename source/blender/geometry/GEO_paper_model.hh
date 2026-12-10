/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <array>
#include <stdexcept>
#include <string>
#include <vector>

namespace blender::geometry::paper_model {

using Point = std::array<double, 3>;
using Point2 = std::array<double, 2>;
using Edge = std::array<int, 2>;
using Matrix4 = std::array<std::array<double, 4>, 4>;

struct InputError : std::runtime_error {
  Edge edge = {-1, -1};
  int face = -1;
  InputError(const std::string &code, Edge edge = {-1, -1}, int face = -1);
};

struct FacePlacement {
  int component = -1;
  int parent = -1;
  Edge parent_edge = {-1, -1};
  Matrix4 to_flat, to_source;
  std::vector<Point2> flat_mm;
};

struct ClosureError {
  Edge edge;
  std::array<int, 2> faces;
  double residual_mm;
};

struct UnfoldResult {
  std::vector<FacePlacement> faces;
  std::vector<ClosureError> closure_errors;
  int components = 0;
  double max_edge_error_mm = 0;
  double max_closure_error_mm = 0;
  double max_roundtrip_error_mm = 0;
  bool isometric = false;
};

/** Pure R3-1 unfolding of an immutable millimetre snapshot.
 * Accepts consistently oriented manifold, planar, strictly convex polygon faces.
 * No automatic seams, triangulation, source edits, page layout, tabs or packaging semantics.
 * All non-kept edges are cuts. Remaining kept cycles must close within tolerance.
 */
UnfoldResult unfold(const std::vector<Point> &vertices,
                    const std::vector<std::vector<int>> &faces,
                    const std::vector<Edge> &kept_edges,
                    int root_face,
                    double tolerance_mm = 1e-4);

}  // namespace blender::geometry::paper_model
