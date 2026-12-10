/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "GEO_packaging_collision.hh"

namespace blender::geometry::packaging {

using Matrix4 = std::array<std::array<double, 4>, 4>;

struct HingeStep {
  int parent;
  Point start;
  Point end;
  double angle;
};

/** Root identity plus parent-ordered rigid transforms, using each crease's own axis in mm. */
std::vector<Matrix4> fold_tree(const std::vector<HingeStep> &steps);

struct FiniteCreaseStep {
  int parent;
  Point start;
  Point end;
  int child_side;
  double angle;
  double width_mm;
  double caliper_mm;
  double compressed_caliper_mm;
};

struct CreasePiece {
  int step;
  std::vector<Point> vertices;
  std::vector<Point> flat_source;
};

struct FiniteCreaseResult {
  std::vector<Matrix4> matrices;
  std::vector<CreasePiece> pieces;
  double max_attachment_error_mm = 0.0;
};

/** Constant neutral-arc length. End attachments, not independent panel offsets, drive the tree.
 * Compressed strips occupy flat Z=[0,c], with step shoulders to the full-thickness rigid plates.
 * Every convex strip segment is returned for solid collision checks. No contact pairs are omitted.
 */
FiniteCreaseResult finite_crease_tree(const std::vector<FiniteCreaseStep> &steps, int segments);

using SurfacePatches = std::vector<std::vector<Point>>;

/** Exact planar difference of convex XY patches and finite rectangular through-cuts.
 * Returned convex patches retain the source Z and winding; no convex hull fills a hole.
 * Used by both physical panel solids and explicitly net bearing-contact measurements.
 */
SurfacePatches subtract_rectangles(const SurfacePatches &patches,
                                   const std::vector<std::array<double, 4>> &rectangles);
SurfacePatches subtract_polygons(const SurfacePatches &patches, const SurfacePatches &cutouts);

struct LayerContactResult {
  double min_signed_gap_mm;
  double max_signed_gap_mm;
  double opposed_normal_dot;
  double max_gap_residual_mm;
  bool projected_inside_target;
  bool passed;
};

/** Measure oriented, planar convex face patches without moving them.
 * Coverage subtracts the union of target patches from each projected source patch;
 * merely testing source vertices would miss gaps between target pieces.
 * Volume penetration is checked separately by the all-solid collision kernel.
 */
LayerContactResult measure_layer_contact(const SurfacePatches &source,
                                         const SurfacePatches &target,
                                         double nominal_gap_mm,
                                         double tolerance_mm);

/** A rigid part in its owner's original dieline coordinate frame. Node zero is the root. */
struct SweepPanel {
  int node;
  std::vector<Point> vertices;
  std::vector<std::vector<int>> faces;
};

enum class SweepStatus { Proven, Penetration, Unresolved };

struct SweepPairResult {
  int first;
  int second;
  SweepStatus status = SweepStatus::Unresolved;
  double interval_start = 0.0;
  double interval_end = 1.0;
  double witness = -1.0;
  double depth_mm = 0.0;
  int intervals = 0;
};

/** Conservative advancement by interval subdivision for the actual finite-crease motion.
 * Angles interpolate together from steps[].angle to end_angles, using one monotone parameter.
 * IDs index rigid panels first, followed by step-major crease segments. All requested pairs are
 * retained, including contacts. A fixed SAT witness and analytic vertex displacement bounds
 * certify each interval in the pair's common ancestor frame; budgets return Unresolved.
 * This proves the specified faceted solids within tolerance, not a smooth material shell.
 */
std::vector<SweepPairResult> finite_crease_sweep(const std::vector<FiniteCreaseStep> &steps,
                                                 const std::vector<double> &end_angles,
                                                 const std::vector<SweepPanel> &panels,
                                                 const std::vector<std::pair<int, int>> &pairs,
                                                 int segments,
                                                 double tolerance_mm,
                                                 int max_intervals);

}  // namespace blender::geometry::packaging
