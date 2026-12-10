/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "GEO_packaging_collision.hh"

namespace blender::geometry::packaging {

struct PouchPreview {
  std::vector<Point> vertices;
  std::vector<std::array<double, 2>> source_mm;
  std::vector<std::array<int, 4>> faces;
  /** Explicit display diagonals avoid a spurious coincident triangle at weld corners. */
  std::vector<std::array<int, 3>> triangles;
  int self_intersections = 0;
  /** 0=FRONT, 1=BACK. Sealed faces represent both films with one two-sided weld sheet. */
  std::vector<int> owners;
  /** LEFT=1, RIGHT=2, BOTTOM=4; corner welds retain both bits. */
  std::vector<int> seal_masks;
  std::vector<double> grid_x;
  std::vector<double> grid_y;
};

/** Uncalibrated appearance only. Fixed/inflated cross-section arc length equals unsealed width;
 * vacuum appearance adds bounded wrinkles and does not claim that equality.
 * A height-dependent circular lens blends to the flat bottom seal; longitudinal strain is NOT
 * constrained. Weld bands stay 8 mm for an 8 mm input, share paired reference coordinates,
 * and are emitted once to avoid coincident faces. The top has no closing cap.
 * The resulting welded surface is not a closed solid or a thin-shell solution.
 */
PouchPreview pouch_preview(double width_mm,
                           double height_mm,
                           double seal_mm,
                           int across_segments,
                           int height_segments,
                           int condition = 0,
                           double amount = 0);

/** Same geometric mapping for business markings and independent reference-point checks.
 * Side 0 is FRONT (OUTER -Z), side 1 is BACK (OUTER +Z), with paired local x,y.
 */
Point pouch_point(double width_mm,
                  double height_mm,
                  double seal_mm,
                  int side,
                  double x,
                  double y,
                  int condition = 0,
                  double amount = 0);

/** Multi-film reference variants. No pressure, caliper, material law or capacity is implied. */
struct SoftBagPreview {
  std::vector<Point> vertices;
  std::vector<std::array<double, 2>> source_mm;
  std::vector<std::array<int, 3>> faces;
  std::vector<int> owners, seal_masks, back_owners;
  std::vector<std::array<std::array<double, 2>, 3>> back_source_mm;
  double max_stretch_ratio = 0;
  double max_compression_ratio = 0;
  int self_intersections = 0;
  std::vector<std::array<int, 2>> intersection_pairs;
};

Point softbag_point(int variant,
                    double width,
                    double height,
                    double gusset,
                    double seal,
                    int owner,
                    double x,
                    double y,
                    int condition = 0,
                    double amount = 0);
SoftBagPreview softbag_preview(int variant,
                               double width,
                               double height,
                               double gusset,
                               double seal,
                               int segments,
                               int condition = 0,
                               double amount = 0);

/** Positive-area coplanar overlaps or proper interior crossings of the actual triangles.
 * Boundary point/edge contacts are excluded. This is not a continuous or thin-shell proof. */
int softbag_intersections(const std::vector<Point> &vertices,
                          const std::vector<std::array<int, 3>> &triangles,
                          std::vector<std::array<int, 2>> *pairs = nullptr);

}  // namespace blender::geometry::packaging
