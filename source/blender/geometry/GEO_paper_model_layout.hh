/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "GEO_paper_model.hh"

namespace blender::geometry::paper_model {

struct Page {
  double width, height, margin;
};
struct Patch {
  int piece, page;
  std::vector<Point2> vertices;
};
struct LayoutIssue {
  std::string code;
  int first, second;
  double area_mm2 = 0, distance_mm = 0;
};

/** Outward CCW trapezoid; never clips or changes the requested width. */
std::vector<Point2> make_tab(const Point2 &a, const Point2 &b, double width);

/** Check all convex faces AND tabs, including self-overlap within each piece.
 * Shared zero-area boundaries are permitted within one piece. Other pieces need gap_mm.
 * Budgets fail closed. This certifies page geometry only, never manufacture or assembly.
 */
std::vector<LayoutIssue> check_layout(const std::vector<Patch> &patches,
                                      const std::vector<Page> &pages,
                                      double gap_mm,
                                      double tolerance_mm = 1e-4);

}  // namespace blender::geometry::paper_model
