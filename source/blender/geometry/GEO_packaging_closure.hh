/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "GEO_packaging_collision.hh"

namespace blender::geometry::packaging {
/** Appearance clearances, not a constitutive film or wire model. */
struct RollTopConfig {
  double width, height, seal, zone, radius, pitch, turns;
  double wire_offset, wire_width, wire_thickness, extension, end_radius, progress;
  void validate() const;
  double arc(double angle) const;
  double target_angle() const;
  double angle() const;
};
/** mode 0/1: original FRONT/BACK film coordinates. mode 2: tin-tie (x,dy,dz). */
Point roll_top_point(const RollTopConfig &config, int mode, const Point &source);
/** One rectangular web, a longitudinal lap and a folded-flat bottom seal.
 * The lower transition is an uncalibrated, potentially stretching appearance. */
Point single_web_point(double width, double height, double lap, double seal, const Point &source);
/** Fixed three-film, 16-chord arc-bottom appearance. Owner: front=0, back=1, bottom=2. */
Point arc_bottom_point(double width,
                       double height,
                       double gusset,
                       double seal,
                       double rise,
                       int owner,
                       const Point &source);
struct ZipperConfig {
  double width, height, seal, scale, margin, end, progress;
  void validate() const;
};
/** Film=0/1; male=2; female low/high jaw=3/4; female wing=5.
 * Rail sources: (reference x, section y, section z), before scaling. */
Point zipper_point(const ZipperConfig &config, int mode, const Point &source);
/** mode,y0,z0,y1,z1, in the unscaled closed section. */
std::vector<std::array<double, 5>> zipper_sections();
/** Exposed section outlines (mode,y,z), internal part interfaces removed. */
std::vector<std::vector<Point>> zipper_profiles();
/** Fixed open fitment on a planar front-film pad; no cap or constitutive film model. */
struct SpoutConfig {
  double width, height, seal, inner_radius, outer_radius, clearance;
  double flange_radius, flange_thickness, length, depth, margin;
  void validate() const;
};
/** mode 0/1: FRONT/BACK (x,y,0); mode 2: fitment (reference x,y,local z). */
Point spout_point(const SpoutConfig &config, int mode, const Point &source);
}  // namespace blender::geometry::packaging
