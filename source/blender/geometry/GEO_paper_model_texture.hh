/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <cstdint>

#include "GEO_paper_model.hh"

namespace blender::geometry::paper_model {

struct TextureRaster {
  int width, height;
  std::array<double, 4> bounds;
  std::vector<uint8_t> rgba;
};

/** Offset each convex CCW edge separately. Does not change the paper geometry. */
std::vector<Point2> texture_coverage(const std::vector<Point2> &polygon,
                                     const std::vector<double> &edge_widths);

/** Corner-0 fan interpolation; outside points may explicitly clamp to the nearest face edge. */
Point2 texture_uv(const std::vector<Point2> &polygon,
                  const std::vector<Point2> &uv,
                  const Point2 &point,
                  bool clamp_to_face);

/** Top-down RGBA8 raster. Nearest sampling, bottom-left UV, transparent outside coverage.
 * Coverage has no manufacturing semantics. Resource exhaustion fails closed.
 */
TextureRaster raster_texture(const std::vector<Point2> &polygon,
                             const std::vector<Point2> &uv,
                             const std::vector<Point2> &coverage,
                             const uint8_t *image,
                             int image_width,
                             int image_height,
                             double pixels_per_mm);

}  // namespace blender::geometry::paper_model
