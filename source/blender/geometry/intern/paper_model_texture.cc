/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "GEO_paper_model_texture.hh"

#include <algorithm>
#include <cmath>
#include <limits>

namespace blender::geometry::paper_model {
namespace {
Point2 sub(const Point2 &a, const Point2 &b)
{
  return {a[0] - b[0], a[1] - b[1]};
}
double cross(const Point2 &a, const Point2 &b)
{
  return a[0] * b[1] - a[1] * b[0];
}
double side(const Point2 &a, const Point2 &b, const Point2 &p)
{
  return cross(sub(b, a), sub(p, a));
}
void check_point(const Point2 &p)
{
  for (const double x : p) {
    if (!std::isfinite(x) || std::abs(x) > 1e9) {
      throw InputError("PAPER_TEXTURE_COORDINATE_DOMAIN");
    }
  }
}
void check_polygon(const std::vector<Point2> &polygon)
{
  if (polygon.size() < 3 || polygon.size() > 64) {
    throw InputError("PAPER_TEXTURE_POLYGON_SIZE");
  }
  for (const auto &p : polygon) {
    check_point(p);
  }
  for (size_t i = 0; i < polygon.size(); i++) {
    const Point2 &a = polygon[i], &b = polygon[(i + 1) % polygon.size()];
    for (size_t j = 0; j < polygon.size(); j++) {
      if (j != i && j != (i + 1) % polygon.size() && side(a, b, polygon[j]) <= 1e-14) {
        throw InputError("PAPER_TEXTURE_REQUIRES_CONVEX_CCW");
      }
    }
  }
}
void check_uv(const std::vector<Point2> &polygon, const std::vector<Point2> &uv)
{
  if (uv.size() != polygon.size()) {
    throw InputError("PAPER_TEXTURE_UV_COUNT");
  }
  for (const auto &p : uv) {
    for (const double x : p) {
      if (!std::isfinite(x) || x < 0 || x > 1) {
        throw InputError("PAPER_TEXTURE_UV_DOMAIN");
      }
    }
  }
}
bool inside(const std::vector<Point2> &polygon, const Point2 &p)
{
  for (size_t i = 0; i < polygon.size(); i++) {
    if (side(polygon[i], polygon[(i + 1) % polygon.size()], p) < -1e-10) {
      return false;
    }
  }
  return true;
}
Point2 mapped_uv(const std::vector<Point2> &polygon,
                 const std::vector<Point2> &uv,
                 Point2 p,
                 bool clamp_to_face)
{
  if (!inside(polygon, p)) {
    if (!clamp_to_face) {
      throw InputError("PAPER_TEXTURE_POINT_OUTSIDE_FACE");
    }
    Point2 nearest{};
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i < polygon.size(); i++) {
      const auto &a = polygon[i];
      const Point2 d = sub(polygon[(i + 1) % polygon.size()], a), q = sub(p, a);
      const double t = std::clamp(
          (q[0] * d[0] + q[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]), 0.0, 1.0);
      const Point2 v = {a[0] + t * d[0], a[1] + t * d[1]};
      const double distance = std::hypot(p[0] - v[0], p[1] - v[1]);
      if (distance < best) {
        best = distance;
        nearest = v;
      }
    }
    p = nearest;
  }
  for (size_t i = 1; i + 1 < polygon.size(); i++) {
    const auto &a = polygon[0], &b = polygon[i], &c = polygon[i + 1];
    const double area = side(a, b, c);
    const double x = side(b, c, p) / area, y = side(c, a, p) / area, z = 1 - x - y;
    if (std::min({x, y, z}) >= -1e-9) {
      return {std::clamp(x * uv[0][0] + y * uv[i][0] + z * uv[i + 1][0], 0.0, 1.0),
              std::clamp(x * uv[0][1] + y * uv[i][1] + z * uv[i + 1][1], 0.0, 1.0)};
    }
  }
  throw InputError("PAPER_TEXTURE_INTERPOLATION_FAILED");
}
}  // namespace

std::vector<Point2> texture_coverage(const std::vector<Point2> &polygon,
                                     const std::vector<double> &edge_widths)
{
  check_polygon(polygon);
  if (edge_widths.size() != polygon.size()) {
    throw InputError("PAPER_TEXTURE_OFFSET_COUNT");
  }
  std::vector<Point2> origins, directions, result;
  for (size_t i = 0; i < polygon.size(); i++) {
    const double w = edge_widths[i];
    if (!std::isfinite(w) || w < 0 || w > 5) {
      throw InputError("PAPER_TEXTURE_BLEED_DOMAIN");
    }
    const Point2 d = sub(polygon[(i + 1) % polygon.size()], polygon[i]);
    const double length = std::hypot(d[0], d[1]);
    origins.push_back({polygon[i][0] + w * d[1] / length, polygon[i][1] - w * d[0] / length});
    directions.push_back(d);
  }
  for (size_t i = 0; i < polygon.size(); i++) {
    const size_t j = (i + polygon.size() - 1) % polygon.size();
    const double denominator = cross(directions[j], directions[i]);
    if (std::abs(denominator) < 1e-14) {
      throw InputError("PAPER_TEXTURE_OFFSET_DEGENERATE");
    }
    const double t = cross(sub(origins[i], origins[j]), directions[i]) / denominator;
    const Point2 p = {origins[j][0] + t * directions[j][0], origins[j][1] + t * directions[j][1]};
    check_point(p);
    // Fail on disappearing short edges or unbounded acute miters; never silently repair a net.
    const double limit = 20 * *std::max_element(edge_widths.begin(), edge_widths.end()) + 1e-7;
    if (std::hypot(p[0] - polygon[i][0], p[1] - polygon[i][1]) > limit) {
      throw InputError("PAPER_TEXTURE_OFFSET_MITER_LIMIT");
    }
    result.push_back(p);
  }
  check_polygon(result);
  for (const auto &p : result) {
    for (size_t i = 0; i < origins.size(); i++) {
      if (cross(directions[i], sub(p, origins[i])) < -1e-8) {
        throw InputError("PAPER_TEXTURE_OFFSET_DEGENERATE");
      }
    }
  }
  return result;
}

Point2 texture_uv(const std::vector<Point2> &polygon,
                  const std::vector<Point2> &uv,
                  const Point2 &point,
                  bool clamp_to_face)
{
  check_polygon(polygon);
  check_uv(polygon, uv);
  check_point(point);
  return mapped_uv(polygon, uv, point, clamp_to_face);
}

TextureRaster raster_texture(const std::vector<Point2> &polygon,
                             const std::vector<Point2> &uv,
                             const std::vector<Point2> &coverage,
                             const uint8_t *image,
                             const int image_width,
                             const int image_height,
                             const double pixels_per_mm)
{
  check_polygon(polygon);
  check_polygon(coverage);
  check_uv(polygon, uv);
  if (!image || image_width < 1 || image_height < 1 ||
      int64_t(image_width) * image_height > 16777216 || !std::isfinite(pixels_per_mm) ||
      pixels_per_mm < 1 || pixels_per_mm > 40)
  {
    throw InputError("PAPER_TEXTURE_RASTER_DOMAIN");
  }
  TextureRaster out{};
  out.bounds = {coverage[0][0], coverage[0][1], coverage[0][0], coverage[0][1]};
  for (const auto &p : coverage) {
    for (int k = 0; k < 2; k++) {
      out.bounds[k] = std::min(out.bounds[k], p[k]);
      out.bounds[k + 2] = std::max(out.bounds[k + 2], p[k]);
    }
  }
  const double w = out.bounds[2] - out.bounds[0], h = out.bounds[3] - out.bounds[1];
  const double nx = std::ceil(w * pixels_per_mm - 1e-10),
               ny = std::ceil(h * pixels_per_mm - 1e-10);
  if (nx < 1 || ny < 1 || nx * ny > 4194304 || nx * ny * polygon.size() > 67108864) {
    throw InputError("PAPER_TEXTURE_RASTER_BUDGET");
  }
  out.width = int(nx);
  out.height = int(ny);
  out.rgba.resize(size_t(out.width) * out.height * 4, 0);
  for (int y = 0; y < out.height; y++) {
    for (int x = 0; x < out.width; x++) {
      const Point2 p = {out.bounds[0] + (x + .5) * w / out.width,
                        out.bounds[3] - (y + .5) * h / out.height};
      if (!inside(coverage, p)) {
        continue;
      }
      const auto tex = mapped_uv(polygon, uv, p, true);
      const int ix = std::clamp(int(std::floor(tex[0] * image_width)), 0, image_width - 1),
                iy = image_height - 1 -
                     std::clamp(int(std::floor(tex[1] * image_height)), 0, image_height - 1);
      const size_t target = (size_t(y) * out.width + x) * 4,
                   source = (size_t(iy) * image_width + ix) * 4;
      std::copy_n(image + source, 4, out.rgba.data() + target);
    }
  }
  return out;
}
}  // namespace blender::geometry::paper_model
