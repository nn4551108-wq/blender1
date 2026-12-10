/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "GEO_packaging_closure.hh"
#include "GEO_packaging_pouch.hh"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace blender::geometry::packaging {
static constexpr double pi = 3.14159265358979323846;

double RollTopConfig::target_angle() const
{
  return 2 * pi * turns;
}
double RollTopConfig::angle() const
{
  return target_angle() * std::clamp((progress - 0.2) / 0.8, 0.0, 1.0);
}
double RollTopConfig::arc(const double angle) const
{
  const double b = pitch / (2 * pi), outer = radius + b * target_angle();
  const auto primitive = [b](double r) {
    return 0.5 * (r * std::hypot(r, b) + b * b * std::asinh(r / b));
  };
  return (primitive(outer) - primitive(outer - b * angle)) / b;
}
void RollTopConfig::validate() const
{
  for (double v : {width,
                   height,
                   seal,
                   zone,
                   radius,
                   pitch,
                   turns,
                   wire_offset,
                   wire_width,
                   wire_thickness,
                   extension,
                   end_radius,
                   progress})
  {
    if (!std::isfinite(v) || std::abs(v) > 100000) {
      throw std::invalid_argument("ROLL_INPUT_NOT_FINITE_OR_BUDGET");
    }
  }
  if (width <= 2 * seal || seal <= 0 || zone <= 0 || zone >= height - seal || radius <= 0 ||
      pitch <= 0 || turns <= 0 || turns > 3 || progress < 0 || progress > 1 || wire_width <= 0 ||
      wire_thickness <= 0 || wire_thickness >= pitch || end_radius <= wire_thickness ||
      extension <= pi * end_radius || wire_offset <= wire_width / 2 ||
      wire_offset + wire_width / 2 >= zone)
  {
    throw std::invalid_argument("ROLL_CONFIGURATION_UNSUPPORTED");
  }
  if (arc(target_angle()) > zone + 1e-8) {
    throw std::invalid_argument("ROLL_ZONE_ARC_INSUFFICIENT");
  }
}

static Point film_point(const RollTopConfig &c, int side, double x, double y)
{
  const Point base = pouch_point(c.width, c.height, c.seal, side, x, y);
  const double y0 = c.height - c.zone, gather = std::min(c.progress / 0.2, 1.0);
  const double transition = std::min(20.0, (y0 - c.seal) / 2);
  const double blend = gather * std::clamp((y - y0 + transition) / transition, 0.0, 1.0);
  Point result = {base[0] * (1 - blend) + x * blend, y, base[2] * (1 - blend)};
  const double theta = c.angle(), length = c.arc(theta), begin = c.height - length;
  if (theta == 0 || y <= begin) {
    return result;
  }
  double lo = 0, hi = theta;
  for (int i = 0; i < 52; i++) {
    const double mid = (lo + hi) / 2;
    (c.arc(mid) < y - begin ? lo : hi) = mid;
  }
  const double t = (lo + hi) / 2, b = c.pitch / (2 * pi);
  const double outer = c.radius + b * c.target_angle(), r = outer - b * t;
  const double a = r * std::sin(t), z = outer - r * std::cos(t), d = std::atan2(b, outer);
  return {x, begin + a * std::cos(d) + z * std::sin(d), -a * std::sin(d) + z * std::cos(d)};
}

Point roll_top_point(const RollTopConfig &c, const int mode, const Point &source)
{
  if (mode < 0 || mode > 2) {
    throw std::invalid_argument("ROLL_SIDE_INVALID");
  }
  if (mode != 2) {
    if (source[0] < 0 || source[0] > c.width || source[1] < 0 || source[1] > c.height) {
      throw std::invalid_argument("ROLL_FILM_SOURCE_OUTSIDE");
    }
    return film_point(c, mode, source[0], source[1]);
  }
  const double x = source[0], y = c.height - c.wire_offset + source[1];
  if (x < -c.extension || x > c.width + c.extension ||
      std::abs(source[1]) > c.wire_width / 2 + 1e-8 ||
      std::abs(source[2]) > c.wire_thickness / 2 + 1e-8)
  {
    throw std::invalid_argument("ROLL_WIRE_SOURCE_OUTSIDE");
  }
  const double cx = std::clamp(x, 0.0, c.width);
  Point p = film_point(c, 0, cx, y);
  const Point q = film_point(c, 0, cx, y + 1e-5);
  const double norm = std::hypot(q[1] - p[1], q[2] - p[2]);
  const double ny = (q[2] - p[2]) / norm, nz = -(q[1] - p[1]) / norm;
  const double sign = x < 0 ? -1 : 1, u = std::abs(x - cx);
  const double phi = pi * std::clamp((c.progress - 0.2) / 0.8, 0.0, 1.0);
  const double a = std::min(u / c.end_radius, phi), tail = u - c.end_radius * a;
  const double along = c.end_radius * std::sin(a) + tail * std::cos(a);
  const double depth = c.end_radius * (1 - std::cos(a)) + tail * std::sin(a);
  const double offset = 0.2 + c.wire_thickness / 2;
  p[0] += sign * (along - source[2] * std::sin(a));
  p[1] += (offset + depth + source[2] * std::cos(a)) * ny;
  p[2] += (offset + depth + source[2] * std::cos(a)) * nz;
  return p;
}
Point single_web_point(double width, double height, double lap, double seal, const Point &source)
{
  for (double v : {width, height, lap, seal, source[0], source[1]}) {
    if (!std::isfinite(v) || std::abs(v) > 100000) {
      throw std::invalid_argument("TUBE_INPUT_BUDGET_OR_FINITE");
    }
  }
  if (lap <= 0 || seal <= 0 || width <= 5 * lap || height <= seal + 1 || source[0] < 0 ||
      source[0] > width || source[1] < 0 || source[1] > height)
  {
    throw std::invalid_argument("TUBE_DIMENSIONS_OR_SOURCE_INVALID");
  }
  const double circumference = width - lap, radius = circumference / (2 * pi);
  // Modulo makes the paired lap coordinates identical, including floating-point rounding.
  const double x = source[0] >= circumference ? source[0] - circumference : source[0];
  const double theta = 2 * pi * x / circumference;
  const double u = std::clamp((source[1] - seal) / std::min(radius, height - seal), 0.0, 1.0);
  const double blend = u * u * (3 - 2 * u);
  return {-radius * std::cos(theta), source[1], radius * std::sin(theta) * blend};
}
Point arc_bottom_point(
    double w, double h, double g, double s, double rise, int owner, const Point &source)
{
  for (double v : {w, h, g, s, rise, source[0], source[1]}) {
    if (!std::isfinite(v) || std::abs(v) > 100000) {
      throw std::invalid_argument("ARC_BOTTOM_INPUT_BUDGET");
    }
  }
  if (!(s > 0 && g > 2 * s && w > g && h > g + rise && rise > 0) || owner < 0 || owner > 2) {
    throw std::invalid_argument("ARC_BOTTOM_CONFIGURATION_INVALID");
  }
  const double x = std::clamp(source[0], 0.0, w), u = x / w * 16;
  const int k = std::min(15, int(u));
  const double a = rise * std::pow(2.0 * k / 16 - 1, 2),
               b = rise * std::pow(2.0 * (k + 1) / 16 - 1, 2);
  const double arc = a + (b - a) * (u - k);
  if (source[0] < -1e-7 || source[0] > w + 1e-7 || source[1] < (owner == 2 ? 0 : arc) - 1e-7 ||
      source[1] > (owner == 2 ? g : h) + 1e-7)
  {
    throw std::invalid_argument("ARC_BOTTOM_SOURCE_OUTSIDE_FILM");
  }
  const double ramp = std::sin(pi * std::clamp((x - s) / (w - 2 * s), 0.0, 1.0));
  const double depth = (g - 2 * s) / 2 * ramp;
  if (owner < 2) {
    return {x, source[1], (owner == 0 ? -1 : 1) * depth};
  }
  const double v = source[1];
  if (v <= s) {
    return {x, arc + v, -depth};
  }
  if (v >= g - s) {
    return {x, arc + g - v, depth};
  }
  const double t = (v - s) / (g - 2 * s);
  return {x,
          arc + s + (1 - ramp) * std::min(v - s, g - s - v) - ramp * (arc + s) * std::sin(pi * t),
          depth * (2 * t - 1)};
}
void ZipperConfig::validate() const
{
  for (const double value : {width, height, seal, scale, margin, end, progress}) {
    if (!std::isfinite(value) || std::abs(value) > 100000) {
      throw std::invalid_argument("ZIPPER_NUMBER_INVALID");
    }
  }
  if (!(seal > 0 && scale > 0 && end > 0 && width > 2 * (seal + end) && margin > 4 * scale &&
        height - margin - 4 * scale > seal && progress >= 0 && progress <= 1))
  {
    throw std::invalid_argument("ZIPPER_DIMENSIONS_INVALID");
  }
}

std::vector<std::array<double, 5>> zipper_sections()
{
  return {{2, -4, -2, 4, -1.6},
          {2, -.4, -1.6, .4, 0},
          {2, -1, 0, 1, .6},
          {5, -4, 1.8, 4, 2.2},
          {3, -1.4, -.4, -1, 1.8},
          {4, 1, -.4, 1.4, 1.8},
          {3, -1, -.4, -.4, 0},
          {4, .4, -.4, 1, 0}};
}

std::vector<std::vector<Point>> zipper_profiles()
{
  return {{{2, -4, -2},
           {2, 4, -2},
           {2, 4, -1.6},
           {2, .4, -1.6},
           {2, .4, 0},
           {2, 1, 0},
           {2, 1, .6},
           {2, -1, .6},
           {2, -1, 0},
           {2, -.4, 0},
           {2, -.4, -1.6},
           {2, -4, -1.6}},
          {{5, -4, 1.8},
           {3, -1.4, 1.8},
           {3, -1.4, -.4},
           {3, -.4, -.4},
           {3, -.4, 0},
           {3, -1, 0},
           {3, -1, 1.8},
           {4, 1, 1.8},
           {4, 1, 0},
           {4, .4, 0},
           {4, .4, -.4},
           {4, 1.4, -.4},
           {4, 1.4, 1.8},
           {5, 4, 1.8},
           {5, 4, 2.2},
           {5, -4, 2.2}}};
}

Point zipper_point(const ZipperConfig &c, const int mode, const Point &p)
{
  c.validate();
  for (double v : p) {
    if (!std::isfinite(v)) {
      throw std::invalid_argument("ZIPPER_SOURCE_INVALID");
    }
  }
  if (mode < 0 || mode > 5 || p[0] < 0 || p[0] > c.width) {
    throw std::invalid_argument("ZIPPER_OWNER_OR_SOURCE_INVALID");
  }
  const double q = std::clamp(std::min(p[0] - c.seal, c.width - c.seal - p[0]) / c.end, 0.0, 1.0);
  const double separation = 8 * c.scale * std::clamp((c.progress - .25) / .75, 0.0, 1.0);
  if (mode >= 2) {
    const double jaw = .7 * std::min(c.progress / .25, 1.0) * (mode == 3 ? -1 : mode == 4 ? 1 : 0);
    return {p[0],
            c.height - c.margin + c.scale * (p[1] + jaw),
            q * (c.scale * p[2] + (mode == 2 ? -1 : 1) * separation / 2)};
  }
  if (p[1] < 0 || p[1] > c.height) {
    throw std::invalid_argument("ZIPPER_FILM_OUTSIDE");
  }
  const double band = c.height - c.margin - 4 * c.scale;
  const double t = std::clamp((p[1] - c.seal) / (band - c.seal), 0.0, 1.0);
  const double target = c.scale * (mode == 0 ? 2 : 2.2) + separation / 2;
  const double depth = target * t + c.width / 12 * std::sin(M_PI * t);
  return {p[0], p[1], (mode == 0 ? -1 : 1) * q * depth};
}

void SpoutConfig::validate() const
{
  for (const double value : {width,
                             height,
                             seal,
                             inner_radius,
                             outer_radius,
                             clearance,
                             flange_radius,
                             flange_thickness,
                             length,
                             depth,
                             margin})
  {
    if (!std::isfinite(value) || value <= 0 || value > 100000) {
      throw std::invalid_argument("SPOUT_NUMBER_INVALID");
    }
  }
  if (!(inner_radius < outer_radius && outer_radius + clearance < flange_radius &&
        flange_thickness < 2 * depth && width > 4 * flange_radius + 2 * seal &&
        margin > flange_radius && height - margin - flange_radius > seal))
  {
    throw std::invalid_argument("SPOUT_PAD_HOLE_OR_CLEARANCE_INVALID");
  }
}

Point spout_point(const SpoutConfig &c, const int mode, const Point &p)
{
  c.validate();
  for (double value : p) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("SPOUT_SOURCE_INVALID");
    }
  }
  if (mode == 2) {
    if (std::abs(p[0] - c.width / 2) > c.flange_radius + 1e-7 ||
        std::abs(p[1] - c.height + c.margin) > c.flange_radius + 1e-7 || p[2] < -c.length - 1e-7 ||
        p[2] > c.flange_thickness + 1e-7)
    {
      throw std::invalid_argument("SPOUT_PART_SOURCE_OUTSIDE");
    }
    return {p[0], p[1], p[2] - c.depth};
  }
  if (mode < 0 || mode > 1 || p[0] < -1e-7 || p[0] > c.width + 1e-7 || p[1] < -1e-7 ||
      p[1] > c.height + 1e-7)
  {
    throw std::invalid_argument("SPOUT_FILM_SOURCE_OUTSIDE");
  }
  const double q = std::clamp(
      std::min(p[0] - c.seal, c.width - c.seal - p[0]) / c.flange_radius, 0.0, 1.0);
  const double u = std::clamp(
      (p[1] - c.seal) / (c.height - c.margin - c.flange_radius - c.seal), 0.0, 1.0);
  return {p[0], p[1], (mode == 0 ? -1 : 1) * c.depth * q * u};
}
}  // namespace blender::geometry::packaging
