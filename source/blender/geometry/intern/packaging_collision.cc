/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "GEO_packaging_collision.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>

namespace blender::geometry::packaging {
namespace {

double dot(const Point &a, const Point &b)
{
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

Point sub(const Point &a, const Point &b)
{
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

Point cross(const Point &a, const Point &b)
{
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

bool normalize(Point &value)
{
  const double length = std::sqrt(dot(value, value));
  if (length <= 1e-12) {
    return false;
  }
  for (double &component : value) {
    component /= length;
  }
  return true;
}

void validate_tolerance(const double tolerance)
{
  if (!std::isfinite(tolerance) || tolerance <= 0.0) {
    throw std::invalid_argument("PACKAGING_TOLERANCE_INVALID");
  }
}

bool finite(const Point &point)
{
  return std::all_of(
      point.begin(), point.end(), [](double value) { return std::isfinite(value); });
}

void append_axis(std::vector<Point> &axes, Point axis)
{
  if (normalize(axis) && std::none_of(axes.begin(),
                                      axes.end(),
                                      [&](const Point &previous) {
                                        return std::abs(dot(axis, previous)) > 1.0 - 1e-9;
                                      }))
  {
    axes.push_back(axis);
  }
}

std::pair<double, double> project(const ConvexSolid &solid, const Point &axis)
{
  double low = std::numeric_limits<double>::infinity(), high = -low;
  for (const Point &vertex : solid.vertices) {
    const double value = dot(vertex, axis);
    low = std::min(low, value);
    high = std::max(high, value);
  }
  return {low, high};
}

void clipped_vertices(const ConvexSolid &source,
                      const ConvexSolid &target,
                      const double tolerance,
                      std::vector<Point> &points)
{
  for (const auto &[i, j] : source.edges) {
    const Point &start = source.vertices[i];
    const Point delta = sub(source.vertices[j], start);
    double low = 0.0, high = 1.0;
    bool valid = true;
    for (const auto &[normal, offset] : target.planes) {
      const double distance = dot(normal, start) - offset;
      const double slope = dot(normal, delta);
      if (std::abs(slope) < 1e-12) {
        if (distance > tolerance) {
          valid = false;
          break;
        }
      }
      else if (slope > 0.0) {
        high = std::min(high, -distance / slope);
      }
      else {
        low = std::max(low, -distance / slope);
      }
      if (low > high) {
        valid = false;
        break;
      }
    }
    if (!valid) {
      continue;
    }
    for (const double value : {low, high}) {
      const Point point = {
          start[0] + value * delta[0], start[1] + value * delta[1], start[2] + value * delta[2]};
      if (std::none_of(points.begin(),
                       points.end(),
                       [&](const Point &previous) {
                         const Point difference = sub(point, previous);
                         return dot(difference, difference) <= tolerance * tolerance;
                       }))
      {
        points.push_back(point);
      }
    }
  }
}

}  // namespace

ConvexSolid make_solid(const std::vector<Point> &vertices,
                       const std::vector<std::vector<int>> &faces,
                       const double tolerance)
{
  validate_tolerance(tolerance);
  if (vertices.size() < 4 || faces.size() < 4 ||
      !std::all_of(vertices.begin(), vertices.end(), finite))
  {
    throw std::invalid_argument("PACKAGING_CONVEX_SOLID_INVALID");
  }
  ConvexSolid result;
  result.vertices = vertices;
  std::map<std::pair<int, int>, std::pair<int, int>> edge_counts;
  std::vector<bool> used(vertices.size(), false);
  double volume_six = 0.0;
  for (const std::vector<int> &face : faces) {
    if (face.size() < 3 ||
        std::any_of(face.begin(),
                    face.end(),
                    [&](int index) { return index < 0 || size_t(index) >= vertices.size(); }))
    {
      throw std::invalid_argument("PACKAGING_FACE_INVALID");
    }
    const Point &origin = vertices[face[0]];
    Point normal = cross(sub(vertices[face[1]], origin), sub(vertices[face[2]], origin));
    if (!normalize(normal)) {
      throw std::invalid_argument("PACKAGING_FACE_DEGENERATE");
    }
    const double offset = dot(normal, origin);
    for (const int index : face) {
      used[index] = true;
      if (std::abs(dot(normal, vertices[index]) - offset) > tolerance) {
        throw std::invalid_argument("PACKAGING_FACE_NONPLANAR");
      }
    }
    for (const Point &vertex : vertices) {
      if (dot(normal, vertex) - offset > tolerance) {
        throw std::invalid_argument("PACKAGING_SOLID_NONCONVEX_OR_INWARD");
      }
    }
    result.planes.emplace_back(normal, offset);
    append_axis(result.normals, normal);
    for (size_t i = 1; i + 1 < face.size(); i++) {
      volume_six += dot(
          sub(origin, vertices[0]),
          cross(sub(vertices[face[i]], vertices[0]), sub(vertices[face[i + 1]], vertices[0])));
    }
    for (size_t i = 0; i < face.size(); i++) {
      const int a = face[i], b = face[(i + 1) % face.size()];
      if (a == b) {
        throw std::invalid_argument("PACKAGING_EDGE_DEGENERATE");
      }
      auto &counts = edge_counts[std::minmax(a, b)];
      counts.first++;
      counts.second += a < b ? 1 : -1;
    }
  }
  for (const auto &[edge, counts] : edge_counts) {
    if (counts.first != 2 || counts.second != 0) {
      throw std::invalid_argument("PACKAGING_SOLID_NOT_CLOSED");
    }
    result.edges.push_back(edge);
    append_axis(result.directions, sub(vertices[edge.second], vertices[edge.first]));
  }
  if (volume_six <= tolerance * tolerance * tolerance ||
      std::find(used.begin(), used.end(), false) != used.end())
  {
    throw std::invalid_argument("PACKAGING_SOLID_DEGENERATE_OR_UNUSED_VERTEX");
  }
  for (int axis = 0; axis < 3; axis++) {
    const auto [low, high] = std::minmax_element(
        vertices.begin(), vertices.end(), [axis](const Point &a, const Point &b) {
          return a[axis] < b[axis];
        });
    result.bounds[axis] = {(*low)[axis], (*high)[axis]};
  }
  return result;
}

Contact contact(const ConvexSolid &a, const ConvexSolid &b, const double tolerance)
{
  validate_tolerance(tolerance);
  Contact result;
  for (int axis = 0; axis < 3; axis++) {
    if (std::min(a.bounds[axis].second, b.bounds[axis].second) -
            std::max(a.bounds[axis].first, b.bounds[axis].first) <
        -tolerance)
    {
      return result;
    }
  }
  std::vector<Point> axes = a.normals;
  axes.insert(axes.end(), b.normals.begin(), b.normals.end());
  for (const Point &left : a.directions) {
    for (const Point &right : b.directions) {
      append_axis(axes, cross(left, right));
    }
  }
  double minimum = std::numeric_limits<double>::infinity();
  for (const Point &axis : axes) {
    const auto [a_low, a_high] = project(a, axis);
    const auto [b_low, b_high] = project(b, axis);
    const double depth = std::min(a_high - b_low, b_high - a_low);
    if (depth < -tolerance) {
      return result;
    }
    if (depth < minimum) {
      minimum = depth;
      result.axis = axis;
    }
  }
  result.kind = minimum > tolerance ? ContactKind::Penetration : ContactKind::Touching;
  result.depth_mm = std::max(0.0, minimum);
  clipped_vertices(a, b, tolerance, result.points);
  clipped_vertices(b, a, tolerance, result.points);
  if (result.kind == ContactKind::Penetration && result.points.empty()) {
    throw std::runtime_error("PACKAGING_INTERSECTION_UNRESOLVED");
  }
  return result;
}

TranslationSweep translation_sweep(const ConvexSolid &a,
                                   const ConvexSolid &b,
                                   const Point &displacement,
                                   const double tolerance)
{
  validate_tolerance(tolerance);
  if (!finite(displacement)) {
    throw std::invalid_argument("PACKAGING_TRANSLATION_INVALID");
  }
  std::vector<Point> axes = a.normals;
  axes.insert(axes.end(), b.normals.begin(), b.normals.end());
  for (const Point &left : a.directions) {
    for (const Point &right : b.directions) {
      append_axis(axes, cross(left, right));
    }
  }
  double start = 0.0, end = 1.0;
  for (const Point &axis : axes) {
    const auto [a_low, a_high] = project(a, axis);
    const auto [b_low, b_high] = project(b, axis);
    const double speed = dot(displacement, axis);
    const double low = a_low - b_high + tolerance;
    const double high = a_high - b_low - tolerance;
    if (speed == 0.0) {
      if (low >= 0.0 || high <= 0.0) {
        return {};
      }
    }
    else {
      const double first = low / speed, second = high / speed;
      start = std::max(start, std::min(first, second));
      end = std::min(end, std::max(first, second));
      if (start >= end) {
        return {};
      }
    }
  }
  return {true, start, end};
}

bool inside_hinge_band(const std::vector<Point> &points,
                       const Point &start,
                       const Point &end,
                       const double radius_mm,
                       const double tolerance)
{
  validate_tolerance(tolerance);
  if (!finite(start) || !finite(end) || !std::isfinite(radius_mm) || radius_mm <= 0.0 ||
      !std::all_of(points.begin(), points.end(), finite))
  {
    throw std::invalid_argument("PACKAGING_HINGE_BAND_INVALID");
  }
  Point axis = sub(end, start);
  const double length = std::sqrt(dot(axis, axis));
  if (length <= tolerance || !normalize(axis)) {
    throw std::invalid_argument("PACKAGING_HINGE_AXIS_INVALID");
  }
  return !points.empty() && std::all_of(points.begin(), points.end(), [&](const Point &point) {
    const Point delta = sub(point, start);
    const double along = dot(delta, axis);
    const Point radial = {
        delta[0] - along * axis[0], delta[1] - along * axis[1], delta[2] - along * axis[2]};
    return along >= -tolerance && along <= length + tolerance &&
           dot(radial, radial) <= (radius_mm + tolerance) * (radius_mm + tolerance);
  });
}

}  // namespace blender::geometry::packaging
