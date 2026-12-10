/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "GEO_packaging_folding.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace blender::geometry::packaging {
namespace {

Matrix4 identity()
{
  Matrix4 result = {};
  for (int i = 0; i < 4; i++) {
    result[i][i] = 1.0;
  }
  return result;
}

Matrix4 multiply(const Matrix4 &a, const Matrix4 &b)
{
  Matrix4 result = {};
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      for (int k = 0; k < 4; k++) {
        result[i][j] += a[i][k] * b[k][j];
      }
    }
  }
  return result;
}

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

Point unit(Point value)
{
  const double length = std::sqrt(dot(value, value));
  if (!std::isfinite(length) || length <= 1e-12) {
    throw std::invalid_argument("PACKAGING_LAYER_FACE_DEGENERATE");
  }
  for (double &component : value) {
    component /= length;
  }
  return value;
}

Point validate_patches(const SurfacePatches &patches, const double tolerance)
{
  /* Perforated lids retain 55 convex material patches in the reference fixture. */
  if (patches.empty() || patches.size() > 128) {
    throw std::invalid_argument("PACKAGING_LAYER_PATCH_BUDGET_INVALID");
  }
  Point normal = {}, origin = {};
  for (size_t i = 0; i < patches.size(); i++) {
    const std::vector<Point> &patch = patches[i];
    if (patch.size() < 3 || patch.size() > 64) {
      throw std::invalid_argument("PACKAGING_LAYER_FACE_SIZE_INVALID");
    }
    for (const Point &p : patch) {
      if (!std::all_of(p.begin(), p.end(), [](double v) { return std::isfinite(v); })) {
        throw std::invalid_argument("PACKAGING_LAYER_FACE_NONFINITE");
      }
    }
    const Point n = unit(cross(sub(patch[1], patch[0]), sub(patch[2], patch[0])));
    if (i == 0) {
      normal = n;
      origin = patch[0];
    }
    if (dot(n, normal) < 1.0 - 1e-8) {
      throw std::invalid_argument("PACKAGING_LAYER_PATCH_NORMAL_MISMATCH");
    }
    for (size_t j = 0; j < patch.size(); j++) {
      if (std::abs(dot(sub(patch[j], origin), normal)) > tolerance) {
        throw std::invalid_argument("PACKAGING_LAYER_FACE_NONPLANAR");
      }
      const Point inward = unit(cross(normal, sub(patch[(j + 1) % patch.size()], patch[j])));
      for (const Point &p : patch) {
        if (dot(sub(p, patch[j]), inward) < -tolerance) {
          throw std::invalid_argument("PACKAGING_LAYER_FACE_NONCONVEX");
        }
      }
    }
  }
  return normal;
}

std::vector<Point> clip_patch(const std::vector<Point> &patch,
                              const Point &normal,
                              const double offset,
                              const bool inside)
{
  std::vector<Point> result;
  for (size_t i = 0; i < patch.size(); i++) {
    const Point &p = patch[i], &q = patch[(i + 1) % patch.size()];
    const double u = dot(p, normal) - offset, v = dot(q, normal) - offset;
    if (inside ? u >= 0 : u <= 0) {
      result.push_back(p);
    }
    if ((u < 0 && v > 0) || (u > 0 && v < 0)) {
      Point intersection = {};
      for (int k = 0; k < 3; k++) {
        intersection[k] = p[k] + u / (u - v) * (q[k] - p[k]);
      }
      result.push_back(intersection);
    }
  }
  return result;
}

bool has_area(const std::vector<Point> &patch)
{
  Point sum = {};
  for (size_t i = 1; i + 1 < patch.size(); i++) {
    const Point triangle = cross(sub(patch[i], patch[0]), sub(patch[i + 1], patch[0]));
    for (int k = 0; k < 3; k++) {
      sum[k] += triangle[k];
    }
  }
  return dot(sum, sum) > 1e-20;
}

Matrix4 rotation(const HingeStep &step)
{
  Point axis = {};
  double length = 0.0;
  for (int i = 0; i < 3; i++) {
    if (!std::isfinite(step.start[i]) || !std::isfinite(step.end[i])) {
      throw std::invalid_argument("PACKAGING_FOLD_NONFINITE_AXIS");
    }
    axis[i] = step.end[i] - step.start[i];
    length += axis[i] * axis[i];
  }
  length = std::sqrt(length);
  if (length < 1e-8 || !std::isfinite(length) || !std::isfinite(step.angle)) {
    throw std::invalid_argument("PACKAGING_FOLD_AXIS_OR_ANGLE_INVALID");
  }
  if (step.angle == 0.0) {
    return identity();
  }
  for (double &value : axis) {
    value /= length;
  }
  const auto [x, y, z] = axis;
  const double c = std::cos(step.angle), s = std::sin(step.angle), v = 1.0 - c;
  Matrix4 result = {{{c + x * x * v, x * y * v - z * s, x * z * v + y * s, 0.0},
                     {y * x * v + z * s, c + y * y * v, y * z * v - x * s, 0.0},
                     {z * x * v - y * s, z * y * v + x * s, c + z * z * v, 0.0},
                     {0.0, 0.0, 0.0, 1.0}}};
  for (int i = 0; i < 3; i++) {
    result[i][3] = step.start[i];
    for (int j = 0; j < 3; j++) {
      result[i][3] -= result[i][j] * step.start[j];
    }
  }
  return result;
}

}  // namespace

std::vector<Matrix4> fold_tree(const std::vector<HingeStep> &steps)
{
  if (steps.size() > 256) {
    throw std::invalid_argument("PACKAGING_FOLD_STEP_BUDGET_EXCEEDED");
  }
  std::vector<Matrix4> result = {identity()};
  for (const HingeStep &step : steps) {
    if (step.parent < 0 || size_t(step.parent) >= result.size()) {
      throw std::invalid_argument("PACKAGING_FOLD_PARENT_ORDER_INVALID");
    }
    result.push_back(multiply(result[step.parent], rotation(step)));
  }
  return result;
}

FiniteCreaseResult finite_crease_tree(const std::vector<FiniteCreaseStep> &steps,
                                      const int segments)
{
  if (steps.size() > 24 || segments < 2 || segments > 16 || steps.size() * size_t(segments) > 240)
  {
    throw std::invalid_argument("PACKAGING_FINITE_CREASE_BUDGET_EXCEEDED");
  }
  FiniteCreaseResult result;
  result.matrices = {identity()};
  const auto point = [](const Matrix4 &matrix, const Point &p) {
    Point output = {};
    for (int i = 0; i < 3; i++) {
      output[i] = matrix[i][3];
      for (int j = 0; j < 3; j++) {
        output[i] += matrix[i][j] * p[j];
      }
    }
    return output;
  };
  for (size_t index = 0; index < steps.size(); index++) {
    const FiniteCreaseStep &step = steps[index];
    const double width = step.width_mm, angle = step.angle, c = step.compressed_caliper_mm;
    if (step.parent < 0 || size_t(step.parent) >= result.matrices.size() ||
        (step.child_side != -1 && step.child_side != 1) || !std::isfinite(width) ||
        !std::isfinite(c) || !std::isfinite(step.caliper_mm) || width <= 0 || c <= 0 ||
        c > step.caliper_mm || !std::isfinite(angle) || angle < 0.0 || angle > 3.141592653589794 ||
        step.start[2] != 0.0 || step.end[2] != 0.0)
    {
      throw std::invalid_argument("PACKAGING_FINITE_CREASE_INPUT_INVALID");
    }
    const Matrix4 rotation_matrix = rotation({0, step.start, step.end, step.child_side * angle});
    const double dx = step.end[0] - step.start[0], dy = step.end[1] - step.start[1];
    const double length = std::hypot(dx, dy);
    const Point normal = {-step.child_side * dy / length, step.child_side * dx / length, 0};
    /* Even a temporary 180 degree pre-fold must leave space for both full-caliper shoulders. */
    if (angle > 0.0 && width / angle < step.caliper_mm / 2.0 + 1e-8) {
      throw std::invalid_argument("PACKAGING_FINITE_CREASE_RADIUS_TOO_SMALL");
    }
    const auto section = [&](const Point &origin, const double fraction, const double z) {
      const double theta = fraction * angle;
      /* Stable sinc and (1-cos)/x keep the flat limit continuous for sub-frame animation. */
      const double sinc = std::abs(theta) < 1e-5 ?
                              1.0 - theta * theta / 6.0 + std::pow(theta, 4) / 120.0 :
                              std::sin(theta) / theta;
      const double cosc = std::abs(theta) < 1e-5 ? theta / 2.0 - std::pow(theta, 3) / 24.0 :
                                                   (1.0 - std::cos(theta)) / theta;
      const double along = -width / 2.0 + width * fraction * sinc -
                           (z - c / 2.0) * std::sin(theta);
      const double height = c / 2.0 + width * fraction * cosc + (z - c / 2.0) * std::cos(theta);
      return Point{origin[0] + normal[0] * along, origin[1] + normal[1] * along, height};
    };
    Matrix4 local = rotation_matrix;
    const Point flat_end = {
        step.start[0] + normal[0] * width / 2.0, step.start[1] + normal[1] * width / 2.0, c / 2.0};
    const Point rotated_end = point(local, flat_end), bent_end = section(step.start, 1, c / 2);
    for (int i = 0; i < 3; i++) {
      local[i][3] += bent_end[i] - rotated_end[i];
    }
    const Matrix4 &parent = result.matrices[step.parent];
    const Matrix4 child = multiply(parent, local);
    for (const Point &origin : {step.start, step.end}) {
      for (const double z : {0.0, c}) {
        const Point expected = point(parent, section(origin, 1.0, z));
        const Point actual = point(
            child, {origin[0] + normal[0] * width / 2.0, origin[1] + normal[1] * width / 2.0, z});
        double error = 0;
        for (int i = 0; i < 3; i++) {
          error += std::pow(expected[i] - actual[i], 2);
        }
        result.max_attachment_error_mm = std::max(result.max_attachment_error_mm,
                                                  std::sqrt(error));
      }
    }
    for (int segment = 0; segment < segments; segment++) {
      CreasePiece piece;
      piece.step = int(index);
      for (const double z : {0.0, c}) {
        for (const auto [fraction, origin] :
             {std::pair{double(segment) / segments, step.start},
              std::pair{double(segment) / segments, step.end},
              std::pair{double(segment + 1) / segments, step.end},
              std::pair{double(segment + 1) / segments, step.start}})
        {
          piece.vertices.push_back(point(parent, section(origin, fraction, z)));
          const double u = -width / 2 + width * fraction;
          piece.flat_source.push_back({origin[0] + normal[0] * u, origin[1] + normal[1] * u, z});
        }
      }
      result.pieces.push_back(std::move(piece));
    }
    result.matrices.push_back(child);
  }
  return result;
}

SurfacePatches subtract_polygons(const SurfacePatches &patches, const SurfacePatches &cutouts)
{
  if (patches.empty() || patches.size() > 128 || cutouts.size() > 64) {
    throw std::invalid_argument("PACKAGING_CUTOUT_BUDGET_EXCEEDED");
  }
  const auto clean = [](std::vector<Point> ring) {
    bool changed = true;
    while (changed && ring.size() >= 3) {
      changed = false;
      for (size_t i = 0; i < ring.size(); i++) {
        const Point &a = ring[(i + ring.size() - 1) % ring.size()];
        const Point &p = ring[i], &b = ring[(i + 1) % ring.size()];
        const Point ab = sub(b, a), ap = sub(p, a), pb = sub(p, b);
        const double length_squared = dot(ab, ab);
        if (dot(ap, ap) < 1e-20 || dot(pb, pb) < 1e-20 ||
            (length_squared > 1e-20 &&
             dot(cross(ab, ap), cross(ab, ap)) < 1e-20 * length_squared && dot(ap, ab) >= 0 &&
             dot(ap, ab) <= length_squared))
        {
          ring.erase(ring.begin() + i);
          changed = true;
          break;
        }
      }
    }
    return ring;
  };
  const auto validate = [](const std::vector<Point> &patch) {
    if (patch.size() < 3 || patch.size() > 256) {
      throw std::invalid_argument("PACKAGING_CUTOUT_PATCH_INVALID");
    }
    double area = 0;
    for (size_t i = 0; i < patch.size(); i++) {
      const Point &a = patch[i], &b = patch[(i + 1) % patch.size()];
      for (double value : a) {
        if (!std::isfinite(value)) {
          throw std::invalid_argument("PACKAGING_CUTOUT_NONFINITE");
        }
      }
      if (std::abs(a[2] - patch[0][2]) > 1e-8) {
        throw std::invalid_argument("PACKAGING_CUTOUT_NOT_XY_PLANAR");
      }
      area += a[0] * b[1] - a[1] * b[0];
    }
    if (std::abs(area) <= 1e-10) {
      throw std::invalid_argument("PACKAGING_CUTOUT_PATCH_DEGENERATE");
    }
    for (size_t i = 0; i < patch.size(); i++) {
      const Point edge = sub(patch[(i + 1) % patch.size()], patch[i]);
      /* Local turn tests alone accept some self-intersecting star polygons. A convex
       * ring must place every vertex in the interior half-plane of every edge. */
      for (size_t j = 0; j < patch.size(); j++) {
        if (cross(edge, sub(patch[j], patch[i]))[2] * (area > 0 ? 1 : -1) < -1e-8) {
          throw std::invalid_argument("PACKAGING_CUTOUT_PATCH_NONCONVEX");
        }
        if (j > i + 1 && !(i == 0 && j == patch.size() - 1)) {
          const Point delta = sub(patch[j], patch[i]);
          if (dot(delta, delta) < 1e-20) {
            throw std::invalid_argument("PACKAGING_CUTOUT_PATCH_REPEATED_VERTEX");
          }
        }
      }
    }
    return area;
  };
  SurfacePatches result;
  for (const auto &patch : patches) {
    validate(patch);
    result.push_back(clean(patch));
  }
  for (const auto &raw_cutout : cutouts) {
    const double winding = validate(raw_cutout) > 0 ? 1 : -1;
    const auto cutout = clean(raw_cutout);
    std::vector<Point> normals;
    std::vector<double> offsets;
    for (size_t i = 0; i < cutout.size(); i++) {
      const Point &a = cutout[i], &b = cutout[(i + 1) % cutout.size()];
      const Point normal = unit({winding * (a[1] - b[1]), winding * (b[0] - a[0]), 0});
      normals.push_back(normal);
      offsets.push_back(dot(a, normal));
    }
    SurfacePatches next;
    for (auto fragment : result) {
      // First prove a positive-area intersection. An external/tangent cut must not
      // needlessly split a panel, since those pieces also enter all-pair collision.
      auto intersection = fragment;
      for (size_t edge = 0; edge < normals.size() && has_area(intersection); edge++) {
        intersection = clip_patch(intersection, normals[edge], offsets[edge], true);
      }
      if (!has_area(intersection)) {
        next.push_back(std::move(fragment));
        continue;
      }
      for (size_t edge = 0; edge < normals.size() && has_area(fragment); edge++) {
        auto outside = clean(clip_patch(fragment, normals[edge], offsets[edge], false));
        if (has_area(outside)) {
          next.push_back(std::move(outside));
        }
        fragment = clip_patch(fragment, normals[edge], offsets[edge], true);
      }
    }
    if (next.size() > 1024) {
      throw std::invalid_argument("PACKAGING_CUTOUT_RESULT_BUDGET_EXCEEDED");
    }
    result = std::move(next);
  }
  return result;
}

SurfacePatches subtract_rectangles(const SurfacePatches &patches,
                                   const std::vector<std::array<double, 4>> &rectangles)
{
  if (rectangles.size() > 64) {
    throw std::invalid_argument("PACKAGING_CUTOUT_BUDGET_EXCEEDED");
  }
  SurfacePatches cutouts;
  for (const auto &r : rectangles) {
    if (!std::all_of(r.begin(), r.end(), [](double v) { return std::isfinite(v); }) ||
        r[0] >= r[2] || r[1] >= r[3])
    {
      throw std::invalid_argument("PACKAGING_CUTOUT_RECTANGLE_INVALID");
    }
    cutouts.push_back({{r[0], r[1], 0}, {r[2], r[1], 0}, {r[2], r[3], 0}, {r[0], r[3], 0}});
  }
  return subtract_polygons(patches, cutouts);
}

LayerContactResult measure_layer_contact(const SurfacePatches &source,
                                         const SurfacePatches &target,
                                         const double nominal_gap_mm,
                                         const double tolerance_mm)
{
  if (!std::isfinite(tolerance_mm) || tolerance_mm <= 0 || !std::isfinite(nominal_gap_mm) ||
      nominal_gap_mm < 0)
  {
    throw std::invalid_argument("PACKAGING_LAYER_TOLERANCE_OR_GAP_INVALID");
  }
  const Point source_normal = validate_patches(source, tolerance_mm);
  const Point target_normal = validate_patches(target, tolerance_mm);
  const Point &origin = target[0][0];
  LayerContactResult result = {std::numeric_limits<double>::infinity(),
                               -std::numeric_limits<double>::infinity(),
                               dot(source_normal, target_normal),
                               0.0,
                               true,
                               false};
  for (const std::vector<Point> &patch : source) {
    std::vector<Point> projected;
    for (const Point &p : patch) {
      const double gap = dot(sub(p, origin), target_normal);
      result.min_signed_gap_mm = std::min(result.min_signed_gap_mm, gap);
      result.max_signed_gap_mm = std::max(result.max_signed_gap_mm, gap);
      result.max_gap_residual_mm = std::max(result.max_gap_residual_mm,
                                            std::abs(gap - nominal_gap_mm));
      projected.push_back({p[0] - gap * target_normal[0],
                           p[1] - gap * target_normal[1],
                           p[2] - gap * target_normal[2]});
    }
    SurfacePatches uncovered = {std::move(projected)};
    for (const std::vector<Point> &target_patch : target) {
      SurfacePatches next;
      for (std::vector<Point> fragment : uncovered) {
        for (size_t i = 0; i < target_patch.size() && has_area(fragment); i++) {
          const Point inward = unit(cross(
              target_normal, sub(target_patch[(i + 1) % target_patch.size()], target_patch[i])));
          const double offset = dot(inward, target_patch[i]) - tolerance_mm;
          std::vector<Point> outside = clip_patch(fragment, inward, offset, false);
          if (has_area(outside)) {
            next.push_back(std::move(outside));
          }
          fragment = clip_patch(fragment, inward, offset, true);
        }
      }
      uncovered = std::move(next);
      if (uncovered.size() > 4096) {
        throw std::invalid_argument("PACKAGING_LAYER_COVERAGE_BUDGET_EXCEEDED");
      }
      if (uncovered.empty()) {
        break;
      }
    }
    result.projected_inside_target &= uncovered.empty();
  }
  result.passed = result.projected_inside_target && result.opposed_normal_dot <= -1.0 + 1e-8 &&
                  result.max_gap_residual_mm <= tolerance_mm;
  return result;
}

}  // namespace blender::geometry::packaging
