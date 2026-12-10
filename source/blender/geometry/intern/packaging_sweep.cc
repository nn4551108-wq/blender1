/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "GEO_packaging_folding.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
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

double length(const Point &p)
{
  return std::sqrt(dot(p, p));
}

Point point(const Matrix4 &matrix, const Point &p)
{
  Point result = {};
  for (int i = 0; i < 3; i++) {
    result[i] = matrix[i][3];
    for (int j = 0; j < 3; j++) {
      result[i] += matrix[i][j] * p[j];
    }
  }
  return result;
}

Point inverse_point(const Matrix4 &matrix, const Point &p)
{
  const Point delta = {p[0] - matrix[0][3], p[1] - matrix[1][3], p[2] - matrix[2][3]};
  Point result = {};
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      result[i] += matrix[j][i] * delta[j];
    }
  }
  return result;
}

/** Positive gap separates. A negative gap bounds the translation along this fixed axis. */
double separating_margin(const ConvexSolid &a, const ConvexSolid &b)
{
  double result = -std::numeric_limits<double>::infinity();
  const auto axis = [&](Point direction) {
    const double size = length(direction);
    if (size < 1e-12) {
      return;
    }
    for (double &value : direction) {
      value /= size;
    }
    double amin = std::numeric_limits<double>::infinity(), amax = -amin;
    double bmin = amin, bmax = -amin;
    for (const Point &p : a.vertices) {
      amin = std::min(amin, dot(direction, p));
      amax = std::max(amax, dot(direction, p));
    }
    for (const Point &p : b.vertices) {
      bmin = std::min(bmin, dot(direction, p));
      bmax = std::max(bmax, dot(direction, p));
    }
    result = std::max({result, bmin - amax, amin - bmax});
  };
  for (const Point &n : a.normals) {
    axis(n);
  }
  for (const Point &n : b.normals) {
    axis(n);
  }
  for (const Point &u : a.directions) {
    for (const Point &v : b.directions) {
      axis(cross(u, v));
    }
  }
  return result;
}

std::vector<std::vector<int>> crease_faces(const std::vector<Point> &vertices)
{
  std::vector<std::vector<int>> faces = {
      {0, 1, 2, 3}, {4, 5, 6, 7}, {0, 4, 5, 1}, {1, 5, 6, 2}, {2, 6, 7, 3}, {3, 7, 4, 0}};
  Point center = {};
  for (const Point &p : vertices) {
    for (int k = 0; k < 3; k++) {
      center[k] += p[k] / vertices.size();
    }
  }
  for (auto &face : faces) {
    const Point normal = cross(sub(vertices[face[1]], vertices[face[0]]),
                               sub(vertices[face[2]], vertices[face[0]]));
    if (dot(normal, sub(vertices[face[0]], center)) < 0.0) {
      std::reverse(face.begin(), face.end());
    }
  }
  return faces;
}

struct BoundedSolid {
  ConvexSolid solid;
  double radius;
};

class Sweep {
 public:
  const std::vector<FiniteCreaseStep> &steps;
  const std::vector<double> &end_angles;
  const std::vector<SweepPanel> &panels;
  int segments;
  double tolerance;

  int anchor(const int id) const
  {
    return id < int(panels.size()) ? panels[id].node :
                                     steps[(id - panels.size()) / segments].parent;
  }

  int common_ancestor(int a, int b) const
  {
    std::set<int> ancestors = {0};
    while (a > 0) {
      ancestors.insert(a);
      a = steps[a - 1].parent;
    }
    while (!ancestors.count(b)) {
      b = steps[b - 1].parent;
    }
    return b;
  }

  BoundedSolid bounded(const int id,
                       const int ancestor,
                       const double half_span,
                       const FiniteCreaseResult &pose) const
  {
    int node = anchor(id);
    std::vector<Point> vertices;
    std::vector<std::vector<int>> faces;
    std::vector<double> radii;
    if (id < int(panels.size())) {
      vertices = panels[id].vertices;
      faces = panels[id].faces;
      radii.resize(vertices.size(), 0.0);
    }
    else {
      const int index = id - panels.size(), joint = index / segments;
      const FiniteCreaseStep &step = steps[joint];
      for (const Point &p : pose.pieces[index].vertices) {
        vertices.push_back(inverse_point(pose.matrices[node], p));
      }
      faces = crease_faces(vertices);
      const double delta = std::abs(end_angles[joint] - step.angle) * half_span;
      for (int i = 0; i < 8; i++) {
        const double f = double(index % segments + ((i % 4) >= 2)) / segments;
        /* ||d section(f,z)/d angle|| <= b*f^2/2 + |z-c/2|*f. */
        radii.push_back(delta *
                        (step.width_mm * f * f / 2.0 + step.compressed_caliper_mm * f / 2.0));
      }
    }
    while (node != ancestor) {
      const FiniteCreaseStep &step = steps[node - 1];
      const double size = length(sub(step.end, step.start));
      const Point normal = {-step.child_side * (step.end[1] - step.start[1]) / size,
                            step.child_side * (step.end[0] - step.start[0]) / size,
                            0.0};
      const Point flat_end = {step.start[0] + normal[0] * step.width_mm / 2.0,
                              step.start[1] + normal[1] * step.width_mm / 2.0,
                              step.compressed_caliper_mm / 2.0};
      const double delta = std::abs(end_angles[node - 1] - step.angle) * half_span;
      for (size_t i = 0; i < vertices.size(); i++) {
        /* Child displacement passes through an isometry. The remaining change is bounded by
         * b/2 for the neutral end integral plus the radius of rotation about flat_end. */
        radii[i] += delta * (step.width_mm / 2.0 + length(sub(vertices[i], flat_end)));
        vertices[i] = inverse_point(pose.matrices[step.parent],
                                    point(pose.matrices[node], vertices[i]));
      }
      node = step.parent;
    }
    return {make_solid(vertices, faces, tolerance), *std::max_element(radii.begin(), radii.end())};
  }

  FiniteCreaseResult pose(const double u) const
  {
    auto current = steps;
    for (size_t i = 0; i < current.size(); i++) {
      current[i].angle += u * (end_angles[i] - current[i].angle);
    }
    return finite_crease_tree(current, segments);
  }
};
}  // namespace

std::vector<SweepPairResult> finite_crease_sweep(const std::vector<FiniteCreaseStep> &steps,
                                                 const std::vector<double> &end_angles,
                                                 const std::vector<SweepPanel> &panels,
                                                 const std::vector<std::pair<int, int>> &pairs,
                                                 const int segments,
                                                 const double tolerance_mm,
                                                 const int max_intervals)
{
  if (end_angles.size() != steps.size() || panels.empty() || panels.size() > 128 ||
      pairs.size() > 4096 || !std::isfinite(tolerance_mm) || tolerance_mm <= 0.0 ||
      max_intervals < 1 || max_intervals > 1000000)
  {
    throw std::invalid_argument("PACKAGING_SWEEP_INPUT_OR_BUDGET_INVALID");
  }
  const Sweep sweep{steps, end_angles, panels, segments, tolerance_mm};
  sweep.pose(0.0);
  sweep.pose(1.0); /* Validate both extrema before consuming any topology. */
  for (const SweepPanel &panel : panels) {
    if (panel.node < 0 || size_t(panel.node) > steps.size()) {
      throw std::invalid_argument("PACKAGING_SWEEP_OWNER_INVALID");
    }
    make_solid(panel.vertices, panel.faces, tolerance_mm);
  }
  const int count = panels.size() + steps.size() * segments;
  std::set<std::pair<int, int>> unique;
  for (const auto &[a, b] : pairs) {
    if (a < 0 || b <= a || b >= count || !unique.emplace(a, b).second) {
      throw std::invalid_argument("PACKAGING_SWEEP_PAIR_INVALID");
    }
  }
  int work = 0;
  std::vector<SweepPairResult> result;
  for (const auto &[a, b] : pairs) {
    SweepPairResult row{a, b};
    const int ancestor = sweep.common_ancestor(sweep.anchor(a), sweep.anchor(b));
    std::vector<std::pair<double, double>> pending = {{0.0, 1.0}};
    bool unresolved = false;
    while (!pending.empty()) {
      const auto [low, high] = pending.back();
      pending.pop_back();
      if (work >= max_intervals || high - low < 1e-12) {
        row.interval_start = low;
        row.interval_end = high;
        unresolved = true;
        break;
      }
      work++;
      row.intervals++;
      const double mid = (low + high) / 2.0;
      const auto pose = sweep.pose(mid);
      const auto x = sweep.bounded(a, ancestor, (high - low) / 2.0, pose);
      const auto y = sweep.bounded(b, ancestor, (high - low) / 2.0, pose);
      const double margin = separating_margin(x.solid, y.solid);
      if (margin < -tolerance_mm) {
        const Contact collision = contact(x.solid, y.solid, tolerance_mm);
        if (collision.kind == ContactKind::Penetration) {
          row.status = SweepStatus::Penetration;
          row.witness = mid;
          row.depth_mm = collision.depth_mm;
          row.interval_start = low;
          row.interval_end = high;
          break;
        }
      }
      double scale = 1.0;
      for (const auto *solid : {&x.solid, &y.solid}) {
        for (const Point &p : solid->vertices) {
          scale = std::max(scale, length(p));
        }
      }
      const double roundoff = 1e-10 * scale;
      if (margin + tolerance_mm >= x.radius + y.radius + roundoff) {
        continue;
      }
      pending.emplace_back(mid, high);
      pending.emplace_back(low, mid);
    }
    if (row.status != SweepStatus::Penetration && !unresolved) {
      row.status = SweepStatus::Proven;
    }
    result.push_back(row);
  }
  return result;
}

}  // namespace blender::geometry::packaging
