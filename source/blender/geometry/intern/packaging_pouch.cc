/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "GEO_packaging_pouch.hh"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>
#include <stdexcept>

namespace blender::geometry::packaging {

static void validate(const double w, const double h, const double s)
{
  if (!std::isfinite(w) || !std::isfinite(h) || !std::isfinite(s) || s <= 0 || w <= 2 * s ||
      h <= s)
  {
    throw std::invalid_argument("POUCH_DIMENSIONS_INVALID");
  }
}

static void validate_condition(int condition, double amount)
{
  if (condition < 0 || condition > 2 || !std::isfinite(amount) || amount < 0 || amount > 1 ||
      (condition == 0 && amount != 0))
  {
    throw std::invalid_argument("SOFTBAG_CONDITION_INVALID");
  }
}

static Point mapped(const double w,
                    const double h,
                    const double s,
                    const int side,
                    const double x,
                    const double y,
                    int condition,
                    double amount)
{
  const double length = w - 2 * s;
  const double v = std::clamp((y - s) / ((h - s) * 0.22), 0.0, 1.0);
  double angle = std::numbers::pi / 3 * v * v * (3 - 2 * v);
  if (condition == 1) {
    angle *= 1 + .25 * amount;
  }
  else if (condition == 2) {
    angle *= 1 - .8 * amount;
  }
  if (angle < 1e-10) {
    return {x, y, 0};
  }
  const double radius = length / (2 * angle);
  const double half_chord = radius * std::sin(angle);
  if (x <= s) {
    return {w / 2 - half_chord + x - s, y, 0};
  }
  if (x >= w - s) {
    return {w / 2 + half_chord + x - (w - s), y, 0};
  }
  const double a = angle * (2 * (x - s) / length - 1);
  /* The difference-of-cosines identity avoids cancellation near the flat bottom seam. */
  double bulge = 2 * radius * std::sin((angle + a) / 2) * std::sin((angle - a) / 2);
  if (condition == 2) {
    bulge *= 1 + .08 * amount * std::sin(16 * std::numbers::pi * (x - s) / length) *
                     std::sin(12 * std::numbers::pi * y / h);
  }
  return {w / 2 + radius * std::sin(a), y, side == 0 ? -bulge : bulge};
}

Point pouch_point(const double w,
                  const double h,
                  const double s,
                  const int side,
                  const double x,
                  const double y,
                  int condition,
                  double amount)
{
  validate(w, h, s);
  validate_condition(condition, amount);
  if ((side != 0 && side != 1) || !std::isfinite(x) || !std::isfinite(y) || x < 0 || x > w ||
      y < 0 || y > h)
  {
    throw std::invalid_argument("POUCH_SOURCE_POINT_INVALID");
  }
  return mapped(w, h, s, side, x, y, condition, amount);
}

PouchPreview pouch_preview(const double w,
                           const double h,
                           const double s,
                           const int nx,
                           const int ny,
                           int condition,
                           double amount)
{
  validate(w, h, s);
  validate_condition(condition, amount);
  if (nx < 4 || nx > 256 || ny < 4 || ny > 256) {
    throw std::invalid_argument("POUCH_SEGMENT_BUDGET_INVALID");
  }
  PouchPreview result;
  result.grid_x.push_back(0);
  for (int i = 0; i <= nx; i++) {
    result.grid_x.push_back(i == nx ? w - s : s + (w - 2 * s) * i / nx);
  }
  result.grid_x.push_back(w);
  result.grid_y = {0, s};
  for (int j = 1; j <= ny; j++) {
    result.grid_y.push_back(j == ny ? h : s + (h - s) * j / ny);
  }
  const int columns = int(result.grid_x.size());
  const int rows = int(result.grid_y.size());
  std::vector<int> ids[2];
  for (int side = 0; side < 2; side++) {
    for (int j = 0; j < rows; j++) {
      for (int i = 0; i < columns; i++) {
        /* Paired heat-seal surfaces collapse to a single display weld, without a fictitious
         * film caliper. Both outer print sides remain addressable by per-face UV attributes. */
        if (side == 1 && (i <= 1 || i >= columns - 2 || j <= 1)) {
          ids[side].push_back(ids[0][j * columns + i]);
          continue;
        }
        ids[side].push_back(int(result.vertices.size()));
        const double x = result.grid_x[i], y = result.grid_y[j];
        result.vertices.push_back(mapped(w, h, s, side, x, y, condition, amount));
        result.source_mm.push_back({x, y});
      }
    }
  }
  for (int side = 0; side < 2; side++) {
    for (int j = 0; j < rows - 1; j++) {
      for (int i = 0; i < columns - 1; i++) {
        const int seal_mask = (i == 0 ? 1 : 0) | (i == columns - 2 ? 2 : 0) | (j == 0 ? 4 : 0);
        if (side == 1 && seal_mask != 0) {
          continue;
        }
        const int a = j * columns + i, b = a + 1, c = b + columns, d = a + columns;
        const auto &index = ids[side];
        result.faces.push_back(side == 0 ? std::array{index[a], index[d], index[c], index[b]} :
                                           std::array{index[a], index[b], index[c], index[d]});
        result.owners.push_back(side);
        result.seal_masks.push_back(seal_mask);
      }
    }
  }
  for (const auto &face : result.faces) {
    int nonzero = 0, pivot = 0;
    for (int i = 0; i < 4; i++) {
      if (std::abs(result.vertices[face[i]][2]) > 1e-12) {
        nonzero++;
        pivot = i;
      }
    }
    if (nonzero != 1) {
      pivot = 0;
    }
    /* Three corner samples can lie on the weld plane, while the fourth is on the body.
     * Include that fourth sample in both triangles rather than inventing a welded triangle. */
    result.triangles.push_back({face[pivot], face[(pivot + 1) % 4], face[(pivot + 2) % 4]});
    result.triangles.push_back({face[pivot], face[(pivot + 2) % 4], face[(pivot + 3) % 4]});
  }
  result.self_intersections = softbag_intersections(result.vertices, result.triangles);
  return result;
}

namespace {

using XY = std::array<double, 2>;
using Tri = std::array<int, 3>;
constexpr double softbag_epsilon = 1e-7;

Point sub(const Point &a, const Point &b)
{
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
double dot(const Point &a, const Point &b)
{
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
Point cross(const Point &a, const Point &b)
{
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
double norm(const Point &a)
{
  return std::sqrt(dot(a, a));
}
double orient(const XY &a, const XY &b, const XY &p)
{
  return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
}

bool triangles_intersect(const std::array<Point, 3> &a, const std::array<Point, 3> &b)
{
  Point na = cross(sub(a[1], a[0]), sub(a[2], a[0]));
  Point nb = cross(sub(b[1], b[0]), sub(b[2], b[0]));
  const double la = norm(na), lb = norm(nb);
  if (la < 1e-12 || lb < 1e-12) {
    throw std::invalid_argument("SOFTBAG_DEGENERATE_TRIANGLE");
  }
  for (int k = 0; k < 3; k++) {
    na[k] /= la;
    nb[k] /= lb;
  }
  std::array<double, 3> da, db;
  for (int i = 0; i < 3; i++) {
    da[i] = dot(sub(a[i], b[0]), nb);
    db[i] = dot(sub(b[i], a[0]), na);
  }
  const auto crosses = [](const std::array<double, 3> &d) {
    return *std::min_element(d.begin(), d.end()) < -softbag_epsilon &&
           *std::max_element(d.begin(), d.end()) > softbag_epsilon;
  };
  const bool coplanar = std::all_of(db.begin(),
                                    db.end(),
                                    [](double d) { return std::abs(d) <= softbag_epsilon; }) &&
                        norm(cross(na, nb)) < softbag_epsilon;
  if (coplanar) {
    int axis = 0;
    for (int k = 1; k < 3; k++) {
      if (std::abs(na[k]) > std::abs(na[axis])) {
        axis = k;
      }
    }
    const auto project = [axis](const Point &p) -> XY {
      return {p[(axis + 1) % 3], p[(axis + 2) % 3]};
    };
    std::vector<XY> poly = {project(a[0]), project(a[1]), project(a[2])};
    std::array<XY, 3> clip = {project(b[0]), project(b[1]), project(b[2])};
    if (orient(clip[0], clip[1], clip[2]) < 0) {
      std::swap(clip[1], clip[2]);
    }
    for (int i = 0; i < 3 && !poly.empty(); i++) {
      std::vector<XY> next;
      for (size_t j = 0; j < poly.size(); j++) {
        const XY p = poly[j], q = poly[(j + 1) % poly.size()];
        const double dp = orient(clip[i], clip[(i + 1) % 3], p);
        const double dq = orient(clip[i], clip[(i + 1) % 3], q);
        if (dp >= 0) {
          next.push_back(p);
        }
        if ((dp < 0 && dq > 0) || (dp > 0 && dq < 0)) {
          const double t = dp / (dp - dq);
          next.push_back({p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t});
        }
      }
      poly = std::move(next);
    }
    double area = 0;
    for (size_t i = 0; i < poly.size(); i++) {
      const XY &p = poly[i], &q = poly[(i + 1) % poly.size()];
      area += p[0] * q[1] - p[1] * q[0];
    }
    return std::abs(area) > 1e-8;
  }
  if (!crosses(da) || !crosses(db)) {
    return false;
  }
  const Point axis = cross(na, nb);
  const auto interval = [&axis](const std::array<Point, 3> &p, const std::array<double, 3> &d) {
    std::array<double, 2> range = {1e300, -1e300};
    for (int i = 0; i < 3; i++) {
      const int j = (i + 1) % 3;
      if (d[i] * d[j] < 0 || std::abs(d[i]) < 1e-12) {
        const double t = std::abs(d[i]) < 1e-12 ? 0 : d[i] / (d[i] - d[j]);
        const double value = dot(p[i], axis) + t * dot(sub(p[j], p[i]), axis);
        range[0] = std::min(range[0], value);
        range[1] = std::max(range[1], value);
      }
    }
    return range;
  };
  const auto ra = interval(a, da), rb = interval(b, db);
  return std::min(ra[1], rb[1]) - std::max(ra[0], rb[0]) > softbag_epsilon * norm(axis);
}

void validate_softbag(
    int variant, double w, double h, double g, double s, int condition, double amount)
{
  if ((variant < 0 || variant > 2) || !std::isfinite(w) || !std::isfinite(h) ||
      !std::isfinite(g) || !std::isfinite(s) || !(0 < 2 * s && 2 * s < g && g < w && h > 2 * g))
  {
    throw std::invalid_argument("SOFTBAG_REFERENCE_DOMAIN_INVALID");
  }
  validate_condition(condition, amount);
}

double appearance_factor(
    int condition, double amount, double u, double v, double w, double h, double g, double s)
{
  const double x = std::clamp((u - s) / (w - 2 * s), 0.0, 1.0);
  /* Protect all welds and the entire inserted bottom fold, not just the flat bottom strip. */
  const double y = std::clamp((v - g / 2) / ((h - g / 2) * .3), 0.0, 1.0);
  const double envelope = std::pow(std::sin(std::numbers::pi * x), 2) * y * y * (3 - 2 * y);
  if (condition == 1) {
    return 1 + .8 * amount * envelope;
  }
  if (condition == 2) {
    const double wrinkles = .82 + .18 * std::sin(std::numbers::pi * x * 16) *
                                      std::sin(std::numbers::pi * v / h * 12);
    return 1 - .7 * amount * envelope * wrinkles;
  }
  return 1;
}

Point softbag_mapped(int variant,
                     double w,
                     double h,
                     double g,
                     double s,
                     int owner,
                     double u,
                     double v,
                     int condition,
                     double amount)
{
  if (variant != 0) {
    const double f = std::clamp(std::min(u - s, w - s - u) / ((w - 2 * s) * .25), 0.0, 1.0);
    const int station = std::min(7, int(f * 8));
    const double f0 = station / 8.0, f1 = (station + 1) / 8.0, weight = f * 8 - station;
    const double angle = variant == 2 ? std::numbers::pi / 2 : std::numbers::pi / 3;
    const double a0 = angle * f0 * f0 * (3 - 2 * f0);
    const double a1 = angle * f1 * f1 * (3 - 2 * f1);
    const double d = (g - 2 * s) * ((1 - weight) * std::sin(a0) + weight * std::sin(a1));
    const double q = (g - 2 * s) / 2 * ((1 - weight) * std::cos(a0) + weight * std::cos(a1));
    if (owner < 2) {
      const double factor = appearance_factor(condition, amount, u, v, w, h, g, s);
      return {u, v, (owner == 0 ? -d / 2 : d / 2) * factor};
    }
    if (v <= s) {
      return {u, v, -d / 2};
    }
    if (v >= g - s) {
      return {u, g - v, d / 2};
    }
    return v <= g / 2 ?
               Point{u, s + (v - s) * 2 * q / (g - 2 * s), -d / 2 + (v - s) * d / (g - 2 * s)} :
               Point{u,
                     s + (g - s - v) * 2 * q / (g - 2 * s),
                     d / 2 - (g - s - v) * d / (g - 2 * s)};
  }
  const double f = std::clamp((v - s) / ((h - s) * .4), 0.0, 1.0);
  /* Shared ruled strips keep all incident films on the same longitudinal interpolation.
   * Interpolating each triangulated film independently through a smooth lens can otherwise
   * introduce crossings arbitrarily close to an exactly paired weld. These eight immutable
   * stations are part of this appearance model, not additional folds in the reference films. */
  const int station = std::min(7, int(f * 8));
  const double f0 = station / 8.0, f1 = (station + 1) / 8.0, weight = f * 8 - station;
  const double a0 = std::numbers::pi / 3 * f0 * f0 * (3 - 2 * f0);
  const double a1 = std::numbers::pi / 3 * f1 * f1 * (3 - 2 * f1);
  const double d = (g - 2 * s) * ((1 - weight) * std::sin(a0) + weight * std::sin(a1));
  if (owner < 2) {
    const double factor = appearance_factor(condition, amount, u, v, w, h, g, s);
    return {u, v, (owner == 0 ? -d / 2 : d / 2) * factor};
  }
  const double q = (g - 2 * s) / 2 * ((1 - weight) * std::cos(a0) + weight * std::cos(a1));
  double x, z;
  if (u <= s) {
    x = u;
    z = -d / 2;
  }
  else if (u >= g - s) {
    x = g - u;
    z = d / 2;
  }
  else if (u <= g / 2) {
    x = s + (u - s) * 2 * q / (g - 2 * s);
    z = -d / 2 + (u - s) * d / (g - 2 * s);
  }
  else {
    x = s + (g - s - u) * 2 * q / (g - 2 * s);
    z = d / 2 - (g - s - u) * d / (g - 2 * s);
  }
  return owner == 2 ? Point{x, v, z} : Point{w - x, v, -z};
}

std::vector<double> grid(double maximum, std::vector<double> stops, int segments)
{
  for (int i = 0; i <= segments; i++) {
    stops.push_back(maximum * i / segments);
  }
  std::sort(stops.begin(), stops.end());
  stops.erase(std::unique(stops.begin(),
                          stops.end(),
                          [](double a, double b) { return std::abs(a - b) < 1e-9; }),
              stops.end());
  return stops;
}
}  // namespace

int softbag_intersections(const std::vector<Point> &vertices,
                          const std::vector<Tri> &triangles,
                          std::vector<std::array<int, 2>> *pairs)
{
  if (vertices.size() > 100000 || triangles.size() > 100000) {
    throw std::invalid_argument("SOFTBAG_INTERSECTION_BUDGET");
  }
  struct Bounds {
    Point lo, hi;
  };
  std::vector<Bounds> boxes;
  for (const Tri &tri : triangles) {
    Bounds b = {{1e300, 1e300, 1e300}, {-1e300, -1e300, -1e300}};
    for (int index : tri) {
      if (index < 0 || size_t(index) >= vertices.size()) {
        throw std::invalid_argument("SOFTBAG_TRIANGLE_INDEX");
      }
      for (int k = 0; k < 3; k++) {
        if (!std::isfinite(vertices[index][k])) {
          throw std::invalid_argument("SOFTBAG_NONFINITE_VERTEX");
        }
        b.lo[k] = std::min(b.lo[k], vertices[index][k]);
        b.hi[k] = std::max(b.hi[k], vertices[index][k]);
      }
    }
    if (norm(cross(sub(vertices[tri[1]], vertices[tri[0]]),
                   sub(vertices[tri[2]], vertices[tri[0]]))) < 1e-12)
    {
      throw std::invalid_argument("SOFTBAG_DEGENERATE_TRIANGLE");
    }
    boxes.push_back(b);
  }
  std::vector<int> order(triangles.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(
      order.begin(), order.end(), [&](int a, int b) { return boxes[a].lo[0] < boxes[b].lo[0]; });
  int intersections = 0;
  for (size_t i = 0; i < order.size(); i++) {
    const int a = order[i];
    for (size_t j = i + 1; j < order.size(); j++) {
      const int b = order[j];
      if (boxes[b].lo[0] > boxes[a].hi[0] + softbag_epsilon) {
        break;
      }
      if (boxes[b].lo[1] > boxes[a].hi[1] + softbag_epsilon ||
          boxes[a].lo[1] > boxes[b].hi[1] + softbag_epsilon ||
          boxes[b].lo[2] > boxes[a].hi[2] + softbag_epsilon ||
          boxes[a].lo[2] > boxes[b].hi[2] + softbag_epsilon)
      {
        continue;
      }
      const Tri &ta = triangles[a], &tb = triangles[b];
      if (triangles_intersect({vertices[ta[0]], vertices[ta[1]], vertices[ta[2]]},
                              {vertices[tb[0]], vertices[tb[1]], vertices[tb[2]]}))
      {
        intersections++;
        if (pairs && pairs->size() < 32) {
          pairs->push_back({a, b});
        }
      }
    }
  }
  return intersections;
}

Point softbag_point(int variant,
                    double w,
                    double h,
                    double g,
                    double s,
                    int owner,
                    double x,
                    double y,
                    int condition,
                    double amount)
{
  validate_softbag(variant, w, h, g, s, condition, amount);
  const double width = variant != 0 || owner < 2 ? w : g;
  const double height = variant != 0 && owner == 2 ? g : h;
  if (owner < 0 || owner > (variant == 0 ? 3 : 2) || !std::isfinite(x) || !std::isfinite(y) ||
      x < 0 || x > width || y < 0 || y > height)
  {
    throw std::invalid_argument("SOFTBAG_SOURCE_POINT_INVALID");
  }
  return softbag_mapped(variant, w, h, g, s, owner, x, y, condition, amount);
}

SoftBagPreview softbag_preview(int variant,
                               double w,
                               double h,
                               double g,
                               double s,
                               int segments,
                               int condition,
                               double amount)
{
  validate_softbag(variant, w, h, g, s, condition, amount);
  if (segments < 4 || segments > 64) {
    throw std::invalid_argument("SOFTBAG_SEGMENT_BUDGET");
  }
  SoftBagPreview out;
  for (int owner = 0; owner < (variant == 0 ? 4 : 3); owner++) {
    const double width = variant != 0 || owner < 2 ? w : g;
    const double height = variant != 0 && owner == 2 ? g : h;
    std::vector<double> x_stops = owner < 2 || variant != 0 ?
                                      std::vector<double>{s, g / 2, w - g / 2, w - s} :
                                      std::vector<double>{s, g / 2, g - s};
    if (variant != 0) {
      for (int k = 0; k <= 8; k++) {
        x_stops.push_back(s + (w - 2 * s) * .25 * k / 8);
        x_stops.push_back(w - s - (w - 2 * s) * .25 * k / 8);
      }
    }
    const auto xs = grid(width, x_stops, segments);
    std::vector<double> stations = {s};
    if (variant == 0) {
      for (int k = 1; k <= 8; k++) {
        stations.push_back(s + (h - s) * .4 * k / 8);
      }
    }
    else {
      stations.push_back(g / 2);
      if (owner == 2) {
        stations.push_back(g - s);
      }
    }
    const auto ys = grid(height, stations, segments);
    const int columns = int(xs.size()), start = int(out.vertices.size());
    for (double y : ys) {
      for (double x : xs) {
        out.vertices.push_back(
            softbag_mapped(variant, w, h, g, s, owner, x, y, condition, amount));
        out.source_mm.push_back({x, y});
      }
    }
    for (int j = 0; j < int(ys.size()) - 1; j++) {
      for (int i = 0; i < columns - 1; i++) {
        const double u = (xs[i] + xs[i + 1]) / 2, v = (ys[j] + ys[j + 1]) / 2;
        const bool hidden = variant == 0 ?
                                ((owner == 1 && v < s) ||
                                 (owner >= 2 && (v < s || u < s || u > g - s))) :
                                ((owner == 1 && (u < s || u > w - s)) ||
                                 (owner == 2 && (u < s || u > w - s || v < s || v > g - s)));
        if (hidden) {
          continue;
        }
        const int mask = owner < 2 ? (u < s ? 1 : 0) | (u > w - s ? 2 : 0) | (v < s ? 4 : 0) : 0;
        const int a = start + j * columns + i, b = a + 1, c = b + columns, d = a + columns;
        /* A diagonal-only split at a collapsed weld can put three sampled vertices on the
         * opposite film even though the analytic interior is separated. Sample the cell centre
         * as well: the displayed triangles and the intersection check must describe one surface.
         */
        const int center = int(out.vertices.size());
        out.vertices.push_back(
            softbag_mapped(variant, w, h, g, s, owner, u, v, condition, amount));
        out.source_mm.push_back({u, v});
        std::array<Tri, 4> triangles = {
            {{a, b, center}, {b, c, center}, {c, d, center}, {d, a, center}}};
        if (owner == 0) {
          for (Tri &tri : triangles) {
            std::swap(tri[1], tri[2]);
          }
        }
        for (const Tri &tri : triangles) {
          out.faces.push_back(tri);
          out.owners.push_back(owner);
          out.seal_masks.push_back(mask);
          int back_owner = owner;
          std::array<XY, 3> back_uv;
          for (int k = 0; k < 3; k++) {
            const XY uv = out.source_mm[tri[k]];
            XY other = uv;
            if (variant != 0 && owner == 0 && (u < s || u > w - s)) {
              back_owner = 1;
            }
            else if (variant != 0 && owner < 2 && v < s) {
              back_owner = 2;
              other[1] = owner == 0 ? uv[1] : g - uv[1];
            }
            else if (variant == 0 && owner == 0 && v < s) {
              back_owner = 1;
            }
            else if (variant == 0 && owner < 2 && u < s) {
              back_owner = 2;
              other[0] = owner == 0 ? uv[0] : g - uv[0];
            }
            else if (variant == 0 && owner < 2 && u > w - s) {
              back_owner = 3;
              other[0] = owner == 0 ? g - w + uv[0] : w - uv[0];
            }
            back_uv[k] = other;
            const int next = tri[(k + 1) % 3];
            const double source_length = std::hypot(uv[0] - out.source_mm[next][0],
                                                    uv[1] - out.source_mm[next][1]);
            const double ratio = norm(sub(out.vertices[tri[k]], out.vertices[next])) /
                                 source_length;
            out.max_stretch_ratio = std::max(out.max_stretch_ratio, ratio - 1);
            out.max_compression_ratio = std::max(out.max_compression_ratio, 1 - ratio);
          }
          out.back_owners.push_back(back_owner);
          out.back_source_mm.push_back(back_uv);
        }
      }
    }
  }
  out.self_intersections = softbag_intersections(out.vertices, out.faces, &out.intersection_pairs);
  return out;
}

}  // namespace blender::geometry::packaging
