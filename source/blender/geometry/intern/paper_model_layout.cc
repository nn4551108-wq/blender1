/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "GEO_paper_model_layout.hh"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>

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
double area(const std::vector<Point2> &p)
{
  double result = 0;
  for (size_t i = 1; i + 1 < p.size(); i++) {
    result += side(p[0], p[i], p[i + 1]);
  }
  return std::abs(result) * .5;
}
void check_point(const Point2 &p)
{
  for (double x : p) {
    if (!std::isfinite(x) || std::abs(x) > 1e9) {
      throw InputError("PAPER_COORDINATE_DOMAIN");
    }
  }
}
std::vector<Point2> intersection(std::vector<Point2> subject, const std::vector<Point2> &clip)
{
  for (size_t i = 0; i < clip.size() && !subject.empty(); i++) {
    std::vector<Point2> output;
    Point2 a = subject.back();
    double sa = side(clip[i], clip[(i + 1) % clip.size()], a);
    for (const Point2 &b : subject) {
      const double sb = side(clip[i], clip[(i + 1) % clip.size()], b);
      if ((sa >= 0) != (sb >= 0)) {
        const double t = std::clamp(sa / (sa - sb), 0.0, 1.0);
        output.push_back({a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])});
      }
      if (sb >= 0) {
        output.push_back(b);
      }
      a = b;
      sa = sb;
    }
    subject = std::move(output);
  }
  return subject;
}
double point_distance(const Point2 &p, const Point2 &a, const Point2 &b)
{
  const Point2 v = sub(b, a), w = sub(p, a);
  const double t = std::clamp((w[0] * v[0] + w[1] * v[1]) / (v[0] * v[0] + v[1] * v[1]), 0.0, 1.0);
  return std::hypot(w[0] - t * v[0], w[1] - t * v[1]);
}
double edge_distance(const Point2 &a, const Point2 &b, const Point2 &c, const Point2 &d)
{
  if (side(a, b, c) * side(a, b, d) <= 0 && side(c, d, a) * side(c, d, b) <= 0 &&
      std::max(std::min(a[0], b[0]), std::min(c[0], d[0])) <=
          std::min(std::max(a[0], b[0]), std::max(c[0], d[0])) &&
      std::max(std::min(a[1], b[1]), std::min(c[1], d[1])) <=
          std::min(std::max(a[1], b[1]), std::max(c[1], d[1])))
  {
    return 0;
  }
  return std::min({point_distance(a, c, d),
                   point_distance(b, c, d),
                   point_distance(c, a, b),
                   point_distance(d, a, b)});
}
double polygon_distance(const std::vector<Point2> &a, const std::vector<Point2> &b)
{
  double result = 1e100;
  for (size_t i = 0; i < a.size(); i++) {
    for (size_t j = 0; j < b.size(); j++) {
      result = std::min(result,
                        edge_distance(a[i], a[(i + 1) % a.size()], b[j], b[(j + 1) % b.size()]));
    }
  }
  return result;
}
struct Bounds {
  Point2 lo, hi;
};
}  // namespace

std::vector<Point2> make_tab(const Point2 &a, const Point2 &b, const double width)
{
  check_point(a);
  check_point(b);
  const double length = std::hypot(b[0] - a[0], b[1] - a[1]);
  if (!std::isfinite(width) || width <= 0 || width > 10000 || length < 1e-8) {
    throw InputError("PAPER_TAB_DOMAIN");
  }
  const double inset = std::min(width, length * .25);
  const Point2 u = {(b[0] - a[0]) / length, (b[1] - a[1]) / length};
  std::vector<Point2> result = {
      a,
      {a[0] + u[0] * inset + u[1] * width, a[1] + u[1] * inset - u[0] * width},
      {b[0] - u[0] * inset + u[1] * width, b[1] - u[1] * inset - u[0] * width},
      b};
  for (const Point2 &p : result) {
    check_point(p);
  }
  return result;
}

std::vector<LayoutIssue> check_layout(const std::vector<Patch> &patches,
                                      const std::vector<Page> &pages,
                                      const double gap_mm,
                                      const double tolerance_mm)
{
  if (patches.empty() || patches.size() > 8192 || pages.empty() || pages.size() > 64 ||
      !std::isfinite(gap_mm) || gap_mm < 0 || gap_mm > 1000 || !std::isfinite(tolerance_mm) ||
      tolerance_mm < 1e-9 || tolerance_mm > 1e-3)
  {
    throw InputError("PAPER_LAYOUT_DOMAIN");
  }
  for (const Page &p : pages) {
    if (!std::isfinite(p.width) || !std::isfinite(p.height) || !std::isfinite(p.margin) ||
        p.width <= 0 || p.height <= 0 || p.width > 100000 || p.height > 100000 || p.margin < 0 ||
        2 * p.margin >= std::min(p.width, p.height))
    {
      throw InputError("PAPER_PAGE_DOMAIN");
    }
  }
  std::vector<LayoutIssue> issues;
  std::vector<Bounds> bounds;
  std::map<int, int> piece_pages;
  size_t corners = 0;
  for (int i = 0; i < int(patches.size()); i++) {
    const Patch &patch = patches[i];
    const auto &v = patch.vertices;
    corners += v.size();
    if (patch.piece < 0 || patch.page < 0 || size_t(patch.page) >= pages.size() || v.size() < 3 ||
        v.size() > 64 || corners > 65536 ||
        (piece_pages.count(patch.piece) && piece_pages[patch.piece] != patch.page))
    {
      throw InputError("PAPER_LAYOUT_PATCH_DOMAIN");
    }
    piece_pages[patch.piece] = patch.page;
    Bounds box = {v[0], v[0]};
    const Page &page = pages[patch.page];
    bool inside = true;
    for (size_t k = 0; k < v.size(); k++) {
      check_point(v[k]);
      for (int axis = 0; axis < 2; axis++) {
        box.lo[axis] = std::min(box.lo[axis], v[k][axis]);
        box.hi[axis] = std::max(box.hi[axis], v[k][axis]);
        const double limit = axis == 0 ? page.width : page.height;
        inside &= v[k][axis] >= page.margin - tolerance_mm &&
                  v[k][axis] <= limit - page.margin + tolerance_mm;
      }
      for (size_t j = 0; j < v.size(); j++) {
        if (j != k && j != (k + 1) % v.size() && side(v[k], v[(k + 1) % v.size()], v[j]) <= 1e-14)
        {
          throw InputError("PAPER_LAYOUT_PATCH_NOT_CONVEX_CCW");
        }
      }
    }
    bounds.push_back(box);
    if (!inside) {
      issues.push_back({"PAPER_PAGE_OUTSIDE", i, -1});
    }
  }
  std::vector<int> order(patches.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(), [&](int a, int b) {
    return patches[a].page == patches[b].page ? bounds[a].lo[0] < bounds[b].lo[0] :
                                                patches[a].page < patches[b].page;
  });
  size_t candidates = 0;
  for (size_t a = 0; a < order.size(); a++) {
    const int i = order[a];
    for (size_t b = a + 1; b < order.size(); b++) {
      const int j = order[b];
      if (patches[i].page != patches[j].page || bounds[j].lo[0] > bounds[i].hi[0] + gap_mm) {
        break;
      }
      if (bounds[i].lo[1] > bounds[j].hi[1] + gap_mm || bounds[j].lo[1] > bounds[i].hi[1] + gap_mm)
      {
        continue;
      }
      if (++candidates > 200000 || issues.size() > 256) {
        throw InputError("PAPER_LAYOUT_PAIR_OR_DIAGNOSTIC_BUDGET");
      }
      const auto &x = patches[i], &y = patches[j];
      const double overlap = area(intersection(x.vertices, y.vertices));
      if (overlap > tolerance_mm * tolerance_mm) {
        issues.push_back({"PAPER_PATCH_OVERLAP", i, j, overlap});
      }
      else if (x.piece != y.piece && gap_mm > 0) {
        const double distance = polygon_distance(x.vertices, y.vertices);
        if (distance + tolerance_mm < gap_mm) {
          issues.push_back({"PAPER_PIECE_GAP", i, j, 0, distance});
        }
      }
    }
  }
  return issues;
}
}  // namespace blender::geometry::paper_model
