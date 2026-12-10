/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "GEO_implicit_field.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <random>
#include <set>
#include <stdexcept>

#include "BLI_task.hh"

namespace blender::geometry::implicit {
namespace {
Vec3 minus(const Vec3 &a, const Vec3 &b)
{
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
Vec3 plus(const Vec3 &a, const Vec3 &b)
{
  return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
Vec3 scale(const Vec3 &a, double b)
{
  return {a[0] * b, a[1] * b, a[2] * b};
}
double dot3(const Vec3 &a, const Vec3 &b)
{
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
double norm2(const Vec3 &a)
{
  return dot3(a, a);
}
Vec3 cross3(const Vec3 &a, const Vec3 &b)
{
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

struct Builder {
  Network result;
  std::map<std::array<int64_t, 3>, int> vertices;
  std::set<std::array<int, 2>> edges;
  double tolerance;
  explicit Builder(double extent) : tolerance(extent * 1e-8) {}
  int vertex(const Vec3 &p)
  {
    std::array<int64_t, 3> key;
    for (int a = 0; a < 3; a++)
      key[a] = int64_t(std::llround(p[a] / tolerance));
    auto [it, inserted] = vertices.emplace(key, int(result.vertices.size()));
    if (inserted)
      result.vertices.push_back(p);
    return it->second;
  }
  void edge(const Vec3 &a, const Vec3 &b)
  {
    int i = vertex(a), j = vertex(b);
    if (i != j)
      edges.insert({std::min(i, j), std::max(i, j)});
  }
  Network finish()
  {
    result.edges.assign(edges.begin(), edges.end());
    if (result.edges.empty() || result.edges.size() > 200000 || result.vertices.size() > 100000)
      throw std::runtime_error("Empty network or node/edge budget exceeded");
    return std::move(result);
  }
};
using Polygon = std::vector<Vec3>;
using Polyhedron = std::vector<Polygon>;

/* Clip convex, ordered polygons against n.p <= d. The new cap is sorted in
 * an orthonormal plane basis. No randomized tessellation or external Python. */
void clip(Polyhedron &poly, const Vec3 &normal, double d, double eps)
{
  Polyhedron next;
  Polygon cap;
  auto cap_vertex = [&](const Vec3 &p) {
    for (const auto &q : cap)
      if (norm2(minus(p, q)) < eps * eps)
        return;
    cap.push_back(p);
  };
  for (const Polygon &face : poly) {
    Polygon out;
    for (size_t i = 0; i < face.size(); i++) {
      const Vec3 &a = face[i], &b = face[(i + 1) % face.size()];
      const double da = dot3(a, normal) - d, db = dot3(b, normal) - d;
      const bool inside = da <= 0, inside_b = db <= 0;
      if (inside)
        out.push_back(a);
      if (inside != inside_b) {
        const Vec3 p = plus(a, scale(minus(b, a), da / (da - db)));
        out.push_back(p);
        cap_vertex(p);
      }
    }
    if (out.size() >= 3)
      next.push_back(std::move(out));
  }
  if (cap.size() >= 3) {
    Vec3 center{};
    for (const Vec3 &p : cap)
      center = plus(center, p);
    center = scale(center, 1.0 / cap.size());
    Vec3 u = cross3(normal, std::abs(normal[0]) < .8 ? Vec3{1, 0, 0} : Vec3{0, 1, 0});
    u = scale(u, 1 / std::sqrt(norm2(u)));
    const Vec3 v = cross3(normal, u);
    std::sort(cap.begin(), cap.end(), [&](const Vec3 &a, const Vec3 &b) {
      const Vec3 ca = minus(a, center), cb = minus(b, center);
      return std::atan2(dot3(ca, v), dot3(ca, u)) < std::atan2(dot3(cb, v), dot3(cb, u));
    });
    next.push_back(std::move(cap));
  }
  poly = std::move(next);
}

struct SegmentTree {
  struct Segment {
    Vec3 a, b;
  };
  struct Branch {
    Vec3 low, high;
    int begin = 0, end = 0, left = -1, right = -1;
  };
  std::vector<Segment> segments;
  std::vector<Branch> branches;
  int build(int begin, int end)
  {
    Branch branch;
    branch.low = {INFINITY, INFINITY, INFINITY};
    branch.high = {-INFINITY, -INFINITY, -INFINITY};
    branch.begin = begin;
    branch.end = end;
    for (int i = begin; i < end; i++)
      for (int a = 0; a < 3; a++) {
        branch.low[a] = std::min({branch.low[a], segments[i].a[a], segments[i].b[a]});
        branch.high[a] = std::max({branch.high[a], segments[i].a[a], segments[i].b[a]});
      }
    const int index = int(branches.size());
    branches.push_back(branch);
    if (end - begin > 8) {
      int axis = 0;
      for (int a = 1; a < 3; a++)
        if (branch.high[a] - branch.low[a] > branch.high[axis] - branch.low[axis])
          axis = a;
      const int mid = (begin + end) / 2;
      std::nth_element(segments.begin() + begin,
                       segments.begin() + mid,
                       segments.begin() + end,
                       [&](const Segment &a, const Segment &b) {
                         return a.a[axis] + a.b[axis] < b.a[axis] + b.b[axis];
                       });
      const int left = build(begin, mid), right = build(mid, end);
      branches[index].left = left;
      branches[index].right = right;
    }
    return index;
  }
  double bound(const Vec3 &p, int index) const
  {
    double distance = 0;
    for (int a = 0; a < 3; a++) {
      const double d = std::max(
          {branches[index].low[a] - p[a], p[a] - branches[index].high[a], 0.0});
      distance += d * d;
    }
    return distance;
  }
  void query(const Vec3 &p, int index, double &best) const
  {
    if (bound(p, index) >= best)
      return;
    const Branch &b = branches[index];
    if (b.left < 0) {
      for (int i = b.begin; i < b.end; i++) {
        const Vec3 ab = minus(segments[i].b, segments[i].a), ap = minus(p, segments[i].a);
        const double t = std::clamp(dot3(ap, ab) / norm2(ab), 0.0, 1.0);
        best = std::min(best, norm2(minus(ap, scale(ab, t))));
      }
    }
    else {
      const bool left = bound(p, b.left) < bound(p, b.right);
      query(p, left ? b.left : b.right, best);
      query(p, left ? b.right : b.left, best);
    }
  }
};
}  // namespace

Network beam_network(int kind, double cell, int count, Control &control)
{
  if ((kind != 0 && kind != 1) || !std::isfinite(cell) || cell <= 0 || count < 1 || count > 8)
    throw std::runtime_error(
        "Beam network requires BCC/Octet, positive cell, and 1..8 cells per axis");
  std::vector<Vec3> motif;
  for (int z = 0; z < 2; z++)
    for (int y = 0; y < 2; y++)
      for (int x = 0; x < 2; x++)
        motif.push_back({double(x), double(y), double(z)});
  if (kind == 0)
    motif.push_back({.5, .5, .5});
  else
    for (int axis = 0; axis < 3; axis++)
      for (int side = 0; side < 2; side++) {
        Vec3 p{.5, .5, .5};
        p[axis] = side;
        motif.push_back(p);
      }
  Builder b(cell * count);
  for (int z = 0; z < count; z++)
    for (int y = 0; y < count; y++)
      for (int x = 0; x < count; x++) {
        control.check();
        for (int i = 0; i < int(motif.size()); i++)
          for (int j = i + 1; j < int(motif.size()); j++) {
            if (kind == 0 ? j != 8 : std::abs(norm2(minus(motif[i], motif[j])) - .5) > 1e-10)
              continue;
            const Vec3 origin{
                (x - count * .5) * cell, (y - count * .5) * cell, (z - count * .5) * cell};
            b.edge(plus(origin, scale(motif[i], cell)), plus(origin, scale(motif[j], cell)));
          }
      }
  return b.finish();
}

Network voronoi_network(int seed, int count, double extent, double spacing, Control &control)
{
  if (seed < 0 || count < 4 || count > 64 || !std::isfinite(extent) || extent <= 0 ||
      !std::isfinite(spacing) || spacing < extent * 1e-5 || spacing > extent)
    throw std::runtime_error(
        "Voronoi requires seed >=0, 4..64 sites, positive extent and spacing");
  std::mt19937_64 generator(uint64_t(seed) + 1);
  std::vector<Vec3> sites;
  for (int attempt = 0; int(sites.size()) < count && attempt < 100000; attempt++) {
    if (attempt % 256 == 0)
      control.check();
    Vec3 p;
    for (double &v : p)
      v = (double(generator() >> 11) * (1.0 / 9007199254740992.0) - .5) * extent;
    bool accept = true;
    for (const Vec3 &q : sites)
      if (norm2(minus(p, q)) < spacing * spacing) {
        accept = false;
        break;
      }
    if (accept)
      sites.push_back(p);
  }
  if (int(sites.size()) != count)
    throw std::runtime_error(
        "Cannot fit seeded sites at requested minimum spacing; no partial network published");
  const double h = extent * .5, eps = extent * 1e-8;
  Builder builder(extent);
  for (const Vec3 &site : sites) {
    control.check();
    Polyhedron poly;
    for (int axis = 0; axis < 3; axis++)
      for (int side = 0; side < 2; side++) {
        Polygon face;
        const int uv[4][2] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
        for (const auto &corner : uv) {
          Vec3 p;
          p[axis] = side ? h : -h;
          p[(axis + 1) % 3] = corner[0] ? h : -h;
          p[(axis + 2) % 3] = corner[1] ? h : -h;
          face.push_back(p);
        }
        poly.push_back(face);
      }
    for (const Vec3 &other : sites) {
      const Vec3 n = minus(other, site);
      const double len = std::sqrt(norm2(n));
      if (len < eps)
        continue;
      clip(poly, scale(n, 1 / len), (norm2(other) - norm2(site)) / (2 * len), eps);
      if (poly.empty())
        throw std::runtime_error("Degenerate Voronoi cell; no network published");
    }
    for (const Polygon &face : poly)
      for (size_t i = 0; i < face.size(); i++)
        builder.edge(face[i], face[(i + 1) % face.size()]);
  }
  builder.result.sites = sites;
  return builder.finish();
}

std::shared_ptr<Grid> network_distance_grid(const Definition &definition,
                                            const Node &node,
                                            Control &control)
{
  const double radius = node.parameters[0];
  if (!std::isfinite(radius) || radius <= 0 || node.vertices.size() > 100000 ||
      node.edges.size() > 200000)
    throw std::runtime_error("Invalid beam radius or node/edge budget");
  SegmentTree tree;
  std::set<std::array<int, 2>> unique;
  for (const auto &e : node.edges) {
    if (e[0] < 0 || e[1] < 0 || e[0] >= int(node.vertices.size()) ||
        e[1] >= int(node.vertices.size()) || e[0] == e[1] ||
        norm2(minus(node.vertices[e[0]], node.vertices[e[1]])) < 1e-24 ||
        !unique.insert({std::min(e[0], e[1]), std::max(e[0], e[1])}).second)
      throw std::runtime_error("Invalid, duplicate or zero-length beam edge");
    tree.segments.push_back({node.vertices[e[0]], node.vertices[e[1]]});
  }
  if (tree.segments.empty())
    throw std::runtime_error("Beam network has no edges");
  tree.build(0, int(tree.segments.size()));
  auto grid = std::make_shared<Grid>();
  const int resolution = int(node.parameters[3]);
  size_t count = 1;
  for (int axis = 0; axis < 3; axis++) {
    const double extent = definition.maximum[axis] - definition.minimum[axis];
    grid->origin[axis] = definition.minimum[axis] - .1 * extent;
    grid->step[axis] = 1.2 * extent / resolution;
    grid->size[axis] = resolution + 1;
    count *= resolution + 1;
    if (grid->step[axis] > radius * .5)
      throw std::runtime_error(
          "Beam radius is undersampled: increase source resolution or radius, or reduce extent");
  }
  if (count > control.max_points || count * sizeof(float) > control.max_bytes)
    throw std::runtime_error("Beam distance grid budget exceeded");
  grid->values.resize(count);
  threading::parallel_for(IndexRange(resolution + 1), 1, [&](IndexRange range) {
    for (const int z : range) {
      control.check();
      for (int y = 0; y <= resolution; y++)
        for (int x = 0; x <= resolution; x++) {
          const Vec3 p{grid->origin[0] + x * grid->step[0],
                       grid->origin[1] + y * grid->step[1],
                       grid->origin[2] + z * grid->step[2]};
          double best = std::numeric_limits<double>::infinity();
          tree.query(p, 0, best);
          grid->values[(size_t(z) * (resolution + 1) + y) * (resolution + 1) + x] = float(
              std::sqrt(best) - radius);
        }
    }
  });
  grid->position_error = std::sqrt(norm2(grid->step));
  return grid;
}
}  // namespace blender::geometry::implicit
