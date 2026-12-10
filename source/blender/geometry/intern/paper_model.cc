/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "GEO_paper_model.hh"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <queue>
#include <set>

namespace blender::geometry::paper_model {

InputError::InputError(const std::string &code, const Edge edge, const int face)
    : std::runtime_error(code), edge(edge), face(face)
{
}

namespace {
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
double length(const Point &a)
{
  return std::sqrt(dot(a, a));
}
Point unit(const Point &a)
{
  const double l = length(a);
  if (!std::isfinite(l) || l < 1e-10) {
    throw InputError("PAPER_DEGENERATE_GEOMETRY");
  }
  return {a[0] / l, a[1] / l, a[2] / l};
}
Edge key(int a, int b)
{
  return {std::min(a, b), std::max(a, b)};
}
Point transform(const Matrix4 &m, const Point &p)
{
  Point out;
  for (int i = 0; i < 3; i++) {
    out[i] = m[i][3];
    for (int j = 0; j < 3; j++) {
      out[i] += m[i][j] * p[j];
    }
  }
  return out;
}
Matrix4 inverse(const Matrix4 &m)
{
  Matrix4 result = {};
  result[3][3] = 1;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      result[i][j] = m[j][i];
      result[i][3] -= m[j][i] * m[j][3];
    }
  }
  return result;
}

Matrix4 frame(const Point &origin,
              const Point &u,
              const Point &normal,
              const Point2 &flat_origin,
              const Point2 &flat_u)
{
  const Point v = cross(normal, u);
  const Point2 flat_v = {-flat_u[1], flat_u[0]};
  Matrix4 result = {};
  result[3][3] = 1;
  for (int j = 0; j < 3; j++) {
    result[0][j] = flat_u[0] * u[j] + flat_v[0] * v[j];
    result[1][j] = flat_u[1] * u[j] + flat_v[1] * v[j];
    result[2][j] = normal[j];
  }
  for (int i = 0; i < 3; i++) {
    result[i][3] = i < 2 ? flat_origin[i] : 0;
    for (int j = 0; j < 3; j++) {
      result[i][3] -= result[i][j] * origin[j];
    }
  }
  return result;
}

struct Incidence {
  int face, a, b;
};
using Topology = std::map<Edge, std::vector<Incidence>>;

std::vector<Point> validate(const std::vector<Point> &vertices,
                            const std::vector<std::vector<int>> &faces,
                            Topology &edges)
{
  if (vertices.empty() || vertices.size() > 4096 || faces.empty() || faces.size() > 4096) {
    throw InputError("PAPER_INPUT_BUDGET");
  }
  for (const Point &p : vertices) {
    for (double x : p) {
      if (!std::isfinite(x) || std::abs(x) > 1e9) {
        throw InputError("PAPER_COORDINATE_DOMAIN");
      }
    }
  }
  std::vector<Point> normals;
  std::set<std::vector<int>> unique_faces;
  size_t corners = 0;
  for (int fi = 0; fi < int(faces.size()); fi++) {
    const auto &f = faces[fi];
    corners += f.size();
    if (f.size() < 3 || f.size() > 64 || corners > 16384) {
      throw InputError("PAPER_CORNER_BUDGET", {-1, -1}, fi);
    }
    std::set<int> seen;
    for (int index : f) {
      if (index < 0 || size_t(index) >= vertices.size() || !seen.insert(index).second) {
        throw InputError("PAPER_FACE_INDEX", {-1, -1}, fi);
      }
    }
    const std::vector<int> signature(seen.begin(), seen.end());
    if (!unique_faces.insert(signature).second) {
      throw InputError("PAPER_DUPLICATE_FACE", {-1, -1}, fi);
    }
    Point normal = {};
    for (size_t i = 0; i < f.size(); i++) {
      const int a = f[i], b = f[(i + 1) % f.size()];
      if (length(sub(vertices[b], vertices[a])) < 1e-8) {
        throw InputError("PAPER_ZERO_EDGE", key(a, b), fi);
      }
      edges[key(a, b)].push_back({fi, a, b});
      const Point term = cross(sub(vertices[a], vertices[f[0]]), sub(vertices[b], vertices[f[0]]));
      for (int k = 0; k < 3; k++) {
        normal[k] += term[k];
      }
    }
    normal = unit(normal);
    for (size_t i = 0; i < f.size(); i++) {
      if (std::abs(dot(normal, sub(vertices[f[i]], vertices[f[0]]))) > 1e-7) {
        throw InputError("PAPER_FACE_NOT_PLANAR", {-1, -1}, fi);
      }
      /* Every other vertex must be strictly left of each directed polygon edge. This rejects
       * concave and self-crossing rings, not merely polygons with mixed turning signs. */
      const Point a = vertices[f[i]], b = vertices[f[(i + 1) % f.size()]];
      for (size_t j = 0; j < f.size(); j++) {
        if (j != i && j != (i + 1) % f.size() &&
            dot(normal, cross(sub(b, a), sub(vertices[f[j]], a))) <= 1e-10)
        {
          throw InputError("PAPER_FACE_NOT_STRICTLY_CONVEX", {-1, -1}, fi);
        }
      }
    }
    normals.push_back(normal);
  }
  for (const auto &[edge, uses] : edges) {
    if (uses.size() > 2) {
      throw InputError("PAPER_NONMANIFOLD_EDGE", edge);
    }
    if (uses.size() == 2 && uses[0].a == uses[1].a) {
      throw InputError("PAPER_INCONSISTENT_WINDING", edge);
    }
  }
  for (int vertex = 0; vertex < int(vertices.size()); vertex++) {
    std::map<int, std::vector<int>> fan;
    int boundary_edges = 0;
    for (const auto &[edge, uses] : edges) {
      if (edge[0] != vertex && edge[1] != vertex) {
        continue;
      }
      for (const auto &use : uses) {
        fan[use.face];
      }
      if (uses.size() == 1) {
        boundary_edges++;
      }
      else {
        fan[uses[0].face].push_back(uses[1].face);
        fan[uses[1].face].push_back(uses[0].face);
      }
    }
    if (fan.empty()) {
      throw InputError("PAPER_ISOLATED_VERTEX", {vertex, vertex});
    }
    std::set<int> visited;
    std::queue<int> todo;
    todo.push(fan.begin()->first);
    while (!todo.empty()) {
      const int fi = todo.front();
      todo.pop();
      if (visited.insert(fi).second) {
        for (int next : fan[fi]) {
          todo.push(next);
        }
      }
    }
    if (visited.size() != fan.size() || (boundary_edges != 0 && boundary_edges != 2)) {
      throw InputError("PAPER_NONMANIFOLD_VERTEX", {vertex, vertex});
    }
  }
  return normals;
}
}  // namespace

UnfoldResult unfold(const std::vector<Point> &vertices,
                    const std::vector<std::vector<int>> &faces,
                    const std::vector<Edge> &kept_edges,
                    const int root_face,
                    const double tolerance_mm)
{
  if (!std::isfinite(tolerance_mm) || tolerance_mm < 1e-9 || tolerance_mm > 1e-3 ||
      root_face < 0 || size_t(root_face) >= faces.size() || kept_edges.size() > 16384)
  {
    throw InputError("PAPER_UNFOLD_ARGUMENT");
  }
  Topology edges;
  const auto normals = validate(vertices, faces, edges);
  std::set<Edge> kept;
  std::vector<std::vector<Incidence>> adjacency(faces.size());
  for (const Edge &e : kept_edges) {
    const Edge k = key(e[0], e[1]);
    const auto it = edges.find(k);
    if (it == edges.end() || !kept.insert(k).second) {
      throw InputError("PAPER_KEEP_EDGE_INVALID_OR_DUPLICATE", k);
    }
    if (it->second.size() != 2) {
      throw InputError("PAPER_KEEP_BOUNDARY_EDGE", k);
    }
    const auto &a = it->second[0], &b = it->second[1];
    adjacency[a.face].push_back({b.face, a.a, a.b});
    adjacency[b.face].push_back({a.face, b.a, b.b});
  }
  UnfoldResult out;
  out.faces.resize(faces.size());
  std::vector<int> roots = {root_face};
  for (int i = 0; i < int(faces.size()); i++) {
    if (i != root_face) {
      roots.push_back(i);
    }
  }
  for (int root : roots) {
    if (out.faces[root].component >= 0) {
      continue;
    }
    FacePlacement &r = out.faces[root];
    r.component = out.components++;
    const auto &f = faces[root];
    r.to_flat = frame(
        vertices[f[0]], unit(sub(vertices[f[1]], vertices[f[0]])), normals[root], {0, 0}, {1, 0});
    std::queue<int> todo;
    todo.push(root);
    while (!todo.empty()) {
      const int parent = todo.front();
      todo.pop();
      for (const auto &step : adjacency[parent]) {
        FacePlacement &child = out.faces[step.face];
        if (child.component >= 0) {
          continue;
        }
        const auto &p = out.faces[parent];
        const Point a = transform(p.to_flat, vertices[step.a]);
        const Point b = transform(p.to_flat, vertices[step.b]);
        const double l = std::hypot(b[0] - a[0], b[1] - a[1]);
        child.to_flat = frame(vertices[step.a],
                              unit(sub(vertices[step.b], vertices[step.a])),
                              normals[step.face],
                              {a[0], a[1]},
                              {(b[0] - a[0]) / l, (b[1] - a[1]) / l});
        child.parent = parent;
        child.parent_edge = key(step.a, step.b);
        child.component = p.component;
        todo.push(step.face);
      }
    }
  }
  for (int fi = 0; fi < int(faces.size()); fi++) {
    auto &p = out.faces[fi];
    p.to_source = inverse(p.to_flat);
    for (int index : faces[fi]) {
      const Point flat = transform(p.to_flat, vertices[index]);
      p.flat_mm.push_back({flat[0], flat[1]});
      out.max_roundtrip_error_mm = std::max(
          out.max_roundtrip_error_mm,
          length(sub(vertices[index], transform(p.to_source, {flat[0], flat[1], 0}))));
    }
    for (size_t i = 0; i < faces[fi].size(); i++) {
      const size_t j = (i + 1) % faces[fi].size();
      const double source = length(sub(vertices[faces[fi][i]], vertices[faces[fi][j]]));
      const double flat = std::hypot(p.flat_mm[i][0] - p.flat_mm[j][0],
                                     p.flat_mm[i][1] - p.flat_mm[j][1]);
      out.max_edge_error_mm = std::max(out.max_edge_error_mm, std::abs(source - flat));
    }
  }
  for (const Edge &edge : kept) {
    const auto &uses = edges.at(edge);
    double residual = 0;
    for (int index : edge) {
      residual = std::max(
          residual,
          length(sub(transform(out.faces[uses[0].face].to_flat, vertices[index]),
                     transform(out.faces[uses[1].face].to_flat, vertices[index]))));
    }
    out.max_closure_error_mm = std::max(out.max_closure_error_mm, residual);
    if (residual > tolerance_mm) {
      out.closure_errors.push_back({edge, {uses[0].face, uses[1].face}, residual});
    }
  }
  out.isometric = out.max_edge_error_mm <= tolerance_mm &&
                  out.max_roundtrip_error_mm <= tolerance_mm && out.closure_errors.empty();
  return out;
}
}  // namespace blender::geometry::paper_model
