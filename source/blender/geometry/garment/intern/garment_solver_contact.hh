/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>

#include "BLI_array.hh"
#include "BLI_kdopbvh.hh"
#include "BLI_map.hh"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "BLI_vector.hh"

#include "MEM_guardedalloc.h"

#include "GEO_garment_mesh.hh"

namespace blender::geometry::garment_contact {

static double3 cross3(const double3 &a, const double3 &b)
{
  return double3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}

static double dot3(const double3 &a, const double3 &b)
{
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

static double len3(const double3 &a)
{
  return std::sqrt(dot3(a, a));
}

static double3 sub3(const double3 &a, const double3 &b)
{
  return double3(a.x - b.x, a.y - b.y, a.z - b.z);
}

static double3 add3(const double3 &a, const double3 &b)
{
  return double3(a.x + b.x, a.y + b.y, a.z + b.z);
}

static double3 mul3(const double3 &a, const double s)
{
  return double3(a.x * s, a.y * s, a.z * s);
}

static double3 normalized(const double3 &a, const double3 &fallback)
{
  const double len = len3(a);
  if (!(len > 1.0e-12)) {
    return fallback;
  }
  return mul3(a, 1.0 / len);
}

static bool tri_normal(const double3 &a, const double3 &b, const double3 &c, double3 &r_n)
{
  const double3 n = cross3(sub3(b, a), sub3(c, a));
  const double len = len3(n);
  if (!(len > 1.0e-12)) {
    return false;
  }
  r_n = mul3(n, 1.0 / len);
  return true;
}

static bool tri_inside(const double3 &p,
                       const double3 &a,
                       const double3 &b,
                       const double3 &c,
                       const double3 &n,
                       double &r_sd)
{
  r_sd = dot3(sub3(p, a), n);
  const double3 ap = sub3(p, a);
  const double3 ab = sub3(b, a);
  const double3 ac = sub3(c, a);
  const double abab = dot3(ab, ab);
  const double abac = dot3(ab, ac);
  const double acac = dot3(ac, ac);
  const double abap = dot3(ab, ap);
  const double acap = dot3(ac, ap);
  const double det = abab * acac - abac * abac;
  if (!(std::abs(det) > 1.0e-16)) {
    return false;
  }
  const double v = (acac * abap - abac * acap) / det;
  const double w = (abab * acap - abac * abap) / det;
  const double u = 1.0 - v - w;
  return u >= -1.0e-4 && v >= -1.0e-4 && w >= -1.0e-4;
}

struct BodySurface {
  std::unique_ptr<BVHTree, BVHTreeDeleter> tree;
  Span<double3> pos;
  Span<int3> tris;
  Array<double3> normals;
  Array<double3> vertex_normals;
  Vector<int2> edges;
  Vector<double3> edge_normals;
  Array<int3> triangle_edges;
};

static void build_body_surface(const Span<double3> pos, const Span<int3> tris, BodySurface &r_body)
{
  r_body.pos = pos;
  r_body.tris = tris;
  if (pos.is_empty() || tris.is_empty()) {
    return;
  }
  r_body.normals.reinitialize(tris.size());
  r_body.vertex_normals = Array<double3>(pos.size(), double3(0.0));
  r_body.triangle_edges = Array<int3>(tris.size(), int3(-1));
  Map<std::pair<int, int>, int> edge_map;
  r_body.tree.reset(BLI_bvhtree_new(int(tris.size()), 1.0e-6f, 4, 6));
  int inserted = 0;
  for (int i = 0; i < tris.size(); i++) {
    const int3 &tri = tris[i];
    if (tri.x < 0 || tri.y < 0 || tri.z < 0 || tri.x >= pos.size() || tri.y >= pos.size() ||
        tri.z >= pos.size())
    {
      continue;
    }
    const double3 &a = pos[tri.x];
    const double3 &b = pos[tri.y];
    const double3 &c = pos[tri.z];
    if (!tri_normal(a, b, c, r_body.normals[i])) {
      continue;
    }
    const double3 area_normal = cross3(b - a, c - a);
    const int vertices[3] = {tri.x, tri.y, tri.z};
    for (int k = 0; k < 3; k++) {
      r_body.vertex_normals[vertices[k]] += area_normal;
      const auto key = std::minmax(vertices[k], vertices[(k + 1) % 3]);
      const std::pair<int, int> value(key.first, key.second);
      int *edge = edge_map.lookup_ptr(value);
      if (edge == nullptr) {
        const int index = int(r_body.edges.size());
        edge_map.add_new(value, index);
        r_body.edges.append(int2(value.first, value.second));
        r_body.edge_normals.append(area_normal);
        r_body.triangle_edges[i][k] = index;
      }
      else {
        r_body.edge_normals[*edge] += area_normal;
        r_body.triangle_edges[i][k] = *edge;
      }
    }
    const float coords[3][3] = {{float(a.x), float(a.y), float(a.z)},
                                {float(b.x), float(b.y), float(b.z)},
                                {float(c.x), float(c.y), float(c.z)}};
    BLI_bvhtree_insert(r_body.tree.get(), i, coords[0], 3);
    inserted++;
  }
  if (inserted == 0) {
    r_body.tree.reset();
    return;
  }
  BLI_bvhtree_balance(r_body.tree.get());
  for (auto &normal : r_body.vertex_normals) {
    normal = normalized(normal, double3(0.0, 0.0, 1.0));
  }
  for (auto &normal : r_body.edge_normals) {
    normal = normalized(normal, double3(0.0, 0.0, 1.0));
  }
}

struct SkinHit {
  double sd = 0.0;
  double dist = 0.0;
  double3 normal = double3(0.0, 0.0, 1.0);
  double3 closest = double3(0.0);
  bool hit = false;
};

/** Closest point on a triangle. Interior hits use the plane distance; a boundary hit uses the 3D
 * distance and the plane side, so a far back face is not nearer than the front face. */
static bool closest_on_triangle(const double3 &p,
                                const double3 &a,
                                const double3 &b,
                                const double3 &c,
                                const double3 &n,
                                double &r_sd,
                                double3 &r_closest)
{
  const double3 ab = sub3(b, a);
  const double3 ac = sub3(c, a);
  const double3 ap = sub3(p, a);
  const double abab = dot3(ab, ab);
  const double abac = dot3(ab, ac);
  const double acac = dot3(ac, ac);
  const double abap = dot3(ab, ap);
  const double acap = dot3(ac, ap);
  const double det = abab * acac - abac * abac;
  if (!(std::abs(det) > 1.0e-16)) {
    return false;
  }
  const double vv = (acac * abap - abac * acap) / det;
  const double ww = (abab * acap - abac * abap) / det;
  const double uu = 1.0 - vv - ww;
  if (uu >= 0.0 && vv >= 0.0 && ww >= 0.0) {
    r_closest = add3(add3(mul3(a, uu), mul3(b, vv)), mul3(c, ww));
    r_sd = dot3(sub3(p, r_closest), n);
    return true;
  }
  auto on_edge = [](const double3 &p0, const double3 &p1, const double3 &point) {
    const double3 edge = sub3(p1, p0);
    const double ee = dot3(edge, edge);
    double t = ee > 1.0e-18 ? dot3(sub3(point, p0), edge) / ee : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    return add3(p0, mul3(edge, t));
  };
  const double3 candidates[3] = {on_edge(a, b, p), on_edge(a, c, p), on_edge(b, c, p)};
  double best = 1.0e300;
  double3 closest = a;
  for (const double3 &candidate : candidates) {
    const double3 delta = sub3(p, candidate);
    const double d2 = dot3(delta, delta);
    if (d2 < best) {
      best = d2;
      closest = candidate;
    }
  }
  r_closest = closest;
  const double plane = dot3(sub3(p, closest), n);
  const double dist = std::sqrt(std::max(best, 0.0));
  /* In front of the plane the feature is not a penetration. Behind it, the
   * signed distance is the distance to the feature, not the plane of a far face. */
  r_sd = plane >= 0.0 ? dist : -dist;
  return true;
}

/** Nearest skin within 80 mm. The sign is recorded after the nearest surface is chosen. */
static SkinHit nearest_skin(const BodySurface &body, const double3 &p)
{
  if (!body.tree) {
    return {};
  }
  struct Query {
    const BodySurface &body;
    const double3 &p;
    SkinHit hit;
    double best_dist = 0.08;
  } query{body, p, {}};
  BVHTreeNearest nearest{};
  nearest.index = -1;
  nearest.dist_sq = 0.08f * 0.08f;
  const float co[3] = {float(p.x), float(p.y), float(p.z)};
  BLI_bvhtree_find_nearest(
      body.tree.get(),
      co,
      &nearest,
      [](void *userdata, const int index, const float[3], BVHTreeNearest *nearest) {
        Query &query = *static_cast<Query *>(userdata);
        const BodySurface &body = query.body;
        const int3 &tri = body.tris[index];
        double sd;
        double3 closest;
        double3 normal = body.normals[index];
        if (!closest_on_triangle(
                query.p, body.pos[tri.x], body.pos[tri.y], body.pos[tri.z], normal, sd, closest))
        {
          return;
        }
        const double dist = len3(sub3(query.p, closest));
        if (!(dist < query.best_dist)) {
          return;
        }
        query.best_dist = dist;
        /* At a shared edge/vertex, a single incident face gives an ambiguous
         * sign and can push an outside point sideways. Use the feature normal
         * to choose the side, and the distance gradient for the contact plane. */
        const int vertices[3] = {tri.x, tri.y, tri.z};
        bool boundary = false;
        for (int k = 0; k < 3; k++) {
          if (len3(closest - body.pos[vertices[k]]) < 1.0e-8) {
            normal = body.vertex_normals[vertices[k]];
            boundary = true;
            break;
          }
          const double3 a = body.pos[vertices[k]], b = body.pos[vertices[(k + 1) % 3]];
          const double3 edge = b - a;
          const double length_sq = dot3(edge, edge);
          const double t = length_sq > 1.0e-20 ? dot3(closest - a, edge) / length_sq : 0.0;
          if (t > 0.0 && t < 1.0 && len3(closest - a - edge * t) < 1.0e-8) {
            const int edge_index = body.triangle_edges[index][k];
            if (edge_index >= 0) {
              normal = body.edge_normals[edge_index];
              boundary = true;
              break;
            }
          }
        }
        if (boundary && dist > 1.0e-12) {
          const bool outside = dot3(query.p - closest, normal) >= 0.0;
          sd = outside ? dist : -dist;
          normal = (query.p - closest) * ((outside ? 1.0 : -1.0) / dist);
        }
        query.hit = {sd, dist, normal, closest, true};
        nearest->index = index;
        nearest->dist_sq = float(dist * dist);
      },
      &query);
  return query.hit;
}

static bool body_push(
    const BodySurface &body, const double3 &p, const double limit, double3 &r_q, double3 &r_n)
{
  const SkinHit skin = nearest_skin(body, p);
  if (!skin.hit || !(skin.sd < limit)) {
    return false;
  }
  r_n = skin.normal;
  r_q = add3(skin.closest, mul3(skin.normal, limit));
  return true;
}

/** Keep the first skin crossed by a moving vertex, even if its endpoint is
 * outside another side of a thin limb. The endpoint keeps its tangent motion. */
static double3 sweep_body(const BodySurface &body,
                          const double3 &start,
                          const double3 &end,
                          const double clearance,
                          SkinHit *r_crossing = nullptr)
{
  const double3 delta = sub3(end, start);
  const double length = len3(delta);
  if (!body.tree || !(length > 1.0e-12)) {
    return end;
  }
  struct Query {
    const BodySurface &body;
    const double3 &start;
    double3 direction;
    double distance;
    double3 normal;
  } query{body, start, mul3(delta, 1.0 / length), length, double3(0.0)};
  const float co[3] = {float(start.x), float(start.y), float(start.z)};
  const float dir[3] = {
      float(query.direction.x), float(query.direction.y), float(query.direction.z)};
  BVHTreeRayHit hit{};
  hit.index = -1;
  hit.dist = float(length);
  BLI_bvhtree_ray_cast(
      body.tree.get(),
      co,
      dir,
      0.0f,
      &hit,
      [](void *userdata, const int index, const BVHTreeRay *, BVHTreeRayHit *hit) {
        Query &query = *static_cast<Query *>(userdata);
        const BodySurface &body = query.body;
        const double3 &normal = body.normals[index];
        const double into = dot3(query.direction, normal);
        if (!(into < -1.0e-12)) {
          return;
        }
        const int3 &tri = body.tris[index];
        const double distance = dot3(sub3(body.pos[tri.x], query.start), normal) / into;
        if (!(distance >= 0.0 && distance < query.distance)) {
          return;
        }
        const double3 point = add3(query.start, mul3(query.direction, distance));
        double sd;
        if (!tri_inside(point, body.pos[tri.x], body.pos[tri.y], body.pos[tri.z], normal, sd)) {
          return;
        }
        query.distance = distance;
        query.normal = normal;
        hit->index = index;
        hit->dist = float(distance);
      },
      &query);
  if (hit.index < 0) {
    return end;
  }
  const double3 surface = add3(start, mul3(query.direction, query.distance));
  if (r_crossing != nullptr) {
    *r_crossing = {0.0, query.distance, query.normal, surface, true};
  }
  const double depth = clearance - dot3(sub3(end, surface), query.normal);
  return add3(end, mul3(query.normal, std::max(0.0, depth)));
}

/** A cloth face/edge point kept outside one body feature. The barycentric row
 * couples free cloth vertices; it does not pin them to a body location. */
struct FeatureContact {
  int v[3] = {0, 0, 0};
  double bary[3] = {1.0, 0.0, 0.0};
  double3 origin = double3(0.0);
  double3 normal = double3(0.0, 0.0, 1.0);
  double clearance = 0.0;
};

static double3 feature_point(const FeatureContact &row, const Span<double3> x)
{
  return x[row.v[0]] * row.bary[0] + x[row.v[1]] * row.bary[1] + x[row.v[2]] * row.bary[2];
}

static double feature_depth(const FeatureContact &row, const Span<double3> x)
{
  return row.clearance - dot3(feature_point(row, x) - row.origin, row.normal);
}

static bool projected_barycentric(
    const double3 &p, const double3 &a, const double3 &b, const double3 &c, double bary[3])
{
  const double3 ab = b - a, ac = c - a, ap = p - a;
  const double aa = dot3(ab, ab), bb = dot3(ab, ac), cc = dot3(ac, ac);
  const double determinant = aa * cc - bb * bb;
  if (!(determinant > 1.0e-20)) {
    return false;
  }
  bary[1] = (cc * dot3(ab, ap) - bb * dot3(ac, ap)) / determinant;
  bary[2] = (aa * dot3(ac, ap) - bb * dot3(ab, ap)) / determinant;
  bary[0] = 1.0 - bary[1] - bary[2];
  return bary[0] >= 0.0 && bary[1] >= 0.0 && bary[2] >= 0.0;
}

static void closest_segments(const double3 &a,
                             const double3 &b,
                             const double3 &c,
                             const double3 &d,
                             double &r_s,
                             double &r_t)
{
  const double3 u = b - a, v = d - c, w = a - c;
  const double aa = dot3(u, u), bb = dot3(u, v), cc = dot3(v, v);
  const double dd = dot3(u, w), ee = dot3(v, w);
  const double denominator = aa * cc - bb * bb;
  r_s = denominator > 1.0e-20 ? std::clamp((bb * ee - cc * dd) / denominator, 0.0, 1.0) : 0.0;
  r_t = cc > 1.0e-20 ? (bb * r_s + ee) / cc : 0.0;
  if (r_t < 0.0) {
    r_t = 0.0;
    r_s = aa > 1.0e-20 ? std::clamp(-dd / aa, 0.0, 1.0) : 0.0;
  }
  else if (r_t > 1.0) {
    r_t = 1.0;
    r_s = aa > 1.0e-20 ? std::clamp((bb - dd) / aa, 0.0, 1.0) : 0.0;
  }
}

/** Discrete body-vertex/cloth-face and edge/edge contacts. Swept bounding boxes
 * cover candidates, but only endpoint distances are tested: this is not CCD.
 * Orient using the accepted outer pose so an opposite thin-body side cannot
 * replace the side from which the cloth approached. */
static Vector<FeatureContact> body_features(const BodySurface &body,
                                            const GEO_GarmentMesh &mesh,
                                            const Span<double3> previous,
                                            const Span<double3> proposed,
                                            const double clearance)
{
  Vector<FeatureContact> rows;
  if (!body.tree || mesh.triangles.is_empty()) {
    return rows;
  }
  const double reach = clearance + 0.004;
  std::unique_ptr<BVHTree, BVHTreeDeleter> cloth_tree(
      BLI_bvhtree_new(int(mesh.triangles.size()), float(reach), 4, 6));
  for (const int index : mesh.triangles.index_range()) {
    const auto &tri = mesh.triangles[index];
    const int vertices[3] = {tri.v0, tri.v1, tri.v2};
    float coordinates[6][3];
    for (int k = 0; k < 6; k++) {
      const double3 &p = k < 3 ? previous[vertices[k]] : proposed[vertices[k - 3]];
      coordinates[k][0] = float(p.x);
      coordinates[k][1] = float(p.y);
      coordinates[k][2] = float(p.z);
    }
    BLI_bvhtree_insert(cloth_tree.get(), index, coordinates[0], 6);
  }
  BLI_bvhtree_balance(cloth_tree.get());
  uint count = 0;
  BVHTreeOverlap *pairs = BLI_bvhtree_overlap_ex(
      body.tree.get(), cloth_tree.get(), &count, nullptr, nullptr, 0, BVH_OVERLAP_RETURN_PAIRS);
  Set<std::pair<int, int>> seen_vertices;
  Set<std::pair<int64_t, int>> seen_edges;
  Map<int64_t, Vector<int>> patches;
  auto append = [&](const FeatureContact &row, const int64_t key) {
    const double3 point = feature_point(row, proposed);
    const double3 old_point = feature_point(row, previous);
    /* Reject the opposite side, and features beyond this local contact band.
     * The old pose may be slightly inside due to a compliant contact. */
    if (dot3(old_point - row.origin, row.normal) < -1.0e-5 || len3(point - row.origin) > reach ||
        feature_depth(row, proposed) < -0.001)
    {
      return;
    }
    /* A dense avatar supplies many almost identical contacts against one
     * coarse cloth feature. Retain the deepest in each small barycentric patch,
     * refreshing patches after every local solve. */
    Vector<int> &patch = patches.lookup_or_add_default(key);
    for (const int index : patch) {
      const auto &old = rows[index];
      double separation = 0.0;
      for (int k = 0; k < 3; k++) {
        separation += std::abs(row.bary[k] - old.bary[k]);
      }
      if (separation < 0.35 && dot3(row.normal, old.normal) > 0.97) {
        if (feature_depth(row, proposed) > feature_depth(old, proposed)) {
          rows[index] = row;
        }
        return;
      }
    }
    patch.append(int(rows.size()));
    rows.append(row);
  };
  for (uint pair_i = 0; pair_i < count; pair_i++) {
    const int bi = pairs[pair_i].indexA, ci = pairs[pair_i].indexB;
    const int3 &bt = body.tris[bi];
    const auto &ct = mesh.triangles[ci];
    const int cv[3] = {ct.v0, ct.v1, ct.v2};
    const int bv[3] = {bt.x, bt.y, bt.z};
    for (int k = 0; k < 3; k++) {
      if (!seen_vertices.add({ci, bv[k]})) {
        continue;
      }
      FeatureContact row;
      std::copy_n(cv, 3, row.v);
      row.origin = body.pos[bv[k]];
      row.normal = body.vertex_normals[bv[k]];
      row.clearance = clearance;
      if (projected_barycentric(
              row.origin, proposed[cv[0]], proposed[cv[1]], proposed[cv[2]], row.bary))
      {
        const double3 old_delta = feature_point(row, previous) - row.origin;
        if (dot3(old_delta, row.normal) < -1.0e-5) {
          continue;
        }
        /* Use the separating face normal as the gradient. The body's vertex
         * normal only identifies the approached side. */
        double3 normal;
        if (!tri_normal(proposed[cv[0]], proposed[cv[1]], proposed[cv[2]], normal)) {
          continue;
        }
        row.normal = dot3(old_delta, normal) >= 0.0 ? normal : -normal;
        append(row, -int64_t(ci) - 1);
      }
    }
    for (int ce = 0; ce < 3; ce++) {
      const int a = std::min(cv[ce], cv[(ce + 1) % 3]);
      const int b = std::max(cv[ce], cv[(ce + 1) % 3]);
      const int64_t key = int64_t(a) * proposed.size() + b;
      for (int be = 0; be < 3; be++) {
        const int edge_index = body.triangle_edges[bi][be];
        if (edge_index < 0 || !seen_edges.add({key, edge_index})) {
          continue;
        }
        const int2 &edge = body.edges[edge_index];
        double s, t;
        closest_segments(proposed[a], proposed[b], body.pos[edge.x], body.pos[edge.y], s, t);
        if (s < 1.0e-5 || s > 1.0 - 1.0e-5 || t < 1.0e-5 || t > 1.0 - 1.0e-5) {
          continue;
        }
        FeatureContact row;
        row.v[0] = a;
        row.v[1] = b;
        row.v[2] = b;
        row.bary[0] = 1.0 - s;
        row.bary[1] = s;
        row.bary[2] = 0.0;
        row.origin = body.pos[edge.x] * (1.0 - t) + body.pos[edge.y] * t;
        row.normal = body.edge_normals[edge_index];
        row.clearance = clearance;
        const double3 old_delta = feature_point(row, previous) - row.origin;
        if (dot3(old_delta, row.normal) < -1.0e-5) {
          continue;
        }
        const double3 normal = normalized(
            cross3(proposed[b] - proposed[a], body.pos[edge.y] - body.pos[edge.x]), row.normal);
        row.normal = dot3(old_delta, normal) >= 0.0 ? normal : -normal;
        if (dot3(row.normal, body.edge_normals[edge_index]) < 0.2) {
          continue;
        }
        append(row, key);
      }
    }
  }
  if (pairs != nullptr) {
    MEM_freeN(pairs);
  }
  return rows;
}

}  // namespace blender::geometry::garment_contact
