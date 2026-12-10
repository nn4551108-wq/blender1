/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include "CLG_log.h"

#include "MEM_guardedalloc.h"

#include "DNA_curve_types.h"
#include "DNA_key_types.h"
#include "DNA_material_types.h"
#include "DNA_object_types.h"
#include "DNA_pointcloud_types.h"
#include "DNA_scene_types.h"

#include "BLI_array.hh"
#include "BLI_index_range.hh"
#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "BLI_math_base.hh"
#include "BLI_span.hh"
#include "BLI_string.hh"
#include "BLI_utildefines.hh"

#include "BLT_translation.hh"

#include "BKE_curves.hh"
#include "BKE_deform.hh"
#include "BKE_displist.h"
#include "BKE_editmesh.hh"
#include "BKE_geometry_set.hh"
#include "BKE_geometry_set_instances.hh"
#include "BKE_key.hh"
#include "BKE_lib_id.hh"
#include "BKE_lib_query.hh"
#include "BKE_main.hh"
#include "BKE_material.hh"
#include "BKE_mball.hh"
#include "BKE_mesh.hh"
#include "BKE_mesh_runtime.hh"
#include "BKE_mesh_wrapper.hh"
#include "BKE_modifier.hh"
#include "BKE_object_types.hh"
/* these 2 are only used by conversion functions */
#include "BKE_curve.hh"
/* -- */
#include "BKE_object.hh"
/* -- */
#include "BKE_pointcloud.hh"

#include "BKE_curve_to_mesh.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_query.hh"

namespace blender {

static CLG_LogRef LOG = {"geom.mesh.convert"};

/* Closed revolution surfaces store the seam as two coincident grid columns, and a
 * pole row collapses to one point. Bin at 1e-5 of the coordinate scale so those
 * samples share a vertex, without merging a real tessellation edge. */
static std::vector<int> displist_weld_map(const float *verts, const int count)
{
  std::vector<int> map(size_t(std::max(count, 0)), 0);
  if (count <= 0 || verts == nullptr) {
    return map;
  }
  const float (*co)[3] = reinterpret_cast<const float (*)[3]>(verts);
  float scale = 0.0f;
  for (int i = 0; i < count; i++) {
    scale = std::max(scale, fabsf(co[i][0]));
    scale = std::max(scale, fabsf(co[i][1]));
    scale = std::max(scale, fabsf(co[i][2]));
  }
  if (scale < 1.0e-8f) {
    scale = 1.0f;
  }
  const double eps = double(scale) * 1.0e-5;

  struct Key {
    long long x, y, z;
    bool operator==(const Key &other) const
    {
      return x == other.x && y == other.y && z == other.z;
    }
  };
  struct Hash {
    size_t operator()(const Key &key) const
    {
      return (size_t(key.x) * 73856093u) ^ (size_t(key.y) * 19349663u) ^ (size_t(key.z) * 83492791u);
    }
  };
  std::unordered_map<Key, int, Hash> first;
  first.reserve(size_t(count));
  for (int i = 0; i < count; i++) {
    const Key key{llround(double(co[i][0]) / eps),
                  llround(double(co[i][1]) / eps),
                  llround(double(co[i][2]) / eps)};
    const auto found = first.find(key);
    if (found == first.end()) {
      first.emplace(key, i);
      map[size_t(i)] = i;
    }
    else {
      map[size_t(i)] = found->second;
    }
  }
  return map;
}

static int trim_weld_find(std::vector<int> &parent, int i)
{
  int root = i;
  while (parent[size_t(root)] != root) {
    root = parent[size_t(root)];
  }
  while (parent[size_t(i)] != root) {
    const int next = parent[size_t(i)];
    parent[size_t(i)] = root;
    i = next;
  }
  return root;
}

static void trim_weld_union(std::vector<int> &parent, int a, int b)
{
  a = trim_weld_find(parent, a);
  b = trim_weld_find(parent, b);
  if (a != b) {
    parent[size_t(a)] = b;
  }
}

/* Trimmed triangles already share a grid-edge crossing in UV. Merge only a
 * repeated sample of that same point, plus periodic seam columns and pole rows.
 * Interior points are not distance-welded. */
static std::vector<int> displist_trim_weld_map(const float *verts, const float *uv, const int count)
{
  std::vector<int> parent(size_t(std::max(count, 0)), 0);
  for (int i = 0; i < count; i++) {
    parent[size_t(i)] = i;
  }
  if (count <= 0 || verts == nullptr || uv == nullptr) {
    return parent;
  }
  const float (*co)[3] = reinterpret_cast<const float (*)[3]>(verts);

  struct Key2 {
    long long u, v;
    bool operator==(const Key2 &other) const
    {
      return u == other.u && v == other.v;
    }
  };
  struct Hash2 {
    size_t operator()(const Key2 &key) const
    {
      return (size_t(key.u) * 73856093u) ^ (size_t(key.v) * 19349663u);
    }
  };
  /* 1e-6 UV bins: the same sample, not a neighborhood that reaches an arc point. */
  std::unordered_map<Key2, int, Hash2> same_uv;
  same_uv.reserve(size_t(count));
  for (int i = 0; i < count; i++) {
    const Key2 key{llround(double(uv[i * 2 + 0]) * 1.0e6), llround(double(uv[i * 2 + 1]) * 1.0e6)};
    const auto found = same_uv.find(key);
    if (found == same_uv.end()) {
      same_uv.emplace(key, i);
    }
    else {
      trim_weld_union(parent, i, found->second);
    }
  }

  float scale = 0.0f;
  for (int i = 0; i < count; i++) {
    scale = std::max(scale, fabsf(co[i][0]));
    scale = std::max(scale, fabsf(co[i][1]));
    scale = std::max(scale, fabsf(co[i][2]));
  }
  if (scale < 1.0e-8f) {
    scale = 1.0f;
  }
  const double eps = double(scale) * 1.0e-5;
  auto on_boundary = [](float u, float v) -> bool {
    return u <= 1.0e-4f || u >= 1.0f - 1.0e-4f || v <= 1.0e-4f || v >= 1.0f - 1.0e-4f;
  };
  struct Key3 {
    long long x, y, z;
    bool operator==(const Key3 &other) const
    {
      return x == other.x && y == other.y && z == other.z;
    }
  };
  struct Hash3 {
    size_t operator()(const Key3 &key) const
    {
      return (size_t(key.x) * 73856093u) ^ (size_t(key.y) * 19349663u) ^ (size_t(key.z) * 83492791u);
    }
  };
  std::unordered_map<Key3, int, Hash3> boundary;
  boundary.reserve(size_t(count));
  for (int i = 0; i < count; i++) {
    const float u = uv[i * 2 + 0];
    const float v = uv[i * 2 + 1];
    if (!on_boundary(u, v)) {
      continue;
    }
    const Key3 key{llround(double(co[i][0]) / eps),
                   llround(double(co[i][1]) / eps),
                   llround(double(co[i][2]) / eps)};
    const auto found = boundary.find(key);
    if (found == boundary.end()) {
      boundary.emplace(key, i);
      continue;
    }
    const int j = found->second;
    const float ju = uv[j * 2 + 0];
    const float jv = uv[j * 2 + 1];
    const bool same_u_side = (u <= 1.0e-4f && ju <= 1.0e-4f) || (u >= 1.0f - 1.0e-4f && ju >= 1.0f - 1.0e-4f);
    const bool same_v_side = (v <= 1.0e-4f && jv <= 1.0e-4f) || (v >= 1.0f - 1.0e-4f && jv >= 1.0f - 1.0e-4f);
    const bool seam_u = fabsf(fabsf(u - ju) - 1.0f) <= 1.0e-4f && fabsf(v - jv) <= 1.0e-4f;
    const bool seam_v = fabsf(fabsf(v - jv) - 1.0f) <= 1.0e-4f && fabsf(u - ju) <= 1.0e-4f;
    if (same_u_side || same_v_side || seam_u || seam_v) {
      trim_weld_union(parent, i, j);
    }
  }

  std::vector<int> map(size_t(count), 0);
  for (int i = 0; i < count; i++) {
    map[size_t(i)] = trim_weld_find(parent, i);
  }
  return map;
}

/* Drop repeated welded corners, keep walk order. 3 = pole triangle, 4 = quad.
 * orig, when set, receives the pre-weld index of each kept corner. */
static int welded_unique(
    const std::vector<int> &weld, const int *src, const int nsrc, int *out, int *orig = nullptr)
{
  int n = 0;
  const int count = int(weld.size());
  for (int i = 0; i < nsrc; i++) {
    const int s = src[i];
    if (s < 0 || s >= count) {
      return 0;
    }
    const int w = weld[size_t(s)];
    bool seen = false;
    for (int j = 0; j < n; j++) {
      if (out[j] == w) {
        seen = true;
        break;
      }
    }
    if (!seen) {
      if (orig != nullptr) {
        orig[n] = s;
      }
      out[n++] = w;
    }
  }
  return n;
}

static bool welded_has_area(const float (*co)[3], const int *idx, const int n)
{
  if (n < 3) {
    return false;
  }
  const blender::float3 a(co[idx[0]]);
  float area = 0.0f;
  for (int i = 1; i + 1 < n; i++) {
    const blender::float3 b(co[idx[i]]);
    const blender::float3 c(co[idx[i + 1]]);
    area += blender::math::length(blender::math::cross(b - a, c - a));
  }
  return area > 1.0e-12f;
}

/* Vertices left over after a weld or a dropped triangle are not part of a face. */
static Mesh *mesh_drop_unreferenced_verts(Mesh *mesh)
{
  using namespace blender;
  using namespace blender::bke;
  const int totvert = mesh->verts_num;
  if (totvert <= 0) {
    return mesh;
  }
  std::vector<char> used(size_t(totvert), 0);
  const Span<int2> edges = mesh->edges();
  for (const int2 &edge : edges) {
    if (edge[0] >= 0 && edge[0] < totvert) {
      used[size_t(edge[0])] = 1;
    }
    if (edge[1] >= 0 && edge[1] < totvert) {
      used[size_t(edge[1])] = 1;
    }
  }
  const Span<int> corners = mesh->corner_verts();
  for (const int vert : corners) {
    if (vert >= 0 && vert < totvert) {
      used[size_t(vert)] = 1;
    }
  }
  std::vector<int> remap(size_t(totvert), -1);
  int new_count = 0;
  for (int i = 0; i < totvert; i++) {
    if (used[size_t(i)]) {
      remap[size_t(i)] = new_count++;
    }
  }
  if (new_count == totvert) {
    return mesh;
  }
  /* Every vertex was welded away or unreferenced. An empty edge array must not
   * keep the old face corners: loose-edge drawing indexes corner_edges. */
  if (new_count <= 0) {
    BKE_id_free(nullptr, mesh);
    return BKE_mesh_new_nomain(0, 0, 0, 0);
  }

  const int totedge = mesh->edges_num;
  const int faces_num = mesh->faces_num;
  const int corners_num = mesh->corners_num;
  Mesh *out = BKE_mesh_new_nomain(new_count, totedge, faces_num, corners_num);

  const Span<float3> src_pos = mesh->vert_positions();
  MutableSpan<float3> dst_pos = out->vert_positions_for_write();
  for (int i = 0; i < totvert; i++) {
    if (remap[size_t(i)] >= 0) {
      dst_pos[remap[size_t(i)]] = src_pos[i];
    }
  }
  MutableSpan<int2> dst_edges = out->edges_for_write();
  for (int i = 0; i < totedge; i++) {
    const int va = edges[i][0];
    const int vb = edges[i][1];
    const int ra = (va >= 0 && va < totvert) ? remap[size_t(va)] : -1;
    const int rb = (vb >= 0 && vb < totvert) ? remap[size_t(vb)] : -1;
    dst_edges[i][0] = ra >= 0 ? ra : 0;
    dst_edges[i][1] = rb >= 0 ? rb : 0;
  }
  if (faces_num > 0) {
    const Span<int> src_off = mesh->face_offsets();
    MutableSpan<int> dst_off = out->face_offsets_for_write();
    const int n_off = std::min(int(src_off.size()), int(dst_off.size()));
    for (int i = 0; i < n_off; i++) {
      dst_off[i] = src_off[i];
    }
    MutableSpan<int> dst_corners = out->corner_verts_for_write();
    for (int i = 0; i < corners_num; i++) {
      const int cv = corners[i];
      const int mapped = (cv >= 0 && cv < totvert) ? remap[size_t(cv)] : -1;
      dst_corners[i] = mapped >= 0 ? mapped : 0;
    }
  }

  auto copy_int_face = [&](const char *name) {
    const AttributeReader<int> src = mesh->attributes().lookup<int>(name);
    if (!src) {
      return;
    }
    SpanAttributeWriter<int> dst = out->attributes_for_write().lookup_or_add_for_write_span<int>(
        name, AttrDomain::Face);
    const VArraySpan<int> span(src.varray);
    const int n = std::min(int(span.size()), faces_num);
    for (int i = 0; i < n; i++) {
      dst.span[i] = span[i];
    }
    dst.finish();
  };
  auto copy_bool_face = [&](const char *name) {
    const AttributeReader<bool> src = mesh->attributes().lookup<bool>(name);
    if (!src) {
      return;
    }
    SpanAttributeWriter<bool> dst = out->attributes_for_write().lookup_or_add_for_write_span<bool>(
        name, AttrDomain::Face);
    const VArraySpan<bool> span(src.varray);
    const int n = std::min(int(span.size()), faces_num);
    for (int i = 0; i < n; i++) {
      dst.span[i] = span[i];
    }
    dst.finish();
  };
  copy_int_face("material_index");
  copy_int_face(".sheet_nu");
  copy_int_face(".sheet_face");
  copy_bool_face("sharp_face");
  copy_bool_face(".sheet_grid_uv");
  {
    const AttributeReader<float2> src = mesh->attributes().lookup<float2>(DATA_("UVMap"));
    if (src) {
      SpanAttributeWriter<float2> dst = out->attributes_for_write().lookup_or_add_for_write_span<float2>(
          DATA_("UVMap"), AttrDomain::Corner);
      const VArraySpan<float2> span(src.varray);
      const int n = std::min(int(span.size()), corners_num);
      for (int i = 0; i < n; i++) {
        dst.span[i] = span[i];
      }
      dst.finish();
    }
  }

  /* BKE_mesh_new_nomain constructs .corner_edge with CD_CONSTRUCT, which does
   * not zero int layers. The indices must be rewritten after the vertex remap
   * or loose-edge drawing reads uninitialized memory. */
  if (faces_num > 0) {
    mesh_calc_edges(*out, true, false);
  }
  if (out->corners_num > 0 && out->edges_num <= 0) {
    BKE_id_free(nullptr, out);
    BKE_id_free(nullptr, mesh);
    return BKE_mesh_new_nomain(0, 0, 0, 0);
  }

  BKE_id_free(nullptr, mesh);
  return out;
}

/**
 * Make the seams of a sheet body watertight. Each face of the body is tessellated on
 * its own, so the two faces along a shared edge put vertices at different places on
 * it, and the mesh has a crack or a T-junction there. Every boundary edge of the mesh
 * that lies on one of the shared curves of the sheet (#Curve.sheet_curves) takes the
 * vertices that the face on the other side has on it, and then the vertices of both
 * sides are merged and put on the curve. Corners follow the faces they split: their UV
 * and normal are interpolated along the edge.
 */
static Mesh *mesh_weld_sheet_seams(const Curve *cu, Mesh *mesh, Array<float3> &corner_normals)
{
  using namespace blender;
  using namespace blender::bke;
  if (cu == nullptr || cu->ob_type != OB_SURF || BLI_listbase_is_empty(&cu->sheet_curves) ||
      mesh->faces_num == 0)
  {
    return mesh;
  }
  const Span<float3> positions = mesh->vert_positions();
  const OffsetIndices<int> faces = mesh->faces();
  const Span<int> corner_verts = mesh->corner_verts();
  float3 lo(1.0e30f), hi(-1.0e30f);
  for (const float3 &p : positions) {
    lo = math::min(lo, p);
    hi = math::max(hi, p);
  }
  const float diag = math::distance(lo, hi);
  /* Only vertices that already lie on the trim curve. A wider band pulls the
   * fillet ribbon onto the seam and turns its triangles inside out. */
  const float tol = std::max(diag * 2.0e-4f, 1.0e-5f);
  const float merge = tol * 0.25f;

  struct Poly {
    Vector<float3> p;
    Vector<float> at;
    float len = 0.0f;
    bool closed = false;
    float3 lo, hi;
    /** Curvature: the largest turn per length between two segments. */
    float curv = 0.0f;
    /** How far the true edge is from the polyline: `tol`, or the sag of a sparse arc. */
    float tol = 0.0f;
  };
  Vector<Poly> polys;
  for (const CurveSheetCurve &curve : cu->sheet_curves) {
    if (curve.co == nullptr || curve.co_num < 2) {
      continue;
    }
    Poly poly;
    poly.lo = float3(1.0e30f);
    poly.hi = float3(-1.0e30f);
    for (int i = 0; i < curve.co_num; i++) {
      const float3 q(&curve.co[size_t(i) * 3]);
      if (!poly.p.is_empty()) {
        poly.len += math::distance(poly.p.last(), q);
      }
      poly.p.append(q);
      poly.at.append(poly.len);
      poly.lo = math::min(poly.lo, q);
      poly.hi = math::max(poly.hi, q);
    }
    if (poly.len <= tol) {
      continue;
    }
    poly.closed = (curve.flag & CU_SHEET_CURVE_CLOSED) != 0 ||
                  math::distance(poly.p.first(), poly.p.last()) <= merge;
    /* The faces put their boundary on the true edge, which bows out from a chord of the
     * polyline by up to its sag, L^2 k / 8. An arc of few samples sags more than `tol`. */
    float sag = 0.0f;
    for (int i = 1; i + 1 < poly.p.size(); i++) {
      const float3 a = poly.p[i] - poly.p[i - 1];
      const float3 b = poly.p[i + 1] - poly.p[i];
      const float la = math::length(a), lb = math::length(b);
      if (la <= 1.0e-12f || lb <= 1.0e-12f) {
        continue;
      }
      const float turn = std::acos(std::clamp(math::dot(a, b) / (la * lb), -1.0f, 1.0f));
      const float l = std::max(la, lb);
      poly.curv = std::max(poly.curv, 2.0f * turn / (la + lb));
      sag = std::max(sag, l * turn / 8.0f);
    }
    poly.tol = std::max(tol, 1.25f * sag);
    polys.append(std::move(poly));
  }
  if (polys.is_empty()) {
    return mesh;
  }
  auto project = [&](const Poly &poly, const float3 &q, float &r_t) {
    float best = 1.0e30f;
    r_t = 0.0f;
    for (int i = 0; i + 1 < poly.p.size(); i++) {
      const float3 ab = poly.p[i + 1] - poly.p[i];
      const float den = math::length_squared(ab);
      const float f = (den > 1.0e-20f) ? std::clamp(math::dot(q - poly.p[i], ab) / den, 0.0f, 1.0f) :
                                         0.0f;
      const float d = math::distance(poly.p[i] + ab * f, q);
      if (d < best) {
        best = d;
        r_t = poly.at[i] + (poly.at[i + 1] - poly.at[i]) * f;
      }
    }
    return best;
  };
  auto point_at = [&](const Poly &poly, float t) {
    t = std::clamp(t, 0.0f, poly.len);
    for (int i = 0; i + 1 < poly.p.size(); i++) {
      if (t <= poly.at[i + 1] || i + 2 == poly.p.size()) {
        const float span = poly.at[i + 1] - poly.at[i];
        const float f = (span > 1.0e-12f) ? std::clamp((t - poly.at[i]) / span, 0.0f, 1.0f) : 0.0f;
        return math::interpolate(poly.p[i], poly.p[i + 1], f);
      }
    }
    return poly.p.last();
  };
  auto near_box = [&](const Poly &poly, const float3 &q) {
    const float t = poly.tol;
    return q.x >= poly.lo.x - t && q.y >= poly.lo.y - t && q.z >= poly.lo.z - t &&
           q.x <= poly.hi.x + t && q.y <= poly.hi.y + t && q.z <= poly.hi.z + t;
  };

  /* Edges used by one face only. */
  std::unordered_map<uint64_t, int> use;
  auto key = [](int a, int b) {
    if (a > b) {
      std::swap(a, b);
    }
    return (uint64_t(uint32_t(a)) << 32) | uint64_t(uint32_t(b));
  };
  for (const int f : faces.index_range()) {
    const IndexRange face = faces[f];
    for (int k = 0; k < face.size(); k++) {
      use[key(corner_verts[face[k]], corner_verts[face[(k + 1) % face.size()]])]++;
    }
  }

  struct SeamEdge {
    int corner;
    int next;
    int poly;
    float ta, tb;
  };
  Vector<SeamEdge> seams;
  Vector<Vector<std::pair<float, int>>> on_poly(polys.size());
  for (const int f : faces.index_range()) {
    const IndexRange face = faces[f];
    for (int k = 0; k < face.size(); k++) {
      const int ca = face[k];
      const int cb = face[(k + 1) % face.size()];
      const int a = corner_verts[ca];
      const int b = corner_verts[cb];
      if (a == b || use[key(a, b)] != 1) {
        continue;
      }
      const float3 &pa = positions[a];
      const float3 &pb = positions[b];
      const float3 mid = (pa + pb) * 0.5f;
      int best = -1;
      float best_sum = 1.0e30f, best_ta = 0.0f, best_tb = 0.0f;
      for (const int c : polys.index_range()) {
        if (!near_box(polys[c], pa) || !near_box(polys[c], pb)) {
          continue;
        }
        float ta, tb, tm;
        const float da = project(polys[c], pa, ta);
        const float db = project(polys[c], pb, tb);
        const float dm = project(polys[c], mid, tm);
        /* The middle of the edge also sits off the true edge, by the edge's own sag. */
        const float edge_sag = math::distance_squared(pa, pb) * polys[c].curv / 8.0f;
        if (da > polys[c].tol || db > polys[c].tol || dm > polys[c].tol + edge_sag) {
          continue;
        }
        if (da + db + dm < best_sum) {
          best_sum = da + db + dm;
          best = c;
          best_ta = ta;
          best_tb = tb;
        }
      }
      if (best < 0) {
        continue;
      }
      seams.append({ca, cb, best, best_ta, best_tb});
      on_poly[best].append({best_ta, a});
      on_poly[best].append({best_tb, b});
    }
  }
  if (seams.is_empty()) {
    return mesh;
  }

  /* Union find over the vertices: vertices at one place on a curve become one. */
  Array<int> parent(mesh->verts_num);
  for (const int i : parent.index_range()) {
    parent[i] = i;
  }
  auto find = [&](int v) {
    while (parent[v] != v) {
      parent[v] = parent[parent[v]];
      v = parent[v];
    }
    return v;
  };
  auto unite = [&](const int a, const int b) {
    const int ra = find(a), rb = find(b);
    if (ra != rb) {
      parent[std::max(ra, rb)] = std::min(ra, rb);
    }
  };
  /* Clusters of each curve: (t, a vertex of the cluster). */
  Vector<Vector<std::pair<float, int>>> clusters(polys.size());
  Array<float3> snap(mesh->verts_num);
  Array<bool> snapped(mesh->verts_num, false);
  for (const int c : polys.index_range()) {
    Vector<std::pair<float, int>> &pts = on_poly[c];
    std::sort(pts.begin(), pts.end());
    Vector<std::pair<float, int>> &out = clusters[c];
    int start = 0;
    while (start < pts.size()) {
      int end = start + 1;
      float sum = pts[start].first;
      while (end < pts.size() && pts[end].first - pts[end - 1].first <= merge) {
        sum += pts[end].first;
        end++;
      }
      for (int i = start + 1; i < end; i++) {
        unite(pts[start].second, pts[i].second);
      }
      out.append({sum / float(end - start), pts[start].second});
      start = end;
    }
    const Poly &poly = polys[c];
    if (poly.closed && out.size() >= 2 && out.first().first + poly.len - out.last().first <= merge) {
      unite(out.first().second, out.last().second);
      out.remove_last();
    }
    for (const std::pair<float, int> &cl : out) {
      const int v = cl.second;
      snap[v] = point_at(poly, cl.first);
      snapped[v] = true;
    }
  }

  /* Vertices of the other side that fall inside each seam edge. */
  Array<Vector<std::pair<float, int>>> inserts(mesh->corners_num);
  for (const SeamEdge &seam : seams) {
    const Poly &poly = polys[seam.poly];
    const Vector<std::pair<float, int>> &cl = clusters[seam.poly];
    float ta = seam.ta, tb = seam.tb;
    if (poly.closed && fabsf(tb - ta) > poly.len * 0.5f) {
      if (ta < tb) {
        ta += poly.len;
      }
      else {
        tb += poly.len;
      }
    }
    const float t0 = std::min(ta, tb), t1 = std::max(ta, tb);
    Vector<std::pair<float, int>> &list = inserts[seam.corner];
    for (int pass = 0; pass < (poly.closed ? 2 : 1); pass++) {
      const float shift = pass * poly.len;
      for (const std::pair<float, int> &c : cl) {
        const float t = c.first + shift;
        if (t > t0 + merge && t < t1 - merge) {
          const float f = (fabsf(tb - ta) > 1.0e-12f) ? (t - ta) / (tb - ta) : 0.5f;
          list.append({f, c.second});
        }
      }
    }
    std::sort(list.begin(), list.end());
  }

  /* T-junctions inside one face's tessellation: a trim corner on the diagonal of a
   * grid cell splits one side of that diagonal and not the other. An open edge that
   * is not on a seam takes the open-edge vertices that lie on it. */
  {
    Set<int> seam_corners;
    for (const SeamEdge &seam : seams) {
      seam_corners.add(seam.corner);
    }
    Vector<int> open_verts;
    Vector<std::pair<int, int>> open_edges;
    for (const int f : faces.index_range()) {
      const IndexRange face = faces[f];
      for (int k = 0; k < face.size(); k++) {
        const int ca = face[k];
        const int a = corner_verts[ca];
        const int b = corner_verts[face[(k + 1) % face.size()]];
        if (a != b && use[key(a, b)] == 1) {
          open_verts.append(a);
          open_verts.append(b);
          if (!seam_corners.contains(ca)) {
            open_edges.append({ca, face[(k + 1) % face.size()]});
          }
        }
      }
    }
    std::sort(open_verts.begin(), open_verts.end());
    open_verts.resize(std::unique(open_verts.begin(), open_verts.end()) - open_verts.begin());
    /* The trimmed mesh drops trim points within its sag tolerance of a chord. Where a
     * curve meets the next one at a tangent, that takes the shared corner with it, and
     * the open edge left runs past it by about that sag times the size of the carrier. */
    const float on_tol = std::max(diag * 2.0e-4f, 1.0e-7f);
    /* An open vertex of one face at the end of an open edge of the other is the same
     * corner: the two faces cut the edge at nearly the same place. */
    for (const std::pair<int, int> &oe : open_edges) {
      for (const int end : {corner_verts[oe.first], corner_verts[oe.second]}) {
        for (const int v : open_verts) {
          if (find(v) != find(end) && math::distance(positions[v], positions[end]) <= on_tol) {
            unite(v, end);
          }
        }
      }
    }
    for (const std::pair<int, int> &oe : open_edges) {
      const int a = corner_verts[oe.first];
      const int b = corner_verts[oe.second];
      const float3 &pa = positions[a];
      const float3 &pb = positions[b];
      const float3 ab = pb - pa;
      const float len2 = math::length_squared(ab);
      if (len2 <= on_tol * on_tol) {
        continue;
      }
      Vector<std::pair<float, int>> &list = inserts[oe.first];
      for (const int v : open_verts) {
        if (v == a || v == b || find(v) == find(a) || find(v) == find(b)) {
          continue;
        }
        const float t = math::dot(positions[v] - pa, ab) / len2;
        if (t <= 1.0e-4f || t >= 1.0f - 1.0e-4f) {
          continue;
        }
        if (math::distance(pa + ab * t, positions[v]) <= on_tol) {
          list.append({t, v});
        }
      }
      std::sort(list.begin(), list.end());
    }
  }

  /* Two seams that end at one vertex each put their own copy of it there, a few microns
   * apart, and the triangles between the copies are needles. Copies closer than a small
   * share of the seam tolerance are one vertex; no two vertices of a tessellation are that
   * close otherwise. */
  {
    const float eps = tol * 0.02f;
    std::unordered_map<uint64_t, Vector<int>> bins;
    auto bin_of = [&](const float3 &p, const int dx, const int dy, const int dz) {
      const int64_t x = int64_t(floorf(p.x / eps)) + dx;
      const int64_t y = int64_t(floorf(p.y / eps)) + dy;
      const int64_t z = int64_t(floorf(p.z / eps)) + dz;
      return uint64_t(x * 73856093) ^ uint64_t(y * 19349663) ^ uint64_t(z * 83492791);
    };
    auto pos_of = [&](const int v) { return snapped[v] ? snap[v] : positions[v]; };
    for (const int v : positions.index_range()) {
      bins[bin_of(pos_of(v), 0, 0, 0)].append(v);
    }
    for (const int v : positions.index_range()) {
      const float3 p = pos_of(v);
      for (int dx = -1; dx <= 1; dx++) {
        for (int dy = -1; dy <= 1; dy++) {
          for (int dz = -1; dz <= 1; dz++) {
            const auto it = bins.find(bin_of(p, dx, dy, dz));
            if (it == bins.end()) {
              continue;
            }
            for (const int w : it->second) {
              if (w != v && math::distance(pos_of(w), p) <= eps) {
                unite(v, w);
              }
            }
          }
        }
      }
    }
    /* The merged vertex is the one the faces use. A copy on a seam keeps its place. */
    for (const int v : positions.index_range()) {
      const int r = find(v);
      if (snapped[v] && !snapped[r]) {
        snap[r] = snap[v];
        snapped[r] = true;
      }
    }
  }

  /* New faces. */
  const VArraySpan<float2> uv_src = *mesh->attributes().lookup<float2>(DATA_("UVMap"),
                                                                      AttrDomain::Corner);
  const bool has_uv = !uv_src.is_empty();
  const bool has_nor = corner_normals.size() == mesh->corners_num;
  Vector<int> new_offsets;
  Vector<int> new_corner_verts;
  Vector<float2> new_uv;
  Vector<float3> new_nor;
  Vector<int> face_src;
  for (const int f : faces.index_range()) {
    const IndexRange face = faces[f];
    const int begin = int(new_corner_verts.size());
    Vector<int> ring;
    Vector<float2> ring_uv;
    Vector<float3> ring_nor;
    /* A face that would visit one vertex twice (a strip whose sides both lie on the
     * same seam) is left as it was: the corner fans of such a polygon are not valid. */
    bool keep_face = false;
    {
      Vector<int> roots;
      for (int k = 0; k < face.size(); k++) {
        roots.append(find(corner_verts[face[k]]));
        for (const std::pair<float, int> &ins : inserts[face[k]]) {
          roots.append(find(ins.second));
        }
      }
      Vector<int> uniq;
      for (int k = 0; k < roots.size(); k++) {
        if (roots[k] != roots[(k + 1) % roots.size()]) {
          uniq.append(roots[k]);
        }
      }
      Vector<int> sorted = uniq;
      std::sort(sorted.begin(), sorted.end());
      keep_face = std::adjacent_find(sorted.begin(), sorted.end()) != sorted.end();
    }
    if (keep_face) {
      for (int k = 0; k < face.size(); k++) {
        new_corner_verts.append(corner_verts[face[k]]);
        new_uv.append(has_uv ? uv_src[face[k]] : float2(0.0f));
        new_nor.append(has_nor ? corner_normals[face[k]] : float3(0.0f));
      }
      new_offsets.append(begin);
      face_src.append(f);
      continue;
    }
    for (int k = 0; k < face.size(); k++) {
      const int ca = face[k];
      const int cb = face[(k + 1) % face.size()];
      ring.append(find(corner_verts[ca]));
      ring_uv.append(has_uv ? uv_src[ca] : float2(0.0f));
      ring_nor.append(has_nor ? corner_normals[ca] : float3(0.0f));
      for (const std::pair<float, int> &ins : inserts[ca]) {
        const float fct = std::clamp(ins.first, 0.0f, 1.0f);
        ring.append(find(ins.second));
        ring_uv.append(has_uv ? math::interpolate(uv_src[ca], uv_src[cb], fct) : float2(0.0f));
        float3 n = has_nor ? math::interpolate(corner_normals[ca], corner_normals[cb], fct) :
                             float3(0.0f);
        if (math::length_squared(n) > 1.0e-12f) {
          n = math::normalize(n);
        }
        ring_nor.append(n);
      }
    }
    /* Merged neighbors in the ring are one corner. */
    for (int k = 0; k < ring.size(); k++) {
      const int prev = new_corner_verts.size() > begin ? new_corner_verts.last() : -1;
      if (ring[k] == prev) {
        continue;
      }
      new_corner_verts.append(ring[k]);
      new_uv.append(ring_uv[k]);
      new_nor.append(ring_nor[k]);
    }
    while (new_corner_verts.size() - begin > 1 && new_corner_verts.last() == new_corner_verts[begin]) {
      new_corner_verts.remove_last();
      new_uv.remove_last();
      new_nor.remove_last();
    }
    /* A face with no area (three collinear grid cut points) has only open edges. */
    float3 area(0.0f);
    const float3 origin = positions[new_corner_verts[begin]];
    for (int k = begin + 1; k + 1 < new_corner_verts.size(); k++) {
      area += math::cross(positions[new_corner_verts[k]] - origin,
                          positions[new_corner_verts[k + 1]] - origin);
    }
    if (new_corner_verts.size() - begin < 3 || math::length(area) <= diag * diag * 1.0e-10f) {
      new_corner_verts.resize(begin);
      new_uv.resize(begin);
      new_nor.resize(begin);
      continue;
    }
    new_offsets.append(begin);
    face_src.append(f);
  }

  /* Caps: triangles with one corner on the line of the opposite edge. A trim sample just
   * off a grid vertex, or a vertex the weld moved onto the curve, leaves them where a face
   * meets a seam, and their own normal is anything. Turning the long edge over to the
   * corner of the triangle next to it gives two triangles with area. */
  {
    const VArraySpan<int> sheet_faces = *mesh->attributes().lookup<int>(".sheet_face",
                                                                        AttrDomain::Face);
    const VArraySpan<int> sheet_carriers = *mesh->attributes().lookup<int>(".sheet_nu",
                                                                           AttrDomain::Face);
    auto pos_of = [&](const int v) { return snapped[v] ? snap[v] : positions[v]; };
    auto quality = [&](const int a, const int b, const int c) {
      const float3 pa = pos_of(a), pb = pos_of(b), pc = pos_of(c);
      const float l = std::max({math::distance(pa, pb), math::distance(pb, pc), math::distance(pc, pa)});
      return (l > 0.0f) ? math::length(math::cross(pb - pa, pc - pa)) / (l * l) : 0.0f;
    };
    auto normal_of = [&](const int a, const int b, const int c) {
      return math::cross(pos_of(b) - pos_of(a), pos_of(c) - pos_of(a));
    };
    const int nfaces = int(new_offsets.size());
    auto face_size = [&](const int f) {
      const int end = (f + 1 < nfaces) ? new_offsets[f + 1] : int(new_corner_verts.size());
      return end - new_offsets[f];
    };
    for (int pass = 0; pass < 4; pass++) {
      std::unordered_map<uint64_t, Vector<int, 2>> tri_of_edge;
      for (int f = 0; f < nfaces; f++) {
        if (face_size(f) != 3) {
          continue;
        }
        const int c0 = new_offsets[f];
        for (int k = 0; k < 3; k++) {
          tri_of_edge[key(new_corner_verts[c0 + k], new_corner_verts[c0 + (k + 1) % 3])].append(f);
        }
      }
      bool changed = false;
      Set<int> touched;
      for (int f = 0; f < nfaces; f++) {
        if (face_size(f) != 3 || touched.contains(f)) {
          continue;
        }
        const int c0 = new_offsets[f];
        for (int k = 0; k < 3; k++) {
          /* Triangle (p, q, r): r is the corner across the edge p -> q. */
          const int cp = c0 + k, cq = c0 + (k + 1) % 3, cr = c0 + (k + 2) % 3;
          const int p = new_corner_verts[cp], q = new_corner_verts[cq], r = new_corner_verts[cr];
          const float3 pp = pos_of(p), pq = pos_of(q), pr = pos_of(r);
          const float len = math::distance(pp, pq);
          if (!(len > 0.0f) || math::length(math::cross(pq - pp, pr - pp)) / len > 0.03f * len) {
            continue;
          }
          const auto it = tri_of_edge.find(key(p, q));
          if (it == tri_of_edge.end() || it->second.size() != 2) {
            continue;
          }
          const int g = (it->second[0] == f) ? it->second[1] : it->second[0];
          /* A topology boundary is a constraint, even when both sides are coplanar.
           * Flipping it would keep the union but move triangles into the wrong face. */
          if (touched.contains(g) ||
              (!sheet_faces.is_empty() && sheet_faces[face_src[f]] != sheet_faces[face_src[g]]) ||
              (!sheet_carriers.is_empty() &&
               sheet_carriers[face_src[f]] != sheet_carriers[face_src[g]]))
          {
            continue;
          }
          const int g0 = new_offsets[g];
          int kd = -1;
          for (int m = 0; m < 3; m++) {
            if (new_corner_verts[g0 + m] == q && new_corner_verts[g0 + (m + 1) % 3] == p) {
              kd = (m + 2) % 3;
            }
          }
          if (kd < 0) {
            continue;
          }
          const int cd = g0 + kd;
          const int d = new_corner_verts[cd];
          if (d == r) {
            continue;
          }
          /* Quad p -> d -> q -> r. The other diagonal: (p, d, r) and (d, q, r). */
          const float before = std::min(quality(p, q, r), quality(q, p, d));
          const float after = std::min(quality(p, d, r), quality(d, q, r));
          const float3 n_ref = math::normalize(new_nor[cr] + new_nor[cd] + new_nor[cp] +
                                               new_nor[cq]);
          const float3 na = normal_of(p, d, r), nb = normal_of(d, q, r);
          if (!(after > 2.0f * before) || math::length(na) <= 0.0f || math::length(nb) <= 0.0f) {
            continue;
          }
          if (has_nor && (math::dot(math::normalize(na), n_ref) < 0.5f ||
                          math::dot(math::normalize(nb), n_ref) < 0.5f))
          {
            continue;
          }
          if (!has_nor && math::dot(na, nb) <= 0.0f) {
            continue;
          }
          /* Corner data follows its vertex: p and r from this triangle, q and d from the
           * other one. */
          const int cq_g = g0 + (kd + 1) % 3;
          const int cp_g = g0 + (kd + 2) % 3;
          (void)cp_g;
          struct Corner {
            int v;
            float2 uv;
            float3 nor;
          };
          const Corner kp{p, new_uv[cp], new_nor[cp]};
          const Corner kr{r, new_uv[cr], new_nor[cr]};
          const Corner kq{q, new_uv[cq_g], new_nor[cq_g]};
          const Corner kdd{d, new_uv[cd], new_nor[cd]};
          const Corner tri_a[3] = {kp, kdd, kr};
          const Corner tri_b[3] = {kdd, kq, kr};
          for (int m = 0; m < 3; m++) {
            new_corner_verts[c0 + m] = tri_a[m].v;
            new_uv[c0 + m] = tri_a[m].uv;
            new_nor[c0 + m] = tri_a[m].nor;
            new_corner_verts[g0 + m] = tri_b[m].v;
            new_uv[g0 + m] = tri_b[m].uv;
            new_nor[g0 + m] = tri_b[m].nor;
          }
          touched.add(f);
          touched.add(g);
          changed = true;
          break;
        }
      }
      if (!changed) {
        break;
      }
    }
  }

  /* Compact the vertices that are still used. */
  Array<int> remap(mesh->verts_num, -1);
  int verts_num = 0;
  for (const int v : new_corner_verts) {
    if (remap[v] < 0) {
      remap[v] = verts_num++;
    }
  }
  const int faces_num = int(face_src.size());
  const int corners_num = int(new_corner_verts.size());
  Mesh *out = BKE_mesh_new_nomain(verts_num, 0, faces_num, corners_num);
  MutableSpan<float3> dst_pos = out->vert_positions_for_write();
  for (const int v : positions.index_range()) {
    if (remap[v] >= 0) {
      dst_pos[remap[v]] = snapped[v] ? snap[v] : positions[v];
    }
  }
  MutableSpan<int> dst_off = out->face_offsets_for_write();
  for (int i = 0; i < faces_num; i++) {
    dst_off[i] = new_offsets[i];
  }
  if (faces_num > 0) {
    dst_off[faces_num] = corners_num;
  }
  MutableSpan<int> dst_cv = out->corner_verts_for_write();
  for (int i = 0; i < corners_num; i++) {
    dst_cv[i] = remap[new_corner_verts[i]];
  }
  MutableAttributeAccessor dst_attr = out->attributes_for_write();
  {
    const VArraySpan<int> src = *mesh->attributes().lookup<int>("material_index", AttrDomain::Face);
    if (!src.is_empty()) {
      SpanAttributeWriter<int> dst = dst_attr.lookup_or_add_for_write_span<int>("material_index",
                                                                               AttrDomain::Face);
      for (int i = 0; i < faces_num; i++) {
        dst.span[i] = src[face_src[i]];
      }
      dst.finish();
    }
  }
  for (const char *name : {".sheet_nu", ".sheet_face"}) {
    const VArraySpan<int> src = *mesh->attributes().lookup<int>(name, AttrDomain::Face);
    if (!src.is_empty()) {
      SpanAttributeWriter<int> dst = dst_attr.lookup_or_add_for_write_span<int>(name,
                                                                                AttrDomain::Face);
      for (int i = 0; i < faces_num; i++) {
        dst.span[i] = src[face_src[i]];
      }
      dst.finish();
    }
  }
  if (mesh->attributes().contains(".sheet_grid_uv")) {
    const VArraySpan<bool> src = *mesh->attributes().lookup<bool>(".sheet_grid_uv",
                                                                 AttrDomain::Face);
    if (!src.is_empty()) {
      SpanAttributeWriter<bool> dst = dst_attr.lookup_or_add_for_write_span<bool>(
          ".sheet_grid_uv", AttrDomain::Face);
      for (int i = 0; i < faces_num; i++) {
        dst.span[i] = src[face_src[i]];
      }
      dst.finish();
    }
  }
  {
    const VArraySpan<bool> src = *mesh->attributes().lookup<bool>("sharp_face", AttrDomain::Face);
    if (!src.is_empty()) {
      SpanAttributeWriter<bool> dst = dst_attr.lookup_or_add_for_write_span<bool>("sharp_face",
                                                                                 AttrDomain::Face);
      for (int i = 0; i < faces_num; i++) {
        dst.span[i] = src[face_src[i]];
      }
      dst.finish();
    }
  }
  if (has_uv) {
    SpanAttributeWriter<float2> dst = dst_attr.lookup_or_add_for_write_span<float2>(
        DATA_("UVMap"), AttrDomain::Corner);
    for (int i = 0; i < corners_num; i++) {
      dst.span[i] = new_uv[i];
    }
    dst.finish();
  }
  if (faces_num > 0) {
    mesh_calc_edges(*out, false, false);
  }
  if (has_nor) {
    corner_normals = Array<float3>(new_nor.as_span());
  }
  BKE_id_free(nullptr, mesh);
  return out;
}

static Mesh *mesh_nurbs_displist_to_mesh(const Curve *cu, const ListBaseT<DispList> *dispbase)
{
  using namespace blender::bke;
  int a, b, ofs;
  const bool conv_polys = (
      /* 2D polys are filled with #DispList.type == #DL_INDEX3. */
      (CU_DO_2DFILL(cu) == false) ||
      /* surf polys are never filled */
      (cu->ob_type == OB_SURF));

  /* count */
  int totvert = 0;
  int totedge = 0;
  int faces_num = 0;
  int totloop = 0;
  for (const DispList &dl : *dispbase) {
    if (dl.type == DL_SEGM) {
      totvert += dl.parts * dl.nr;
      totedge += dl.parts * (dl.nr - 1);
    }
    else if (dl.type == DL_POLY) {
      if (conv_polys) {
        totvert += dl.parts * dl.nr;
        totedge += dl.parts * dl.nr;
      }
    }
    else if (dl.type == DL_SURF) {
      /* Robustness: skip invalid/empty surface displists to avoid null deref. */
      if (dl.parts == 0 || dl.nr == 0 || dl.verts == nullptr) {
        continue;
      }
      totvert += dl.parts * dl.nr;
      /* Pole rows collapse to one point: keep the sector as a triangle.
       * Coincident seam columns share a vertex so the edge is not a boundary. */
      int valid_faces = 0;
      int valid_corners = 0;
      const float(*co)[3] = reinterpret_cast<const float(*)[3]>(dl.verts);
      const std::vector<int> weld = displist_weld_map(dl.verts, dl.parts * dl.nr);
      const bool cyc_u = (dl.flag & DL_CYCL_U) != 0;
      const bool cyc_v = (dl.flag & DL_CYCL_V) != 0;
        auto quant = [](float f) -> long long {
          /* 1e-6 quantization to robustly hash positions. */
          const double scale = 1e6; /* micrometer */
          return (long long)llround(f * scale);
        };
        auto face_key_n = [&](const int *idx, const int n) {
          std::array<std::array<long long, 3>, 4> pts{};
          for (int i = 0; i < n; i++) {
            const float *p = co[idx[i]];
            pts[i] = {quant(p[0]), quant(p[1]), quant(p[2])};
          }
          std::sort(pts.begin(), pts.begin() + n);
          std::string key;
          key.push_back(char(n));
          for (int i = 0; i < n; i++) {
            key.append(reinterpret_cast<const char *>(pts[i].data()), sizeof(long long) * 3);
          }
          return key;
        };
        std::unordered_set<std::string> seen;
        for (int a = 0; a < dl.parts; a++) {
          if (!cyc_v && a == dl.parts - 1) {
            break;
          }
          int b_start, p1, p2, p3, p4;
          if (cyc_u) {
            p1 = dl.nr * a;
            p2 = p1 + dl.nr - 1;
            p3 = p1 + dl.nr;
            p4 = p2 + dl.nr;
            b_start = 0;
          }
          else {
            p2 = dl.nr * a;
            p1 = p2 + 1;
            p4 = p2 + dl.nr;
            p3 = p1 + dl.nr;
            b_start = 1;
          }
          if (cyc_v && a == dl.parts - 1) {
            p3 -= dl.nr * dl.parts;
            p4 -= dl.nr * dl.parts;
          }
          for (int b = b_start; b < dl.nr; b++) {
            /* Emit order matches the face below: p2, p1, p3, p4. */
            const int src[4] = {p2, p1, p3, p4};
            int uniq[4];
            const int nuniq = welded_unique(weld, src, 4, uniq);
            if (nuniq >= 3 && welded_has_area(co, uniq, nuniq)) {
              if (seen.insert(face_key_n(uniq, nuniq)).second) {
                valid_faces++;
                valid_corners += nuniq;
              }
            }
            p2 = p1;
            p1++;
            p4 = p3;
            p3++;
          }
        }
        faces_num += valid_faces;
        totloop += valid_corners;
    }
    else if (dl.type == DL_INDEX3) {
      totvert += dl.nr;
      int kept = 0;
      if (dl.verts != nullptr && dl.index != nullptr && dl.nr > 0 && dl.parts > 0) {
        const std::vector<int> weld = displist_trim_weld_map(dl.verts, dl.uv_coords, dl.nr);
        const float (*co)[3] = reinterpret_cast<const float (*)[3]>(dl.verts);
        const int *index = dl.index;
        for (int i = 0; i < dl.parts; i++, index += 3) {
          /* Same corner swap as the emit loop: 0, 2, 1. */
          const int src[3] = {index[0], index[2], index[1]};
          int uniq[3];
          if (welded_unique(weld, src, 3, uniq) == 3 && welded_has_area(co, uniq, 3)) {
            kept++;
          }
        }
      }
      faces_num += kept;
      totloop += kept * 3;
    }
  }

  if (totvert == 0) {
    return BKE_mesh_new_nomain(0, 0, 0, 0);
  }

  Mesh *mesh = BKE_mesh_new_nomain(totvert, totedge, faces_num, totloop);
  MutableSpan<float3> positions = mesh->vert_positions_for_write();
  MutableSpan<int2> edges = mesh->edges_for_write();
  MutableSpan<int> face_offsets = mesh->face_offsets_for_write();
  MutableSpan<int> corner_verts = mesh->corner_verts_for_write();

  MutableAttributeAccessor attributes = mesh->attributes_for_write();
  SpanAttributeWriter<int> material_indices = attributes.ensure_for_write_only_span<int>(
      "material_index", AttrDomain::Face);
  SpanAttributeWriter<bool> sharp_faces = attributes.ensure_for_write_span<bool>("sharp_face",
                                                                                 AttrDomain::Face);
  const StringRef uv_name = DATA_("UVMap");
  SpanAttributeWriter<float2> uv_attribute = attributes.ensure_for_write_span<float2>(
      uv_name, AttrDomain::Corner);
  mesh->uv_maps_active_set(uv_name);
  mesh->uv_maps_default_set(uv_name);
  MutableSpan<float2> uv_map = uv_attribute.span;
  bool has_sheet_nu = false;
  for (const DispList &dl : *dispbase) {
    has_sheet_nu |= (dl.flag & DL_SHEET_NU) != 0;
  }
  SpanAttributeWriter<int> sheet_nu_attr;
  SpanAttributeWriter<int> sheet_face_attr;
  SpanAttributeWriter<bool> sheet_grid_uv;
  if (has_sheet_nu && faces_num > 0) {
    sheet_nu_attr = attributes.lookup_or_add_for_write_span<int>(".sheet_nu", AttrDomain::Face);
    sheet_nu_attr.span.fill(-1);
    sheet_face_attr = attributes.lookup_or_add_for_write_span<int>(".sheet_face",
                                                                   AttrDomain::Face);
    sheet_face_attr.span.fill(0);
    /* Grid displists store V in UV.x and U in UV.y. Trim meshes store (u, v). */
    sheet_grid_uv = attributes.lookup_or_add_for_write_span<bool>(".sheet_grid_uv",
                                                                 AttrDomain::Face);
    sheet_grid_uv.span.fill(false);
  }

  /* Exact surface normal (dU x dV) per corner. Zero means "use the averaged
   * normal". Written as custom normals so shading follows the surface, not the
   * tessellation. */
  Array<float3> corner_normals(totloop, float3(0.0f));
  bool has_corner_normals = false;
  auto sample_normal = [](const DispList &dl, const int sample, const int samples_num) {
    if (dl.nors == nullptr || sample < 0 || sample >= samples_num) {
      return float3(0.0f);
    }
    const float3 n(&dl.nors[size_t(sample) * 3]);
    const float len = math::length(n);
    return (std::isfinite(len) && len > 1.0e-6f) ? n / len : float3(0.0f);
  };

  int dst_vert = 0;
  int dst_edge = 0;
  int dst_poly = 0;
  int dst_loop = 0;
  /* Face ranges of surfaces whose sheet face points against the surface normal. */
  Vector<IndexRange> reversed_faces;
  for (const DispList &dl : *dispbase) {
    const bool is_smooth = (dl.rt & CU_SMOOTH) != 0;
    const int dl_first_poly = dst_poly;
    BLI_SCOPED_DEFER([&]() {
      if ((dl.rt & CU_NURB_FACE_REVERSED) && dst_poly > dl_first_poly) {
        reversed_faces.append(IndexRange::from_begin_end(dl_first_poly, dst_poly));
      }
    });

    if (dl.type == DL_SEGM) {
      const int startvert = dst_vert;
      a = dl.parts * dl.nr;
      const float *data = dl.verts;
      while (a--) {
        copy_v3_v3(positions[dst_vert], data);
        data += 3;
        dst_vert++;
      }

      for (a = 0; a < dl.parts; a++) {
        ofs = a * dl.nr;
        for (b = 1; b < dl.nr; b++) {
          edges[dst_edge][0] = startvert + ofs + b - 1;
          edges[dst_edge][1] = startvert + ofs + b;

          dst_edge++;
        }
      }
    }
    else if (dl.type == DL_POLY) {
      if (conv_polys) {
        const int startvert = dst_vert;
        a = dl.parts * dl.nr;
        const float *data = dl.verts;
        while (a--) {
          copy_v3_v3(positions[dst_vert], data);
          data += 3;
          dst_vert++;
        }

        for (a = 0; a < dl.parts; a++) {
          ofs = a * dl.nr;
          for (b = 0; b < dl.nr; b++) {
            edges[dst_edge][0] = startvert + ofs + b;
            if (b == dl.nr - 1) {
              edges[dst_edge][1] = startvert + ofs;
            }
            else {
              edges[dst_edge][1] = startvert + ofs + b + 1;
            }
            dst_edge++;
          }
        }
      }
    }
    else if (dl.type == DL_INDEX3) {
      const int startvert = dst_vert;
      a = dl.nr;
      const float *data = dl.verts;
      while (a--) {
        copy_v3_v3(positions[dst_vert], data);
        data += 3;
        dst_vert++;
      }

      const std::vector<int> weld = (dl.verts != nullptr && dl.nr > 0) ?
                                        displist_trim_weld_map(dl.verts, dl.uv_coords, dl.nr) :
                                        std::vector<int>();
      const float (*co)[3] = reinterpret_cast<const float (*)[3]>(dl.verts);
      a = dl.parts;
      const int *index = dl.index;
      if (index == nullptr) {
        a = 0;
      }
      while (a--) {
        const int src[3] = {index[0], index[2], index[1]};
        int uniq[3];
        if (welded_unique(weld, src, 3, uniq) != 3 || co == nullptr ||
            !welded_has_area(co, uniq, 3))
        {
          index += 3;
          continue;
        }
        int corner_of[3] = {uniq[0], uniq[1], uniq[2]};
        int uv_of[3] = {src[0], src[1], src[2]};
        /* Cut triangles sometimes come out opposite the surface. The displist
         * normal is dU×dV at the sample. Flip a face that disagrees with the
         * sum of those samples so a boundary triangle does not sit 180° from
         * its neighbor. */
        if (dl.nors != nullptr) {
          const float (*vn)[3] = reinterpret_cast<const float (*)[3]>(dl.nors);
          float ref[3] = {0.0f, 0.0f, 0.0f};
          for (int k = 0; k < 3; k++) {
            const int s = uv_of[k];
            if (s >= 0 && s < dl.nr) {
              ref[0] += vn[s][0];
              ref[1] += vn[s][1];
              ref[2] += vn[s][2];
            }
          }
          const float *p0 = co[corner_of[0]];
          const float *p1 = co[corner_of[1]];
          const float *p2 = co[corner_of[2]];
          const float e1[3] = {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
          const float e2[3] = {p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]};
          const float fn[3] = {e1[1] * e2[2] - e1[2] * e2[1],
                               e1[2] * e2[0] - e1[0] * e2[2],
                               e1[0] * e2[1] - e1[1] * e2[0]};
          const float agree = fn[0] * ref[0] + fn[1] * ref[1] + fn[2] * ref[2];
          const float ref_len2 = ref[0] * ref[0] + ref[1] * ref[1] + ref[2] * ref[2];
          if (ref_len2 > 1.0e-12f && agree < 0.0f) {
            std::swap(corner_of[1], corner_of[2]);
            std::swap(uv_of[1], uv_of[2]);
          }
        }
        corner_verts[dst_loop + 0] = startvert + corner_of[0];
        corner_verts[dst_loop + 1] = startvert + corner_of[1];
        corner_verts[dst_loop + 2] = startvert + corner_of[2];
        face_offsets[dst_poly] = dst_loop;
        material_indices.span[dst_poly] = dl.col;

        /* UV stays on the pre-weld sample so a seam corner keeps its own parameter. */
        if (dl.uv_coords) {
          for (int i = 0; i < 3; i++) {
            uv_map[dst_loop + i][0] = dl.uv_coords[uv_of[i] * 2 + 0];
            uv_map[dst_loop + i][1] = dl.uv_coords[uv_of[i] * 2 + 1];
          }
        }
        else {
          for (int i = 0; i < 3; i++) {
            uv_map[dst_loop + i][0] = uv_of[i] / float(std::max(dl.nr - 1, 1));
            uv_map[dst_loop + i][1] = 0.0f;
          }
        }

        /* Faces were flipped above to agree with dl.nors, so no sign fix here. */
        if (is_smooth) {
          for (int i = 0; i < 3; i++) {
            const float3 n = sample_normal(dl, uv_of[i], dl.nr);
            if (!math::is_zero(n)) {
              corner_normals[dst_loop + i] = n;
              has_corner_normals = true;
            }
          }
        }

        sharp_faces.span[dst_poly] = !is_smooth;
        if (sheet_nu_attr) {
          sheet_nu_attr.span[dst_poly] = (dl.flag & DL_SHEET_NU) ? dl.sheet_nu : -1;
          sheet_face_attr.span[dst_poly] = (dl.flag & DL_SHEET_NU) ? dl.sheet_face : 0;
        }
        dst_poly++;
        dst_loop += 3;
        index += 3;
      }
    }
    else if (dl.type == DL_SURF) {
      const int startvert = dst_vert;
      a = dl.parts * dl.nr;
      const float *data = dl.verts;
      while (a--) {
        copy_v3_v3(positions[dst_vert], data);
        data += 3;
        dst_vert++;
      }

      /* Same weld and triangle-fan rule as the counting pass. */
      const float (*co)[3] = reinterpret_cast<const float (*)[3]>(dl.verts);
      const std::vector<int> weld = displist_weld_map(dl.verts, dl.parts * dl.nr);
      auto quant = [](float f) -> long long {
        const double scale = 1e6; /* micrometer */
        return (long long)llround(f * scale);
      };
      auto face_key_n = [&](const int *idx, const int n) {
        std::array<std::array<long long, 3>, 4> pts{};
        for (int i = 0; i < n; i++) {
          const float *p = co[idx[i]];
          pts[i] = {quant(p[0]), quant(p[1]), quant(p[2])};
        }
        std::sort(pts.begin(), pts.begin() + n);
        std::string key;
        key.push_back(char(n));
        for (int i = 0; i < n; i++) {
          key.append(reinterpret_cast<const char *>(pts[i].data()), sizeof(long long) * 3);
        }
        return key;
      };
      std::unordered_set<std::string> seen;

      for (a = 0; a < dl.parts; a++) {

        if ((dl.flag & DL_CYCL_V) == 0 && a == dl.parts - 1) {
          break;
        }

        int p1, p2, p3, p4;
        if (dl.flag & DL_CYCL_U) {    /* p2 -> p1 -> */
          p1 = startvert + dl.nr * a; /* p4 -> p3 -> */
          p2 = p1 + dl.nr - 1;        /* -----> next row */
          p3 = p1 + dl.nr;
          p4 = p2 + dl.nr;
          b = 0;
        }
        else {
          p2 = startvert + dl.nr * a;
          p1 = p2 + 1;
          p4 = p2 + dl.nr;
          p3 = p1 + dl.nr;
          b = 1;
        }
        if ((dl.flag & DL_CYCL_V) && a == dl.parts - 1) {
          p3 -= dl.parts * dl.nr;
          p4 -= dl.parts * dl.nr;
        }

        for (; b < dl.nr; b++) {
          const int src[4] = {p2 - startvert, p1 - startvert, p3 - startvert, p4 - startvert};
          int uniq[4];
          int orig[4];
          const int nuniq = welded_unique(weld, src, 4, uniq, orig);
          if (nuniq >= 3 && welded_has_area(co, uniq, nuniq) &&
              seen.insert(face_key_n(uniq, nuniq)).second)
          {
            for (int i = 0; i < nuniq; i++) {
              corner_verts[dst_loop + i] = startvert + uniq[i];
            }
            face_offsets[dst_poly] = dst_loop;
            material_indices.span[dst_poly] = dl.col;

            int orco_sizeu = dl.nr - 1;
            int orco_sizev = dl.parts - 1;

            /* exception as handled in convertblender.c too */
            if (dl.flag & DL_CYCL_U) {
              orco_sizeu++;
              if (dl.flag & DL_CYCL_V) {
                orco_sizev++;
              }
            }
            else if (dl.flag & DL_CYCL_V) {
              orco_sizev++;
            }
            orco_sizeu = std::max(orco_sizeu, 1);
            orco_sizev = std::max(orco_sizev, 1);

            for (int i = 0; i < nuniq; i++) {
              /* UV from the pre-weld sample. Welding would pull a seam corner to u=0. */
              const int sample = orig[i];
              const int row = sample / dl.nr;
              const int column = sample % dl.nr;
              float2 uv = dl.uv_coords ?
                              float2(dl.uv_coords[sample * 2 + 1], dl.uv_coords[sample * 2]) :
                              float2(row / float(orco_sizev), column / float(orco_sizeu));

              /* Only unwrap corners of cells crossing a periodic seam. Open boundaries must
               * retain zero. Use source indices so welded pole triangles follow the same rule. */
              if ((dl.flag & DL_CYCL_V) && a == dl.parts - 1 && row == 0) {
                uv.x += 1.0f;
              }
              if ((dl.flag & DL_CYCL_U) && b == 0 && column == 0) {
                uv.y += 1.0f;
              }
              uv_map[dst_loop + i] = uv;
            }

            if (is_smooth && dl.nors != nullptr) {
              /* The grid winding is fixed, dU x dV may point either way. Orient the
               * samples to the face so the custom normal never faces backwards. */
              float3 face_no(0.0f);
              float3 ref(0.0f);
              for (int i = 0; i < nuniq; i++) {
                const float3 &pa = positions[startvert + uniq[i]];
                const float3 &pb = positions[startvert + uniq[(i + 1) % nuniq]];
                face_no += math::cross(pa, pb);
                ref += sample_normal(dl, orig[i], dl.parts * dl.nr);
              }
              const float sign = math::dot(face_no, ref) < 0.0f ? -1.0f : 1.0f;
              for (int i = 0; i < nuniq; i++) {
                const float3 n = sample_normal(dl, orig[i], dl.parts * dl.nr);
                if (!math::is_zero(n)) {
                  corner_normals[dst_loop + i] = n * sign;
                  has_corner_normals = true;
                }
              }
            }

            sharp_faces.span[dst_poly] = !is_smooth;
            if (sheet_nu_attr) {
              sheet_nu_attr.span[dst_poly] = (dl.flag & DL_SHEET_NU) ? dl.sheet_nu : -1;
              sheet_face_attr.span[dst_poly] = (dl.flag & DL_SHEET_NU) ? dl.sheet_face : 0;
              sheet_grid_uv.span[dst_poly] = (dl.flag & DL_SHEET_NU) != 0;
            }
            dst_poly++;
            dst_loop += nuniq;
          }

          p4 = p3;
          p3++;
          p2 = p1;
          p1++;
        }
      }
    }
  }

  /* A sheet face that points against its surface: turn its triangles around. The
   * first corner stays, the rest run backwards, and the exact normals turn with them. */
  for (const IndexRange range : reversed_faces) {
    for (const int f : range) {
      const int begin = face_offsets[f];
      const int end = (f + 1 < faces_num) ? face_offsets[f + 1] : totloop;
      std::reverse(corner_verts.begin() + begin + 1, corner_verts.begin() + end);
      std::reverse(uv_map.begin() + begin + 1, uv_map.begin() + end);
      std::reverse(corner_normals.begin() + begin + 1, corner_normals.begin() + end);
      for (int c = begin; c < end; c++) {
        corner_normals[c] = -corner_normals[c];
      }
    }
  }

  if (faces_num) {
    mesh_calc_edges(*mesh, true, false);
  }

  material_indices.finish();
  sharp_faces.finish();
  uv_attribute.finish();
  if (sheet_nu_attr) {
    sheet_nu_attr.finish();
    sheet_face_attr.finish();
    sheet_grid_uv.finish();
  }

  Mesh *result = mesh_drop_unreferenced_verts(mesh);
  /* Dropping verts keeps face and corner order, so corner_normals still lines up. The
   * seam weld rebuilds the corners and carries the normals along. */
  const int corners_before = result->corners_num;
  result = mesh_weld_sheet_seams(cu, result, corner_normals);
  if (has_corner_normals && corners_before == totloop &&
      result->corners_num == int(corner_normals.size()))
  {
    mesh_set_custom_normals_normalized(*result, corner_normals);
  }
  return result;
}

/**
 * Copy evaluated texture space from curve to mesh.
 *
 * \note We disable auto texture space feature since that will cause texture space to evaluate
 * differently for curve and mesh, since curves use control points and handles to calculate the
 * bounding box, and mesh uses the tessellated curve.
 */
static void mesh_copy_texture_space_from_curve_type(const Curve *cu, Mesh *mesh)
{
  mesh->texspace_flag = eMesh_TexSpaceFlag(cu->texspace_flag & ~CU_TEXSPACE_FLAG_AUTO);
  copy_v3_v3(mesh->texspace_location, cu->texspace_location);
  copy_v3_v3(mesh->texspace_size, cu->texspace_size);
  BKE_mesh_texspace_calc(mesh);
}

Mesh *BKE_mesh_new_nomain_from_curve_displist(const Object *ob,
                                              const ListBaseT<DispList> *dispbase)
{
  const Curve *cu = id_cast<const Curve *>(ob->data);

  Mesh *mesh = mesh_nurbs_displist_to_mesh(cu, dispbase);
  mesh_copy_texture_space_from_curve_type(cu, mesh);
  mesh->mat = MEM_dupalloc(cu->mat);
  mesh->totcol = cu->totcol;

  return mesh;
}

Mesh *BKE_mesh_new_nomain_from_curve(const Object *ob)
{
  ListBaseT<DispList> disp = {nullptr, nullptr};

  if (ob->runtime->curve_cache) {
    disp = ob->runtime->curve_cache->disp;
  }

  return BKE_mesh_new_nomain_from_curve_displist(ob, &disp);
}

struct EdgeLink {
  EdgeLink *next, *prev;
  const void *edge;
};

struct VertLink {
  Link *next, *prev;
  uint index;
};

static void prependPolyLineVert(ListBaseT<VertLink> *lb, uint index)
{
  VertLink *vl = MEM_new_zeroed<VertLink>("VertLink");
  vl->index = index;
  BLI_addhead(lb, vl);
}

static void appendPolyLineVert(ListBaseT<VertLink> *lb, uint index)
{
  VertLink *vl = MEM_new_zeroed<VertLink>("VertLink");
  vl->index = index;
  BLI_addtail(lb, vl);
}

void BKE_mesh_to_curve_nurblist(const Mesh *mesh,
                                ListBaseT<Nurb> *nurblist,
                                const int edge_users_test)
{
  const Span<float3> positions = mesh->vert_positions();
  const Span<int2> mesh_edges = mesh->edges();
  const OffsetIndices polys = mesh->faces();
  const Span<int> corner_edges = mesh->corner_edges();

  /* only to detect edge polylines */
  int *edge_users;

  ListBaseT<EdgeLink> edges = {nullptr, nullptr};

  /* get boundary edges */
  edge_users = MEM_new_array_zeroed<int>(mesh_edges.size(), __func__);
  for (const int i : polys.index_range()) {
    for (const int edge : corner_edges.slice(polys[i])) {
      edge_users[edge]++;
    }
  }

  /* create edges from all faces (so as to find edges not in any faces) */
  for (const int i : mesh_edges.index_range()) {
    if (edge_users[i] == edge_users_test) {
      EdgeLink *edl = MEM_new_zeroed<EdgeLink>("EdgeLink");
      edl->edge = &mesh_edges[i];

      BLI_addtail(&edges, edl);
    }
  }
  MEM_delete(edge_users);

  if (edges.first()) {
    while (edges.first()) {
      /* each iteration find a polyline and add this as a nurbs poly spline */

      ListBaseT<VertLink> polyline = {nullptr, nullptr}; /* store a list of VertLink's */
      bool closed = false;
      int faces_num = 0;
      int2 &edge_current = *static_cast<int2 *>(const_cast<void *>((edges.last())->edge));
      uint startVert = edge_current[0];
      uint endVert = edge_current[1];
      bool ok = true;

      appendPolyLineVert(&polyline, startVert);
      faces_num++;
      appendPolyLineVert(&polyline, endVert);
      faces_num++;
      BLI_freelinkN(&edges, edges.last());

      while (ok) { /* while connected edges are found... */
        EdgeLink *edl = edges.last();
        ok = false;
        while (edl) {
          EdgeLink *edl_prev = edl->prev;

          const int2 &edge = *static_cast<int2 *>(const_cast<void *>(edl->edge));

          if (edge[0] == endVert) {
            endVert = edge[1];
            appendPolyLineVert(&polyline, endVert);
            faces_num++;
            BLI_freelinkN(&edges, edl);
            ok = true;
          }
          else if (edge[1] == endVert) {
            endVert = edge[0];
            appendPolyLineVert(&polyline, endVert);
            faces_num++;
            BLI_freelinkN(&edges, edl);
            ok = true;
          }
          else if (edge[0] == startVert) {
            startVert = edge[1];
            prependPolyLineVert(&polyline, startVert);
            faces_num++;
            BLI_freelinkN(&edges, edl);
            ok = true;
          }
          else if (edge[1] == startVert) {
            startVert = edge[0];
            prependPolyLineVert(&polyline, startVert);
            faces_num++;
            BLI_freelinkN(&edges, edl);
            ok = true;
          }

          edl = edl_prev;
        }
      }

      /* Now we have a polyline, make into a curve */
      if (startVert == endVert) {
        BLI_freelinkN(&polyline, polyline.last());
        faces_num--;
        closed = true;
      }

      /* --- nurbs --- */
      {
        Nurb *nu;
        BPoint *bp;
        VertLink *vl;

        /* create new 'nurb' within the curve */
        nu = MEM_new<Nurb>(__func__);

        nu->pntsu = faces_num;
        nu->pntsv = 1;
        nu->orderu = 4;
        nu->flagu = CU_NURB_ENDPOINT | (closed ? CU_NURB_CYCLIC : eNurbKnotFlag{}); /* endpoint */
        nu->resolu = 12;

        nu->bp = MEM_new_array_zeroed<BPoint>(faces_num, "bpoints");

        /* add points */
        vl = polyline.first();
        int i;
        for (i = 0, bp = nu->bp; i < faces_num;
             i++, bp++, vl = reinterpret_cast<VertLink *>(vl->next))
        {
          copy_v3_v3(bp->vec, positions[vl->index]);
          bp->f1 = SELECT;
          bp->radius = bp->weight = 1.0;
        }
        polyline.free_no_destruct();

        /* add nurb to curve */
        BLI_addtail(nurblist, nu);
      }
      /* --- done with nurbs --- */
    }
  }
}

void BKE_mesh_to_curve(Main *bmain, Depsgraph *depsgraph, Scene * /*scene*/, Object *ob)
{
  const Object *ob_eval = DEG_get_evaluated(depsgraph, ob);
  if (!ob_eval) {
    return;
  }
  Mesh *mesh_eval = BKE_object_get_evaluated_mesh(ob_eval);
  if (!mesh_eval) {
    return;
  }
  BKE_mesh_wrapper_ensure_mdata(mesh_eval);

  ListBaseT<Nurb> nurblist = {nullptr, nullptr};

  BKE_mesh_to_curve_nurblist(mesh_eval, &nurblist, 0);
  BKE_mesh_to_curve_nurblist(mesh_eval, &nurblist, 1);

  if (nurblist.first()) {
    Curve *cu = BKE_curve_add(bmain, ob->id.name + 2, OB_CURVES_LEGACY);
    cu->flag |= CU_3D;

    cu->nurb = nurblist;

    id_us_min(&(id_cast<Mesh *>(ob->data))->id);
    ob->data = id_cast<ID *>(cu);
    ob->type = OB_CURVES_LEGACY;

    BKE_object_free_derived_caches(ob);
  }
}

void BKE_mesh_to_pointcloud(Main *bmain, Depsgraph *depsgraph, Scene * /*scene*/, Object *ob)
{
  using namespace blender::bke;
  BLI_assert(ob->type == OB_MESH);
  const Object *ob_eval = DEG_get_evaluated(depsgraph, ob);
  if (!ob_eval) {
    return;
  }
  Mesh *mesh_eval = BKE_object_get_evaluated_mesh(ob_eval);
  if (!mesh_eval) {
    return;
  }

  BKE_mesh_wrapper_ensure_mdata(mesh_eval);
  PointCloud *pointcloud = BKE_pointcloud_add(bmain, ob->id.name + 2);
  pointcloud->totpoint = mesh_eval->verts_num;

  const AttributeAccessor src_attributes = mesh_eval->attributes();
  MutableAttributeAccessor dst_attributes = pointcloud->attributes_for_write();
  copy_attributes(src_attributes,
                  AttrDomain::Point,
                  AttrDomain::Point,
                  attribute_filter_from_skip_ref({".select_vert", ".select_edge", ".select_poly"}),
                  dst_attributes);

  if (const GAttributeReader src = src_attributes.lookup(".select_vert")) {
    const AttrType type = cpp_type_to_attribute_type(src.varray.type());
    if (src.sharing_info && src.varray.is_span()) {
      const bke::AttributeInitShared init(src.varray.get_internal_span().data(),
                                          *src.sharing_info);
      dst_attributes.add(".selection", AttrDomain::Point, type, init);
    }
    else {
      dst_attributes.add(".selection", AttrDomain::Point, type, AttributeInitVArray(src.varray));
    }
  }

  BKE_id_materials_copy(bmain, ob->data, id_cast<ID *>(pointcloud));

  id_us_min(&(id_cast<Mesh *>(ob->data))->id);
  ob->data = id_cast<ID *>(pointcloud);
  ob->type = OB_POINTCLOUD;

  BKE_object_free_derived_caches(ob);
}

void BKE_pointcloud_to_mesh(Main *bmain, Depsgraph *depsgraph, Scene * /*scene*/, Object *ob)
{
  using namespace blender::bke;
  BLI_assert(ob->type == OB_POINTCLOUD);

  const Object *ob_eval = DEG_get_evaluated(depsgraph, ob);
  const GeometrySet geometry = object_get_evaluated_geometry_set(*ob_eval);

  Mesh *mesh = BKE_mesh_add(bmain, ob->id.name + 2);
  if (const PointCloud *points = geometry.get_pointcloud()) {
    mesh->verts_num = points->totpoint;
    const AttributeAccessor src_attributes = points->attributes();
    MutableAttributeAccessor dst_attributes = mesh->attributes_for_write();
    copy_attributes(src_attributes,
                    AttrDomain::Point,
                    AttrDomain::Point,
                    attribute_filter_from_skip_ref({".selection"}),
                    dst_attributes);

    if (const GAttributeReader src = src_attributes.lookup(".selection")) {
      const AttrType type = cpp_type_to_attribute_type(src.varray.type());
      if (src.sharing_info && src.varray.is_span()) {
        const bke::AttributeInitShared init(src.varray.get_internal_span().data(),
                                            *src.sharing_info);
        dst_attributes.add(".select_vert", AttrDomain::Point, type, init);
      }
      else {
        const AttributeInitVArray init(src.varray);
        dst_attributes.add(".select_vert", AttrDomain::Point, type, init);
      }
    }
  }

  BKE_id_materials_copy(bmain, ob->data, id_cast<ID *>(mesh));

  id_us_min(&(id_cast<PointCloud *>(ob->data))->id);
  ob->data = id_cast<ID *>(mesh);
  ob->type = OB_MESH;

  bke::mesh_ensure_active_uv_map(*mesh);

  BKE_object_free_derived_caches(ob);
}

/* Create a temporary object to be used for nurbs-to-mesh conversion. */
static Object *object_for_curve_to_mesh_create(const Object *object)
{
  const Curve *curve = id_cast<const Curve *>(object->data);

  /* Create a temporary object which can be evaluated and modified by generic
   * curve evaluation (hence the #LIB_ID_COPY_SET_COPIED_ON_WRITE flag). */
  Object *temp_object = id_cast<Object *>(BKE_id_copy_ex(
      nullptr, &object->id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_SET_COPIED_ON_WRITE));

  /* Remove all modifiers, since we don't want them to be applied. */
  BKE_object_free_modifiers(temp_object, LIB_ID_CREATE_NO_USER_REFCOUNT);

  /* Need to create copy of curve itself as well, since it will be changed by the curve evaluation
   * process. NOTE: Copies the data, but not the shape-keys. */
  temp_object->data = BKE_id_copy_ex(nullptr,
                                     static_cast<const ID *>(object->data),
                                     nullptr,
                                     LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_SET_COPIED_ON_WRITE);
  Curve *temp_curve = id_cast<Curve *>(temp_object->data);

  /* Make sure texture space is calculated for a copy of curve, it will be used for the final
   * result. */
  BKE_curve_texspace_calc(temp_curve);

  /* Temporarily set edit so we get updates from edit mode, but also because for text data-blocks
   * copying it while in edit mode gives invalid data structures. */
  temp_curve->editfont = curve->editfont;
  temp_curve->editnurb = curve->editnurb;

  return temp_object;
}

static void object_for_curve_to_mesh_free(Object *temp_object)
{
  /* Clear edit mode pointers that were explicitly copied to the temporary curve. */
  ID *final_object_data = temp_object->data;
  if (GS(final_object_data->name) == ID_CU_LEGACY) {
    Curve &curve = *reinterpret_cast<Curve *>(final_object_data);
    curve.editfont = nullptr;
    curve.editnurb = nullptr;
  }

  /* Only free the final object data if it is *not* stored in the #data_eval field. This is still
   * necessary because #temp_object's data could be replaced by a #Curve data-block that isn't also
   * assigned to #data_eval. */
  const bool object_data_stored_in_data_eval = final_object_data ==
                                               temp_object->runtime->data_eval;

  BKE_id_free(nullptr, temp_object);
  if (!object_data_stored_in_data_eval) {
    BKE_id_free(nullptr, final_object_data);
  }
}

/**
 * Populate `object->runtime->curve_cache` which is then used to create the mesh.
 */
static void curve_to_mesh_eval_ensure(Object &object)
{
  BLI_assert(GS(object.data->name) == ID_CU_LEGACY);
  Curve &curve = *id_cast<Curve *>(object.data);
  /* Clear all modifiers for the bevel object.
   *
   * This is because they can not be reliably evaluated for an original object (at least because
   * the state of dependencies is not know).
   *
   * So we create temporary copy of the object which will use same data as the original bevel, but
   * will have no modifiers. */
  Object bevel_object = dna::shallow_zero_initialize();
  bke::ObjectRuntime bevel_runtime;
  if (curve.bevobj != nullptr) {
    bevel_object = dna::shallow_copy(*curve.bevobj);
    bevel_runtime = *curve.bevobj->runtime;
    bevel_object.runtime = &bevel_runtime;

    bevel_object.modifiers.clear_no_delete();
    BKE_object_runtime_reset(&bevel_object);
    curve.bevobj = &bevel_object;
  }

  /* Same thing for taper. */
  Object taper_object = dna::shallow_zero_initialize();
  bke::ObjectRuntime taper_runtime;
  if (curve.taperobj != nullptr) {
    taper_object = dna::shallow_copy(*curve.taperobj);
    taper_runtime = *curve.taperobj->runtime;
    taper_object.runtime = &taper_runtime;

    taper_object.modifiers.clear_no_delete();
    BKE_object_runtime_reset(&taper_object);
    curve.taperobj = &taper_object;
  }

  /* NOTE: We don't have dependency graph or scene here, so we pass nullptr. This is all fine since
   * they are only used for modifier stack, which we have explicitly disabled for all objects.
   *
   * TODO(sergey): This is a very fragile logic, but proper solution requires re-writing quite a
   * bit of internal functions (#BKE_mesh_nomain_to_mesh) and also Mesh From Curve operator.
   * Brecht says hold off with that. */
  BKE_displist_make_curveTypes(nullptr, nullptr, &object, true);

  if (bevel_object.runtime) {
    BKE_object_runtime_free_data(&bevel_object);
  }
  if (taper_object.runtime) {
    BKE_object_runtime_free_data(&taper_object);
  }
}

static const Curves *get_evaluated_curves_from_object(const Object *object)
{
  if (bke::GeometrySet *geometry_set_eval = object->runtime->geometry_set_eval) {
    return geometry_set_eval->get_curves();
  }
  return nullptr;
}

static Mesh *mesh_new_from_evaluated_curve_type_object(const Object *evaluated_object)
{
  if (const Mesh *mesh = BKE_object_get_evaluated_mesh(evaluated_object)) {
    return BKE_mesh_copy_for_eval(*mesh);
  }
  if (const Curves *curves = get_evaluated_curves_from_object(evaluated_object)) {
    return bke::curve_to_wire_mesh(curves->geometry.wrap());
  }
  return nullptr;
}

static Mesh *mesh_new_from_curve_type_object(const Object *object)
{
  /* If the object is evaluated, it should either have an evaluated mesh or curve data already.
   * The mesh can be duplicated, or the curve converted to wire mesh edges. */
  if (DEG_is_evaluated(object)) {
    return mesh_new_from_evaluated_curve_type_object(object);
  }

  /* Otherwise, create a temporary "fake" evaluated object and try again. This might have
   * different results, since in order to avoid having adverse affects to other original objects,
   * modifiers are cleared. An alternative would be to create a temporary depsgraph only for this
   * object and its dependencies. */
  Object *temp_object = object_for_curve_to_mesh_create(object);
  ID *temp_data = temp_object->data;
  curve_to_mesh_eval_ensure(*temp_object);

  /* If evaluating the curve replaced object data with different data, free the original data. */
  if (temp_data != temp_object->data) {
    if (GS(temp_data->name) == ID_CU_LEGACY) {
      /* Clear edit mode pointers that were explicitly copied to the temporary curve. */
      Curve *curve = reinterpret_cast<Curve *>(temp_data);
      curve->editfont = nullptr;
      curve->editnurb = nullptr;
    }
    BKE_id_free(nullptr, temp_data);
  }

  Mesh *mesh = mesh_new_from_evaluated_curve_type_object(temp_object);

  object_for_curve_to_mesh_free(temp_object);

  return mesh;
}

static Mesh *mesh_new_from_mball_object(Object *object)
{
  /* NOTE: We can only create mesh for a polygonized meta ball. This figures out all original meta
   * balls and all evaluated child meta balls (since polygonization is only stored in the mother
   * ball).
   *
   * Create empty mesh so script-authors don't run into None objects. */
  if (!DEG_is_evaluated(object)) {
    return BKE_id_new_nomain<Mesh>((object->data)->name + 2);
  }

  const Mesh *mesh_eval = BKE_object_get_evaluated_mesh(object);
  if (mesh_eval == nullptr) {
    return BKE_id_new_nomain<Mesh>((object->data)->name + 2);
  }

  return BKE_mesh_copy_for_eval(*mesh_eval);
}

static Mesh *mesh_new_from_mesh(Object *object, const Mesh *mesh, const bool ensure_subdivision)
{
  /* While we could copy this into the new mesh,
   * add the data to 'mesh' so future calls to this function don't need to re-convert the data. */
  if (mesh->runtime->wrapper_type == ME_WRAPPER_TYPE_BMESH) {
    BKE_mesh_wrapper_ensure_mdata(const_cast<Mesh *>(mesh));
  }
  else if (ensure_subdivision) {
    mesh = BKE_mesh_wrapper_ensure_subdivision(const_cast<Mesh *>(mesh));
  }

  Mesh *mesh_result = id_cast<Mesh *>(BKE_id_copy_ex(
      nullptr, &mesh->id, nullptr, LIB_ID_CREATE_NO_MAIN | LIB_ID_CREATE_NO_USER_REFCOUNT));
  /* NOTE: Materials should already be copied. */
  /* Copy original mesh name. This is because edit meshes might not have one properly set name. */
  STRNCPY(mesh_result->id.name, object->data->name);
  return mesh_result;
}

static Mesh *mesh_new_from_mesh_object_with_layers(Depsgraph *depsgraph,
                                                   Object *object,
                                                   const bool preserve_origindex,
                                                   const bool ensure_subdivision)
{
  if (DEG_is_original(object)) {
    return mesh_new_from_mesh(object, id_cast<Mesh *>(object->data), ensure_subdivision);
  }

  if (depsgraph == nullptr) {
    return nullptr;
  }

  Object object_for_eval = dna::shallow_copy(*object);
  bke::ObjectRuntime runtime = *object->runtime;
  object_for_eval.runtime = &runtime;

  if (object_for_eval.runtime->data_orig != nullptr) {
    object_for_eval.data = object_for_eval.runtime->data_orig;
  }

  Scene *scene = DEG_get_evaluated_scene(depsgraph);
  CustomData_MeshMasks mask = CD_MASK_MESH;
  if (preserve_origindex) {
    mask.vmask |= CD_MASK_ORIGINDEX;
    mask.emask |= CD_MASK_ORIGINDEX;
    mask.lmask |= CD_MASK_ORIGINDEX;
    mask.pmask |= CD_MASK_ORIGINDEX;
  }

  Mesh *result = bke::mesh_create_eval_final(depsgraph, scene, &object_for_eval, &mask);

  if (ensure_subdivision) {
    /* Returns a borrowed reference which is still owned by `result`.
     * Steal the reference from `result` which can then be freed. */
    Mesh *result_maybe_subdiv = BKE_mesh_wrapper_ensure_subdivision(result);
    if (result != result_maybe_subdiv) {
      /* Expected, but assert this is the case. */
      BLI_assert(result->runtime->mesh_eval == result_maybe_subdiv);
      if (result->runtime->mesh_eval == result_maybe_subdiv) {
        result->runtime->mesh_eval = nullptr;
        BKE_id_free(nullptr, result);
        result = result_maybe_subdiv;
        /* Don't inherit shape keys, they are not valid anymore.
         * See #mesh_build_data for why they are on the subdiv wrapper at all. */
        result->key = nullptr;
      }
    }
  }

  return result;
}

static Mesh *mesh_new_from_mesh_object(Depsgraph *depsgraph,
                                       Object *object,
                                       const bool preserve_all_data_layers,
                                       const bool preserve_origindex,
                                       const bool use_subdivision)
{
  /* This function tries to reevaluate the object from the original data. If the original object
   * was not a mesh object, this won't work because it uses mesh object evaluation which assumes
   * the type of the original object data. */
  if (!(object->runtime->data_orig && GS(object->runtime->data_orig->name) != ID_ME) &&
      (preserve_all_data_layers || preserve_origindex))
  {
    return mesh_new_from_mesh_object_with_layers(
        depsgraph, object, preserve_origindex, use_subdivision);
  }
  const Mesh *mesh_input = id_cast<const Mesh *>(object->data);
  /* If we are in edit mode, use evaluated mesh from edit structure, matching to what
   * viewport is using for visualization. */
  if (mesh_input->runtime->edit_mesh != nullptr) {
    if (const Mesh *editmesh_eval_final = BKE_object_get_editmesh_eval_final(object)) {
      mesh_input = editmesh_eval_final;
    }
  }
  return mesh_new_from_mesh(object, mesh_input, use_subdivision);
}

Mesh *BKE_mesh_new_from_object(Depsgraph *depsgraph,
                               Object *object,
                               const bool preserve_all_data_layers,
                               const bool preserve_origindex,
                               const bool ensure_subdivision)
{
  Mesh *new_mesh = nullptr;
  switch (object->type) {
    case OB_FONT:
    case OB_CURVES_LEGACY:
    case OB_SURF:
      new_mesh = mesh_new_from_curve_type_object(object);
      break;
    case OB_MBALL:
      new_mesh = mesh_new_from_mball_object(object);
      break;
    case OB_ANALYTIC:
      /* Display mesh lives in the evaluated geometry set, same as a metaball. */
      new_mesh = mesh_new_from_mball_object(object);
      break;
    case OB_MESH:
      new_mesh = mesh_new_from_mesh_object(
          depsgraph, object, preserve_all_data_layers, preserve_origindex, ensure_subdivision);
      break;
    default:
      /* Object does not have geometry data. */
      return nullptr;
  }
  if (new_mesh == nullptr) {
    /* Happens in special cases like request of mesh for non-mother meta ball. */
    return nullptr;
  }

  /* The result must have 0 users, since it's just a mesh which is free-dangling data-block.
   * All the conversion functions are supposed to ensure mesh is not counted. */
  BLI_assert(new_mesh->id.us == 0);

  /* It is possible that mesh came from modifier stack evaluation, which preserves edit_mesh
   * pointer (which allows draw manager to access edit mesh when drawing). Normally this does
   * not cause ownership problems because evaluated object runtime is keeping track of the real
   * ownership.
   *
   * Here we are constructing a mesh which is supposed to be independent, which means no shared
   * ownership is allowed, so we make sure edit mesh is reset to nullptr (which is similar to as if
   * one duplicates the objects and applies all the modifiers). */
  new_mesh->runtime->edit_mesh = nullptr;

  /* Object slots overriding material. */
  if (new_mesh->mat != nullptr && object->matbits != nullptr) {
    const bool is_evaluated = DEG_is_evaluated(object);
    const int slots_num = math::min<int>(new_mesh->totcol, object->totcol);
    for (int i = 0; i < slots_num; i++) {
      if (object->matbits[i]) {
        new_mesh->mat[i] = is_evaluated ? BKE_object_material_get_eval(object, i + 1) :
                                          BKE_object_material_get(object, i + 1);
      }
    }
  }

  return new_mesh;
}

static int foreach_libblock_make_original_callback(LibraryIDLinkCallbackData *cb_data)
{
  ID **id_p = cb_data->id_pointer;
  if (*id_p == nullptr) {
    return IDWALK_RET_NOP;
  }
  *id_p = DEG_get_original(*id_p);

  return IDWALK_RET_NOP;
}

static int foreach_libblock_make_usercounts_callback(LibraryIDLinkCallbackData *cb_data)
{
  ID **id_p = cb_data->id_pointer;
  if (*id_p == nullptr) {
    return IDWALK_RET_NOP;
  }

  const LibraryForeachIDCallbackFlag cb_flag = cb_data->cb_flag;
  if (cb_flag & IDWALK_CB_USER) {
    id_us_plus(*id_p);
  }
  else if (cb_flag & IDWALK_CB_USER_ONE) {
    /* NOTE: in that context, that one should not be needed (since there should be at least already
     * one USER_ONE user of that ID), but better be consistent. */
    id_us_ensure_real(*id_p);
  }
  return IDWALK_RET_NOP;
}

Mesh *BKE_mesh_new_from_object_to_bmain(Main *bmain,
                                        Depsgraph *depsgraph,
                                        Object *object,
                                        bool preserve_all_data_layers)
{
  BLI_assert(ELEM(object->type, OB_FONT, OB_CURVES_LEGACY, OB_SURF, OB_MBALL, OB_MESH));

  Mesh *mesh = BKE_mesh_new_from_object(depsgraph, object, preserve_all_data_layers, false, true);
  if (mesh == nullptr) {
    /* Unable to convert the object to a mesh, return an empty one. */
    Mesh *mesh_in_bmain = BKE_mesh_add(bmain, (object->data)->name + 2);
    id_us_min(&mesh_in_bmain->id);
    return mesh_in_bmain;
  }

  /* Make sure mesh only points to original data-blocks. Also increase user count of materials and
   * other possibly referenced data-blocks.
   *
   * Changing to original data-blocks is required to have bmain in a consistent state, where
   * everything is only allowed to reference original data-blocks.
   *
   * Note that user-count updates have to be done *after* the mesh has been transferred to Main
   * database (since doing reference-counting on non-Main IDs is forbidden). */
  BKE_library_foreach_ID_link(
      nullptr, &mesh->id, foreach_libblock_make_original_callback, nullptr, IDWALK_NOP);

  /* Add the mesh to 'bmain'. We do it in a bit longer way since there is no simple and clear way
   * of adding existing data-blocks to the 'bmain'. So we create new empty mesh (which guarantees
   * all the naming and order and flags) and move the temporary mesh in place there. */
  Mesh *mesh_in_bmain = BKE_mesh_add(bmain, mesh->id.name + 2);

  /* NOTE: BKE_mesh_nomain_to_mesh() does not copy materials and instead preserves them in the
   * destination mesh. So we "steal" materials before calling it.
   *
   * TODO(sergey): We really ought to have a function which gets an ID and accepts it into #Main.
   */
  mesh_in_bmain->mat = mesh->mat;
  mesh_in_bmain->totcol = mesh->totcol;
  mesh->mat = nullptr;

  BKE_mesh_nomain_to_mesh(mesh, mesh_in_bmain, nullptr);

  /* Anonymous attributes shouldn't exist on original data. */
  mesh_in_bmain->attributes_for_write().remove_anonymous();

  /* User-count is required because so far mesh was in a limbo, where library management does
   * not perform any user management (i.e. copy of a mesh will not increase users of materials). */
  BKE_library_foreach_ID_link(
      nullptr, &mesh_in_bmain->id, foreach_libblock_make_usercounts_callback, nullptr, IDWALK_NOP);

  /* Make sure user count from BKE_mesh_add() is the one we expect here and bring it down to 0. */
  BLI_assert(mesh_in_bmain->id.us == 1);
  id_us_min(&mesh_in_bmain->id);

  return mesh_in_bmain;
}

static void copy_loose_vert_hint(const Mesh &src, Mesh &dst)
{
  const auto &src_cache = src.runtime->loose_verts_cache;
  if (src_cache.is_cached() && src_cache.data().mask.is_empty()) {
    dst.tag_loose_verts_none();
  }
}

static void copy_loose_edge_hint(const Mesh &src, Mesh &dst)
{
  const auto &src_cache = src.runtime->loose_edges_cache;
  if (src_cache.is_cached() && src_cache.data().mask.is_empty()) {
    dst.tag_loose_edges_none();
  }
}

static void copy_overlapping_hint(const Mesh &src, Mesh &dst)
{
  if (src.no_overlapping_topology()) {
    dst.tag_overlapping_none();
  }
}

static KeyBlock *keyblock_ensure_from_uid(Key &key, const int uid, const StringRefNull name)
{
  if (KeyBlock *kb = BKE_keyblock_find_uid(&key, uid)) {
    return kb;
  }
  KeyBlock *kb = BKE_keyblock_add(&key, name.c_str());
  kb->uid = uid;
  return kb;
}

static int find_object_active_key_uid(const Key &key, const Object &object)
{
  const int active_kb_index = object.shapenr - 1;
  const KeyBlock *kb = static_cast<const KeyBlock *>(BLI_findlink(&key.block, active_kb_index));
  if (!kb) {
    CLOG_ERROR(&LOG, "Could not find object's active shapekey %d", active_kb_index);
    return -1;
  }
  return kb->uid;
}

static void move_shapekey_layers_to_keyblocks(const Mesh &mesh,
                                              const CustomData &custom_data,
                                              Key &key_dst,
                                              const int actshape_uid)
{
  using namespace blender::bke;
  for (const int i : IndexRange(CustomData_number_of_layers(&custom_data, CD_SHAPEKEY))) {
    const int layer_index = CustomData_get_layer_index_n(&custom_data, CD_SHAPEKEY, i);
    const CustomDataLayer &layer = custom_data.layers[layer_index];

    KeyBlock *kb = keyblock_ensure_from_uid(key_dst, layer.uid, layer.name);
    MEM_delete(static_cast<float3 *>(kb->data));

    kb->totelem = mesh.verts_num;
    kb->data = MEM_new_array_uninitialized<float3>(size_t(kb->totelem), __func__);
    MutableSpan<float3> kb_coords(static_cast<float3 *>(kb->data), kb->totelem);
    if (kb->uid == actshape_uid) {
      mesh.attributes().lookup<float3>("position").varray.materialize(kb_coords);
    }
    else {
      kb_coords.copy_from({static_cast<const float3 *>(layer.data), mesh.verts_num});
    }
  }

  for (KeyBlock &kb : key_dst.block) {
    if (kb.totelem != mesh.verts_num) {
      MEM_delete(static_cast<float3 *>(kb.data));
      kb.totelem = mesh.verts_num;
      kb.data = MEM_new_array_zeroed<float3>(kb.totelem, __func__);
      CLOG_ERROR(&LOG, "Data for shape key '%s' on mesh missing from evaluated mesh ", kb.name);
    }
  }
}

void BKE_mesh_nomain_to_mesh(Mesh *mesh_src, Mesh *mesh_dst, Object *ob, bool process_shape_keys)
{
  using namespace blender::bke;
  BLI_assert(mesh_src->id.tag & ID_TAG_NO_MAIN);
  if (ob) {
    BLI_assert(id_cast<ID *>(mesh_dst) == ob->data);
  }

  const bool verts_num_changed = mesh_dst->verts_num != mesh_src->verts_num;

  BKE_mesh_clear_geometry_and_metadata(mesh_dst);

  mesh_dst->verts_num = mesh_src->verts_num;
  mesh_dst->edges_num = mesh_src->edges_num;
  mesh_dst->faces_num = mesh_src->faces_num;
  mesh_dst->corners_num = mesh_src->corners_num;

  /* Using #CD_MASK_MESH ensures that only data that should exist in Main meshes is moved. */
  const CustomData_MeshMasks mask = CD_MASK_MESH;
  mesh_dst->attribute_storage.wrap() = std::move(mesh_src->attribute_storage.wrap());
  CustomData_init_from(
      &mesh_src->vert_data, &mesh_dst->vert_data, mask.vmask, mesh_src->verts_num);
  CustomData_init_from(
      &mesh_src->edge_data, &mesh_dst->edge_data, mask.emask, mesh_src->edges_num);
  CustomData_init_from(
      &mesh_src->face_data, &mesh_dst->face_data, mask.pmask, mesh_src->faces_num);
  CustomData_init_from(
      &mesh_src->corner_data, &mesh_dst->corner_data, mask.lmask, mesh_src->corners_num);
  std::swap(mesh_dst->face_offset_indices, mesh_src->face_offset_indices);
  std::swap(mesh_dst->runtime->face_offsets_sharing_info,
            mesh_src->runtime->face_offsets_sharing_info);

  /* Make sure attribute names are moved. */
  std::swap(mesh_dst->active_color_attribute, mesh_src->active_color_attribute);
  std::swap(mesh_dst->default_color_attribute, mesh_src->default_color_attribute);
  std::swap(mesh_dst->active_uv_map_attribute, mesh_src->active_uv_map_attribute);
  std::swap(mesh_dst->stencil_uv_map_attribute, mesh_src->stencil_uv_map_attribute);
  std::swap(mesh_dst->clone_uv_map_attribute, mesh_src->clone_uv_map_attribute);
  std::swap(mesh_dst->default_uv_map_attribute, mesh_src->default_uv_map_attribute);
  std::swap(mesh_dst->vertex_group_names, mesh_src->vertex_group_names);
  mesh_dst->mselect = std::exchange(mesh_src->mselect, nullptr);
  mesh_dst->totselect = std::exchange(mesh_src->totselect, 0);
  mesh_validate_selection_history(*mesh_dst);

  BKE_mesh_copy_parameters(mesh_dst, mesh_src);
  mesh_dst->act_face = IndexRange(mesh_src->faces_num).contains(mesh_src->act_face) ?
                           mesh_src->act_face :
                           -1;

  /* For original meshes, shape key data is stored in the #Key data-block, so it
   * must be moved from the storage in #CustomData layers used for evaluation. */
  if (process_shape_keys) {
    if (Key *key_dst = mesh_dst->key) {
      if (CustomData_has_layer(&mesh_src->vert_data, CD_SHAPEKEY)) {
        /* If no object, set to -1 so we don't mess up any shapekey layers. */
        const int uid_active = ob ? find_object_active_key_uid(*key_dst, *ob) : -1;
        move_shapekey_layers_to_keyblocks(*mesh_dst, mesh_src->vert_data, *key_dst, uid_active);
      }
      else if (verts_num_changed) {
        CLOG_WARN(&LOG, "Shape key data lost when replacing mesh '%s' in Main", mesh_src->id.name);
        id_us_min(&mesh_dst->key->id);
        mesh_dst->key = nullptr;
      }
    }
  }

  /* Caches can have a large memory impact and aren't necessarily used, so don't indiscriminately
   * store all of them in the #Main data-base mesh. However, some caches are quite small and
   * copying them is "free" relative to how much work would be required if the data was needed. */
  copy_loose_vert_hint(*mesh_src, *mesh_dst);
  copy_loose_edge_hint(*mesh_src, *mesh_dst);
  copy_overlapping_hint(*mesh_src, *mesh_dst);

  BKE_id_free(nullptr, mesh_src);
}

void BKE_mesh_nomain_to_meshkey(Mesh *mesh_src, Mesh *mesh_dst, KeyBlock *kb)
{
  BLI_assert(mesh_src->id.tag & ID_TAG_NO_MAIN);

  const int totvert = mesh_src->verts_num;

  if (totvert == 0 || mesh_dst->verts_num == 0 || mesh_dst->verts_num != totvert) {
    return;
  }

  if (kb->data) {
    MEM_delete(static_cast<float3 *>(kb->data));
  }
  kb->data = MEM_new_array_uninitialized<float3>(size_t(mesh_dst->verts_num), "kb->data");
  kb->totelem = totvert;
  MutableSpan(static_cast<float3 *>(kb->data), kb->totelem).copy_from(mesh_src->vert_positions());
}

}  // namespace blender
