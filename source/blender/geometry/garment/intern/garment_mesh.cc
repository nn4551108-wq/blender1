/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 */

#include <algorithm>
#include <cmath>
#include <utility>

#include "BLI_delaunay_2d.hh"
#include "BLI_map.hh"

#include "GEO_garment_mesh.hh"
#include "GEO_garment_material.hh"

namespace blender::geometry {

constexpr double kGarmentPi = 3.14159265358979323846;
/**
 * Interior points come from a square grid of the target edge over the outline's bounds.
 * Above this many grid cells the request is refused rather than filled: 250000 cells is a
 * 4 m square at 8 mm. A cap on cells per side used to drop the fill silently for any piece
 * 80 edges long, such as a 646 mm bodice at 8 mm, leaving its triangles 250 mm long.
 */
constexpr double kGarmentMaxGridCells = 250000.0;

static double dist2(const double2 &a, const double2 &b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return std::sqrt(dx * dx + dy * dy);
}

static double shoelace(const Span<double2> ring)
{
  double area = 0.0;
  const int n = int(ring.size());
  for (int i = 0; i < n; i++) {
    const double2 &a = ring[i];
    const double2 &b = ring[(i + 1) % n];
    area += a.x * b.y - b.x * a.y;
  }
  return 0.5 * area;
}

static bool point_in_ring(const double2 &p, const Span<double2> ring)
{
  bool inside = false;
  const int n = int(ring.size());
  for (int i = 0; i < n; i++) {
    const double2 &a = ring[i];
    const double2 &b = ring[(i + 1) % n];
    const bool crosses = (a.y > p.y) != (b.y > p.y);
    if (!crosses) {
      continue;
    }
    const double xint = a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y);
    if (p.x < xint) {
      inside = !inside;
    }
  }
  return inside;
}

static double dist_to_segment(const double2 &p, const double2 &a, const double2 &b)
{
  const double abx = b.x - a.x;
  const double aby = b.y - a.y;
  const double ab2 = abx * abx + aby * aby;
  if (!(ab2 > 1.0e-18)) {
    return dist2(p, a);
  }
  double t = ((p.x - a.x) * abx + (p.y - a.y) * aby) / ab2;
  t = std::clamp(t, 0.0, 1.0);
  const double2 q(a.x + t * abx, a.y + t * aby);
  return dist2(p, q);
}

struct RingPoint {
  double2 p = {0.0, 0.0};
  double param = 0.0;
  int notch_id = 0;
  int seam_id = 0;
  double seam_param = -1.0;
};

static Vector<RingPoint> resample_ring(const Span<double2> ring,
                                       const double target_mm,
                                       const Span<double> must_params)
{
  Vector<RingPoint> out;
  const int n = int(ring.size());
  if (n < 3) {
    return out;
  }
  Vector<double> cum;
  cum.append(0.0);
  double perim = 0.0;
  for (int i = 0; i < n; i++) {
    perim += dist2(ring[i], ring[(i + 1) % n]);
    cum.append(perim);
  }
  if (!(perim > 1.0e-9)) {
    return out;
  }
  const double step = std::max(target_mm, perim / 400.0);
  for (int i = 0; i < n; i++) {
    const double a = cum[i] / perim;
    const double b = cum[i + 1] / perim;
    const double edge_len = cum[i + 1] - cum[i];
    Vector<double> cuts;
    cuts.append(0.0);
    const int segments = std::max(1, int(std::lround(edge_len / step)));
    for (int s = 1; s < segments; s++) {
      cuts.append(double(s) / double(segments));
    }
    for (const double must : must_params) {
      if (must > a + 1.0e-9 && must < b - 1.0e-9) {
        cuts.append((must - a) / (b - a));
      }
    }
    std::sort(cuts.begin(), cuts.end());
    double previous = -1.0;
    for (const double cut : cuts) {
      if (cut < previous + 1.0e-8) {
        continue;
      }
      previous = cut;
      RingPoint point;
      point.p = double2(ring[i].x + cut * (ring[(i + 1) % n].x - ring[i].x),
                        ring[i].y + cut * (ring[(i + 1) % n].y - ring[i].y));
      point.param = a + cut * (b - a);
      out.append(point);
    }
  }
  return out;
}

static void orient_ccw(Vector<double2> &ring)
{
  if (shoelace(ring) < 0.0) {
    std::reverse(ring.begin(), ring.end());
  }
}

static double tri_area_mm(const double2 &a, const double2 &b, const double2 &c)
{
  return 0.5 * std::abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
}

struct InputMeta {
  int loop_index = -1;
  double param = -1.0;
  int seam_id = 0;
  double seam_param = -1.0;
  int notch_id = 0;
};

struct EdgeFlag {
  bool constraint = false;
  bool crease = false;
  double crease_rest_rad = 0.0;
};

bool GEO_garment_mesh_build(const GEO_GarmentMeshBuild &request, GEO_GarmentMesh &r_mesh)
{
  r_mesh = GEO_GarmentMesh();
  if (request.outer_mm.size() < 3) {
    return false;
  }
  Vector<double2> outer(request.outer_mm);
  orient_ccw(outer);
  const double outer_area = shoelace(outer);
  if (!(outer_area > 1.0e-6)) {
    return false;
  }

  const int hole_count = request.hole_offsets.size() > 0 ? int(request.hole_offsets.size()) - 1 : 0;
  Vector<Vector<double2>> holes;
  double hole_area = 0.0;
  for (int hole = 0; hole < hole_count; hole++) {
    const int begin = request.hole_offsets[hole];
    const int end = request.hole_offsets[hole + 1];
    if (end - begin < 3) {
      return false;
    }
    Vector<double2> ring;
    for (int i = begin; i < end; i++) {
      ring.append(request.hole_points_mm[i]);
    }
    orient_ccw(ring);
    hole_area += std::abs(shoelace(ring));
    holes.append(std::move(ring));
  }
  r_mesh.net_area_mm2 = outer_area - hole_area;
  if (!(r_mesh.net_area_mm2 > 1.0e-6)) {
    return false;
  }

  Vector<double> outer_must;
  for (const GEO_GarmentNotchMark &notch : request.notches) {
    if (notch.loop_index == 0) {
      outer_must.append(std::clamp(notch.loop_param, 0.0, 1.0));
    }
  }
  for (const GEO_GarmentSeamMark &seam : request.seams) {
    if (seam.loop_index == 0) {
      outer_must.append(std::clamp(seam.param_start, 0.0, 1.0));
      outer_must.append(std::clamp(seam.param_end, 0.0, 1.0));
    }
  }

  const double target = std::max(request.target_edge_mm, 1.0e-3);
  Vector<RingPoint> outer_pts = resample_ring(outer, target, outer_must);
  if (outer_pts.size() < 3) {
    return false;
  }
  for (RingPoint &point : outer_pts) {
    for (const GEO_GarmentNotchMark &notch : request.notches) {
      if (notch.loop_index == 0 && std::abs(point.param - notch.loop_param) <= 1.0e-8) {
        point.notch_id = notch.notch_id;
      }
    }
    for (const GEO_GarmentSeamMark &seam : request.seams) {
      if (seam.loop_index != 0) {
        continue;
      }
      const double span = seam.param_end - seam.param_start;
      if (!(std::abs(span) > 1.0e-12)) {
        continue;
      }
      const double lo = std::min(seam.param_start, seam.param_end);
      const double hi = std::max(seam.param_start, seam.param_end);
      if (point.param + 1.0e-10 < lo || point.param - 1.0e-10 > hi) {
        continue;
      }
      point.seam_id = seam.seam_id;
      point.seam_param = (point.param - seam.param_start) / span;
    }
  }

  Vector<Vector<RingPoint>> hole_pts;
  for (const Vector<double2> &hole : holes) {
    Vector<double> none;
    Vector<RingPoint> pts = resample_ring(hole, target, none);
    if (pts.size() < 3) {
      return false;
    }
    hole_pts.append(std::move(pts));
  }

  const int internal_count = request.internal_offsets.size() > 0 ?
                                 int(request.internal_offsets.size()) - 1 :
                                 0;
  Vector<Vector<double2>> internal_lines;
  for (int line = 0; line < internal_count; line++) {
    const int begin = request.internal_offsets[line];
    const int end = request.internal_offsets[line + 1];
    Vector<double2> pts;
    for (int i = begin; i < end; i++) {
      pts.append(request.internal_points_mm[i]);
    }
    if (pts.size() >= 2) {
      Vector<double2> sampled;
      sampled.append(pts[0]);
      for (int i = 0; i < pts.size() - 1; i++) {
        const double len = dist2(pts[i], pts[i + 1]);
        const int segments = std::max(1, int(std::lround(len / target)));
        for (int s = 1; s <= segments; s++) {
          const double t = double(s) / double(segments);
          sampled.append(double2(pts[i].x + t * (pts[i + 1].x - pts[i].x),
                                 pts[i].y + t * (pts[i + 1].y - pts[i].y)));
        }
      }
      internal_lines.append(std::move(sampled));
    }
    else {
      internal_lines.append(std::move(pts));
    }
  }

  Vector<double2> verts;
  Vector<InputMeta> meta;
  auto add_vert = [&](const double2 &p, const InputMeta &info) -> int {
    const int index = int(verts.size());
    verts.append(p);
    meta.append(info);
    return index;
  };

  Vector<int> outer_index;
  for (const RingPoint &point : outer_pts) {
    InputMeta info;
    info.loop_index = 0;
    info.param = point.param;
    info.seam_id = point.seam_id;
    info.seam_param = point.seam_param;
    info.notch_id = point.notch_id;
    outer_index.append(add_vert(point.p, info));
  }

  Vector<Vector<int>> hole_index;
  for (int hole = 0; hole < hole_pts.size(); hole++) {
    Vector<int> indices;
    for (const RingPoint &point : hole_pts[hole]) {
      InputMeta info;
      info.loop_index = hole + 1;
      info.param = point.param;
      indices.append(add_vert(point.p, info));
    }
    hole_index.append(std::move(indices));
  }

  Vector<int2> edges;
  Vector<EdgeFlag> edge_flags;
  for (int line = 0; line < internal_lines.size(); line++) {
    const bool crease = line < request.internal_crease.size() && request.internal_crease[line] != 0;
    const Vector<double2> &pts = internal_lines[line];
    if (pts.size() < 2) {
      continue;
    }
    int previous = -1;
    for (const double2 &p : pts) {
      InputMeta info;
      const int index = add_vert(p, info);
      if (previous >= 0) {
        edges.append(int2(previous, index));
        EdgeFlag flag;
        flag.constraint = true;
        flag.crease = crease;
        flag.crease_rest_rad = crease ? request.crease_rest_rad : 0.0;
        edge_flags.append(flag);
      }
      previous = index;
    }
  }

  double min_x = outer[0].x;
  double max_x = outer[0].x;
  double min_y = outer[0].y;
  double max_y = outer[0].y;
  for (const double2 &p : outer) {
    min_x = std::min(min_x, p.x);
    max_x = std::max(max_x, p.x);
    min_y = std::min(min_y, p.y);
    max_y = std::max(max_y, p.y);
  }
  const double step = target;
  if (((max_x - min_x) / step) * ((max_y - min_y) / step) > kGarmentMaxGridCells) {
    return false;
  }
  {
    for (double y = min_y + step; y < max_y - 0.25 * step; y += step) {
      for (double x = min_x + step; x < max_x - 0.25 * step; x += step) {
        const double2 p(x, y);
        if (!point_in_ring(p, outer)) {
          continue;
        }
        bool in_hole = false;
        for (const Vector<double2> &hole : holes) {
          if (point_in_ring(p, hole)) {
            in_hole = true;
            break;
          }
        }
        if (in_hole) {
          continue;
        }
        double clearance = 1.0e30;
        for (int i = 0; i < outer.size(); i++) {
          clearance = std::min(clearance, dist_to_segment(p, outer[i], outer[(i + 1) % outer.size()]));
        }
        for (const Vector<double2> &hole : holes) {
          for (int i = 0; i < hole.size(); i++) {
            clearance = std::min(clearance, dist_to_segment(p, hole[i], hole[(i + 1) % hole.size()]));
          }
        }
        if (clearance < 0.35 * step) {
          continue;
        }
        InputMeta info;
        add_vert(p, info);
      }
    }
  }

  const int face_count = 1 + int(hole_index.size());
  Array<int> face_offsets(face_count + 1);
  Vector<int> face_verts;
  face_offsets[0] = 0;
  for (const int index : outer_index) {
    face_verts.append(index);
  }
  face_offsets[1] = int(face_verts.size());
  for (int hole = 0; hole < hole_index.size(); hole++) {
    for (const int index : hole_index[hole]) {
      face_verts.append(index);
    }
    face_offsets[hole + 2] = int(face_verts.size());
  }

  Array<VecBase<double, 2>> cdt_verts(verts.size());
  for (int i = 0; i < verts.size(); i++) {
    cdt_verts[i] = VecBase<double, 2>(verts[i].x, verts[i].y);
  }
  Array<int2> cdt_edges(edges.size());
  for (int i = 0; i < edges.size(); i++) {
    cdt_edges[i] = edges[i];
  }

  meshintersect::CDT_input<double> input;
  input.vert = cdt_verts;
  input.edge = cdt_edges;
  input.face_offsets = OffsetIndices<int>(face_offsets);
  input.face_vert_indices = face_verts;
  input.epsilon = 1.0e-6;
  input.needed_ids = CDT_ORIG_VERTS | CDT_ORIG_EDGES;
  const meshintersect::CDT_result<double> result = meshintersect::delaunay_2d_calc(
      input, CDT_INSIDE_WITH_HOLES);
  if (result.vert.is_empty() || result.face.is_empty()) {
    return false;
  }

  const double grain_rad = request.grain_angle_deg * (kGarmentPi / 180.0);
  const double warp_x = std::cos(grain_rad);
  const double warp_y = std::sin(grain_rad);
  r_mesh.grain_angle_deg = request.grain_angle_deg;

  for (int i = 0; i < result.vert.size(); i++) {
    GEO_GarmentMeshVertex vertex;
    vertex.rest_mm_x = result.vert[i].x;
    vertex.rest_mm_y = result.vert[i].y;
    if (i < result.vert_orig.size()) {
      for (const uint32_t orig : result.vert_orig[i]) {
        if (int(orig) < 0 || int(orig) >= meta.size()) {
          continue;
        }
        const InputMeta &info = meta[int(orig)];
        if (vertex.loop_index < 0 && info.loop_index >= 0) {
          vertex.loop_index = info.loop_index;
          vertex.boundary_param = info.param;
        }
        if (vertex.seam_id == 0 && info.seam_id != 0) {
          vertex.seam_id = info.seam_id;
          vertex.seam_param = info.seam_param;
        }
        if (vertex.notch_id == 0 && info.notch_id != 0) {
          vertex.notch_id = info.notch_id;
        }
      }
    }
    r_mesh.vertices.append(vertex);
  }

  auto orig_edge_flag = [&](const int output_edge) -> EdgeFlag {
    EdgeFlag flag;
    if (output_edge < 0 || output_edge >= result.edge_orig.size()) {
      return flag;
    }
    for (const uint32_t encoded : result.edge_orig[output_edge]) {
      if (encoded >= result.face_edge_offset) {
        continue;
      }
      if (int(encoded) < edge_flags.size()) {
        const EdgeFlag &src = edge_flags[int(encoded)];
        flag.constraint = flag.constraint || src.constraint;
        if (src.crease) {
          flag.crease = true;
          flag.crease_rest_rad = src.crease_rest_rad;
        }
      }
    }
    return flag;
  };

  struct EdgeUse {
    int v0 = 0;
    int v1 = 0;
    int faces = 0;
    bool constraint = false;
    bool crease = false;
    double crease_rest_rad = 0.0;
  };
  Map<std::pair<int, int>, int> edge_slot;
  Vector<EdgeUse> uses;
  auto touch_edge = [&](const int a, const int b, const EdgeFlag &flag) {
    const int lo = std::min(a, b);
    const int hi = std::max(a, b);
    const std::pair<int, int> key(lo, hi);
    int slot = -1;
    if (edge_slot.contains(key)) {
      slot = edge_slot.lookup(key);
    }
    else {
      slot = int(uses.size());
      EdgeUse use;
      use.v0 = lo;
      use.v1 = hi;
      uses.append(use);
      edge_slot.add_new(key, slot);
    }
    uses[slot].faces++;
    uses[slot].constraint = uses[slot].constraint || flag.constraint;
    if (flag.crease) {
      uses[slot].crease = true;
      uses[slot].crease_rest_rad = flag.crease_rest_rad;
    }
  };

  for (int face = 0; face < result.face.size(); face++) {
    const Vector<int> &poly = result.face[face];
    if (poly.size() < 3) {
      continue;
    }
    for (int corner = 1; corner + 1 < poly.size(); corner++) {
      const int i0 = poly[0];
      const int i1 = poly[corner];
      const int i2 = poly[corner + 1];
      const double2 a(r_mesh.vertices[i0].rest_mm_x, r_mesh.vertices[i0].rest_mm_y);
      const double2 b(r_mesh.vertices[i1].rest_mm_x, r_mesh.vertices[i1].rest_mm_y);
      const double2 c(r_mesh.vertices[i2].rest_mm_x, r_mesh.vertices[i2].rest_mm_y);
      const double2 centroid((a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0);
      if (!point_in_ring(centroid, outer)) {
        continue;
      }
      bool in_hole = false;
      for (const Vector<double2> &hole : holes) {
        if (point_in_ring(centroid, hole)) {
          in_hole = true;
          break;
        }
      }
      if (in_hole) {
        continue;
      }
      const double area = tri_area_mm(a, b, c);
      if (!(area > 1.0e-8)) {
        continue;
      }
      GEO_GarmentMeshTriangle tri;
      tri.v0 = i0;
      tri.v1 = i1;
      tri.v2 = i2;
      tri.rest_area_mm2 = area;
      tri.warp_x = warp_x;
      tri.warp_y = warp_y;
      r_mesh.triangles.append(tri);
      r_mesh.triangle_area_mm2 += area;
      touch_edge(i0, i1, EdgeFlag());
      touch_edge(i1, i2, EdgeFlag());
      touch_edge(i2, i0, EdgeFlag());
    }
  }

  for (int e = 0; e < result.edge.size(); e++) {
    const EdgeFlag flag = orig_edge_flag(e);
    if (!flag.constraint && !flag.crease) {
      continue;
    }
    const int a = result.edge[e][0];
    const int b = result.edge[e][1];
    touch_edge(a, b, flag);
  }

  if (r_mesh.triangles.is_empty()) {
    return false;
  }

  for (const EdgeUse &use : uses) {
    GEO_GarmentMeshEdge edge;
    edge.v0 = use.v0;
    edge.v1 = use.v1;
    const double2 a(r_mesh.vertices[use.v0].rest_mm_x, r_mesh.vertices[use.v0].rest_mm_y);
    const double2 b(r_mesh.vertices[use.v1].rest_mm_x, r_mesh.vertices[use.v1].rest_mm_y);
    edge.rest_length_mm = dist2(a, b);
    edge.boundary = use.faces <= 1;
    edge.constraint = use.constraint;
    edge.crease = use.crease;
    edge.crease_rest_rad = use.crease_rest_rad;
    r_mesh.edges.append(edge);
  }

  const double area_m2 = GEO_garment_mm2_to_m2(r_mesh.triangle_area_mm2);
  const double density = request.areal_density_kg_m2;
  for (const GEO_GarmentMeshTriangle &tri : r_mesh.triangles) {
    const double mass = density * GEO_garment_mm2_to_m2(tri.rest_area_mm2) / 3.0;
    r_mesh.vertices[tri.v0].mass_kg += mass;
    r_mesh.vertices[tri.v1].mass_kg += mass;
    r_mesh.vertices[tri.v2].mass_kg += mass;
  }
  r_mesh.total_mass_kg = density * area_m2;
  (void)area_m2;
  return true;
}

bool GEO_garment_mesh_grid(const double width_mm,
                           const double height_mm,
                           const int nx,
                           const int ny,
                           const double grain_angle_deg,
                           const double areal_density_kg_m2,
                           GEO_GarmentMesh &r_mesh)
{
  r_mesh = GEO_GarmentMesh();
  if (!(width_mm > 0.0) || !(height_mm > 0.0) || nx < 1 || ny < 1) {
    return false;
  }
  const double hx = width_mm / double(nx);
  const double hy = height_mm / double(ny);
  const double perim = 2.0 * (width_mm + height_mm);
  const double grain_rad = grain_angle_deg * (kGarmentPi / 180.0);
  const double warp_x = std::cos(grain_rad);
  const double warp_y = std::sin(grain_rad);
  r_mesh.grain_angle_deg = grain_angle_deg;
  r_mesh.net_area_mm2 = width_mm * height_mm;

  const int cols = nx + 1;
  const int rows = ny + 1;
  for (int j = 0; j < rows; j++) {
    for (int i = 0; i < cols; i++) {
      GEO_GarmentMeshVertex vertex;
      vertex.rest_mm_x = double(i) * hx;
      vertex.rest_mm_y = double(j) * hy;
      const bool boundary = i == 0 || j == 0 || i == nx || j == ny;
      if (boundary) {
        vertex.loop_index = 0;
        double along = 0.0;
        if (j == 0) {
          along = vertex.rest_mm_x;
        }
        else if (i == nx) {
          along = width_mm + vertex.rest_mm_y;
        }
        else if (j == ny) {
          along = width_mm + height_mm + (width_mm - vertex.rest_mm_x);
        }
        else {
          along = 2.0 * width_mm + height_mm + (height_mm - vertex.rest_mm_y);
        }
        vertex.boundary_param = along / perim;
        if (j == 0) {
          vertex.seam_id = 1;
          vertex.seam_param = vertex.rest_mm_x / width_mm;
        }
      }
      r_mesh.vertices.append(vertex);
    }
  }

  auto index = [&](const int i, const int j) { return j * cols + i; };
  for (int j = 0; j < ny; j++) {
    for (int i = 0; i < nx; i++) {
      const int v00 = index(i, j);
      const int v10 = index(i + 1, j);
      const int v11 = index(i + 1, j + 1);
      const int v01 = index(i, j + 1);
      const double2 a(r_mesh.vertices[v00].rest_mm_x, r_mesh.vertices[v00].rest_mm_y);
      const double2 b(r_mesh.vertices[v10].rest_mm_x, r_mesh.vertices[v10].rest_mm_y);
      const double2 c(r_mesh.vertices[v11].rest_mm_x, r_mesh.vertices[v11].rest_mm_y);
      const double2 d(r_mesh.vertices[v01].rest_mm_x, r_mesh.vertices[v01].rest_mm_y);
      GEO_GarmentMeshTriangle t0;
      t0.v0 = v00;
      t0.v1 = v10;
      t0.v2 = v11;
      t0.rest_area_mm2 = tri_area_mm(a, b, c);
      t0.warp_x = warp_x;
      t0.warp_y = warp_y;
      GEO_GarmentMeshTriangle t1;
      t1.v0 = v00;
      t1.v1 = v11;
      t1.v2 = v01;
      t1.rest_area_mm2 = tri_area_mm(a, c, d);
      t1.warp_x = warp_x;
      t1.warp_y = warp_y;
      r_mesh.triangle_area_mm2 += t0.rest_area_mm2 + t1.rest_area_mm2;
      r_mesh.triangles.append(t0);
      r_mesh.triangles.append(t1);
    }
  }

  Map<std::pair<int, int>, int> seen;
  auto add_edge = [&](const int a, const int b, const bool boundary) {
    const int lo = std::min(a, b);
    const int hi = std::max(a, b);
    const std::pair<int, int> key(lo, hi);
    if (seen.contains(key)) {
      if (!boundary) {
        return;
      }
      r_mesh.edges[seen.lookup(key)].boundary = true;
      return;
    }
    GEO_GarmentMeshEdge edge;
    edge.v0 = lo;
    edge.v1 = hi;
    const double2 pa(r_mesh.vertices[lo].rest_mm_x, r_mesh.vertices[lo].rest_mm_y);
    const double2 pb(r_mesh.vertices[hi].rest_mm_x, r_mesh.vertices[hi].rest_mm_y);
    edge.rest_length_mm = dist2(pa, pb);
    edge.boundary = boundary;
    seen.add_new(key, int(r_mesh.edges.size()));
    r_mesh.edges.append(edge);
  };
  for (int j = 0; j < ny; j++) {
    for (int i = 0; i < nx; i++) {
      const int v00 = index(i, j);
      const int v10 = index(i + 1, j);
      const int v11 = index(i + 1, j + 1);
      const int v01 = index(i, j + 1);
      add_edge(v00, v10, j == 0);
      add_edge(v10, v11, i + 1 == nx);
      add_edge(v11, v01, j + 1 == ny);
      add_edge(v01, v00, i == 0);
      add_edge(v00, v11, false);
    }
  }

  const double density = areal_density_kg_m2;
  for (const GEO_GarmentMeshTriangle &tri : r_mesh.triangles) {
    const double mass = density * GEO_garment_mm2_to_m2(tri.rest_area_mm2) / 3.0;
    r_mesh.vertices[tri.v0].mass_kg += mass;
    r_mesh.vertices[tri.v1].mass_kg += mass;
    r_mesh.vertices[tri.v2].mass_kg += mass;
  }
  r_mesh.total_mass_kg = density * GEO_garment_mm2_to_m2(r_mesh.triangle_area_mm2);
  return true;
}

void GEO_garment_mesh_crease_at_x(GEO_GarmentMesh &mesh,
                                  const double x_mm,
                                  const double rest_rad,
                                  const double tol_mm)
{
  for (GEO_GarmentMeshEdge &edge : mesh.edges) {
    const double x0 = mesh.vertices[edge.v0].rest_mm_x;
    const double x1 = mesh.vertices[edge.v1].rest_mm_x;
    const double y0 = mesh.vertices[edge.v0].rest_mm_y;
    const double y1 = mesh.vertices[edge.v1].rest_mm_y;
    if (std::abs(x0 - x_mm) <= tol_mm && std::abs(x1 - x_mm) <= tol_mm && std::abs(y1 - y0) > tol_mm) {
      edge.crease = true;
      edge.constraint = true;
      edge.crease_rest_rad = rest_rad;
    }
  }
}

}  // namespace blender::geometry
