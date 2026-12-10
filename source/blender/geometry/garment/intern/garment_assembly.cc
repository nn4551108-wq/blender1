/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 */

#include <algorithm>
#include <cmath>

#include "GEO_garment_assembly.hh"

namespace blender::geometry {

static double dist3(const double3 &a, const double3 &b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  const double dz = a.z - b.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

static double dot3(const double3 &a, const double3 &b)
{
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

static double3 cross3(const double3 &a, const double3 &b)
{
  return double3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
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

uint64_t GEO_garment_document_hash(const int revision,
                                   const int document_id,
                                   const int piece_count,
                                   const double designed_ease_mm,
                                   const int calibration_version)
{
  uint64_t hash = 1469598103934665603ull;
  auto mix = [&](uint64_t value) {
    hash ^= value;
    hash *= 1099511628211ull;
  };
  mix(uint64_t(revision));
  mix(uint64_t(document_id));
  mix(uint64_t(piece_count));
  mix(uint64_t(calibration_version));
  const int ease_um = int(std::llround(designed_ease_mm * 1000.0));
  mix(uint64_t(ease_um));
  return hash;
}

struct SeamVertex {
  int index = 0;
  double param = 0.0;
  int notch_id = 0;
  double along_mm = 0.0;
};

static void collect_seam(const GEO_GarmentMesh &mesh, const int seam_id, Vector<SeamVertex> &r_chain)
{
  r_chain.clear();
  for (int i = 0; i < mesh.vertices.size(); i++) {
    const GEO_GarmentMeshVertex &vertex = mesh.vertices[i];
    if (vertex.seam_id != seam_id || vertex.seam_param < 0.0) {
      continue;
    }
    SeamVertex sample;
    sample.index = i;
    sample.param = vertex.seam_param;
    sample.notch_id = vertex.notch_id;
    r_chain.append(sample);
  }
  std::sort(r_chain.begin(), r_chain.end(), [](const SeamVertex &a, const SeamVertex &b) {
    return a.param < b.param;
  });
  if (r_chain.size() < 2) {
    return;
  }
  r_chain[0].along_mm = 0.0;
  for (int i = 1; i < r_chain.size(); i++) {
    const double dx = mesh.vertices[r_chain[i].index].rest_mm_x -
                      mesh.vertices[r_chain[i - 1].index].rest_mm_x;
    const double dy = mesh.vertices[r_chain[i].index].rest_mm_y -
                      mesh.vertices[r_chain[i - 1].index].rest_mm_y;
    r_chain[i].along_mm = r_chain[i - 1].along_mm + std::sqrt(dx * dx + dy * dy);
  }
}

bool GEO_garment_seam_couple(const GEO_GarmentSeamChain &side_a,
                             const GEO_GarmentSeamChain &side_b,
                             const int index_offset_b,
                             GEO_GarmentSeamCouple &r_couple)
{
  r_couple.links.clear();
  r_couple.pattern_ease_mm = 0.0;
  r_couple.gap_m = 0.0;
  if (side_a.mesh == nullptr || side_b.mesh == nullptr) {
    return false;
  }
  Vector<SeamVertex> chain_a;
  Vector<SeamVertex> chain_b;
  collect_seam(*side_a.mesh, side_a.seam_id, chain_a);
  collect_seam(*side_b.mesh, side_b.seam_id, chain_b);
  if (chain_a.size() < 2 || chain_b.size() < 2) {
    return false;
  }
  const double length_a = chain_a.last().along_mm;
  const double length_b = chain_b.last().along_mm;
  r_couple.pattern_ease_mm = length_b - length_a;

  Vector<double> knot_a;
  Vector<double> knot_b;
  knot_a.append(0.0);
  knot_b.append(0.0);
  for (const SeamVertex &vertex : chain_a) {
    if (vertex.notch_id == 0) {
      continue;
    }
    for (const SeamVertex &other : chain_b) {
      if (other.notch_id == vertex.notch_id) {
        knot_a.append(vertex.param);
        knot_b.append(other.param);
        break;
      }
    }
  }
  knot_a.append(1.0);
  knot_b.append(1.0);

  auto map_param = [&](const double param) {
    int k = 0;
    for (int i = 0; i < knot_a.size() - 1; i++) {
      k = i;
      if (param <= knot_a[i + 1] || i + 2 == knot_a.size()) {
        break;
      }
    }
    const double a0 = knot_a[k];
    const double a1 = knot_a[k + 1];
    const double span = a1 - a0;
    const double local = span > 1.0e-12 ? (param - a0) / span : 0.0;
    const double clamped = std::clamp(local, 0.0, 1.0);
    return knot_b[k] + clamped * (knot_b[k + 1] - knot_b[k]);
  };

  for (const SeamVertex &vertex : chain_a) {
    const double target_param = map_param(vertex.param);
    int edge = 0;
    for (int i = 0; i < chain_b.size() - 1; i++) {
      if (target_param >= chain_b[i].param && target_param <= chain_b[i + 1].param) {
        edge = i;
        break;
      }
      edge = i;
    }
    const double span = chain_b[edge + 1].param - chain_b[edge].param;
    const double u = span > 1.0e-12 ? (target_param - chain_b[edge].param) / span : 0.0;
    GEO_GarmentSeamLink link;
    link.vertex = vertex.index;
    link.target0 = chain_b[edge].index + index_offset_b;
    link.target1 = chain_b[edge + 1].index + index_offset_b;
    link.target_u = std::clamp(u, 0.0, 1.0);
    link.rest_m = 0.0;
    link.stiffness_n_per_m = r_couple.stiffness_n_per_m;
    r_couple.links.append(link);
  }
  return !r_couple.links.is_empty();
}

double GEO_garment_seam_gap(const Span<double3> position_m, const Span<GEO_GarmentSeamLink> links)
{
  double gap = 0.0;
  for (const GEO_GarmentSeamLink &link : links) {
    if (link.vertex < 0 || link.vertex >= position_m.size() || link.target0 < 0 ||
        link.target0 >= position_m.size())
    {
      continue;
    }
    double3 target = position_m[link.target0];
    if (link.target1 >= 0 && link.target1 < position_m.size()) {
      const double3 &a = position_m[link.target0];
      const double3 &b = position_m[link.target1];
      const double u = link.target_u;
      target = double3((1.0 - u) * a.x + u * b.x, (1.0 - u) * a.y + u * b.y, (1.0 - u) * a.z + u * b.z);
    }
    gap = std::max(gap, dist3(position_m[link.vertex], target));
  }
  return gap;
}

bool GEO_garment_mesh_join(const GEO_GarmentMesh &mesh_a,
                           const GEO_GarmentMesh &mesh_b,
                           const double3 &origin_b_m,
                           GEO_GarmentMesh &r_mesh,
                           Vector<double3> &r_position_m)
{
  r_mesh = GEO_GarmentMesh();
  r_position_m.clear();
  if (mesh_a.vertices.is_empty() || mesh_b.vertices.is_empty()) {
    return false;
  }
  auto append_piece = [&](const GEO_GarmentMesh &mesh, const double3 &origin, const int offset) {
    for (const GEO_GarmentMeshVertex &vertex : mesh.vertices) {
      r_mesh.vertices.append(vertex);
      const double x = GEO_garment_mm_to_m(vertex.rest_mm_x) + origin.x;
      const double y = GEO_garment_mm_to_m(vertex.rest_mm_y) + origin.y;
      r_position_m.append(double3(x, y, origin.z));
    }
    for (GEO_GarmentMeshTriangle tri : mesh.triangles) {
      tri.v0 += offset;
      tri.v1 += offset;
      tri.v2 += offset;
      r_mesh.triangles.append(tri);
    }
    for (GEO_GarmentMeshEdge edge : mesh.edges) {
      edge.v0 += offset;
      edge.v1 += offset;
      r_mesh.edges.append(edge);
    }
  };
  append_piece(mesh_a, double3(0.0, 0.0, 0.0), 0);
  append_piece(mesh_b, origin_b_m, mesh_a.vertices.size());
  r_mesh.net_area_mm2 = mesh_a.net_area_mm2 + mesh_b.net_area_mm2;
  r_mesh.total_mass_kg = mesh_a.total_mass_kg + mesh_b.total_mass_kg;
  r_mesh.grain_angle_deg = mesh_a.grain_angle_deg;
  return true;
}

bool GEO_garment_friction_sticks(const double normal_force_n,
                                 const double tangent_force_n,
                                 const double friction)
{
  if (!(normal_force_n > 0.0) || !(friction >= 0.0)) {
    return false;
  }
  return std::abs(tangent_force_n) <= friction * normal_force_n;
}

static bool segment_hits_triangle(const double3 &a,
                                  const double3 &b,
                                  const double3 &v0,
                                  const double3 &v1,
                                  const double3 &v2)
{
  const double3 dir = sub3(b, a);
  const double3 e1 = sub3(v1, v0);
  const double3 e2 = sub3(v2, v0);
  const double3 p = cross3(dir, e2);
  const double det = dot3(e1, p);
  if (std::abs(det) < 1.0e-12) {
    return false;
  }
  const double inv = 1.0 / det;
  const double3 tvec = sub3(a, v0);
  const double u = dot3(tvec, p) * inv;
  if (u < -1.0e-8 || u > 1.0 + 1.0e-8) {
    return false;
  }
  const double3 q = cross3(tvec, e1);
  const double v = dot3(dir, q) * inv;
  if (v < -1.0e-8 || u + v > 1.0 + 1.0e-8) {
    return false;
  }
  const double t = dot3(e2, q) * inv;
  return t > 1.0e-6 && t < 1.0 - 1.0e-6;
}

static bool same_point(const double3 &a, const double3 &b)
{
  return dist3(a, b) < 1.0e-8;
}

static bool edge_uses_triangle_vertex(const double3 &a,
                                      const double3 &b,
                                      const double3 &v0,
                                      const double3 &v1,
                                      const double3 &v2)
{
  return same_point(a, v0) || same_point(a, v1) || same_point(a, v2) || same_point(b, v0) ||
         same_point(b, v1) || same_point(b, v2);
}

static void add_hit(GEO_GarmentContactReport &report,
                    const int kind,
                    const int cloth_index,
                    const int other_index,
                    const bool swept,
                    const bool initial)
{
  GEO_GarmentContactHit hit;
  hit.kind = kind;
  hit.cloth_index = cloth_index;
  hit.other_index = other_index;
  hit.swept = swept;
  hit.initial = initial;
  report.hits.append(hit);
  if (kind == 0) {
    report.face_hits++;
  }
  else {
    report.edge_hits++;
  }
  if (initial) {
    report.initial_hits++;
  }
  if (swept) {
    report.swept_hits++;
  }
}

static bool triangles_hit(const double3 &a0,
                          const double3 &a1,
                          const double3 &a2,
                          const double3 &b0,
                          const double3 &b1,
                          const double3 &b2)
{
  const double3 ae[3][2] = {{a0, a1}, {a1, a2}, {a2, a0}};
  const double3 be[3][2] = {{b0, b1}, {b1, b2}, {b2, b0}};
  for (int i = 0; i < 3; i++) {
    if (!edge_uses_triangle_vertex(ae[i][0], ae[i][1], b0, b1, b2) &&
        segment_hits_triangle(ae[i][0], ae[i][1], b0, b1, b2))
    {
      return true;
    }
    if (!edge_uses_triangle_vertex(be[i][0], be[i][1], a0, a1, a2) &&
        segment_hits_triangle(be[i][0], be[i][1], a0, a1, a2))
    {
      return true;
    }
  }
  return false;
}

void GEO_garment_contact_query(const Span<double3> cloth_position_m,
                               const Span<int3> cloth_triangles,
                               const Span<double3> body_position_m,
                               const Span<int3> body_triangles,
                               const double thickness_m,
                               const double friction,
                               const bool initial,
                               GEO_GarmentContactReport &r_report)
{
  r_report.thickness_m = thickness_m;
  r_report.friction = friction;
  r_report.used_vertex_distance = false;
  auto tri_pos = [](const Span<double3> pos, const int3 &tri, double3 &a, double3 &b, double3 &c) {
    a = pos[tri.x];
    b = pos[tri.y];
    c = pos[tri.z];
  };
  for (int ci = 0; ci < cloth_triangles.size(); ci++) {
    double3 a, b, c;
    tri_pos(cloth_position_m, cloth_triangles[ci], a, b, c);
    for (int bi = 0; bi < body_triangles.size(); bi++) {
      double3 d, e, f;
      tri_pos(body_position_m, body_triangles[bi], d, e, f);
      if (triangles_hit(a, b, c, d, e, f)) {
        add_hit(r_report, 1, ci, bi, false, initial);
      }
    }
    for (int other = ci + 1; other < cloth_triangles.size(); other++) {
      const int3 &left = cloth_triangles[ci];
      const int3 &right = cloth_triangles[other];
      if (left.x == right.x || left.x == right.y || left.x == right.z || left.y == right.x ||
          left.y == right.y || left.y == right.z || left.z == right.x || left.z == right.y ||
          left.z == right.z)
      {
        continue;
      }
      double3 d, e, f;
      tri_pos(cloth_position_m, right, d, e, f);
      if (triangles_hit(a, b, c, d, e, f)) {
        add_hit(r_report, 0, ci, other, false, initial);
      }
    }
  }
}

void GEO_garment_contact_swept(const double3 &edge_a0,
                               const double3 &edge_b0,
                               const double3 &edge_a1,
                               const double3 &edge_b1,
                               const double3 &tri0,
                               const double3 &tri1,
                               const double3 &tri2,
                               GEO_GarmentContactReport &r_report)
{
  r_report.used_vertex_distance = false;
  const bool end_hit = segment_hits_triangle(edge_a1, edge_b1, tri0, tri1, tri2);
  if (end_hit) {
    add_hit(r_report, 1, 0, 0, false, false);
    return;
  }
  for (int step = 1; step < 16; step++) {
    const double t = double(step) / 16.0;
    const double3 a = add3(mul3(edge_a0, 1.0 - t), mul3(edge_a1, t));
    const double3 b = add3(mul3(edge_b0, 1.0 - t), mul3(edge_b1, t));
    if (segment_hits_triangle(a, b, tri0, tri1, tri2)) {
      add_hit(r_report, 1, 0, 0, true, false);
      return;
    }
  }
}

void GEO_garment_session_pause(GEO_GarmentSession &session)
{
  session.paused_positions_m = session.positions_m;
  session.paused_hash = session.document_hash;
  session.paused = true;
}

void GEO_garment_session_cancel(GEO_GarmentSession &session)
{
  if (!session.paused) {
    return;
  }
  session.positions_m = session.paused_positions_m;
  session.document_hash = session.paused_hash;
}

bool GEO_garment_drag(const GEO_GarmentMesh &mesh,
                      const GEO_GarmentMaterial &material,
                      const GEO_GarmentSolveSettings settings,
                      const int vertex,
                      const double3 &delta_m,
                      Vector<double3> &positions_m,
                      GEO_GarmentSolveReport &r_report)
{
  if (vertex < 0 || vertex >= positions_m.size() || positions_m.size() != mesh.vertices.size()) {
    return false;
  }
  positions_m[vertex] = add3(positions_m[vertex], delta_m);
  const double3 held = positions_m[vertex];
  const int pin[1] = {vertex};
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = material;
  input.settings = settings;
  input.pin_xyz = Span<int>(pin, 1);
  r_report = GEO_garment_solve(input, positions_m);
  if (vertex < positions_m.size()) {
    positions_m[vertex] = held;
  }
  return positions_m.size() == mesh.vertices.size() && std::isfinite(positions_m[vertex].x);
}

GEO_GarmentWornMeasure GEO_garment_worn_measure(const double3 &neck_a,
                                                const double3 &neck_b,
                                                const double3 &bust_a,
                                                const double3 &bust_b,
                                                const double3 &hem,
                                                const double3 &shoulder,
                                                const double3 &cuff,
                                                const double pattern_ease_m)
{
  GEO_GarmentWornMeasure measure;
  measure.neck_m = dist3(neck_a, neck_b);
  measure.bust_m = dist3(bust_a, bust_b);
  measure.length_m = dist3(double3(0.5 * (neck_a.x + neck_b.x), 0.5 * (neck_a.y + neck_b.y), 0.5 * (neck_a.z + neck_b.z)),
                           hem);
  measure.sleeve_m = dist3(shoulder, cuff);
  measure.pattern_ease_m = pattern_ease_m;
  return measure;
}

void GEO_garment_sample_report(const GEO_GarmentSolveReport &solve,
                               const GEO_GarmentContactReport &contact,
                               const double seam_error_m,
                               const GEO_GarmentFingerprint &fingerprint,
                               const int current_revision,
                               GEO_GarmentSampleReport &r_report)
{
  r_report.uncalibrated = solve.uncalibrated || solve.calibration_version == 0;
  r_report.result_class = r_report.uncalibrated ? GEO_GARMENT_RESULT_PREVIEW :
                                                   GEO_GARMENT_RESULT_CALIBRATED;
  r_report.converged = solve.converged;
  r_report.warp_strain = solve.warp_strain;
  r_report.weft_strain = solve.weft_strain;
  r_report.shear_strain = solve.shear_strain;
  r_report.strain_is_pressure = false;
  r_report.seam_error_m = seam_error_m;
  r_report.contact_count = contact.face_hits + contact.edge_hits;
  r_report.fingerprint = fingerprint;
  r_report.fingerprint.hash = GEO_garment_document_hash(fingerprint.pattern_revision,
                                                        fingerprint.body_id,
                                                        fingerprint.mesh_vertex_count,
                                                        fingerprint.designed_ease_mm,
                                                        fingerprint.material_version);
  r_report.expired = current_revision != fingerprint.pattern_revision;
}

}  // namespace blender::geometry
