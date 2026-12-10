/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Analytic solids are a second geometry model beside legacy NURBS surfaces.
 * Plane, cylinder, sphere and torus are exact primitive types. Shell, draft,
 * hole and pattern are stored features. The mesh produced here is only the
 * viewport/display cache.
 */

#include <algorithm>
#include <cmath>

#include "MEM_guardedalloc.h"

#include "DNA_mesh_types.h"
#include "DNA_meshdata_types.h"
#include "DNA_object_types.h"
#include "DNA_solid_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_span.hh"
#include "BLI_utildefines.hh"
#include "BLI_vector.hh"

#include "BLT_translation.hh"

#include "BKE_anim_data.hh"
#include "BKE_geometry_set.hh"
#include "BKE_idtype.hh"
#include "BKE_lib_id.hh"
#include "BKE_lib_query.hh"
#include "BKE_main.hh"
#include "BKE_mesh.hh"
#include "BKE_object.hh"
#include "BKE_object_types.hh"
#include "BKE_solid.hh"

#include "DEG_depsgraph.hh"

#include "BLO_read_write.hh"

namespace blender::bke {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTau = 6.28318530717958647692f;

struct SolidBuild {
  Vector<float3> verts;
  Vector<int> corners;
  Vector<int> face_sizes;

  int add_vert(const float3 &p)
  {
    verts.append(p);
    return int(verts.size()) - 1;
  }

  void add_poly(Span<int> loop, const float3 &preferred_normal)
  {
    if (loop.size() < 3) {
      return;
    }
    const float3 a = verts[loop[0]];
    const float3 b = verts[loop[1]];
    const float3 c = verts[loop[2]];
    float3 n = math::cross(b - a, c - a);
    if (math::length_squared(n) < 1.0e-16f) {
      return;
    }
    const bool flip = math::dot(n, preferred_normal) < 0.0f;
    face_sizes.append(int(loop.size()));
    if (flip) {
      for (int i = int(loop.size()) - 1; i >= 0; i--) {
        corners.append(loop[i]);
      }
    }
    else {
      for (int index : loop) {
        corners.append(index);
      }
    }
  }

  void add_tri(int a, int b, int c, const float3 &preferred_normal)
  {
    const int idx[3] = {a, b, c};
    add_poly(Span<int>(idx, 3), preferred_normal);
  }

  void add_quad(int a, int b, int c, int d, const float3 &preferred_normal)
  {
    const int idx[4] = {a, b, c, d};
    add_poly(Span<int>(idx, 4), preferred_normal);
  }

  void compact()
  {
    if (corners.is_empty()) {
      verts.clear();
      return;
    }
    Vector<int> remap(verts.size(), -1);
    Vector<float3> used;
    for (int &corner : corners) {
      if (remap[corner] == -1) {
        remap[corner] = int(used.size());
        used.append(verts[corner]);
      }
      corner = remap[corner];
    }
    verts = std::move(used);
  }

  Mesh *finish(const bool smooth) const
  {
    if (verts.is_empty() || face_sizes.is_empty()) {
      return BKE_mesh_new_nomain(0, 0, 0, 0);
    }
    const int faces_num = int(face_sizes.size());
    const int corners_num = int(corners.size());
    Mesh *mesh = BKE_mesh_new_nomain(int(verts.size()), 0, faces_num, corners_num);
    mesh->vert_positions_for_write().copy_from(verts);
    MutableSpan<int> offsets = mesh->face_offsets_for_write();
    int corner = 0;
    for (int face : face_sizes.index_range()) {
      offsets[face] = corner;
      corner += face_sizes[face];
    }
    offsets[faces_num] = corner;
    mesh->corner_verts_for_write().copy_from(corners);
    mesh_calc_edges(*mesh, false, false);
    mesh_smooth_set(*mesh, smooth);
    mesh->tag_positions_changed();
    mesh->tag_overlapping_none();
    return mesh;
  }
};

struct Ring {
  int start = 0;
  int count = 0;
};

static int clamp_segs(const int segs)
{
  return std::clamp(segs, 3, 128);
}

static float draft_scale(const float z, const float z0, const float height, const float angle)
{
  const float span = std::max(height, 1.0e-6f);
  return std::max(0.05f, 1.0f + std::tan(angle) * ((z - z0) / span));
}

static Ring add_circle(SolidBuild &build, const float z, const float radius, const int segs)
{
  if (radius < 1.0e-6f) {
    return {build.add_vert(float3(0.0f, 0.0f, z)), 1};
  }
  const int start = int(build.verts.size());
  for (int i = 0; i < segs; i++) {
    const float a = kTau * float(i) / float(segs);
    build.add_vert(float3(radius * std::cos(a), radius * std::sin(a), z));
  }
  return {start, segs};
}

static void connect_rings(SolidBuild &build, const Ring a, const Ring b, const float3 &normal)
{
  if (a.count == 1 && b.count > 1) {
    for (int i = 0; i < b.count; i++) {
      const int i1 = (i + 1) % b.count;
      build.add_tri(a.start, b.start + i, b.start + i1, normal);
    }
  }
  else if (b.count == 1 && a.count > 1) {
    for (int i = 0; i < a.count; i++) {
      const int i1 = (i + 1) % a.count;
      build.add_tri(b.start, a.start + i1, a.start + i, normal);
    }
  }
  else if (a.count == b.count && a.count > 1) {
    for (int i = 0; i < a.count; i++) {
      const int i1 = (i + 1) % a.count;
      build.add_quad(a.start + i, a.start + i1, b.start + i1, b.start + i, normal);
    }
  }
}

static void add_disk(SolidBuild &build,
                     const float z,
                     const float radius_inner,
                     const float radius_outer,
                     const int segs,
                     const int radial_steps,
                     const float3 &normal)
{
  const int steps = std::max(radial_steps, 1);
  const float r0 = std::max(radius_inner, 0.0f);
  const float r1 = std::max(radius_outer, r0 + 1.0e-4f);
  Vector<Ring> rings;
  for (int j = 0; j <= steps; j++) {
    const float t = float(j) / float(steps);
    rings.append(add_circle(build, z, r0 + (r1 - r0) * t, segs));
  }
  for (int j = 0; j < steps; j++) {
    connect_rings(build, rings[j], rings[j + 1], normal);
  }
}

static void connect_cylinder_side(SolidBuild &build,
                                  const Ring a,
                                  const Ring b,
                                  const bool outward)
{
  if (a.count != b.count || a.count < 3) {
    return;
  }
  for (int i = 0; i < a.count; i++) {
    const int i1 = (i + 1) % a.count;
    const float3 mid = (build.verts[a.start + i] + build.verts[a.start + i1] +
                        build.verts[b.start + i] + build.verts[b.start + i1]) *
                       0.25f;
    float3 hint(mid.x, mid.y, 0.0f);
    if (math::length_squared(hint) < 1.0e-12f) {
      hint = float3(1.0f, 0.0f, 0.0f);
    }
    if (!outward) {
      hint = -hint;
    }
    build.add_quad(a.start + i, a.start + i1, b.start + i1, b.start + i, hint);
  }
}

static void add_cylinder(SolidBuild &build,
                         float radius,
                         float height,
                         int segs,
                         int v_res,
                         float draft,
                         float shell)
{
  radius = std::max(radius, 1.0e-4f);
  height = std::max(height, 1.0e-4f);
  segs = clamp_segs(segs);
  v_res = std::clamp(v_res, 1, 64);
  shell = std::max(shell, 0.0f);
  const float z0 = -0.5f * height;
  const int cap_steps = std::max(4, segs / 4);

  auto radius_at = [&](const float z, const bool inner) {
    float r = radius * draft_scale(z, z0, height, draft);
    if (inner) {
      r = std::max(r - shell, r * 0.2f);
    }
    return r;
  };

  Vector<Ring> outer;
  Vector<Ring> inner;
  for (int j = 0; j <= v_res; j++) {
    const float z = z0 + height * (float(j) / float(v_res));
    outer.append(add_circle(build, z, radius_at(z, false), segs));
    if (shell > 1.0e-6f) {
      inner.append(add_circle(build, z, radius_at(z, true), segs));
    }
  }
  for (int j = 0; j < v_res; j++) {
    connect_cylinder_side(build, outer[j], outer[j + 1], true);
    if (shell > 1.0e-6f) {
      connect_cylinder_side(build, inner[j], inner[j + 1], false);
    }
  }

  const float r_bottom = radius_at(z0, false);
  const float r_top = radius_at(z0 + height, false);
  if (shell > 1.0e-6f) {
    add_disk(build, z0, radius_at(z0, true), r_bottom, segs, cap_steps, float3(0.0f, 0.0f, -1.0f));
    add_disk(build,
             z0 + height,
             radius_at(z0 + height, true),
             r_top,
             segs,
             cap_steps,
             float3(0.0f, 0.0f, 1.0f));
  }
  else {
    add_disk(build, z0, 0.0f, r_bottom, segs, cap_steps, float3(0.0f, 0.0f, -1.0f));
    add_disk(build, z0 + height, 0.0f, r_top, segs, cap_steps, float3(0.0f, 0.0f, 1.0f));
  }
}

static void add_sphere(SolidBuild &build,
                       float radius,
                       int u_res,
                       int v_res,
                       float draft,
                       float shell)
{
  radius = std::max(radius, 1.0e-4f);
  u_res = clamp_segs(u_res);
  v_res = std::clamp(v_res, 2, 64);
  shell = std::max(shell, 0.0f);

  auto emit = [&](const float use_radius, const bool outward) {
    const int base = int(build.verts.size());
    auto index_of = [&](const int j, const int i) {
      if (j <= 0) {
        return base;
      }
      if (j >= v_res) {
        return base + 1 + (v_res - 1) * u_res;
      }
      return base + 1 + (j - 1) * u_res + (i % u_res);
    };
    const float z_pole = use_radius;
    build.add_vert(float3(0.0f, 0.0f, outward ? z_pole : z_pole));
    for (int j = 1; j < v_res; j++) {
      const float v = kPi * float(j) / float(v_res);
      const float z = use_radius * std::cos(v);
      const float ring = use_radius * std::sin(v) *
                         draft_scale(z, -radius, 2.0f * radius, draft);
      for (int i = 0; i < u_res; i++) {
        const float u = kTau * float(i) / float(u_res);
        build.add_vert(float3(ring * std::cos(u), ring * std::sin(u), z));
      }
    }
    build.add_vert(float3(0.0f, 0.0f, -use_radius));

    for (int j = 0; j < v_res; j++) {
      for (int i = 0; i < u_res; i++) {
        const int a = index_of(j, i);
        const int b = index_of(j, i + 1);
        const int c = index_of(j + 1, i + 1);
        const int d = index_of(j + 1, i);
        float3 hint = (build.verts[a] + build.verts[c]) * 0.5f;
        if (!outward) {
          hint = -hint;
        }
        if (a == b) {
          build.add_tri(a, d, c, hint);
        }
        else if (c == d) {
          build.add_tri(a, b, c, hint);
        }
        else {
          build.add_quad(a, b, c, d, hint);
        }
      }
    }
  };

  emit(radius, true);
  if (shell > 1.0e-6f) {
    emit(std::max(radius - shell, radius * 0.2f), false);
  }
}

static void add_torus(SolidBuild &build,
                      float major_radius,
                      float minor_radius,
                      int u_res,
                      int v_res,
                      float draft,
                      float shell)
{
  major_radius = std::max(major_radius, 1.0e-4f);
  minor_radius = std::clamp(minor_radius, 1.0e-4f, major_radius * 0.95f);
  u_res = clamp_segs(u_res);
  v_res = clamp_segs(v_res);
  shell = std::max(shell, 0.0f);

  auto emit = [&](const float tube, const bool outward) {
    const int base = int(build.verts.size());
    for (int i = 0; i < u_res; i++) {
      const float u = kTau * float(i) / float(u_res);
      for (int j = 0; j < v_res; j++) {
        const float v = kTau * float(j) / float(v_res);
        const float cz = tube * std::sin(v);
        const float radial = major_radius + tube * std::cos(v);
        const float scale = draft_scale(cz, -minor_radius, 2.0f * minor_radius, draft);
        build.add_vert(float3(radial * scale * std::cos(u), radial * scale * std::sin(u), cz));
      }
    }
    auto at = [&](const int i, const int j) {
      return base + (i % u_res) * v_res + (j % v_res);
    };
    for (int i = 0; i < u_res; i++) {
      const float u = kTau * (float(i) + 0.5f) / float(u_res);
      for (int j = 0; j < v_res; j++) {
        const float v = kTau * (float(j) + 0.5f) / float(v_res);
        float3 hint(std::cos(v) * std::cos(u), std::cos(v) * std::sin(u), std::sin(v));
        if (!outward) {
          hint = -hint;
        }
        build.add_quad(at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1), hint);
      }
    }
  };

  emit(minor_radius, true);
  if (shell > 1.0e-6f) {
    emit(std::max(minor_radius - shell, minor_radius * 0.2f), false);
  }
}

static void add_plane(SolidBuild &build,
                      float width,
                      float depth,
                      int u_res,
                      int v_res,
                      float draft,
                      float shell)
{
  width = std::max(width, 1.0e-4f);
  depth = std::max(depth, 1.0e-4f);
  u_res = std::clamp(u_res, 1, 128);
  v_res = std::clamp(v_res, 1, 128);
  shell = std::max(shell, 0.0f);
  const float z0 = (shell > 1.0e-6f) ? -0.5f * shell : 0.0f;
  const float z1 = (shell > 1.0e-6f) ? 0.5f * shell : 0.0f;
  const int layers = (shell > 1.0e-6f) ? 2 : 1;
  const int nu = u_res + 1;
  const int nv = v_res + 1;

  auto place = [&](const float x, const float y, const float z) {
    return float3(x + z * std::tan(draft), y, z);
  };
  auto index_of = [&](const int layer, const int ix, const int iy) {
    return layer * nu * nv + iy * nu + ix;
  };

  for (int layer = 0; layer < layers; layer++) {
    const float z = (layer == 0) ? z0 : z1;
    for (int iy = 0; iy < nv; iy++) {
      const float y = -0.5f * depth + depth * (float(iy) / float(v_res));
      for (int ix = 0; ix < nu; ix++) {
        const float x = -0.5f * width + width * (float(ix) / float(u_res));
        build.add_vert(place(x, y, z));
      }
    }
  }

  auto add_grid = [&](const int layer, const float3 &normal) {
    for (int iy = 0; iy < v_res; iy++) {
      for (int ix = 0; ix < u_res; ix++) {
        const int a = index_of(layer, ix, iy);
        const int b = index_of(layer, ix + 1, iy);
        const int c = index_of(layer, ix + 1, iy + 1);
        const int d = index_of(layer, ix, iy + 1);
        build.add_quad(a, b, c, d, normal);
      }
    }
  };

  if (layers == 1) {
    add_grid(0, float3(0.0f, 0.0f, 1.0f));
    add_grid(0, float3(0.0f, 0.0f, -1.0f));
    return;
  }

  add_grid(0, float3(0.0f, 0.0f, -1.0f));
  add_grid(1, float3(0.0f, 0.0f, 1.0f));

  auto side = [&](const int ix0, const int iy0, const int ix1, const int iy1, const float3 &hint) {
    build.add_quad(index_of(0, ix0, iy0),
                   index_of(0, ix1, iy1),
                   index_of(1, ix1, iy1),
                   index_of(1, ix0, iy0),
                   hint);
  };
  for (int ix = 0; ix < u_res; ix++) {
    side(ix, 0, ix + 1, 0, float3(0.0f, -1.0f, 0.0f));
    side(ix + 1, v_res, ix, v_res, float3(0.0f, 1.0f, 0.0f));
  }
  for (int iy = 0; iy < v_res; iy++) {
    side(0, iy + 1, 0, iy, float3(-1.0f, 0.0f, 0.0f));
    side(u_res, iy, u_res, iy + 1, float3(1.0f, 0.0f, 0.0f));
  }
}

struct Hole {
  float3 center;
  float3 axis;
  float radius = 0.0f;
  float depth = 0.0f;

  float axial(const float3 &p) const
  {
    return math::dot(p - center, axis);
  }

  bool contains_point(const float3 &p) const
  {
    if (radius <= 1.0e-8f) {
      return false;
    }
    const float t = axial(p);
    if (std::abs(t) > 0.5f * depth) {
      return false;
    }
    const float3 radial = (p - center) - axis * t;
    return math::length_squared(radial) < radius * radius;
  }
};

static Hole hole_from_feature(const AnalyticFeature &feature)
{
  Hole hole;
  hole.center = float3(feature.center);
  hole.axis = float3(feature.axis);
  if (math::length_squared(hole.axis) < 1.0e-12f) {
    hole.axis = float3(0.0f, 0.0f, 1.0f);
  }
  else {
    hole.axis = math::normalize(hole.axis);
  }
  hole.radius = std::max(feature.radius, 0.0f);
  hole.depth = std::max(feature.depth, 0.0f);
  return hole;
}

static void axis_bounds(const SolidBuild &build,
                        const Hole &hole,
                        float &r_min,
                        float &r_max)
{
  r_min = 1.0e30f;
  r_max = -1.0e30f;
  for (const float3 &p : build.verts) {
    const float t = hole.axial(p);
    r_min = std::min(r_min, t);
    r_max = std::max(r_max, t);
  }
  if (build.verts.is_empty()) {
    r_min = 0.0f;
    r_max = 0.0f;
  }
}

static void remove_faces_in_hole(SolidBuild &build, const Hole &hole)
{
  Vector<int> new_corners;
  Vector<int> new_sizes;
  int corner = 0;
  for (const int n : build.face_sizes) {
    float3 centroid(0.0f);
    for (int k = 0; k < n; k++) {
      centroid += build.verts[build.corners[corner + k]];
    }
    centroid /= float(std::max(n, 1));
    if (!hole.contains_point(centroid)) {
      new_sizes.append(n);
      for (int k = 0; k < n; k++) {
        new_corners.append(build.corners[corner + k]);
      }
    }
    corner += n;
  }
  build.corners = std::move(new_corners);
  build.face_sizes = std::move(new_sizes);
}

static void ortho_basis(const float3 &axis, float3 &u, float3 &v)
{
  const float3 tmp = (std::abs(axis.z) < 0.9f) ? float3(0.0f, 0.0f, 1.0f) :
                                                 float3(1.0f, 0.0f, 0.0f);
  u = math::normalize(math::cross(axis, tmp));
  v = math::cross(axis, u);
}

static void add_hole_wall(SolidBuild &build, const Hole &hole)
{
  if (hole.radius <= 1.0e-6f || hole.depth <= 1.0e-6f) {
    return;
  }
  float solid_min = 0.0f;
  float solid_max = 0.0f;
  axis_bounds(build, hole, solid_min, solid_max);
  const float hole_min = -0.5f * hole.depth;
  const float hole_max = 0.5f * hole.depth;
  const float a0 = std::max(hole_min, solid_min);
  const float a1 = std::min(hole_max, solid_max);
  if (a1 - a0 < 1.0e-5f) {
    return;
  }

  float3 u, v;
  ortho_basis(hole.axis, u, v);
  constexpr int segs = 24;
  const float3 origin0 = hole.center + hole.axis * a0;
  const float3 origin1 = hole.center + hole.axis * a1;
  const int ring0 = int(build.verts.size());
  for (int i = 0; i < segs; i++) {
    const float a = kTau * float(i) / float(segs);
    const float3 radial = (u * std::cos(a) + v * std::sin(a)) * hole.radius;
    build.add_vert(origin0 + radial);
  }
  const int ring1 = int(build.verts.size());
  for (int i = 0; i < segs; i++) {
    const float a = kTau * float(i) / float(segs);
    const float3 radial = (u * std::cos(a) + v * std::sin(a)) * hole.radius;
    build.add_vert(origin1 + radial);
  }
  for (int i = 0; i < segs; i++) {
    const int i1 = (i + 1) % segs;
    const float3 mid = (build.verts[ring0 + i] + build.verts[ring1 + i]) * 0.5f;
    const float t = hole.axial(mid);
    const float3 on_axis = hole.center + hole.axis * t;
    /* Material is outside the hole, so the wall faces the void. */
    build.add_quad(ring0 + i, ring0 + i1, ring1 + i1, ring1 + i, on_axis - mid);
  }

  const bool cap_low = hole_min > solid_min + 1.0e-3f;
  const bool cap_high = hole_max < solid_max - 1.0e-3f;
  if (cap_low) {
    const int center = build.add_vert(origin0);
    for (int i = 0; i < segs; i++) {
      const int i1 = (i + 1) % segs;
      build.add_tri(center, ring0 + i1, ring0 + i, -hole.axis);
    }
  }
  if (cap_high) {
    const int center = build.add_vert(origin1);
    for (int i = 0; i < segs; i++) {
      const int i1 = (i + 1) % segs;
      build.add_tri(center, ring1 + i, ring1 + i1, hole.axis);
    }
  }
}

static void apply_hole(SolidBuild &build, const AnalyticFeature &feature)
{
  const Hole hole = hole_from_feature(feature);
  if (hole.radius <= 1.0e-8f) {
    return;
  }
  remove_faces_in_hole(build, hole);
  add_hole_wall(build, hole);
}

static void apply_pattern(SolidBuild &build, const AnalyticFeature &feature)
{
  const int count = std::clamp(feature.count, 1, 64);
  if (count <= 1 || build.verts.is_empty()) {
    return;
  }
  float3 dir(feature.axis);
  if (math::length_squared(dir) < 1.0e-12f) {
    dir = float3(1.0f, 0.0f, 0.0f);
  }
  else {
    dir = math::normalize(dir);
  }
  const Vector<float3> src_verts = build.verts;
  const Vector<int> src_corners = build.corners;
  const Vector<int> src_sizes = build.face_sizes;
  build.verts.clear();
  build.corners.clear();
  build.face_sizes.clear();
  for (int copy = 0; copy < count; copy++) {
    const int base = int(build.verts.size());
    const float3 offset = dir * (feature.spacing * float(copy));
    for (const float3 &p : src_verts) {
      build.verts.append(p + offset);
    }
    for (const int corner : src_corners) {
      build.corners.append(corner + base);
    }
    build.face_sizes.extend(src_sizes);
  }
}

static void apply_draft_mesh(SolidBuild &build, const float angle)
{
  if (std::abs(angle) < 1.0e-8f || build.verts.is_empty()) {
    return;
  }
  float z0 = 1.0e30f;
  float z1 = -1.0e30f;
  for (const float3 &p : build.verts) {
    z0 = std::min(z0, p.z);
    z1 = std::max(z1, p.z);
  }
  const float height = std::max(z1 - z0, 1.0e-6f);
  for (float3 &p : build.verts) {
    const float scale = draft_scale(p.z, z0, height, angle);
    p.x *= scale;
    p.y *= scale;
  }
}

static void apply_shell_mesh(SolidBuild &build, const float thickness)
{
  if (thickness <= 1.0e-6f || build.verts.is_empty() || build.face_sizes.is_empty()) {
    return;
  }
  Vector<float3> normals(build.verts.size(), float3(0.0f));
  int corner = 0;
  for (const int n : build.face_sizes) {
    if (n >= 3) {
      const float3 a = build.verts[build.corners[corner]];
      const float3 b = build.verts[build.corners[corner + 1]];
      const float3 c = build.verts[build.corners[corner + 2]];
      const float3 face_n = math::cross(b - a, c - a);
      for (int k = 0; k < n; k++) {
        normals[build.corners[corner + k]] += face_n;
      }
    }
    corner += n;
  }
  for (float3 &n : normals) {
    if (math::length_squared(n) > 1.0e-16f) {
      n = math::normalize(n);
    }
    else {
      n = float3(0.0f, 0.0f, 1.0f);
    }
  }

  const int vert_count = int(build.verts.size());
  const Vector<int> old_corners = build.corners;
  const Vector<int> old_sizes = build.face_sizes;
  /* Existing faces become the inner wall. */
  int cursor = 0;
  build.corners.clear();
  for (const int n : old_sizes) {
    for (int k = n - 1; k >= 0; k--) {
      build.corners.append(old_corners[cursor + k]);
    }
    cursor += n;
  }
  for (int i = 0; i < vert_count; i++) {
    build.verts.append(build.verts[i] + normals[i] * thickness);
  }
  cursor = 0;
  for (const int n : old_sizes) {
    build.face_sizes.append(n);
    for (int k = 0; k < n; k++) {
      build.corners.append(old_corners[cursor + k] + vert_count);
    }
    cursor += n;
  }
}

static void realize_primitive(SolidBuild &build,
                              const AnalyticSolid &solid,
                              const float draft,
                              const float shell)
{
  const int u = solid.tess_u > 0 ? solid.tess_u : 32;
  const int v = solid.tess_v > 0 ? solid.tess_v : 16;
  switch (solid.primitive) {
    case ANALYTIC_SOLID_PLANE:
      add_plane(build, solid.width, solid.depth, u, v, draft, shell);
      break;
    case ANALYTIC_SOLID_SPHERE:
      add_sphere(build, solid.radius, u, v, draft, shell);
      break;
    case ANALYTIC_SOLID_TORUS:
      add_torus(build, solid.radius, solid.radius_minor, u, v, draft, shell);
      break;
    case ANALYTIC_SOLID_CYLINDER:
    default:
      add_cylinder(build, solid.radius, solid.height, u, std::max(v / 2, 1), draft, shell);
      break;
  }
}

}  // namespace blender::bke

namespace blender {

Mesh *BKE_solid_tessellate(const AnalyticSolid *solid)
{
  using namespace blender::bke;
  if (solid == nullptr) {
    return BKE_mesh_new_nomain(0, 0, 0, 0);
  }

  SolidBuild build;
  float draft = 0.0f;
  float shell = 0.0f;
  bool realized = false;
  auto realize = [&]() {
    if (realized) {
      return;
    }
    realize_primitive(build, *solid, draft, shell);
    realized = true;
  };

    for (const AnalyticFeature &feature_ref : listbase_typed<const AnalyticFeature>(solid->features)) {
    const AnalyticFeature * feature = &feature_ref;
    switch (feature->type) {
      case ANALYTIC_FEATURE_SHELL:
        if (!realized) {
          shell += std::max(feature->thickness, 0.0f);
        }
        else {
          apply_shell_mesh(build, feature->thickness);
        }
        break;
      case ANALYTIC_FEATURE_DRAFT:
        if (!realized) {
          draft += feature->angle;
        }
        else {
          apply_draft_mesh(build, feature->angle);
        }
        break;
      case ANALYTIC_FEATURE_HOLE:
        realize();
        apply_hole(build, *feature);
        break;
      case ANALYTIC_FEATURE_PATTERN:
        realize();
        apply_pattern(build, *feature);
        break;
      default:
        break;
    }
  }
  realize();
  build.compact();
  const bool smooth = solid->primitive != ANALYTIC_SOLID_PLANE;
  return build.finish(smooth);
}

static void solid_init_data(ID *id)
{
  AnalyticSolid *solid = (AnalyticSolid *)id;
  BLI_assert(memory_is_zero((const char *)solid + OFFSETOF_STRUCT_AFTER(solid, id),
                           sizeof(*solid) - OFFSETOF_STRUCT_AFTER(solid, id)));
  solid->primitive = ANALYTIC_SOLID_CYLINDER;
  solid->radius = 1.0f;
  solid->radius_minor = 0.25f;
  solid->height = 2.0f;
  solid->width = 2.0f;
  solid->depth = 2.0f;
  solid->tess_u = 32;
  solid->tess_v = 16;
  BLI_listbase_clear(&solid->features);
}

static void solid_copy_data(Main * /*bmain*/,
                            std::optional<Library *> /*owner_library*/,
                            ID *id_dst,
                            const ID *id_src,
                            const int /*flag*/)
{
  AnalyticSolid *dst = (AnalyticSolid *)id_dst;
  const AnalyticSolid *src = (const AnalyticSolid *)id_src;
  BLI_duplicatelist(&dst->features, &src->features);
}

static void solid_free_data(ID *id)
{
  AnalyticSolid *solid = (AnalyticSolid *)id;
  BKE_animdata_free(&solid->id, false);
  BLI_freelistN(&solid->features);
}

static void solid_foreach_id(ID * /*id*/, LibraryForeachIDData * /*data*/)
{
  /* Features store parameters only. They do not reference other IDs. */
}

static void solid_blend_write(BlendWriter *writer, ID *id, const void *id_address)
{
  AnalyticSolid *solid = (AnalyticSolid *)id;
  writer->write_id_struct(id_address, solid);
  BKE_id_blend_write(writer, &solid->id);
  writer->write_struct_list(&solid->features);
}

static void solid_blend_read_data(BlendDataReader *reader, ID *id)
{
  AnalyticSolid *solid = (AnalyticSolid *)id;
  BLO_read_struct_list(reader, AnalyticFeature, &solid->features);
}

IDTypeInfo IDType_ID_AS = {
    /*id_code*/ AnalyticSolid::id_type,
    /*id_filter*/ FILTER_ID_AS,
    /*dependencies_id_types*/ 0,
    /*main_listbase_index*/ INDEX_ID_AS,
    /*struct_size*/ sizeof(AnalyticSolid),
    /*name*/ "AnalyticSolid",
    /*name_plural*/ N_("analytic solids"),
    /*translation_context*/ BLT_I18NCONTEXT_ID_ID,
    /*flags*/ IDTYPE_FLAGS_APPEND_IS_REUSABLE,
    /*asset_type_info*/ nullptr,

    /*init_data*/ solid_init_data,
    /*copy_data*/ solid_copy_data,
    /*free_data*/ solid_free_data,
    /*sanitize_data*/ nullptr,
    /*make_local*/ nullptr,
    /*foreach_id*/ solid_foreach_id,
    /*foreach_cache*/ nullptr,
    /*foreach_path*/ nullptr,
    /*foreach_working_space_color*/ nullptr,
    /*foreach_asset_weak_reference*/ nullptr,
    /*owner_pointer_get*/ nullptr,
    /*foreach_embedded_id*/ nullptr,

    /*blend_write*/ solid_blend_write,
    /*blend_read_data*/ solid_blend_read_data,
    /*blend_read_after_liblink*/ nullptr,

    /*blend_read_undo_preserve*/ nullptr,

    /*lib_override_apply_post*/ nullptr,
};

AnalyticSolid *BKE_solid_add(Main *bmain, const char *name)
{
  return BKE_id_new<AnalyticSolid>(bmain, name);
}

AnalyticFeature *BKE_solid_feature_add(AnalyticSolid *solid, const int type)
{
  AnalyticFeature *feature = MEM_callocN<AnalyticFeature>(__func__);
  feature->type = type;
  feature->axis[2] = 1.0f;
  feature->thickness = 0.2f;
  feature->angle = 0.17453292f;
  feature->radius = 0.35f;
  feature->depth = 100.0f;
  feature->count = 3;
  feature->spacing = 3.0f;
  BLI_addtail(&solid->features, feature);
  return feature;
}

void BKE_solid_data_update(Depsgraph * /*depsgraph*/, Scene * /*scene*/, Object *object)
{
  BLI_assert(object->type == OB_ANALYTIC);
  BKE_object_free_derived_caches(object);

  const AnalyticSolid *solid = reinterpret_cast<const AnalyticSolid *>(object->data);
  Mesh *mesh = BKE_solid_tessellate(solid);
  /* The mesh is display cache. Object type stays OB_ANALYTIC, so the depsgraph
   * instances this mesh for viewport drawing and selection. */
  object->runtime->geometry_set_eval = new blender::bke::GeometrySet(
      blender::bke::GeometrySet::from_mesh(mesh));
}

}  // namespace blender
