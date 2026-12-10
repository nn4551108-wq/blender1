/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The planar sheet (GN10a of memo/geometry_nodes_port_plan.md). Each face is built as the
 * extrusion of its region is, and then only its start cap is kept: the edges of the cap lie on
 * the curves the walls gave it, so a line of the sketch is a line, an arc a circle, a spline a
 * free curve, never the samples the cap was first trimmed with. The faces of one sheet are made
 * one by one and copied into the first.
 */

#include <algorithm>
#include <cfloat>
#include <cmath>

#include "BLI_string.hh"
#include "BKE_nurbs_deriv.hh"

#include "MEM_guardedalloc.h"

#include "DNA_curve_types.h"
#include "DNA_object_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_vector.hh"

#include "BKE_curve.hh"
#include "BKE_lib_id.hh"
#include "BKE_object.hh"
#include "BKE_object_types.hh"
#include "BKE_sheet_kernel.hh"

#include "GEO_sheet.hh"
#include "GEO_sheet_nodes.hh"
#include "GEO_sheet_planar.hh"
#include "GEO_sheet_sketch_feature.hh"

namespace blender {

/** Move the points of `nu` by `m`; their weights stay. */
static void planar_nurb_transform(Nurb *nu, const float4x4 &m)
{
  const int n = nu->pntsu * std::max<int>(nu->pntsv, 1);
  for (int i = 0; i < n; i++) {
    const float3 p = math::transform_point(m, float3(nu->bp[i].vec));
    copy_v3_v3(nu->bp[i].vec, p);
  }
}

/** How far the extrusion that makes a face goes: a quarter of its size, so walls never meet. */
static float planar_depth(const Span<Nurb *> profiles)
{
  float3 lo(FLT_MAX), hi(-FLT_MAX);
  for (const Nurb *nu : profiles) {
    const int n = nu->pntsu * std::max<int>(nu->pntsv, 1);
    for (int i = 0; i < n; i++) {
      lo = math::min(lo, float3(nu->bp[i].vec));
      hi = math::max(hi, float3(nu->bp[i].vec));
    }
  }
  const float size = (lo.x <= hi.x) ? math::distance(lo, hi) : 0.0f;
  return std::max(0.25f * size, 1.0e-3f);
}

/**
 * One planar face from `face`, whose curves it frees, on a body outside of Main: `number` is its
 * place among the faces of the sheet. Null with `r_why` set when it cannot be built.
 */
static Object *planar_face_body(SketchFace &face,
                                const float4x4 &to_local,
                                const int number,
                                const char **r_why)
{
  for (Nurb *nu : face.profiles) {
    planar_nurb_transform(nu, to_local);
  }
  const float3 normal = math::normalize(math::transform_direction(to_local, float3(face.normal)));
  const float3 dir = normal * planar_depth(face.profiles);
  Vector<Nurb *> parts;
  const char *err = nullptr;
  const bool built = build_feature_parts(face.profiles, dir, parts, &err, face.loop_sizes);
  const Vector<int> loop_sizes = face.loop_sizes;
  const Vector<int> wall_uids = face.wall_uids;
  face.free();
  if (!built || parts.size() < 3) {
    free_prism(parts);
    *r_why = (err != nullptr) ? err : "Could not build the face of a region";
    return nullptr;
  }
  Object *ob = ed_sheet_node_surface_new(parts[0], "Planar");
  Curve *cu = id_cast<Curve *>(ob->data);
  for (int i = 1; i < parts.size(); i++) {
    parts[i]->resolu = SKIN_RES;
    parts[i]->resolv = SKIN_RES;
    BLI_addtail(&cu->nurb, parts[i]);
  }
  const int walls = int(parts.size()) - 2;
  ed_sheet_feature_loops(ob, walls, loop_sizes);
  ed_sheet_note_extrusion(ob, 0, walls, 2, wall_uids);
  if (!ed_sheet_planar_cap(ob, walls, number)) {
    ed_sheet_node_surface_free(ob);
    *r_why = "The face of a region has no edges";
    return nullptr;
  }
  return ob;
}

bool ed_sheet_thicken_planar(Object *ob,
                             const float thickness,
                             int *r_made,
                             const char **r_error)
{
  Vector<SketchFace> faces;
  if (!ed_sheet_planar_profiles(ob, thickness, faces, r_error)) {
    for (SketchFace &face : faces) {
      face.free();
    }
    return false;
  }
  Object *result = nullptr;
  bool ok = true;
  for (const int i : faces.index_range()) {
    SketchFace &face = faces[i];
    if (!ok) {
      face.free();
      continue;
    }
    Vector<Nurb *> parts;
    const float3 direction = float3(face.normal) * thickness;
    ok = build_feature_parts(face.profiles, direction, parts, r_error, face.loop_sizes);
    if (!ok || parts.size() < 3) {
      free_prism(parts);
      face.free();
      ok = false;
      continue;
    }
    Object *part = ed_sheet_node_surface_new(parts[0], "Thicken Planar");
    Curve *cu = id_cast<Curve *>(part->data);
    for (int j = 1; j < parts.size(); j++) {
      BLI_addtail(&cu->nurb, parts[j]);
    }
    const int walls = int(parts.size()) - 2;
    ed_sheet_feature_loops(part, walls, face.loop_sizes);
    ed_sheet_note_extrusion(part, 0, walls, 2, face.wall_uids);
    ed_sheet_planar_number(part, i);
    face.free();
    if (result == nullptr) {
      result = part;
    }
    else {
      ok = ed_sheet_take_body(result, part);
      ed_sheet_node_surface_free(part);
    }
  }
  if (ok && result != nullptr) {
    Curve *cu = id_cast<Curve *>(ob->data);
    Curve *made = id_cast<Curve *>(result->data);
    bke::sheet::remap_objects(*made, [&](Object *other) { return other == result ? ob : other; });
    *r_made = BLI_listbase_count(&made->sheet_faces) - BLI_listbase_count(&cu->sheet_faces);
    BKE_curve_sheet_swap(cu, made);
    ed_sheet_delta_reset(cu);
  }
  if (result != nullptr) {
    ed_sheet_node_surface_free(result);
  }
  return ok && result != nullptr;
}

namespace sheet_op {


struct PlanarCurveLoop {
  Vector<Nurb *> curves;
  Vector<float3> samples;
  Vector<float2> polygon;
  float area = 0.0f;
  int parent = -1;
  int depth = 0;
};

static bool planar_curve_point(const Nurb *nu, const float t, float3 &point)
{
  const int end = (nu->flagu & CU_NURB_CYCLIC) ? nu->pntsu + nu->orderu - 1 : nu->pntsu;
  const float u = math::interpolate(nu->knotsu[nu->orderu - 1], nu->knotsu[end], t);
  bke::nurbs_deriv::CurveDeriv3<float> value;
  if (!bke::nurbs_deriv::eval_curve(nu, u, value)) {
    return false;
  }
  point = value.point;
  return true;
}

static bool planar_polygon_contains(const Span<float2> polygon, const float2 point)
{
  bool inside = false;
  for (int i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const float2 a = polygon[j], b = polygon[i];
    if ((a.y > point.y) != (b.y > point.y) &&
        point.x < (b.x - a.x) * (point.y - a.y) / (b.y - a.y) + a.x)
    {
      inside = !inside;
    }
  }
  return inside;
}

Result planar_curves(Body &body, const Span<Nurb *> profiles, const Context &ctx)
{
  Vector<Nurb *> curves;
  auto release = [&]() {
    for (Nurb *nu : curves) {
      BKE_nurb_free(nu);
    }
  };
  /* A polyline's corners are distinct exact walls, as a rectangle from a sketch is. */
  for (const Nurb *profile : profiles) {
    if (!profile || !profile->bp || !profile->knotsu || profile->pntsv > 1) {
      release();
      return Result::failed("Planar Sheet needs curves, not surfaces");
    }
    if (profile->orderu == 2 && profile->pntsu > 2) {
      const int segments = profile->pntsu - ((profile->flagu & CU_NURB_CYCLIC) ? 0 : 1);
      for (int i = 0; i < segments; i++) {
        Nurb *line = BKE_nurb_duplicate(profile);
        MEM_freeN(line->bp);
        MEM_SAFE_FREE(line->knotsu);
        line->pntsu = 2;
        line->flagu = CU_NURB_ENDPOINT;
        line->bp = MEM_calloc_arrayN<BPoint>(2, __func__);
        line->bp[0] = profile->bp[i];
        line->bp[1] = profile->bp[(i + 1) % profile->pntsu];
        BKE_nurb_knot_calc_u(line);
        curves.append(line);
      }
    }
    else {
      curves.append(BKE_nurb_duplicate(profile));
    }
  }
  if (curves.is_empty()) {
    return Result::failed("Planar Sheet needs a closed boundary");
  }
  float3 lo(FLT_MAX), hi(-FLT_MAX);
  Vector<float3> controls;
  for (Nurb *nu : curves) {
    for (int i = 0; i < nu->pntsu; i++) {
      const float3 p(nu->bp[i].vec);
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        release();
        return Result::failed("A boundary has a non-finite control point");
      }
      controls.append(p);
      lo = math::min(lo, p);
      hi = math::max(hi, p);
    }
  }
  const float tolerance = std::max(1.0e-5f, math::distance(lo, hi) * 1.0e-6f);
  const float3 origin = controls[0];
  float3 axis(0), normal(0);
  for (const float3 p : controls) {
    if (math::length_squared(p - origin) > math::length_squared(axis)) {
      axis = p - origin;
    }
  }
  for (const float3 p : controls) {
    const float3 n = math::cross(axis, p - origin);
    if (math::length_squared(n) > math::length_squared(normal)) {
      normal = n;
    }
  }
  if (math::length_squared(normal) < 1.0e-18f) {
    release();
    return Result::failed("The boundaries do not define a plane");
  }
  normal = math::normalize(normal);
  int dominant = 0;
  for (int i = 1; i < 3; i++) {
    if (std::abs(normal[i]) > std::abs(normal[dominant])) {
      dominant = i;
    }
  }
  if (normal[dominant] < 0) {
    normal = -normal;
  }
  axis = math::normalize(axis);
  const float3 axis_y = math::cross(normal, axis);
  float deviation = 0.0f;
  for (const float3 p : controls) {
    deviation = std::max(deviation, std::abs(math::dot(p - origin, normal)));
  }
  if (deviation > tolerance) {
    char message[160];
    SNPRINTF(message, "The curves are not coplanar: maximum deviation %.9g (tolerance %.9g)",
             double(deviation), double(tolerance));
    release();
    return Result::failed(message);
  }
  Vector<float3> starts, ends;
  for (Nurb *nu : curves) {
    float3 start, end;
    if (!planar_curve_point(nu, 0.0f, start) || !planar_curve_point(nu, 1.0f, end)) {
      release();
      return Result::failed("A boundary curve cannot be evaluated");
    }
    starts.append(start);
    ends.append(end);
  }
  Vector<bool> used(curves.size(), false);
  Vector<PlanarCurveLoop> loops;
  const float tol_sq = tolerance * tolerance;
  for (const int first : curves.index_range()) {
    if (used[first]) {
      continue;
    }
    PlanarCurveLoop loop;
    used[first] = true;
    loop.curves.append(curves[first]);
    float3 tail = ends[first];
    while (math::distance_squared(tail, starts[first]) > tol_sq) {
      int next = -1;
      bool reverse = false;
      for (const int j : curves.index_range()) {
        if (used[j]) {
          continue;
        }
        const bool at_start = math::distance_squared(tail, starts[j]) <= tol_sq;
        const bool at_end = math::distance_squared(tail, ends[j]) <= tol_sq;
        if (at_start || at_end) {
          if (next >= 0) {
            release();
            return Result::failed("The boundary branches at an endpoint");
          }
          next = j;
          reverse = !at_start;
        }
      }
      if (next < 0) {
        release();
        return Result::failed("The curves do not join into closed loops");
      }
      used[next] = true;
      if (reverse) {
        BKE_nurb_direction_switch(curves[next]);
      }
      loop.curves.append(curves[next]);
      tail = reverse ? starts[next] : ends[next];
    }
    for (Nurb *nu : loop.curves) {
      const int count = nu->orderu == 2 ? 1 : std::max(64, int(nu->pntsu) * 8);
      for (int i = 0; i < count; i++) {
        float3 p;
        if (!planar_curve_point(nu, float(i) / count, p)) {
          release();
          return Result::failed("A boundary curve cannot be evaluated");
        }
        loop.samples.append(p);
        loop.polygon.append(float2(math::dot(p - origin, axis), math::dot(p - origin, axis_y)));
      }
    }
    for (const int i : loop.polygon.index_range()) {
      const float2 a = loop.polygon[i], b = loop.polygon[(i + 1) % loop.polygon.size()];
      loop.area += (a.x * b.y - a.y * b.x) * 0.5f;
    }
    if (std::abs(loop.area) < tol_sq) {
      release();
      return Result::failed("A boundary has zero area or crosses itself");
    }
    loops.append(std::move(loop));
  }
  /* Reject crossings before containment: nested touching/crossing rings are not holes. */
  auto cross = [](const float2 a, const float2 b) { return a.x * b.y - a.y * b.x; };
  for (const int a : loops.index_range()) {
    for (const int b : loops.index_range()) {
      if (b < a) {
        continue;
      }
      for (const int i : loops[a].polygon.index_range()) {
        const auto &pa = loops[a].polygon;
        const auto &pb = loops[b].polygon;
        const float2 p = pa[i], r = pa[(i + 1) % pa.size()] - p;
        for (const int j : pb.index_range()) {
          if (a == b && (j <= i || j == i + 1 || (i == 0 && j == pa.size() - 1))) {
            continue;
          }
          const float2 q = pb[j], s = pb[(j + 1) % pb.size()] - q;
          const float den = cross(r, s);
          if (std::abs(den) < 1.0e-12f) {
            continue;
          }
          const float t = cross(q - p, s) / den, u = cross(q - p, r) / den;
          if (t >= 0.0f && t <= 1.0f && u >= 0.0f && u <= 1.0f) {
            release();
            return Result::failed("The planar boundary loops intersect");
          }
        }
      }
    }
  }
  for (const int i : loops.index_range()) {
    float parent_area = FLT_MAX;
    for (const int j : loops.index_range()) {
      if (i != j && std::abs(loops[j].area) > std::abs(loops[i].area) &&
          std::abs(loops[j].area) < parent_area &&
          planar_polygon_contains(loops[j].polygon, loops[i].polygon[0]))
      {
        loops[i].parent = j;
        parent_area = std::abs(loops[j].area);
      }
    }
  }
  for (PlanarCurveLoop &loop : loops) {
    for (int p = loop.parent; p >= 0; p = loops[p].parent) {
      loop.depth++;
    }
    const bool reverse = (loop.area < 0.0f) != bool(loop.depth % 2);
    if (reverse) {
      std::reverse(loop.curves.begin(), loop.curves.end());
      for (Nurb *nu : loop.curves) {
        BKE_nurb_direction_switch(nu);
      }
    }
  }
  Result result = run(body, ctx, [&](Object *host, Result &r) {
    Object *made = nullptr;
    const char *why = nullptr;
    int number = 0;
    for (const int i : loops.index_range()) {
      if (loops[i].depth % 2 || why) {
        continue;
      }
      SketchFace face;
      copy_v3_v3(face.normal, normal);
      auto append_loop = [&](PlanarCurveLoop &loop) {
        face.loop_sizes.append(loop.curves.size());
        for (Nurb *nu : loop.curves) {
          face.profiles.append(BKE_nurb_duplicate(nu));
          face.wall_uids.append(nu->charidx);
        }
      };
      append_loop(loops[i]);
      for (PlanarCurveLoop &hole : loops) {
        if (hole.parent == i && hole.depth % 2) {
          append_loop(hole);
        }
      }
      Object *part = planar_face_body(face, math::invert(body.to_world), number++, &why);
      if (!part) {
        continue;
      }
      if (!made) {
        made = part;
      }
      else {
        if (!ed_sheet_take_body(made, part)) {
          why = "The planar faces could not be put in one sheet";
        }
        ed_sheet_node_surface_free(part);
      }
    }
    if (made && !why) {
      Curve *cu = id_cast<Curve *>(made->data);
      bke::sheet::remap_objects(*cu, [&](Object *other) { return other == made ? host : other; });
      BKE_curve_sheet_swap(body.cu, cu);
      ed_sheet_delta_reset(body.cu);
      r.ok = true;
    }
    if (made) {
      ed_sheet_node_surface_free(made);
    }
    if (!r.ok) {
      r.why = why ? why : "No closed loop gave a planar face";
    }
  });
  release();
  return result;
}

Result planar(Body &body,
              Object *sketch_ob,
              const Span<CurveHistRegion> use,
              const Context &ctx,
              PlanarMade *r_made)
{
  return run(body, ctx, [&](Object *host, Result &r) {
    Vector<SketchFace> faces;
    int region_count = 0;
    bool lost = false;
    /* The count is the caller's to note on the sketch: nothing here writes to it. */
    const bool found = sketch_region_faces(
        sketch_ob, true, faces, region_count, use, &lost, false);
    if (r_made != nullptr) {
      r_made->region_count = region_count;
    }
    if (!found) {
      r.lost_refs = lost ? 1 : 0;
      r.why = lost ? "A sketch region it was built from is gone" :
                     "The sketch has no closed region";
      return;
    }
    Vector<CurveHistRegion> sources;
    for (const SketchFace &face : faces) {
      sources.extend(face.sources);
    }
    const float4x4 to_local = math::invert(host->object_to_world());
    Curve *host_cu = id_cast<Curve *>(host->data);
    Curve *before = id_cast<Curve *>(
        BKE_id_copy_ex(nullptr, &host_cu->id, nullptr, LIB_ID_COPY_LOCALIZE));
    const char *why = nullptr;
    int made = 0;
    for (int i = 0; i < faces.size(); i++) {
      if (why != nullptr) {
        faces[i].free();
        continue;
      }
      Object *ob = planar_face_body(faces[i], to_local, i, &why);
      if (ob == nullptr) {
        continue;
      }
      Curve *cu = id_cast<Curve *>(ob->data);
      /* Pointers to the object the face was built on are pointers to the body it goes to. */
      bke::sheet::remap_objects(*cu, [&](Object *other) { return (other == ob) ? host : other; });
      if (made == 0) {
        BKE_curve_sheet_swap(host_cu, cu);
        ed_sheet_delta_reset(host_cu);
      }
      else if (!ed_sheet_take_body(host, ob)) {
        why = "The faces of two regions could not be put in one sheet";
      }
      ed_sheet_node_surface_free(ob);
      made++;
    }
    if (why != nullptr || made == 0) {
      BKE_curve_sheet_swap(host_cu, before);
      ed_sheet_delta_reset(host_cu);
      BKE_id_free(nullptr, before);
      r.why = (why != nullptr) ? why : "No region gave a face";
      return;
    }
    BKE_id_free(nullptr, before);
    if (r_made != nullptr) {
      r_made->sources = std::move(sources);
      r_made->faces = BLI_listbase_count(&host_cu->sheet_faces);
    }
    r.ok = true;
  });
}

}  // namespace sheet_op

bool sheet_node_planar(const float4x4 &to_world,
                       const Curve &sketch,
                       const float4x4 &sketch_to_world,
                       const Span<CurveHistRegion> regions,
                       const int step_id,
                       Curve **r_body,
                       std::string &r_error)
{
  Curve *cu = static_cast<Curve *>(BKE_libblock_alloc(
      nullptr, ID_CU_LEGACY, "Planar", LIB_ID_CREATE_NO_MAIN | LIB_ID_CREATE_NO_USER_REFCOUNT));
  BKE_curve_init(cu, OB_SURF);
  cu->flag |= CU_3D;
  /* The sketch is only read. */
  Object *sketch_ob = BKE_object_add_only_object(nullptr, OB_CURVES_LEGACY, "SheetNodeSketch");
  sketch_ob->data = const_cast<ID *>(&sketch.id);
  BKE_object_apply_mat4(sketch_ob, sketch_to_world.ptr(), false, false);
  sketch_ob->runtime->object_to_world = sketch_to_world;
  sketch_ob->runtime->world_to_object = math::invert(sketch_to_world);
  sheet_op::Body body;
  body.cu = cu;
  body.to_world = to_world;
  sheet_op::Context ctx;
  ctx.step_id = step_id;
  ctx.in_node = true;
  const sheet_op::Result r = sheet_op::planar(body, sketch_ob, regions, ctx);
  sketch_ob->data = nullptr;
  BKE_id_free(nullptr, sketch_ob);
  if (!r.ok) {
    r_error = r.why;
    ed_sheet_node_curve_free(cu);
    return false;
  }
  *r_body = cu;
  return true;
}

}  // namespace blender
