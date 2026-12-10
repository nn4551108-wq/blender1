/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 * Pure Surface menu construction, shared by history replay and Geometry Nodes (GN10).
 */

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstring>

#include "BKE_attribute.hh"
#include "BKE_curve.hh"
#include "BKE_curves.hh"
#include "BKE_idprop.hh"
#include "BKE_lib_id.hh"
#include "BKE_mesh.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_object.hh"
#include "BKE_object_types.hh"
#include "BKE_sheet_kernel.hh"
#include "BKE_sketch.hh"
#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "DNA_curves_types.h"
#include "DNA_object_types.h"
#include "GEO_set_curve_type.hh"
#include "GEO_sheet_construct.hh"
#include "GEO_sheet_kernel.hh"
#include "GEO_sheet_patch_fill.hh"
#include "GEO_sheet_planar.hh"
#include "GEO_sheet_surface.hh"
#include "GEO_sheet_surface_boolean.hh"
#include "GEO_sheet_surface_flange.hh"
#include "GEO_sheet_surface_match.hh"
#include "GEO_sheet_surface_network.hh"
#include "MEM_guardedalloc.h"

namespace blender {

int sheet_surface_boundary_side(const Curve &curve, const CurveSheetEdge &edge)
{
  if (edge.side < 0 || edge.side >= 4 ||
      !((edge.t0 == 0.0f && edge.t1 == 0.0f) || (edge.t0 == 0.0f && edge.t1 == 1.0f)))
  {
    return -1;
  }
  const Nurb *surface = nullptr;
  int index = 0;
  for (const Nurb &candidate : curve.nurb) {
    if (index++ == edge.nu_index) {
      surface = &candidate;
      break;
    }
  }
  if (surface == nullptr ||
      ((edge.side % 2 == 0 ? surface->flagv : surface->flagu) & CU_NURB_CYCLIC))
  {
    /* A periodic seam can carry UV samples on the parameter rectangle, but is not a
     * physical boundary side. Let the explicit-chain preflight diagnose it. */
    return -1;
  }
  const CurveSheetCurve *carrier = nullptr;
  for (const CurveSheetCurve &candidate : curve.sheet_curves) {
    if (candidate.curve_id == edge.curve_id) {
      carrier = &candidate;
      break;
    }
  }
  const float *uv = carrier == nullptr                ? nullptr :
                    carrier->coedge_a == edge.edge_id ? carrier->uv_a :
                    carrier->coedge_b == edge.edge_id ? carrier->uv_b :
                                                        nullptr;
  if (uv == nullptr || carrier->co_num < 2) {
    return -1;
  }
  static constexpr float2 starts[] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
  static constexpr float2 ends[] = {{1, 0}, {1, 1}, {0, 1}, {0, 0}};
  const float2 a = starts[edge.side], b = ends[edge.side];
  const float2 first(&uv[0]), last(&uv[2 * (carrier->co_num - 1)]);
  constexpr float tolerance = 1.0e-5f;
  if (!((math::distance(first, a) < tolerance && math::distance(last, b) < tolerance) ||
        (math::distance(first, b) < tolerance && math::distance(last, a) < tolerance)))
  {
    return -1;
  }
  const int fixed_axis = edge.side % 2 == 0 ? 1 : 0;
  for (int i = 0; i < carrier->co_num; i++) {
    const float2 point(&uv[2 * i]);
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        fabsf(point[fixed_axis] - a[fixed_axis]) > tolerance ||
        point[1 - fixed_axis] < -tolerance || point[1 - fixed_axis] > 1.0f + tolerance)
    {
      return -1;
    }
  }
  static constexpr int sides[] = {2, 1, 3, 0};
  return sides[edge.side];
}

static int surface_input_side(const PatchSrc &src, int side, const float near[3], float r_co[3])
{
  float d1[3], d2[3];
  int sides[5];
  int n = 0;
  if (side >= 0 && side < 4) {
    sides[n++] = side;
  }
  else {
    n = ED_patch_list_sides(src.nu, sides, 5);
    if (n == 0) {
      for (int s = 0; s < 4; s++) {
        sides[n++] = s;
      }
    }
  }
  float best = FLT_MAX;
  int found = -1;
  for (int i = 0; i < n; i++) {
    float p[3];
    if (!sample_raw(src, sides[i], 0.5f, p, d1, d2)) {
      continue;
    }
    const float d = (near != nullptr) ? len_squared_v3v3(p, near) : 0.0f;
    if (d < best) {
      best = d;
      copy_v3_v3(r_co, p);
      found = sides[i];
    }
  }
  return found;
}
static bool surface_patch_plane(const PatchSrc *src,
                                const int nsrc,
                                float r_origin[3],
                                float r_normal[3])
{
  Vector<float3> points;
  float center[3] = {};
  for (int i = 0; i < nsrc; i++) {
    float c[3];
    source_centroid(src[i], c);
    add_v3_v3(center, c);
  }
  mul_v3_fl(center, 1.0f / float(std::max(nsrc, 1)));

  for (int i = 0; i < nsrc; i++) {
    float anchor[3] = {};
    const int side = src[i].curve ? 0 : surface_input_side(src[i], -1, center, anchor);
    if (!src[i].curve && side < 0) {
      continue;
    }
    for (int j = 0; j <= 16; j++) {
      float p[3], d1[3], d2[3];
      if (sample_raw(src[i], side, float(j) / 16.0f, p, d1, d2)) {
        points.append(float3(p));
      }
    }
  }
  if (points.size() < 3) {
    return false;
  }
  zero_v3(r_origin);
  for (const float3 &p : points) {
    add_v3_v3(r_origin, p);
  }
  mul_v3_fl(r_origin, 1.0f / float(points.size()));

  float axis[3] = {};
  float axis_len = 0.0f;
  for (const float3 &p : points) {
    float d[3];
    sub_v3_v3v3(d, &p.x, r_origin);
    const float len = len_squared_v3(d);
    if (len > axis_len) {
      axis_len = len;
      copy_v3_v3(axis, d);
    }
  }
  if (axis_len < 1.0e-12f) {
    return false;
  }

  float best_normal[3] = {};
  float normal_len = 0.0f;
  for (const float3 &p : points) {
    float d[3], n[3];
    sub_v3_v3v3(d, &p.x, r_origin);
    cross_v3_v3v3(n, axis, d);
    const float len = len_squared_v3(n);
    if (len > normal_len) {
      normal_len = len;
      copy_v3_v3(best_normal, n);
    }
  }
  if (normal_len < 1.0e-12f || normalize_v3(best_normal) < 1.0e-8f) {
    return false;
  }
  copy_v3_v3(r_normal, best_normal);
  return true;
}

bool sheet_patch_project_planar(Nurb *nurbs,
                                const PatchSrc *src,
                                const int nsrc,
                                const char **r_err)
{
  float origin[3], normal[3];
  if (!surface_patch_plane(src, nsrc, origin, normal)) {
    *r_err = "The selected boundaries do not define a plane";
    return false;
  }
  for (Nurb *nu = nurbs; nu != nullptr; nu = nu->next) {
    BKE_nurbs_cached_UV_mesh_clear(nu, true);
    for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
      float delta[3];
      sub_v3_v3v3(delta, nu->bp[i].vec, origin);
      madd_v3_v3fl(nu->bp[i].vec, normal, -dot_v3v3(delta, normal));
    }
  }
  return true;
}

Curve *sheet_curves_to_legacy(const bke::CurvesGeometry &input)
{
  bke::CurvesGeometry converted;
  const bke::CurvesGeometry *curves = &input;
  if (input.has_curve_with_type(CURVE_TYPE_CATMULL_ROM)) {
    converted = geometry::convert_curves(
        input, IndexMask(input.curves_range()), CURVE_TYPE_NURBS, {});
    curves = &converted;
  }
  Curve *result = BKE_id_new_nomain<Curve>(nullptr);
  BKE_curve_init(result, OB_CURVES_LEGACY);
  result->flag |= CU_3D;
  const OffsetIndices points = curves->points_by_curve();
  const Span<float3> positions = curves->positions();
  const VArray<int8_t> types = curves->curve_types();
  const VArray<bool> cyclic = curves->cyclic();
  const VArray<int8_t> orders = curves->nurbs_orders();
  const VArray<int8_t> modes = curves->nurbs_knots_modes();
  const Span<float> weights = curves->nurbs_weights().value_or(Span<float>());
  for (const int i : curves->curves_range()) {
    const IndexRange range = points[i];
    if (range.size() < 2) {
      continue;
    }
    Nurb *nu = MEM_callocN<Nurb>(__func__);
    nu->pntsu = range.size();
    nu->pntsv = 1;
    nu->orderv = 1;
    nu->resolu = 16;
    nu->resolv = 1;
    nu->flagu = cyclic[i] ? CU_NURB_CYCLIC : eNurbKnotFlag(0);
    if (types[i] == CURVE_TYPE_BEZIER) {
      nu->type = CU_BEZIER;
      nu->bezt = MEM_calloc_arrayN<BezTriple>(range.size(), __func__);
      const Span<float3> left = curves->handle_positions_left().value();
      const Span<float3> right = curves->handle_positions_right().value();
      for (const int j : range.index_range()) {
        copy_v3_v3(nu->bezt[j].vec[0], left[range[j]]);
        copy_v3_v3(nu->bezt[j].vec[1], positions[range[j]]);
        copy_v3_v3(nu->bezt[j].vec[2], right[range[j]]);
        nu->bezt[j].h1 = nu->bezt[j].h2 = HD_FREE;
        nu->bezt[j].f1 = nu->bezt[j].f2 = nu->bezt[j].f3 = eBezTriple_Flag(SELECT);
        nu->bezt[j].radius = 1.0f;
      }
      const char *why = nullptr;
      if (!BKE_nurb_type_convert(nu, CU_NURBS, true, &why)) {
        BKE_nurb_free(nu);
        continue;
      }
    }
    else {
      nu->type = CU_NURBS;
      nu->orderu = types[i] == CURVE_TYPE_NURBS ? orders[i] : 2;
      if (types[i] != CURVE_TYPE_NURBS ||
          ELEM(modes[i], NURBS_KNOT_MODE_ENDPOINT, NURBS_KNOT_MODE_ENDPOINT_BEZIER))
      {
        nu->flagu |= CU_NURB_ENDPOINT;
      }
      if (types[i] == CURVE_TYPE_NURBS &&
          ELEM(modes[i], NURBS_KNOT_MODE_BEZIER, NURBS_KNOT_MODE_ENDPOINT_BEZIER))
      {
        nu->flagu |= CU_NURB_BEZIER;
      }
      nu->bp = MEM_calloc_arrayN<BPoint>(range.size(), __func__);
      for (const int j : range.index_range()) {
        const float w = types[i] == CURVE_TYPE_NURBS && !weights.is_empty() ? weights[range[j]] :
                                                                              1.0f;
        bp_set(&nu->bp[j], positions[range[j]], w, 1.0f, 0.0f);
        /* Conversion must not repair invalid or very small rational weights. Queries
         * that rely on positive weights must see the original value and validate it. */
        nu->bp[j].vec[3] = w;
      }
      if (types[i] == CURVE_TYPE_NURBS && modes[i] == NURBS_KNOT_MODE_CUSTOM) {
        const Span<float> knots = curves->nurbs_custom_knots().slice(
            curves->nurbs_custom_knots_by_curve()[i]);
        /* CurvesGeometry stores the nonwrapped prefix. The evaluator derives the
         * remaining order - 1 knots from the period for cyclic curves. */
        if (knots.size() != nu->pntsu + nu->orderu) {
          BKE_nurb_free(nu);
          continue;
        }
        nu->flagu |= CU_NURB_CUSTOM;
        nu->knotsu = MEM_malloc_arrayN<float>(KNOTSU(nu), __func__);
        bke::curves::nurbs::load_curve_knots(NURBS_KNOT_MODE_CUSTOM,
                                             nu->pntsu,
                                             nu->orderu,
                                             cyclic[i],
                                             knots.index_range(),
                                             knots,
                                             MutableSpan<float>(nu->knotsu, KNOTSU(nu)));
      }
      else {
        BKE_nurb_knot_calc_u(nu);
      }
    }
    nu->next = nu->prev = nullptr;
    BLI_addtail(&result->nurb, nu);
  }
  return result;
}

const Nurb *sheet_surface_input_spline(const Curve &curve, const CurveHistInput &input)
{
  int index = input.nu_index;
  if (input.sketch_uids[0] > 0 && BKE_sketch_id_has(&curve.id)) {
    Sketch *sketch = BKE_sketch_read_id(&curve.id, nullptr);
    const int chain = sketch ? BKE_sketch_find_chain(sketch, input.sketch_uids, 4) : -1;
    BKE_sketch_free(sketch);
    if (chain < 0) {
      return nullptr;
    }
    bool numbered = false;
    for (const Nurb &spline : curve.nurb) {
      if (spline.charidx == chain + 1) {
        return &spline;
      }
      numbered |= spline.charidx > 0;
    }
    if (numbered) {
      return nullptr;
    }
    index = chain;
  }
  return static_cast<const Nurb *>(BLI_findlink(&curve.nurb, std::max(0, index)));
}

Nurb *sheet_surface_working_curve(const SurfaceSource &source, const bool world)
{
  const Nurb *selected = source.spline;
  if (selected == nullptr) {
    return nullptr;
  }
  ListBaseT<Nurb> built = {nullptr, nullptr};
  Nurb *result = nullptr;
  if (source.curve != nullptr && BKE_sketch_id_has(&source.curve->id)) {
    Sketch *sketch = BKE_sketch_read_id(&source.curve->id, nullptr);
    const char *why = nullptr;
    if (sketch != nullptr && BKE_sketch_solve(sketch, nullptr, &why) &&
        BKE_sketch_append_nurbs(sketch, &built, std::max<short>(1, source.curve->resolu), &why))
    {
      int index = 0;
      int piece = 0;
      int wanted_piece = 0;
      for (const Nurb &spline : source.curve->nurb) {
        if (&spline == selected) {
          break;
        }
        wanted_piece += selected->charidx > 0 && spline.charidx == selected->charidx;
      }
      const int wanted = BLI_findindex(&source.curve->nurb, selected);
      for (const Nurb &spline : built) {
        const bool same_chain = selected->charidx > 0 && spline.charidx == selected->charidx;
        const bool same_piece = same_chain && piece++ == wanted_piece;
        if (same_piece || (selected->charidx <= 0 && index == wanted)) {
          result = surface_construct::duplicate_as_nurbs(&spline);
          break;
        }
        index++;
      }
    }
    BKE_sketch_free(sketch);
    BKE_nurbList_free(&built);
  }
  else {
    result = surface_construct::duplicate_as_nurbs(selected);
  }
  if (result != nullptr && world) {
    for (int i = 0; i < result->pntsu * std::max(1, result->pntsv); i++) {
      copy_v3_v3(result->bp[i].vec,
                 math::transform_point(source.to_world, float3(result->bp[i].vec)));
    }
  }
  return result;
}

bool sheet_surface_is_constructor(const int type)
{
  return ELEM(type, CU_HIST_SHEET_GEM, CU_HIST_TPMS_RECONSTRUCT, CU_HIST_FILLET) ||
         ELEM(type,
              CU_HIST_BOOLEAN,
              CU_HIST_LOFT,
              CU_HIST_SWEEP,
              CU_HIST_EXTRUDE,
              CU_HIST_REVOLVE,
              CU_HIST_PATCH,
              CU_HIST_MATCH,
              CU_HIST_BLEND,
              CU_HIST_FLANGE,
              CU_HIST_HEM,
              CU_HIST_PLANAR_CURVES) ||
         ELEM(type,
              CU_HIST_BIRAIL,
              CU_HIST_TRIRAIL,
              CU_HIST_PIPE,
              CU_HIST_SQUARE,
              CU_HIST_XNURBS,
              CU_HIST_CONSTRAINED,
              CU_HIST_CORNER_PATCH,
              CU_HIST_CENTER_FILL,
              CU_HIST_OFFSET_SURFACE,
              CU_HIST_FIT_MESH);
}

CurveHistStep sheet_surface_defaults(const int type)
{
  CurveHistStep p{};
  p.type = type;
  p.param_radius = 1.0f;
  p.param_depth = 1.0f;
  p.param_angle = type == CU_HIST_REVOLVE ? float(2.0 * M_PI) : 0.0f;
  p.param_count = 16;
  p.extrude_dir[2] = p.revolve_axis[2] = 1.0f;
  p.patch_degree = 3;
  p.patch_points_u = p.patch_points_v = 7;
  p.patch_tol_g0 = 0.01f;
  p.patch_tol_g1 = 0.1f;
  if (ELEM(type, CU_HIST_MATCH, CU_HIST_BLEND, CU_HIST_FLANGE, CU_HIST_HEM)) {
    p.param_operation = 4;
  }
  if (type == CU_HIST_MATCH) {
    p.param_reverse = 4;
    p.param_profile = 1;
    p.patch_quad_corners = p.patch_energy = 1;
    p.param_angle = 0.0f;
  }
  if (type == CU_HIST_BLEND) {
    p.edge_id = 4;
    p.param_profile = p.param_reverse = 1;
    p.patch_points_u = 1;
    p.param_depth = 0.0f;
  }
  return p;
}

namespace sheet_op {

Result construct_surface(Body &body,
                         const Span<SurfaceSource> sources,
                         const CurveHistStep &p,
                         const Context &context)
{
  if (p.type == CU_HIST_SHEET_GEM) {
    return gem(body, p.param_radius, context);
  }
  if (sources.is_empty()) {
    return Result::failed("The surface has no construction inputs");
  }
  if (p.type == CU_HIST_TPMS_RECONSTRUCT) {
    const Mesh *mesh = sources[0].mesh;
    if (!mesh) {
      return Result::failed("TPMS needs a mesh control archive");
    }
    Object *controls = BKE_object_add_only_object(nullptr, OB_MESH, "TPMS Controls");
    controls->data = const_cast<ID *>(&mesh->id);
    const Result result = tpms(body, controls, p.param_radius, p.param_depth > 0.5f, context);
    controls->data = nullptr;
    BKE_id_free(nullptr, controls);
    return result;
  }
  return run(body, context, [&](Object *host, Result &r) {
    using namespace surface_construct;
    Vector<Nurb *> curves;
    Vector<Object *> objects;
    Vector<TrimChain> boundaries;
    Vector<int> levels;
    Vector<PatchPoint> points;
    PatchStats patch_stats;
    bool has_patch_stats = false;
    const char *why = nullptr;
    const char *note = nullptr;
    auto release = [&]() {
      for (Object *ob : objects) {
        ed_sheet_node_surface_free(ob);
      }
    };
    for (const SurfaceSource &source : sources) {
      TrimChain boundary;
      if (source.boundary_edge_id != 0 &&
          (source.curve == nullptr || source.spline == nullptr ||
           !trim_chain_from_logical_edge(
               *source.curve, *source.spline, source.boundary_edge_id, boundary, &why)))
      {
        release();
        r.why = why ? why : "A logical boundary must name its owning Sheet surface";
        return;
      }
      if (source.point) {
        PatchPoint point;
        copy_v3_v3(point.v, source.to_world.location());
        points.append(point);
        continue;
      }
      if (source.mesh != nullptr) {
        const Span<float3> positions = source.mesh->vert_positions();
        const int room = 400 - int(points.size());
        if (room > 0) {
          const int stride = std::max(1, (int(positions.size()) + room - 1) / room);
          for (int i = 0; i < positions.size() && points.size() < 400; i += stride) {
            PatchPoint point;
            copy_v3_v3(point.v, math::transform_point(source.to_world, positions[i]));
            points.append(point);
          }
        }
        continue;
      }
      Nurb *nu = nullptr;
      if (p.type == CU_HIST_PLANAR_CURVES && source.spline && source.spline->type == CU_POLY) {
        nu = BKE_nurb_duplicate(source.spline);
        nu->type = CU_NURBS;
        nu->orderu = 2;
        nu->orderv = 1;
        nu->flagu |= CU_NURB_ENDPOINT;
        BKE_nurb_knot_calc_u(nu);
        for (int i = 0; i < nu->pntsu; i++) {
          copy_v3_v3(nu->bp[i].vec, math::transform_point(source.to_world, float3(nu->bp[i].vec)));
        }
      }
      else {
        nu = sheet_surface_working_curve(source);
      }
      if (nu == nullptr) {
        release();
        r.why = "A construction spline is missing or invalid";
        return;
      }
      Object *ob = ed_sheet_node_surface_new(nu, "Surface Input");
      objects.append(ob);
      curves.append(nu);
      boundaries.append(std::move(boundary));
      levels.append(source.continuity);
    }
    if (curves.is_empty()) {
      release();
      r.why = "Select boundary curves or surfaces for this construction";
      return;
    }
    if (p.type == CU_HIST_PLANAR_CURVES) {
      r = planar_curves(body, curves, context);
      release();
      return;
    }
    Vector<Nurb *> parts;
    Nurb *surface = nullptr;
    int walls = -1;
    bool feature = false;
    auto boundary = [&](const int index) -> const TrimChain * {
      return boundaries[index].valid ? &boundaries[index] : nullptr;
    };
    Vector<int> loop_sizes, wall_uids;
    const float scale = p.param_radius > 0.0f ? p.param_radius : 1.0f;
    const int last_clamp = p.param_clamp_end > 0 ? p.param_clamp_end - 1 : p.param_profile;
    if (p.type == CU_HIST_EXTRUDE) {
      float3 direction(p.extrude_dir);
      if (math::length_squared(direction) < 1.0e-16f) {
        direction = float3(0, 0, 1);
      }
      direction = math::normalize(direction) * p.param_depth;
      Vector<SketchFace> faces;
      int regions = 0;
      bool lost = false;
      Vector<CurveHistRegion> use;
      for (const CurveHistRegion &region : p.regions) {
        use.append(region);
      }
      Object *sketch_ob = nullptr;
      if (sources[0].curve && BKE_sketch_id_has(&sources[0].curve->id)) {
        sketch_ob = BKE_object_add_only_object(nullptr, OB_CURVES_LEGACY, "Surface Sketch");
        sketch_ob->data = const_cast<ID *>(&sources[0].curve->id);
        sketch_ob->runtime->object_to_world = sources[0].to_world;
        sketch_ob->runtime->world_to_object = math::invert(sources[0].to_world);
        BKE_object_apply_mat4(sketch_ob, sources[0].to_world.ptr(), false, false);
      }
      if (sketch_ob && sketch_region_faces(sketch_ob, true, faces, regions, use, &lost, false)) {
        feature = build_feature_parts(
            faces[0].profiles, direction, parts, &why, faces[0].loop_sizes);
        loop_sizes = faces[0].loop_sizes;
        wall_uids = faces[0].wall_uids;
        walls = parts.size() - 2;
      }
      else if (!lost) {
        const Nurb *section = curves[0];
        const bool closed = (section->flagu & CU_NURB_CYCLIC) ||
                            (section->pntsu > 2 &&
                             len_squared_v3v3(section->bp[0].vec,
                                              section->bp[section->pntsu - 1].vec) < 1.0e-10f);
        if (closed && section->orderu > 2) {
          Vector<Nurb *> profile{curves[0]};
          feature = build_feature_parts(profile, direction, parts, &why);
          walls = parts.size() - 2;
        }
        else if (closed) {
          build_prism(section, direction, parts, walls, &why);
        }
        else {
          surface = build_extrude(section, direction, &why);
          walls = 1;
        }
      }
      else {
        why = "A sketch region the extrusion used is gone";
      }
      for (SketchFace &face : faces) {
        face.free();
      }
      if (sketch_ob) {
        sketch_ob->data = nullptr;
        BKE_id_free(nullptr, sketch_ob);
      }
    }
    else if (p.type == CU_HIST_BOOLEAN && curves.size() >= 2) {
      surface_boolean::build(
          objects[0], curves[0], objects[1], curves[1], p.param_operation, parts, &why);
    }
    else if (p.type == CU_HIST_REVOLVE) {
      surface = build_revolve(curves[0], p.revolve_center, p.revolve_axis, p.param_angle, &why);
    }
    else if (p.type == CU_HIST_LOFT) {
      const int count = (p.param_count >= 2) ? std::min<int>(curves.size(), p.param_count) :
                                               curves.size();
      const int guides_num = std::clamp(p.param_operation, 0, std::max(0, count - 2));
      Vector<Nurb *> profiles, guides;
      for (int i = 0; i < count; i++) {
        (i < count - guides_num ? profiles : guides).append(curves[i]);
      }
      surface = build_loft(profiles,
                           guides,
                           p.param_profile,
                           last_clamp,
                           p.param_angle > 0.0f ? p.param_angle : 1.0f,
                           &why);
    }
    else if (p.type == CU_HIST_SWEEP && curves.size() >= 2) {
      surface = build_sweep(curves[0], curves[1], true, &why);
      if (surface) {
        ed_surf_apply_end_clamps(
            surface, p.param_profile, last_clamp, p.param_angle > 0.0f ? p.param_angle : 1.0f);
        Vector<Nurb *> guides;
        if (p.param_operation > 0) {
          guides.extend(curves.as_span().drop_front(2));
        }
        if (!ed_surf_apply_guides(surface, guides, 0.0f, &why)) {
          BKE_nurb_free(surface);
          surface = nullptr;
        }
      }
    }
    else if (ELEM(p.type, CU_HIST_PATCH, CU_HIST_XNURBS, CU_HIST_FIT_MESH)) {
      PatchSrc src[16];
      int continuity[16] = {};
      const int n = std::min<int>(16, curves.size());
      for (int i = 0; i < n; i++) {
        src[i] = {objects[i], curves[i], curves[i]->pntsv <= 1, levels[i]};
        continuity[i] = curves[i]->pntsv <= 1 ? 0 : levels[i];
      }
      PatchNotes notes;
      PatchStats &stats = patch_stats;
      has_patch_stats = true;
      surface = build_patch_fill_sources(src,
                                         n,
                                         p.patch_degree,
                                         p.patch_points_u,
                                         p.patch_points_v,
                                         continuity,
                                         scale,
                                         p.patch_tension,
                                         p.patch_uv_flow,
                                         p.patch_tol_g0,
                                         p.patch_tol_g1,
                                         p.patch_quad_corners != 0,
                                         points,
                                         p.patch_energy,
                                         notes,
                                         stats,
                                         &why,
                                         nullptr,
                                         p.type == CU_HIST_XNURBS);
      /* The patch solver can succeed after a fallback that wrote its diagnostic. */
      if (surface) {
        why = nullptr;
      }
      if (surface && p.patch_planar && !sheet_patch_project_planar(surface, src, n, &why)) {
        free_nurb_chain(surface);
        surface = nullptr;
      }
    }
    else if (p.type == CU_HIST_MATCH && curves.size() >= 2) {
      if (boundary(0) && (p.param_angle != 0.0f || p.param_depth != 1.0f)) {
        release();
        r.why = "A partial Match range on a logical trim requires splitting the edge first";
        return;
      }
      surface = surface_match::build_match(objects[0],
                                           curves[0],
                                           p.param_operation,
                                           objects[1],
                                           curves[1],
                                           p.param_reverse,
                                           p.param_profile,
                                           scale,
                                           p.patch_uv_flow != 0,
                                           p.param_angle,
                                           p.param_depth,
                                           p.patch_quad_corners != 0,
                                           p.patch_energy != 0,
                                           &note,
                                           &why,
                                           boundary(0),
                                           boundary(1));
    }
    else if (p.type == CU_HIST_BLEND && curves.size() >= 2) {
      surface = surface_match::build_blend(objects[0],
                                           curves[0],
                                           p.param_operation,
                                           objects[1],
                                           curves[1],
                                           p.edge_id,
                                           p.param_profile,
                                           p.param_reverse,
                                           std::max(2, p.param_count),
                                           scale,
                                           p.patch_uv_flow != 0,
                                           &note,
                                           &why,
                                           std::max<int>(1, p.patch_points_u),
                                           p.param_angle,
                                           p.param_depth,
                                           boundary(0),
                                           boundary(1));
      if (surface && p.patch_quad_corners != 0) {
        Vector<Nurb *> guides;
        guides.extend(curves.as_span().drop_front(2));
        if (!ed_surf_apply_guides(surface, guides, 0.0f, &why)) {
          BKE_nurb_free(surface);
          surface = nullptr;
        }
      }
    }
    else if (p.type == CU_HIST_FLANGE) {
      surface = surface_flange::build_flange(objects[0],
                                             curves[0],
                                             p.param_operation,
                                             p.param_radius,
                                             p.param_angle,
                                             p.param_profile,
                                             float3(p.extrude_dir),
                                             &why,
                                             boundary(0));
    }
    else if (p.type == CU_HIST_HEM) {
      surface = surface_flange::build_hem(objects[0],
                                          curves[0],
                                          p.param_operation,
                                          p.param_radius,
                                          p.param_angle,
                                          p.param_depth,
                                          p.patch_tension,
                                          p.param_profile,
                                          p.param_count,
                                          p.param_reverse != 0,
                                          float3(p.extrude_dir),
                                          &why,
                                          boundary(0));
    }
    else if (p.type == CU_HIST_BIRAIL && curves.size() >= 3) {
      Vector<Nurb *> rails, sections;
      rails.extend(curves.as_span().take_front(2));
      sections.extend(curves.as_span().drop_front(2));
      surface = build_birail(rails, sections, &why);
    }
    else if (p.type == CU_HIST_TRIRAIL && curves.size() >= 3) {
      Vector<Nurb *> three;
      three.extend(curves.as_span().take_front(3));
      surface = try_trirail_coons(three, &why);
      if (!surface) {
        why = nullptr;
        surface = build_trirail_columns(three, &why);
        const char *elev_error = nullptr;
        if (surface && !elevate_u(surface, &elev_error) && !surface->knotsu) {
          BKE_nurb_free(surface);
          surface = nullptr;
          why = elev_error;
        }
      }
    }
    else if (p.type == CU_HIST_PIPE) {
      surface = surface_network::build_pipe(curves[0], p.param_radius, &why);
      if (surface && surface->pntsv == 2 && surface->orderv == 2) {
        /* A straight pipe is an extrusion. Record its analytic carriers and cap roles too;
         * carrier_set_extrusion checks that the rows really are a translation. */
        walls = 1;
      }
    }
    else if (ELEM(p.type, CU_HIST_SQUARE, CU_HIST_CONSTRAINED)) {
      bke::nurbs_fit::FitStats stats_u, stats_v;
      const bool constrained = p.type == CU_HIST_CONSTRAINED;
      surface = surface_network::build_coons(
          curves, p.patch_points_u, constrained, constrained, &stats_u, &stats_v, &why);
      if (surface) {
        if (stats_u.order > 2) {
          surface->resolu = bke::nurbs_fit::display_resolution(stats_u);
        }
        if (stats_v.order > 2) {
          surface->resolv = bke::nurbs_fit::display_resolution(stats_v);
        }
      }
    }
    else if (p.type == CU_HIST_CORNER_PATCH && curves.size() >= 3) {
      Object *obs[3] = {objects[0], objects[1], objects[2]};
      Nurb *nus[3] = {curves[0], curves[1], curves[2]};
      const int sides[3] = {p.param_operation, p.param_reverse, p.edge_id};
      const TrimChain *chains[3] = {boundary(0), boundary(1), boundary(2)};
      surface = surface_match::build_corner(
          obs, nus, sides, p.param_profile, scale, &note, &why, chains);
    }
    else if (p.type == CU_HIST_CENTER_FILL && ELEM(curves.size(), 4, 6, 8)) {
      using namespace surface_match;
      const int n = curves.size();
      CenterCap caps[8][2];
      bool ok = true;
      for (int i = 0; i < n; i++) {
        const int last = curves[i]->pntsv - 1;
        ok &= last > 0 && fill_cap(objects[i], curves[i], 0, 1, last >= 2 ? 2 : -1, caps[i][0]) &&
              fill_cap(
                  objects[i], curves[i], last, last - 1, last >= 2 ? last - 2 : -1, caps[i][1]);
      }
      if (ok && unify_cap_counts(caps, n, &why)) {
        const int order = std::min<int>(caps[0][0].pos.size(), NURBS_MAX_ORDER);
        Nurb *b = nullptr, *c = nullptr;
        float gap = 0.0f;
        if (n == 4) {
          surface = build_center_surface(caps, p.param_profile, order, scale, gap, &why);
        }
        else if (n == 6) {
          build_hex_centers(caps, p.param_profile, order, scale, &surface, &b, gap, &why);
        }
        else {
          build_oct_centers(caps, p.param_profile, order, scale, &surface, &b, &c, gap, &why);
        }
        for (Nurb *part : {surface, b, c}) {
          if (part) {
            if (!attach_domain_trim(part, &why)) {
              BKE_nurb_free(part);
            }
            else {
              parts.append(part);
            }
          }
        }
        surface = nullptr;
      }
    }
    else if (p.type == CU_HIST_OFFSET_SURFACE) {
      /* Saved trees retain local distance. New graphs may explicitly offset the
       * transformed carrier in world units, including non-uniform source scales. */
      const bool world_distance = p.patch_energy == 1;
      surface = sheet_surface_working_curve(sources[0], world_distance);
      if (surface && offset_surface(surface, p.param_radius, &why)) {
        if (!world_distance) {
          for (int i = 0; i < surface->pntsu * surface->pntsv; i++) {
            copy_v3_v3(surface->bp[i].vec,
                       math::transform_point(sources[0].to_world, float3(surface->bp[i].vec)));
          }
        }
      }
      else if (surface) {
        BKE_nurb_free(surface);
        surface = nullptr;
      }
    }
    if (surface != nullptr && ELEM(p.type, CU_HIST_MATCH, CU_HIST_BLEND)) {
      if (!surface_match::attach_domain_trim(surface, &why)) {
        BKE_nurb_free(surface);
        surface = nullptr;
      }
    }
    while (surface != nullptr) {
      Nurb *next = surface->next;
      surface->next = surface->prev = nullptr;
      parts.append(surface);
      surface = next;
    }
    release();
    if (parts.is_empty() || why != nullptr) {
      free_prism(parts);
      r.why = why ? why : "The construction needs more input curves or surfaces";
      return;
    }
    Curve *made = id_cast<Curve *>(host->data);
    BKE_nurbList_free(&made->nurb);
    BKE_curve_sheet_clear(made);
    ed_sheet_delta_reset(made);
    bool logical_boundary = false;
    for (const TrimChain &chain : boundaries) {
      logical_boundary |= chain.logical_edge;
    }
    if (logical_boundary) {
      IDPropertyTemplate data{};
      data.i = 1;
      IDP_ReplaceInGroup(IDP_EnsureProperties(&made->id),
                         IDP_New(IDP_INT, &data, "sheet_boundary_approximate"));
      note = p.type == CU_HIST_MATCH && boundary(0) ?
                 "Match on a logical source trim constructs a boundary strip from the sampled "
                 "pcurve; no global error envelope or continuity certification is implied" :
                 "The selected logical boundary uses a sampled pcurve and a fitted surface; "
                 "no global error envelope or continuity certification is implied";
    }
    if (has_patch_stats) {
      IDProperty *properties = IDP_EnsureProperties(&made->id);
      auto set_float = [&](const char *name, const float value) {
        IDPropertyTemplate data{};
        data.f = value;
        IDP_ReplaceInGroup(properties, IDP_New(IDP_FLOAT, &data, name));
      };
      auto set_int = [&](const char *name, const int value) {
        IDPropertyTemplate data{};
        data.i = value;
        IDP_ReplaceInGroup(properties, IDP_New(IDP_INT, &data, name));
      };
      set_float("patch_g0", patch_stats.g0);
      set_float("patch_g1", patch_stats.g1);
      set_float("patch_point_error", patch_stats.point_error);
      set_int("patch_trim_edges", patch_stats.trim_edges);
      set_int("patch_free_arcs", patch_stats.free_arcs);
    }
    const float4x4 to_local = math::invert(body.to_world);
    for (Nurb *part : parts) {
      for (int i = 0; i < part->pntsu * part->pntsv; i++) {
        copy_v3_v3(part->bp[i].vec, math::transform_point(to_local, float3(part->bp[i].vec)));
      }
      BLI_addtail(&made->nurb, part);
    }
    if (feature) {
      ed_sheet_feature_loops(host, walls, loop_sizes);
    }
    else {
      sheet_rebuild(host);
      sheet_delta_stage(host, "new-object");
    }
    if (walls >= 0) {
      ed_sheet_note_extrusion(host, 0, walls, int(parts.size()) - walls, wall_uids);
    }
    if (ELEM(p.type, CU_HIST_FLANGE, CU_HIST_HEM)) {
      made->surf_role = CU_SURF_ROLE_FLANGE;
      for (CurveSheetFace &face : made->sheet_faces) {
        face.role = CU_SURF_ROLE_FLANGE;
      }
    }
    r.ok = !BLI_listbase_is_empty(&made->sheet_faces);
    if (r.ok && note) {
      r.why = note;
    }
  });
}
}  // namespace sheet_op

bool sheet_node_surface(const float4x4 &to_world,
                        const Span<SurfaceSource> sources,
                        const CurveHistStep &parameters,
                        Curve **r_body,
                        std::string &r_error)
{
  Curve *curve = BKE_id_new_nomain<Curve>(nullptr);
  BKE_curve_init(curve, OB_SURF);
  curve->flag |= CU_3D;
  sheet_op::Body body;
  body.cu = curve;
  body.to_world = to_world;
  sheet_op::Context context;
  context.step_id = parameters.step_id;
  context.replaying = parameters.step_id != 0;
  context.in_node = true;
  const sheet_op::Result result = sheet_op::construct_surface(body, sources, parameters, context);
  if (!result.ok) {
    r_error = result.why;
    ed_sheet_node_curve_free(curve);
    return false;
  }
  *r_body = curve;
  r_error = result.why;
  return true;
}

Curve *sheet_surface_body_copy(const Curve &curve,
                               const float4x4 &to_world,
                               const int generation_step)
{
  Curve *copy = id_cast<Curve *>(
      BKE_id_copy_ex(nullptr, &curve.id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
  sheet_op::Body body;
  body.cu = copy;
  body.to_world = to_world;
  sheet_op::Context context;
  context.in_node = true;
  context.step_id = generation_step;
  context.replaying = generation_step != 0;
  sheet_op::run(body, context, [&](Object *host, sheet_op::Result &result) {
    sheet_rebuild(host);
    if (generation_step != 0) {
      sheet_delta_stage(host, "new-object");
    }
    result.ok = !BLI_listbase_is_empty(&copy->sheet_faces);
  });
  return copy;
}

}  // namespace blender
