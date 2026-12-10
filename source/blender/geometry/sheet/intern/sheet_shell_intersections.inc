/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Staging of intersection crossings into cuts: resolution against the carriers, and the boundary points each cut ends on.
 * Included by sheet_kernel.cc.
 */

#pragma once

#include "sheet_shell_fwd.inc"

/** \file
 * \ingroup edcurve
 *
 * Operation-local intersection definitions. Resolve supported analytic endpoints before
 * imprint changes any face, then split all uses of their original boundary curves together.
 * Included after #SheetCut by sheet_shell.inc.
 */

/** Signed residual for the initial plane/cylinder reconciliation slice. */
static bool sheet_intersection_residual(const CurveSheetCarrier *carrier,
                                        const float3 &point,
                                        float &r_value)
{
  if (carrier == nullptr) {
    return false;
  }
  const float3 relative = point - d3f(carrier->origin);
  if (carrier->kind == CU_SHEET_CARRIER_PLANE) {
    r_value = math::dot(relative, d3f(carrier->normal));
    return true;
  }
  if (carrier->kind == CU_SHEET_CARRIER_CYLINDER) {
    const float3 axis = d3f(carrier->axis);
    r_value = math::length(relative - axis * math::dot(relative, axis)) - float(carrier->radius);
    return true;
  }
  return false;
}

/** Sample parameter of a point on an exact circle, rather than its polygonal chord. */
static float sheet_intersection_parameter(const CurveSheetCurve *curve, const float3 &point)
{
  int segment;
  float fraction;
  curve_closest(curve, point, segment, fraction);
  if (curve->curve_kind == CU_SHEET_CURVE_KIND_CIRCLE) {
    const float a = circle_angle(curve, curve_co(curve, segment));
    float step = circle_angle(curve, curve_co(curve, segment + 1)) - a;
    float offset = circle_angle(curve, point) - a;
    const float turn = 2.0f * float(M_PI);
    step -= turn * roundf(step / turn);
    offset -= turn * roundf(offset / turn);
    if (fabsf(step) > 1.0e-10f) {
      fraction = clamp_f(offset / step, 0.0f, 1.0f);
    }
  }
  return float(segment) + fraction;
}

/** Refine an endpoint on an original boundary curve and the other support simultaneously. */
static bool sheet_intersection_boundary_point(const CurveSheetCurve *curve,
                                              const CurveSheetCarrier *other,
                                              const float3 &near_point,
                                              const float tolerance,
                                              float3 &r_point)
{
  if (curve == nullptr || other == nullptr || curve->co_num < 2 ||
      !ELEM(curve->curve_kind, CU_SHEET_CURVE_KIND_LINE, CU_SHEET_CURVE_KIND_CIRCLE))
  {
    return false;
  }
  auto point_at = [&](const float parameter) {
    const int segment = std::min(int(std::floor(parameter)), curve->co_num - 2);
    return curve_sample_point(curve, segment, parameter - float(segment));
  };
  const float seed = sheet_intersection_parameter(curve, near_point);
  const float low = std::max(seed - 1.0f, 0.0f);
  const float high = std::min(seed + 1.0f, float(curve->co_num - 1));
  float best = tolerance;
  bool found = false;
  /* The residual is computed in float from coordinates of the size of the model, so it cannot
   * get below a few units in the last place of those coordinates. An absolute floor alone
   * rejects exact roots of a model a few units across while accepting them on a unit box. */
  const float coordinate_scale = std::max({1.0f,
                                           math::reduce_max(math::abs(near_point)),
                                           math::reduce_max(math::abs(d3f(other->origin))),
                                           float(other->radius)});
  const float residual_tolerance = std::max(
      {tolerance * 1.0e-5f, 1.0e-7f, 8.0f * FLT_EPSILON * coordinate_scale});
  auto consider = [&](const float parameter) {
    const float3 point = point_at(parameter);
    float residual;
    if (sheet_intersection_residual(other, point, residual) &&
        fabsf(residual) <= residual_tolerance)
    {
      const float distance = math::distance(point, near_point);
      if (distance < best) {
        best = distance;
        r_point = point;
        found = true;
      }
    }
  };
  consider(seed);
  float a = low, value_a;
  if (!sheet_intersection_residual(other, point_at(a), value_a)) {
    return false;
  }
  /* Restrict root finding to the original interval around the traced endpoint. Tangencies
   * without an isolated bracket remain unresolved; do not invent an endpoint by proximity. */
  for (int interval = 1; interval <= 16; interval++) {
    const float b = math::interpolate(low, high, float(interval) / 16.0f);
    float value_b;
    sheet_intersection_residual(other, point_at(b), value_b);
    if (value_a * value_b < 0.0f) {
      float left = a, right = b, left_value = value_a;
      for (int iteration = 0; iteration < 32; iteration++) {
        const float middle = (left + right) * 0.5f;
        float value;
        sheet_intersection_residual(other, point_at(middle), value);
        if (left_value * value <= 0.0f) {
          right = middle;
        }
        else {
          left = middle;
          left_value = value;
        }
      }
      consider((left + right) * 0.5f);
    }
    a = b;
    value_a = value_b;
  }
  return found;
}

static bool sheet_intersections_stage_cut_crossings(Curve *cu, Vector<SheetCut> &cuts);

/**
 * Collect first, resolve second, split last. Source-curve identity is required to relate
 * definitions from different branches; distance alone never joins unrelated endpoints.
 * Closed branches and unsupported carriers retain their existing imprint path.
 */
static bool sheet_intersections_resolve(Curve *cu,
                                        Vector<SheetCut> &cuts,
                                        const bool finite_sheet = false)
{
  struct Endpoint {
    int relation_id;
    bool start;
    float3 point;
    Vector<int> source_curves;
    int node = -1;
  };
  struct Node {
    float3 point;
    Vector<int> definitions;
    Vector<int> source_curves;
    int vertex = 0;
  };
  const float tolerance = sheet_tol_of(cu);
  const float resolve_tolerance = std::max(tolerance * 0.005f, 1.0e-6f);
  Vector<Endpoint> definitions;
  Set<int> visited;
  for (const SheetCut &cut : cuts) {
    if (cut.relation_id == 0 || cut.closed || cut.pts.size() < 6 || !visited.add(cut.relation_id))
    {
      continue;
    }
    for (const bool start : {true, false}) {
      const float3 point(&cut.pts[start ? 0 : cut.pts.size() - 3]);
      struct Candidate {
        int curve_id;
        float3 point;
      };
      Vector<Candidate> candidates;
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (!ELEM(edge.nu_index, cut.nu_index, cut.other_nu_index)) {
          continue;
        }
        const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
        const int other_nu = edge.nu_index == cut.nu_index ? cut.other_nu_index : cut.nu_index;
        float3 refined;
        bool found = sheet_intersection_boundary_point(
            curve, nurb_carrier(cu, other_nu), point, tolerance, refined);
        if (!found && finite_sheet && coedge_distance(cu, &edge, point) <= tolerance * 2.0f) {
          ExtractKind kind;
          Nurb *boundary = sheet_edge_curve(cu, &edge, &kind);
          if (boundary != nullptr) {
            float best = tolerance * 2.0f;
            for (const CurveSheetFace &face : cu->sheet_faces) {
              if (face.nu_index != other_nu) {
                continue;
              }
              const auto hits = sheet_query::intersect_curve_face(*boundary,
                                                                  float4x4::identity(),
                                                                  *cu,
                                                                  face.face_id,
                                                                  float4x4::identity(),
                                                                  resolve_tolerance * .1,
                                                                  64);
              for (const auto &hit : hits.events) {
                const float gap = math::distance(point, float3(hit.position));
                if (gap < best) {
                  best = gap;
                  refined = float3(hit.position);
                  found = true;
                }
              }
            }
            BKE_nurb_free(boundary);
          }
        }
        if (found) {
          candidates.append({curve->curve_id, refined});
        }
      }
      if (candidates.is_empty()) {
        continue;
      }
      std::sort(candidates.begin(), candidates.end(), [](const Candidate &a, const Candidate &b) {
        return a.curve_id < b.curve_id;
      });
      Endpoint endpoint;
      endpoint.relation_id = cut.relation_id;
      endpoint.start = start;
      endpoint.point = candidates.first().point;
      for (const Candidate &candidate : candidates) {
        if (math::distance(endpoint.point, candidate.point) <= resolve_tolerance &&
            !endpoint.source_curves.contains(candidate.curve_id))
        {
          endpoint.source_curves.append(candidate.curve_id);
        }
      }
      definitions.append(std::move(endpoint));
    }
  }
  /* Stable geometric ordering prevents the first traced branch from selecting the answer. */
  std::sort(definitions.begin(), definitions.end(), [](const Endpoint &a, const Endpoint &b) {
    for (int axis = 0; axis < 3; axis++) {
      if (a.point[axis] != b.point[axis]) {
        return a.point[axis] < b.point[axis];
      }
    }
    return a.source_curves.first() < b.source_curves.first();
  });
  Vector<Node> nodes;
  for (int i = 0; i < definitions.size(); i++) {
    Endpoint &definition = definitions[i];
    for (int n = 0; n < nodes.size(); n++) {
      Node &node = nodes[n];
      bool common_source = false, compatible = true;
      for (const int source : definition.source_curves) {
        common_source |= node.source_curves.contains(source);
      }
      for (const int previous : node.definitions) {
        compatible &= math::distance(definition.point, definitions[previous].point) <=
                      resolve_tolerance;
      }
      if (common_source && compatible) {
        definition.node = n;
        break;
      }
    }
    if (definition.node < 0) {
      definition.node = int(nodes.size());
      Node node;
      node.point = definition.point;
      nodes.append(std::move(node));
    }
    Node &node = nodes[definition.node];
    node.definitions.append(i);
    for (const int source : definition.source_curves) {
      if (!node.source_curves.contains(source)) {
        node.source_curves.append(source);
      }
    }
  }
  struct Split {
    float parameter;
    int node;
  };
  Map<int, Vector<Split>> splits_by_curve;
  for (int n = 0; n < nodes.size(); n++) {
    Node &node = nodes[n];
    for (const int source : node.source_curves) {
      const CurveSheetCurve *curve = curve_by_id(cu, source);
      for (const int vertex_id : {curve->vert_a_id, curve->vert_b_id}) {
        const CurveSheetVertex *vertex = vert_by_id(cu, vertex_id);
        /* The node is this curve's own end when it lands within the boolean
         * tolerance. A tighter sample tolerance splits off a sliver and leaves
         * two ids for one corner. */
        if (vertex != nullptr && math::distance(node.point, float3(vertex->co)) <= tolerance) {
          if (node.vertex != 0 && node.vertex != vertex_id) {
            /* Both ids are this corner. One vertex remains, on every curve. */
            vert_merge(cu, vertex_id, node.vertex);
          }
          else if (node.vertex == 0) {
            node.vertex = vertex_id;
          }
        }
      }
      splits_by_curve.lookup_or_add_default(source).append(
          {sheet_intersection_parameter(curve, node.point), n});
    }
    if (node.vertex == 0) {
      node.vertex = vert_new(cu, node.point)->vert_id;
    }
  }
  for (auto item : splits_by_curve.items()) {
    CurveSheetCurve *curve = curve_by_id(cu, item.key);
    Vector<Split> &splits = item.value;
    std::sort(splits.begin(), splits.end(), [](const Split &a, const Split &b) {
      return a.parameter > b.parameter;
    });
    float remaining = float(curve->co_num - 1);
    for (const Split &split : splits) {
      const Node &node = nodes[split.node];
      if (ELEM(node.vertex, curve->vert_a_id, curve->vert_b_id)) {
        continue;
      }
      float parameter = split.parameter;
      const float tail = std::floor(remaining);
      if (parameter > tail && remaining > tail) {
        parameter = tail + (parameter - tail) / (remaining - tail);
      }
      const int segment = std::min(int(std::floor(parameter)), curve->co_num - 2);
      const float fraction = parameter - float(segment);
      const bool segment_ok = segment >= 0 && fraction >= 0.0f && fraction <= 1.0f;
      const float3 sampled = segment_ok ? curve_sample_point(curve, segment, fraction) : float3(0.0f);
      const float sample_gap = segment_ok ? math::distance(sampled, node.point) : 1.0e30f;
      if (!segment_ok || sample_gap > resolve_tolerance ||
          curve_split_at(cu, curve, segment, fraction, node.point, node.vertex) != node.vertex)
      {
        if (std::getenv("COINCIDE_DEBUG") != nullptr) {
          fprintf(stderr,
                  "RESOLVE_SPLIT curve=%d kind=%d seg=%d f=%.5f gap=%.6g tol=%.6g "
                  "node=(%.3f,%.3f,%.3f) sample=(%.3f,%.3f,%.3f) vert=%d\n",
                  curve->curve_id,
                  int(curve->curve_kind),
                  segment,
                  fraction,
                  sample_gap,
                  resolve_tolerance,
                  node.point.x,
                  node.point.y,
                  node.point.z,
                  sampled.x,
                  sampled.y,
                  sampled.z,
                  node.vertex);
        }
        return false;
      }
      remaining = split.parameter;
    }
  }
  for (const Endpoint &definition : definitions) {
    const Node &node = nodes[definition.node];
    const CurveSheetVertex *vertex = vert_by_id(cu, node.vertex);
    for (SheetCut &cut : cuts) {
      if (cut.relation_id == definition.relation_id) {
        (definition.start ? cut.v0 : cut.v1) = node.vertex;
        copy_v3_v3(&cut.pts[definition.start ? 0 : cut.pts.size() - 3], vertex->co);
      }
    }
  }
  /* A trace that already reached the boundary has its last sample there too: moved onto the
   * vertex, the end then has a copy next to it. The segment between them has no length, and the
   * crossing stage would read the other cut that ends at the same vertex as crossing it there. */
  for (SheetCut &cut : cuts) {
    if (cut.closed) {
      if (finite_sheet && cut.v0 == 0 && cut.pts.size() >= 6) {
        const int vertex = vert_new(cu, cut.pts.data())->vert_id;
        for (SheetCut &use : cuts) {
          if (use.relation_id == cut.relation_id) {
            use.v0 = use.v1 = vertex;
            const float3 seam(use.pts.data());
            const float gap = math::distance(seam, float3(&use.pts[use.pts.size() - 3]));
            if (gap > resolve_tolerance) {
              use.pts.extend({seam.x, seam.y, seam.z});
            }
            else {
              copy_v3_v3(&use.pts[use.pts.size() - 3], seam);
            }
            use.point_vertex_ids.resize(use.pts.size() / 3, 0);
            use.point_vertex_ids.first() = use.point_vertex_ids.last() = vertex;
          }
        }
      }
      continue;
    }
    for (const bool start : {true, false}) {
      while (cut.pts.size() > 6) {
        const int count = int(cut.pts.size() / 3);
        const int end = start ? 0 : count - 1;
        const int next = start ? 1 : count - 2;
        const bool named = cut.point_vertex_ids.size() == count && cut.point_vertex_ids[next] != 0;
        if (named || math::distance(float3(&cut.pts[int64_t(end) * 3]),
                                    float3(&cut.pts[int64_t(next) * 3])) > resolve_tolerance)
        {
          break;
        }
        cut.pts.remove(int64_t(next) * 3, 3);
        if (cut.point_vertex_ids.size() == count) {
          cut.point_vertex_ids.remove(next);
        }
        for (int &b : cut.breaks) {
          b = (b > next || (b == next && !start)) ? b - 1 : b;
        }
      }
    }
  }
  for (SheetCut &cut : cuts) {
    if (cut.closed) {
      continue;
    }
    const int count = int(cut.pts.size() / 3);
    if (count < 2) {
      return false;
    }
    if (cut.point_vertex_ids.is_empty()) {
      cut.point_vertex_ids.resize(count, 0);
    }
    /* The trace and the boundary resolution name one corner when they land on the same
     * point. Keep the resolved vertex so every support splits there. */
    auto same_corner = [&](const int stored, const int resolved) {
      if (stored == 0 || stored == resolved) {
        return true;
      }
      const CurveSheetVertex *a = vert_by_id(cu, stored);
      const CurveSheetVertex *b = vert_by_id(cu, resolved);
      return a != nullptr && b != nullptr &&
             math::distance(float3(a->co), float3(b->co)) <= tolerance;
    };
    if (cut.point_vertex_ids.size() != count ||
        (cut.v0 != 0 && !same_corner(cut.point_vertex_ids.first(), cut.v0)) ||
        (cut.v1 != 0 && !same_corner(cut.point_vertex_ids.last(), cut.v1)))
    {
      if (std::getenv("COINCIDE_DEBUG") != nullptr) {
        fprintf(stderr,
                "RESOLVE_END rel=%d count=%d ids=%d v0=%d/%d v1=%d/%d\n",
                cut.relation_id,
                count,
                int(cut.point_vertex_ids.size()),
                cut.v0,
                cut.point_vertex_ids.is_empty() ? 0 : cut.point_vertex_ids.first(),
                cut.v1,
                cut.point_vertex_ids.is_empty() ? 0 : cut.point_vertex_ids.last());
      }
      return false;
    }
    if (cut.v0 != 0) {
      cut.point_vertex_ids.first() = cut.v0;
    }
    if (cut.v1 != 0) {
      cut.point_vertex_ids.last() = cut.v1;
    }
  }
  return sheet_intersections_stage_cut_crossings(cu, cuts);
}

/** Closest points on two finite segments. Parameters are clamped to [0, 1]. */
static void sheet_cut_segment_closest(const float3 &p0,
                                      const float3 &p1,
                                      const float3 &q0,
                                      const float3 &q1,
                                      float &r_s,
                                      float &r_t,
                                      float3 &r_p,
                                      float3 &r_q)
{
  const float3 d1 = p1 - p0;
  const float3 d2 = q1 - q0;
  const float3 r = p0 - q0;
  const float a = math::dot(d1, d1);
  const float e = math::dot(d2, d2);
  const float f = math::dot(d2, r);
  float s = 0.0f, t = 0.0f;
  if (a <= 1.0e-20f && e <= 1.0e-20f) {
    r_p = p0;
    r_q = q0;
    r_s = r_t = 0.0f;
    return;
  }
  if (a <= 1.0e-20f) {
    t = std::clamp(f / e, 0.0f, 1.0f);
  }
  else {
    const float c = math::dot(d1, r);
    if (e <= 1.0e-20f) {
      s = std::clamp(-c / a, 0.0f, 1.0f);
    }
    else {
      const float b = math::dot(d1, d2);
      const float denominator = a * e - b * b;
      if (denominator > 1.0e-20f * a * e) {
        s = std::clamp((b * f - c * e) / denominator, 0.0f, 1.0f);
      }
      t = (b * s + f) / e;
      if (t < 0.0f) {
        t = 0.0f;
        s = std::clamp(-c / a, 0.0f, 1.0f);
      }
      else if (t > 1.0f) {
        t = 1.0f;
        s = std::clamp((b - c) / a, 0.0f, 1.0f);
      }
    }
  }
  r_s = s;
  r_t = t;
  r_p = p0 + d1 * s;
  r_q = q0 + d2 * t;
}

/**
 * Stage transverse intersections between different open SSI branches before any face is
 * imprinted. One branch relation has one sampled 3D curve on each supporting face. A node
 * found between two relations is inserted into every support copy with one shared vertex ID,
 * so independent per-face UV arrangements cannot create separate vertices at the same
 * cut/cut crossing.
 */
static bool sheet_intersections_stage_cut_crossings(Curve *cu, Vector<SheetCut> &cuts)
{
  struct RelationPath {
    int relation_id;
    int branch_id;
    int cut_index;
  };
  struct Crossing {
    int relation_a;
    int relation_b;
    float parameter_a;
    float parameter_b;
    float3 point;
    int parent;
    int vertex = 0;
  };
  struct Placement {
    float parameter;
    float3 point;
    int vertex;
  };
  Vector<RelationPath> relations;
  for (int i = 0; i < cuts.size(); i++) {
    const SheetCut &cut = cuts[i];
    if (cut.closed || cut.relation_id == 0 || cut.pts.size() < 6) {
      continue;
    }
    int relation = -1;
    for (int j = 0; j < relations.size(); j++) {
      if (relations[j].relation_id == cut.relation_id) {
        relation = j;
        break;
      }
    }
    if (relation < 0) {
      relations.append({cut.relation_id, cut.branch_id, i});
      continue;
    }
    const SheetCut &reference = cuts[relations[relation].cut_index];
    const int count = int(cut.pts.size() / 3);
    if (relations[relation].branch_id != cut.branch_id || count != reference.pts.size() / 3 ||
        cut.point_vertex_ids.size() != count)
    {
      if (std::getenv("COINCIDE_DEBUG") != nullptr) {
        fprintf(stderr,
                "RESOLVE_PATH rel=%d branch=%d/%d count=%d/%d ids=%d\n",
                cut.relation_id,
                relations[relation].branch_id,
                cut.branch_id,
                count,
                int(reference.pts.size() / 3),
                int(cut.point_vertex_ids.size()));
      }
      return false;
    }
    const float same = math::distance(float3(cut.pts.data()), float3(reference.pts.data())) +
                       math::distance(float3(&cut.pts[cut.pts.size() - 3]),
                                      float3(&reference.pts[reference.pts.size() - 3]));
    const float reverse = math::distance(float3(cut.pts.data()),
                                         float3(&reference.pts[reference.pts.size() - 3])) +
                          math::distance(float3(&cut.pts[cut.pts.size() - 3]),
                                         float3(reference.pts.data()));
    if (std::min(same, reverse) > std::max(sheet_tol_of(cu), sheet_sample_tol(cu) * 8.0f)) {
      if (std::getenv("COINCIDE_DEBUG") != nullptr) {
        fprintf(stderr,
                "RESOLVE_ENDS rel=%d same=%.6g reverse=%.6g\n",
                cut.relation_id,
                same,
                reverse);
      }
      return false;
    }
  }

  const float sample_tolerance = sheet_sample_tol(cu);
  const float candidate_tolerance = std::max(sample_tolerance * 4.0f,
                                             sheet_tol_of(cu) * 0.01f);
  const float support_tolerance = std::max(sample_tolerance * 8.0f,
                                           sheet_tol_of(cu) * 0.1f);
  auto relation_point = [&](const RelationPath &relation, const float parameter) {
    const SheetCut &cut = cuts[relation.cut_index];
    const int count = int(cut.pts.size() / 3);
    const float t = std::clamp(parameter, 0.0f, float(count - 1));
    const int segment = std::min(int(std::floor(t)), count - 2);
    const float fraction = t - float(segment);
    return math::interpolate(float3(&cut.pts[int64_t(segment) * 3]),
                             float3(&cut.pts[int64_t(segment + 1) * 3]),
                             fraction);
  };
  auto refine_crossing = [&](const RelationPath &a,
                             const RelationPath &b,
                             const float3 &seed,
                             float3 &r_point) {
    const SheetCut &ca = cuts[a.cut_index];
    const SheetCut &cb = cuts[b.cut_index];
    Vector<int> supports;
    for (const int nu : {ca.nu_index, ca.other_nu_index, cb.nu_index, cb.other_nu_index}) {
      if (nu >= 0 && !supports.contains(nu)) {
        supports.append(nu);
      }
    }
    if (supports.size() < 3) {
      return false;
    }
    Vector<const CurveSheetCarrier *> carriers;
    for (const int nu_index : supports) {
      const CurveSheetCarrier *carrier = nurb_carrier(cu, nu_index);
      if (carrier == nullptr ||
          !ELEM(carrier->kind, CU_SHEET_CARRIER_PLANE, CU_SHEET_CARRIER_CYLINDER))
      {
        return false;
      }
      carriers.append(carrier);
    }
    const float residual_tolerance = std::max(sheet_tol_of(cu) * 1.0e-4f, 1.0e-7f);
    r_point = seed;
    for (int iteration = 0; iteration < 24; iteration++) {
      float matrix[3][3] = {};
      float rhs[3] = {};
      float maximum_residual = 0.0f;
      for (const CurveSheetCarrier *carrier : carriers) {
        float residual;
        if (!sheet_intersection_residual(carrier, r_point, residual)) {
          return false;
        }
        maximum_residual = std::max(maximum_residual, fabsf(residual));
        float3 gradient;
        if (carrier->kind == CU_SHEET_CARRIER_PLANE) {
          gradient = math::normalize(d3f(carrier->normal));
        }
        else {
          const float3 axis = math::normalize(d3f(carrier->axis));
          const float3 relative = r_point - d3f(carrier->origin);
          const float3 radial = relative - axis * math::dot(relative, axis);
          if (math::length(radial) <= 1.0e-8f) {
            return false;
          }
          gradient = math::normalize(radial);
        }
        for (int row = 0; row < 3; row++) {
          rhs[row] -= gradient[row] * residual;
          for (int column = 0; column < 3; column++) {
            matrix[row][column] += gradient[row] * gradient[column];
          }
        }
      }
      if (maximum_residual <= residual_tolerance) {
        return math::distance(r_point, seed) <= candidate_tolerance * 4.0f;
      }
      float inverse[3][3];
      if (!invert_m3_m3(inverse, matrix)) {
        return false;
      }
      float step[3];
      mul_v3_m3v3(step, inverse, rhs);
      const float3 delta(step);
      if (!std::isfinite(delta.x) || !std::isfinite(delta.y) || !std::isfinite(delta.z) ||
          math::length(delta) > candidate_tolerance * 4.0f)
      {
        return false;
      }
      r_point += delta;
    }
    for (const CurveSheetCarrier *carrier : carriers) {
      float residual;
      if (!sheet_intersection_residual(carrier, r_point, residual) ||
          fabsf(residual) > residual_tolerance * 4.0f)
      {
        return false;
      }
    }
    return math::distance(r_point, seed) <= candidate_tolerance * 4.0f;
  };

  /* `parameter` is the first or the last sample when `point` is the vertex the cut already
   * ends at. */
  auto snap_to_end = [&](const SheetCut &cut, const float3 &point, float &parameter) {
    const int count = int(cut.pts.size() / 3);
    for (const std::pair<int, int> end : {std::pair<int, int>{cut.v0, 0},
                                          std::pair<int, int>{cut.v1, count - 1}})
    {
      const CurveSheetVertex *vertex = vert_by_id(cu, end.first);
      if (vertex != nullptr && math::distance(float3(vertex->co), point) <= sheet_tol_of(cu)) {
        parameter = float(end.second);
        return;
      }
    }
  };
  Vector<Crossing> crossings;
  for (int ia = 0; ia < relations.size(); ia++) {
    const RelationPath &relation_a = relations[ia];
    const SheetCut &cut_a = cuts[relation_a.cut_index];
    const int count_a = int(cut_a.pts.size() / 3);
    for (int ib = ia + 1; ib < relations.size(); ib++) {
      const RelationPath &relation_b = relations[ib];
      if (relation_a.branch_id == relation_b.branch_id) {
        continue;
      }
      const SheetCut &cut_b = cuts[relation_b.cut_index];
      const int count_b = int(cut_b.pts.size() / 3);
      for (int i = 0; i + 1 < count_a; i++) {
        const float3 a0(&cut_a.pts[int64_t(i) * 3]);
        const float3 a1(&cut_a.pts[int64_t(i + 1) * 3]);
        const float3 da = a1 - a0;
        const float length_a = math::length(da);
        if (length_a <= candidate_tolerance) {
          continue;
        }
        for (int j = 0; j + 1 < count_b; j++) {
          const float3 b0(&cut_b.pts[int64_t(j) * 3]);
          const float3 b1(&cut_b.pts[int64_t(j + 1) * 3]);
          const float3 db = b1 - b0;
          const float length_b = math::length(db);
          if (length_b <= candidate_tolerance) {
            continue;
          }
          bool bounds_overlap = true;
          for (int axis = 0; axis < 3; axis++) {
            if (std::max(a0[axis], a1[axis]) + candidate_tolerance <
                    std::min(b0[axis], b1[axis]) ||
                std::max(b0[axis], b1[axis]) + candidate_tolerance <
                    std::min(a0[axis], a1[axis]))
            {
              bounds_overlap = false;
              break;
            }
          }
          if (!bounds_overlap) {
            continue;
          }
          float s, t;
          float3 closest_a, closest_b;
          sheet_cut_segment_closest(a0, a1, b0, b1, s, t, closest_a, closest_b);
          if (math::distance(closest_a, closest_b) > candidate_tolerance ||
              math::length(math::cross(da, db)) <= 1.0e-3f * length_a * length_b)
          {
            continue;
          }
          float parameter_a = float(i) + s;
          float parameter_b = float(j) + t;
          /* A multi-support crossing can terminate on an existing coedge on one branch
           * while remaining interior to another. Keep those endpoints in the same node;
           * the source endpoint ID is reconciled below before any new vertex is made. */
          const float3 seed = (closest_a + closest_b) * 0.5f;
          float3 point;
          if (!refine_crossing(relation_a, relation_b, seed, point)) {
            continue;
          }
          /* Where an edge of one body pierces a face of the other, the cuts on that face end
           * at the point the endpoint resolution already gave a vertex. Two such cuts meet
           * there, and that meeting is their end, not a crossing at the segments that found
           * it: end segments shorter than the candidate tolerance are skipped above, so it is
           * found one sample in. */
          snap_to_end(cut_a, point, parameter_a);
          snap_to_end(cut_b, point, parameter_b);
          bool duplicate = false;
          for (const Crossing &crossing : crossings) {
            if (crossing.relation_a == ia && crossing.relation_b == ib &&
                math::distance(crossing.point, point) <= candidate_tolerance * 2.0f)
            {
              duplicate = true;
              break;
            }
          }
          if (!duplicate) {
            crossings.append({ia, ib, parameter_a, parameter_b, point, int(crossings.size()), 0});
          }
        }
      }
    }
  }
  if (crossings.is_empty()) {
    return true;
  }

  auto find_root = [&](int value) {
    int root = value;
    while (crossings[root].parent != root) {
      root = crossings[root].parent;
    }
    while (crossings[value].parent != value) {
      const int next = crossings[value].parent;
      crossings[value].parent = root;
      value = next;
    }
    return root;
  };
  for (int i = 0; i < crossings.size(); i++) {
    for (int j = i + 1; j < crossings.size(); j++) {
      Crossing &a = crossings[i];
      Crossing &b = crossings[j];
      if (math::distance(a.point, b.point) > candidate_tolerance * 2.0f) {
        continue;
      }
      const int shared_relation = (a.relation_a == b.relation_a || a.relation_a == b.relation_b) ?
                                      a.relation_a :
                                  (a.relation_b == b.relation_a || a.relation_b == b.relation_b) ?
                                      a.relation_b :
                                      -1;
      if (shared_relation < 0) {
        continue;
      }
      const float ta = (a.relation_a == shared_relation) ? a.parameter_a : a.parameter_b;
      const float tb = (b.relation_a == shared_relation) ? b.parameter_a : b.parameter_b;
      const RelationPath &shared = relations[shared_relation];
      if (math::distance(relation_point(shared, ta), relation_point(shared, tb)) <=
          candidate_tolerance * 2.0f)
      {
        const int root_a = find_root(i), root_b = find_root(j);
        if (root_a != root_b) {
          crossings[root_b].parent = root_a;
        }
      }
    }
  }

  /* A crossing is at a sample when its parameter is, or when it is that close in space: near
   * the end of a short segment the parameter moves far for a small distance, and a crossing at a
   * shared end would get a second vertex beside the end's own. */
  auto at_sample = [&](const SheetCut &cut, const int sample, const float parameter, const float3 &point) {
    return fabsf(parameter - float(sample)) <= 1.0e-4f ||
           math::distance(float3(&cut.pts[int64_t(sample) * 3]), point) <= candidate_tolerance;
  };
  Map<int, Vector<Placement>> placements_by_relation;
  /* Two ids for one corner. The trace can miss the boolean tolerance by a sample, so the
   * ids differ while the points do not. One vertex is kept and every support is retargeted.
   * Vertices farther apart than the boolean tolerance stay distinct. */
  auto coincident_vertices = [&](const int a_id, const int b_id) {
    if (a_id == 0 || b_id == 0 || a_id == b_id) {
      return false;
    }
    const CurveSheetVertex *a = vert_by_id(cu, a_id);
    const CurveSheetVertex *b = vert_by_id(cu, b_id);
    return a != nullptr && b != nullptr &&
           math::distance(float3(a->co), float3(b->co)) <= sheet_tol_of(cu);
  };
  auto keep_one_vertex = [&](const int drop, const int keep) {
    if (drop == 0 || keep == 0 || drop == keep) {
      return;
    }
    vert_merge(cu, drop, keep);
    for (SheetCut &cut : cuts) {
      if (cut.v0 == drop) {
        cut.v0 = keep;
      }
      if (cut.v1 == drop) {
        cut.v1 = keep;
      }
      for (int &stored : cut.point_vertex_ids) {
        if (stored == drop) {
          stored = keep;
        }
      }
    }
    for (Crossing &crossing : crossings) {
      if (crossing.vertex == drop) {
        crossing.vertex = keep;
      }
    }
    for (auto item : placements_by_relation.items()) {
      for (Placement &placed : item.value) {
        if (placed.vertex == drop) {
          placed.vertex = keep;
        }
      }
    }
  };
  for (int i = 0; i < crossings.size(); i++) {
    const int root = find_root(i);
    if (crossings[root].vertex == 0) {
      int existing = 0;
      for (int j = 0; j < crossings.size(); j++) {
        if (find_root(j) != root) {
          continue;
        }
        for (const auto [relation_index, parameter] :
             {std::pair<int, float>{crossings[j].relation_a, crossings[j].parameter_a},
              std::pair<int, float>{crossings[j].relation_b, crossings[j].parameter_b}})
        {
          const RelationPath &relation = relations[relation_index];
          const SheetCut &cut = cuts[relation.cut_index];
          const int sample = int(std::round(parameter));
          if (sample < 0 || sample >= cut.point_vertex_ids.size() ||
              !at_sample(cut, sample, parameter, crossings[root].point))
          {
            continue;
          }
          const int id = cut.point_vertex_ids[sample];
          if (id != 0 && existing != 0 && existing != id) {
            /* Two supports already named this corner. Share one vertex when they
             * are the same point; a real pair of corners stays separate. */
            const CurveSheetVertex *kept = vert_by_id(cu, existing);
            const CurveSheetVertex *other = vert_by_id(cu, id);
            if (!coincident_vertices(existing, id)) {
              if (std::getenv("COINCIDE_DEBUG") != nullptr) {
                const float apart = (kept != nullptr && other != nullptr) ?
                                        math::distance(float3(kept->co), float3(other->co)) :
                                        -1.0f;
                fprintf(stderr,
                        "STAGE_ABORT ids %d/%d apart=%.6g tol=%.6g point=(%.3f,%.3f,%.3f)\n",
                        existing,
                        id,
                        apart,
                        sheet_tol_of(cu),
                        crossings[root].point.x,
                        crossings[root].point.y,
                        crossings[root].point.z);
              }
              return false;
            }
            const bool other_closer = math::distance(float3(other->co), crossings[root].point) <
                                      math::distance(float3(kept->co), crossings[root].point);
            const int drop = other_closer ? existing : id;
            const int keep = other_closer ? id : existing;
            keep_one_vertex(drop, keep);
            existing = keep;
          }
          else if (id != 0) {
            existing = id;
          }
        }
      }
      if (existing != 0) {
        const CurveSheetVertex *vertex = vert_by_id(cu, existing);
        if (vertex == nullptr ||
            math::distance(float3(vertex->co), crossings[root].point) >
                std::max(support_tolerance, sheet_tol_of(cu)))
        {
          if (std::getenv("COINCIDE_DEBUG") != nullptr) {
            fprintf(stderr,
                    "STAGE_ABORT vertex-gap id=%d gap=%.6g limit=%.6g\n",
                    existing,
                    vertex == nullptr ? -1.0f :
                                        math::distance(float3(vertex->co), crossings[root].point),
                    std::max(support_tolerance, sheet_tol_of(cu)));
          }
          return false;
        }
        crossings[root].vertex = existing;
      }
      else {
        crossings[root].vertex = vert_new(cu, crossings[root].point)->vert_id;
      }
      if (i == root && sheet_debug_enabled()) {
        fprintf(stderr,
                "SSI_CUT_CROSSING relations=(%d,%d) vertex=%d point=(%.9g,%.9g,%.9g)\n",
                relations[crossings[root].relation_a].relation_id,
                relations[crossings[root].relation_b].relation_id,
                crossings[root].vertex,
                crossings[root].point.x,
                crossings[root].point.y,
                crossings[root].point.z);
      }
    }
    const Crossing &crossing = crossings[i];
    placements_by_relation.lookup_or_add_default(
        relations[crossing.relation_a].relation_id)
        .append({crossing.parameter_a, crossings[root].point, crossings[root].vertex});
    placements_by_relation.lookup_or_add_default(
        relations[crossing.relation_b].relation_id)
        .append({crossing.parameter_b, crossings[root].point, crossings[root].vertex});
  }

  for (auto item : placements_by_relation.items()) {
    const int relation_id = item.key;
    Vector<Placement> &placements = item.value;
    std::sort(placements.begin(), placements.end(), [](const Placement &a, const Placement &b) {
      return a.parameter < b.parameter;
    });
    for (SheetCut &cut : cuts) {
      if (cut.relation_id != relation_id || cut.closed) {
        continue;
      }
      const int count = int(cut.pts.size() / 3);
      if (count < 2 || cut.point_vertex_ids.size() != count) {
        if (std::getenv("COINCIDE_DEBUG") != nullptr) {
          fprintf(stderr, "STAGE_ABORT id-count rel=%d\n", relation_id);
        }
        return false;
      }
      const RelationPath *relation = nullptr;
      for (const RelationPath &candidate : relations) {
        if (candidate.relation_id == relation_id) {
          relation = &candidate;
          break;
        }
      }
      if (relation == nullptr) {
        return false;
      }
      const SheetCut &reference = cuts[relation->cut_index];
      const float same = math::distance(float3(cut.pts.data()), float3(reference.pts.data())) +
                         math::distance(float3(&cut.pts[cut.pts.size() - 3]),
                                        float3(&reference.pts[reference.pts.size() - 3]));
      const float reverse = math::distance(
                                float3(cut.pts.data()),
                                float3(&reference.pts[reference.pts.size() - 3])) +
                            math::distance(float3(&cut.pts[cut.pts.size() - 3]),
                                           float3(reference.pts.data()));
      if (std::min(same, reverse) > support_tolerance * 2.0f) {
        if (std::getenv("COINCIDE_DEBUG") != nullptr) {
          fprintf(stderr,
                  "STAGE_ABORT ends rel=%d same=%.6g reverse=%.6g\n",
                  relation_id,
                  same,
                  reverse);
        }
        return false;
      }
      const bool reversed = reverse < same;
      Vector<Placement> local;
      for (const Placement &placement : placements) {
        const float parameter = reversed ? float(count - 1) - placement.parameter :
                                            placement.parameter;
        local.append({parameter, placement.point, placement.vertex});
      }
      std::sort(local.begin(), local.end(), [](const Placement &a, const Placement &b) {
        return a.parameter < b.parameter;
      });
      Vector<float3> points(count);
      Vector<int> point_ids(cut.point_vertex_ids);
      for (int i = 0; i < count; i++) {
        points[i] = float3(&cut.pts[int64_t(i) * 3]);
      }
      Vector<Placement> interior;
      for (const Placement &placement : local) {
        const int sample = int(std::round(placement.parameter));
        if (sample >= 0 && sample < count &&
            (fabsf(placement.parameter - float(sample)) <= 1.0e-4f ||
             math::distance(points[sample], placement.point) <= candidate_tolerance))
        {
          if (point_ids[sample] != 0 && point_ids[sample] != placement.vertex) {
            if (!coincident_vertices(point_ids[sample], placement.vertex) ||
                math::distance(points[sample], placement.point) > sheet_tol_of(cu))
            {
              if (std::getenv("COINCIDE_DEBUG") != nullptr) {
                fprintf(stderr,
                        "STAGE_ABORT sample rel=%d sample=%d ids=%d/%d gap=%.6g limit=%.6g\n",
                        relation_id,
                        sample,
                        point_ids[sample],
                        placement.vertex,
                        math::distance(points[sample], placement.point),
                        support_tolerance);
              }
              return false;
            }
            const int drop = point_ids[sample];
            const int keep = placement.vertex;
            keep_one_vertex(drop, keep);
            for (int &stored : point_ids) {
              if (stored == drop) {
                stored = keep;
              }
            }
            for (Placement &item : local) {
              if (item.vertex == drop) {
                item.vertex = keep;
              }
            }
            for (Placement &item : interior) {
              if (item.vertex == drop) {
                item.vertex = keep;
              }
            }
          }
          else if (math::distance(points[sample], placement.point) > support_tolerance) {
            if (std::getenv("COINCIDE_DEBUG") != nullptr) {
              fprintf(stderr,
                      "STAGE_ABORT sample-gap rel=%d sample=%d gap=%.6g limit=%.6g\n",
                      relation_id,
                      sample,
                      math::distance(points[sample], placement.point),
                      support_tolerance);
            }
            return false;
          }
          point_ids[sample] = placement.vertex;
          points[sample] = placement.point;
        }
        else {
          if (placement.parameter <= 0.0f || placement.parameter >= float(count - 1)) {
            if (std::getenv("COINCIDE_DEBUG") != nullptr) {
              fprintf(stderr,
                      "STAGE_ABORT end-param rel=%d t=%.6g n=%d\n",
                      relation_id,
                      placement.parameter,
                      count);
            }
            return false;
          }
          const int segment = int(std::floor(placement.parameter));
          const float fraction = placement.parameter - float(segment);
          const float3 interpolated = math::interpolate(points[segment], points[segment + 1], fraction);
          if (math::distance(interpolated, placement.point) > support_tolerance) {
            if (std::getenv("COINCIDE_DEBUG") != nullptr) {
              fprintf(stderr,
                      "STAGE_ABORT interior rel=%d gap=%.6g limit=%.6g\n",
                      relation_id,
                      math::distance(interpolated, placement.point),
                      support_tolerance);
            }
            return false;
          }
          if (!interior.is_empty() &&
              fabsf(interior.last().parameter - placement.parameter) <= 1.0e-5f)
          {
            if (interior.last().vertex != placement.vertex) {
              if (std::getenv("COINCIDE_DEBUG") != nullptr) {
                fprintf(stderr,
                        "STAGE_ABORT twin rel=%d verts=%d/%d\n",
                        relation_id,
                        interior.last().vertex,
                        placement.vertex);
              }
              return false;
            }
            continue;
          }
          interior.append(placement);
        }
      }
      if ((cut.v0 != 0 && point_ids.first() != cut.v0) ||
          (cut.v1 != 0 && point_ids.last() != cut.v1))
      {
        if (std::getenv("COINCIDE_DEBUG") != nullptr) {
          fprintf(stderr,
                  "STAGE_ABORT ends-id rel=%d v0=%d/%d v1=%d/%d\n",
                  relation_id,
                  cut.v0,
                  point_ids.first(),
                  cut.v1,
                  point_ids.last());
        }
        return false;
      }
      Vector<float> new_points;
      Vector<int> new_ids;
      int placement_index = 0;
      for (int i = 0; i < count; i++) {
        const float3 point = points[i];
        new_points.extend({point.x, point.y, point.z});
        new_ids.append(point_ids[i]);
        while (placement_index < interior.size() &&
               int(std::floor(interior[placement_index].parameter)) == i)
        {
          const Placement &placement = interior[placement_index++];
          new_points.extend({placement.point.x, placement.point.y, placement.point.z});
          new_ids.append(placement.vertex);
        }
      }
      if (placement_index != interior.size()) {
        if (std::getenv("COINCIDE_DEBUG") != nullptr) {
          fprintf(stderr,
                  "STAGE_ABORT leftover rel=%d %d/%d\n",
                  relation_id,
                  placement_index,
                  int(interior.size()));
        }
        return false;
      }
      cut.pts = std::move(new_points);
      cut.point_vertex_ids = std::move(new_ids);
      if (cut.point_vertex_ids.first() != 0) {
        if (cut.v0 != 0 && cut.v0 != cut.point_vertex_ids.first()) {
          if (std::getenv("COINCIDE_DEBUG") != nullptr) {
            fprintf(stderr, "STAGE_ABORT v0 rel=%d\n", cut.relation_id);
          }
          return false;
        }
        cut.v0 = cut.point_vertex_ids.first();
      }
      if (cut.point_vertex_ids.last() != 0) {
        if (cut.v1 != 0 && cut.v1 != cut.point_vertex_ids.last()) {
          if (std::getenv("COINCIDE_DEBUG") != nullptr) {
            fprintf(stderr, "STAGE_ABORT v1 rel=%d\n", cut.relation_id);
          }
          return false;
        }
        cut.v1 = cut.point_vertex_ids.last();
      }
    }
  }
  return true;
}
