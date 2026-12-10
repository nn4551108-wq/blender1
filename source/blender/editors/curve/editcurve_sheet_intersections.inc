/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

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
  if (curve == nullptr || curve->co_num < 2 ||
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
  auto consider = [&](const float parameter) {
    const float3 point = point_at(parameter);
    float residual;
    if (sheet_intersection_residual(other, point, residual) &&
        fabsf(residual) <= std::max(tolerance * 1.0e-5f, 1.0e-7f))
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
static bool sheet_intersections_resolve(Curve *cu, Vector<SheetCut> &cuts)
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
        if (sheet_intersection_boundary_point(
                curve, nurb_carrier(cu, other_nu), point, tolerance, refined))
        {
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
        if (vertex != nullptr &&
            math::distance(node.point, float3(vertex->co)) <= resolve_tolerance)
        {
          if (node.vertex != 0 && node.vertex != vertex_id) {
            return false;
          }
          node.vertex = vertex_id;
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
      if (segment < 0 || fraction < 0.0f || fraction > 1.0f ||
          math::distance(curve_sample_point(curve, segment, fraction), node.point) >
              resolve_tolerance ||
          curve_split_at(cu, curve, segment, fraction, node.point, node.vertex) != node.vertex)
      {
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
    if (cut.point_vertex_ids.size() != count ||
        (cut.v0 != 0 && cut.point_vertex_ids.first() != 0 &&
         cut.point_vertex_ids.first() != cut.v0) ||
        (cut.v1 != 0 && cut.point_vertex_ids.last() != 0 &&
         cut.point_vertex_ids.last() != cut.v1))
    {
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
          const float parameter_a = float(i) + s;
          const float parameter_b = float(j) + t;
          /* A multi-support crossing can terminate on an existing coedge on one branch
           * while remaining interior to another. Keep those endpoints in the same node;
           * the source endpoint ID is reconciled below before any new vertex is made. */
          const float3 seed = (closest_a + closest_b) * 0.5f;
          float3 point;
          if (!refine_crossing(relation_a, relation_b, seed, point)) {
            continue;
          }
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

  Map<int, Vector<Placement>> placements_by_relation;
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
          if (fabsf(parameter - float(sample)) > 1.0e-4f || sample < 0 ||
              sample >= cut.point_vertex_ids.size())
          {
            continue;
          }
          const int id = cut.point_vertex_ids[sample];
          if (id != 0 && existing != 0 && existing != id) {
            return false;
          }
          if (id != 0) {
            existing = id;
          }
        }
      }
      if (existing != 0) {
        const CurveSheetVertex *vertex = vert_by_id(cu, existing);
        if (vertex == nullptr || math::distance(float3(vertex->co), crossings[root].point) >
                                     support_tolerance)
        {
          return false;
        }
        crossings[root].vertex = existing;
      }
      else {
        crossings[root].vertex = vert_new(cu, crossings[root].point)->vert_id;
      }
      if (i == root) {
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
            fabsf(placement.parameter - float(sample)) <= 1.0e-4f)
        {
          if ((point_ids[sample] != 0 && point_ids[sample] != placement.vertex) ||
              math::distance(points[sample], placement.point) > support_tolerance)
          {
            return false;
          }
          point_ids[sample] = placement.vertex;
          points[sample] = placement.point;
        }
        else {
          if (placement.parameter <= 0.0f || placement.parameter >= float(count - 1)) {
            return false;
          }
          const int segment = int(std::floor(placement.parameter));
          const float fraction = placement.parameter - float(segment);
          const float3 interpolated = math::interpolate(points[segment], points[segment + 1], fraction);
          if (math::distance(interpolated, placement.point) > support_tolerance) {
            return false;
          }
          if (!interior.is_empty() &&
              fabsf(interior.last().parameter - placement.parameter) <= 1.0e-5f)
          {
            if (interior.last().vertex != placement.vertex) {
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
        return false;
      }
      cut.pts = std::move(new_points);
      cut.point_vertex_ids = std::move(new_ids);
      if (cut.point_vertex_ids.first() != 0) {
        if (cut.v0 != 0 && cut.v0 != cut.point_vertex_ids.first()) {
          return false;
        }
        cut.v0 = cut.point_vertex_ids.first();
      }
      if (cut.point_vertex_ids.last() != 0) {
        if (cut.v1 != 0 && cut.v1 != cut.point_vertex_ids.last()) {
          return false;
        }
        cut.v1 = cut.point_vertex_ids.last();
      }
    }
  }
  return true;
}
