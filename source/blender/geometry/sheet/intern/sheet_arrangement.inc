/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/**
 * Piecewise-linear UV arrangement used to split CurveSheet face boundaries and SSI cuts.
 * Each input path is kept as a source so the topology commit can recover its 3D samples.
 */

struct SheetArrangementPath {
  Vector<float2> points;
  /** Existing topology vertices at any sampled point, including interior split nodes. */
  Vector<int> point_vertex_ids;
  /** Source SSI branches; used to propagate arrangement junctions across supports. */
  Vector<int> branch_ids;
  int source_id = -1;
  bool boundary = false;
  /** Existing CurveSheet identities at open path endpoints, when present. */
  int vertex_a_id = 0;
  int vertex_b_id = 0;
};

struct SheetArrangementSplit {
  float parameter = 0.0f;
  float2 uv;
  int token = -1;
};

struct SheetArrangementNodeToken {
  float2 uv;
  int parent = -1;
  int vertex_id = 0;
};

struct SheetArrangementEdge {
  int path = -1;
  int node_a = -1;
  int node_b = -1;
  float t0 = 0.0f;
  float t1 = 0.0f;
};

struct SheetArrangementUse {
  int edge = -1;
  bool reversed = false;
};

struct SheetArrangementCycle {
  Vector<SheetArrangementUse> uses;
  Vector<float2> polygon;
  double area = 0.0;
};

struct SheetArrangement {
  Vector<float2> nodes;
  Vector<int> vertex_ids;
  Vector<SheetArrangementEdge> edges;
  Vector<SheetArrangementCycle> cycles;
};

static float sheet_arrangement_cross(const float2 &a, const float2 &b)
{
  return a.x * b.y - a.y * b.x;
}

static float2 sheet_arrangement_path_point(const SheetArrangementPath &path, const float t)
{
  const int last = int(path.points.size()) - 1;
  const float clamped = std::clamp(t, 0.0f, float(last));
  const int index = std::min(int(std::floor(clamped)), last - 1);
  return math::interpolate(path.points[index], path.points[index + 1], clamped - float(index));
}

static void sheet_arrangement_unwrap_path(SheetArrangementPath &path, const bool cyclic[2])
{
  for (int i = 1; i < path.points.size(); i++) {
    for (int axis = 0; axis < 2; axis++) {
      if (cyclic[axis]) {
        path.points[i][axis] -= roundf(path.points[i][axis] - path.points[i - 1][axis]);
      }
    }
  }
}

/** Split all proper segment intersections and extract oriented face walks. */
static bool sheet_arrangement_build(const Span<SheetArrangementPath> paths,
                                    const float tol,
                                    const bool cyclic[2],
                                    SheetArrangement &r_arrangement,
                                    const char **r_error)
{
  r_arrangement = {};
  auto fail = [&](const char *reason) {
    if (r_error != nullptr) {
      *r_error = reason;
    }
    return false;
  };
  if (r_error != nullptr) {
    *r_error = "unknown arrangement error";
  }
  if (paths.is_empty() || !(tol > 0.0f)) {
    return fail("empty paths or invalid tolerance");
  }
  Vector<Vector<SheetArrangementSplit>> splits(paths.size());
  Vector<SheetArrangementNodeToken> tokens;
  Vector<int> topology_vertex_ids, topology_vertex_tokens;
  auto add_token = [&](const float2 &uv, const int vertex_id) {
    const int token = int(tokens.size());
    tokens.append({uv, token, vertex_id});
    return token;
  };
  auto find_root = [&](int token) {
    int root = token;
    while (tokens[root].parent != root) {
      root = tokens[root].parent;
    }
    while (tokens[token].parent != token) {
      const int next = tokens[token].parent;
      tokens[token].parent = root;
      token = next;
    }
    return root;
  };
  const char *identity_error = nullptr;
  auto merge_tokens = [&](int a, int b) {
    a = find_root(a);
    b = find_root(b);
    if (a == b) {
      return true;
    }
    if (tokens[a].vertex_id != 0 && tokens[b].vertex_id != 0 &&
        tokens[a].vertex_id != tokens[b].vertex_id)
    {
      identity_error = "intersection joins distinct CurveSheet vertices";
      if (std::getenv("SHEET_ARR_IDENTITY_DEBUG") != nullptr) {
        fprintf(stderr,
                "ARR_IDENTITY_CONFLICT vertex_a=%d uv_a=(%.9g,%.9g) vertex_b=%d "
                "uv_b=(%.9g,%.9g)\n",
                tokens[a].vertex_id,
                tokens[a].uv.x,
                tokens[a].uv.y,
                tokens[b].vertex_id,
                tokens[b].uv.x,
                tokens[b].uv.y);
      }
      return false;
    }
    if (b < a) {
      std::swap(a, b);
    }
    tokens[b].parent = a;
    if (tokens[a].vertex_id == 0) {
      tokens[a].vertex_id = tokens[b].vertex_id;
    }
    return true;
  };
  int segment_count = 0;
  for (int p = 0; p < paths.size(); p++) {
    const SheetArrangementPath &path = paths[p];
    if (path.points.size() < 2) {
      return fail("path has fewer than two points");
    }
    for (const float2 &point : path.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
        return fail("path has a non-finite UV point");
      }
    }
    segment_count += int(path.points.size()) - 1;
    /* Keep each input polyline segment in the arrangement. If only crossings split a path,
     * two curved paths with the same endpoints collapse to the same graph chord. */
    for (int i = 0; i < path.points.size(); i++) {
      int vertex_id = 0;
      if (!path.point_vertex_ids.is_empty()) {
        if (path.point_vertex_ids.size() != path.points.size()) {
          return fail("path topology vertices do not match its UV samples");
        }
        vertex_id = path.point_vertex_ids[i];
      }
      if (i == 0) {
        if (vertex_id != 0 && path.vertex_a_id != 0 && vertex_id != path.vertex_a_id) {
          return fail("path start has conflicting CurveSheet vertices");
        }
        vertex_id = vertex_id != 0 ? vertex_id : path.vertex_a_id;
      }
      if (i + 1 == path.points.size()) {
        if (vertex_id != 0 && path.vertex_b_id != 0 && vertex_id != path.vertex_b_id) {
          return fail("closed path endpoints have conflicting CurveSheet vertices");
        }
        vertex_id = path.vertex_b_id != 0 ? path.vertex_b_id : vertex_id;
      }
      int token = -1;
      if (vertex_id != 0) {
        for (int j = 0; j < topology_vertex_ids.size(); j++) {
          if (topology_vertex_ids[j] == vertex_id) {
            token = topology_vertex_tokens[j];
            break;
          }
        }
      }
      if (token < 0) {
        token = add_token(path.points[i], vertex_id);
        if (vertex_id != 0) {
          topology_vertex_ids.append(vertex_id);
          topology_vertex_tokens.append(token);
        }
      }
      splits[p].append({float(i), path.points[i], token});
    }
  }
  if (segment_count > 20000) {
    return fail("segment limit exceeded");
  }

  auto split_token = [&](const int path_id,
                         const float parameter,
                         const float2 &uv,
                         int &r_token) {
    const SheetArrangementPath &path = paths[path_id];
    for (const SheetArrangementSplit &split : splits[path_id]) {
      if (fabsf(split.parameter - parameter) > 1.0e-6f) {
        continue;
      }
      const int segment = std::clamp(int(std::floor(parameter)), 0, int(path.points.size()) - 2);
      float2 delta = split.uv - uv;
      float wrapped = 0.0f;
      for (int axis = 0; axis < 2; axis++) {
        if (cyclic[axis]) {
          const float shift = roundf(delta[axis]);
          delta[axis] -= shift;
          wrapped = std::max(wrapped, fabsf(shift));
        }
      }
      /* A cyclic axis may carry one of the two nodes a whole period away. Taking the period
       * back off in float leaves the rounding of the shifted value: adding and subtracting
       * 1.0 near 1.3 keeps about 1.2e-7, which is larger than the tightest coordinate
       * epsilon below. Allow for it so a wrapped pair is compared on its unwrapped value,
       * still far tighter than the arrangement tolerance that decides real adjacency. */
      const float wrap_epsilon = wrapped * 8.0f * FLT_EPSILON;
      /* Parameter equivalence already permits a displacement along the segment. Coordinate
       * rounding is an additional error, including for a circle meeting its tangent; taking
       * the maximum of these bounds can reject two evaluations of the same endpoint. */
      const float coordinate_epsilon = std::max(1.0e-7f, wrap_epsilon) +
                                       1.0e-6f * math::distance(path.points[segment],
                                                                path.points[segment + 1]);
      if (math::length(delta) > coordinate_epsilon) {
        if (std::getenv("SHEET_ARR_IDENTITY_DEBUG") != nullptr) {
          fprintf(stderr,
                  "ARR_IDENTITY_MISMATCH path=%d parameter=%.9g split_parameter=%.9g "
                  "split_uv=(%.9g,%.9g) uv=(%.9g,%.9g) delta=%.9g eps=%.9g points=%d\n",
                  path_id,
                  parameter,
                  split.parameter,
                  split.uv.x,
                  split.uv.y,
                  uv.x,
                  uv.y,
                  math::length(delta),
                  coordinate_epsilon,
                  int(path.points.size()));
        }
        identity_error = "one source parameter resolves to different UV nodes";
        return false;
      }
      r_token = split.token;
      return true;
    }
    r_token = add_token(uv, 0);
    splits[path_id].append({parameter, uv, r_token});
    return true;
  };
  auto add_intersection = [&](const int pa,
                              const int ia,
                              const int pb,
                              const int ib,
                              const float t,
                              const float u,
                              const float2 &point_a,
                              const float2 &point_b) {
    int token_a, token_b;
    if (!split_token(pa, float(ia) + t, point_a, token_a) ||
        !split_token(pb, float(ib) + u, point_b, token_b))
    {
      return false;
    }
    return merge_tokens(token_a, token_b);
  };
  for (int pa = 0; pa < paths.size(); pa++) {
    for (int ia = 0; ia + 1 < paths[pa].points.size(); ia++) {
      const float2 a = paths[pa].points[ia];
      const float2 r = paths[pa].points[ia + 1] - a;
      const float rr = math::length_squared(r);
      if (rr <= tol * tol) {
        return fail("input contains a degenerate segment");
      }
      for (int pb = pa; pb < paths.size(); pb++) {
        const int begin = (pb == pa) ? ia + 1 : 0;
        for (int ib = begin; ib + 1 < paths[pb].points.size(); ib++) {
          if (pa == pb && ib == ia + 1) {
            continue;
          }
          const float2 c_base = paths[pb].points[ib];
          const float2 s = paths[pb].points[ib + 1] - c_base;
          const float ss = math::length_squared(s);
          if (ss <= tol * tol) {
            return fail("input contains a degenerate segment");
          }
          /* Arrangement tolerance decides whether a committed edge is usable; it does not
           * turn two nearby, disjoint segments into a shared graph node. Use a much tighter
           * arithmetic threshold here and let source-vertex identity handle known joins. */
          const float coordinate_epsilon =
              4.0e-7f * std::max({1.0f, std::sqrt(rr), std::sqrt(ss)});
          const int shift_u_min = (pa != pb && cyclic[0]) ? -1 : 0;
          const int shift_u_max = (pa != pb && cyclic[0]) ? 1 : 0;
          const int shift_v_min = (pa != pb && cyclic[1]) ? -1 : 0;
          const int shift_v_max = (pa != pb && cyclic[1]) ? 1 : 0;
          for (int shift_u = shift_u_min; shift_u <= shift_u_max; shift_u++) {
            for (int shift_v = shift_v_min; shift_v <= shift_v_max; shift_v++) {
              const float2 c = c_base + float2(float(shift_u), float(shift_v));
              const float den = sheet_arrangement_cross(r, s);
              const float2 ca = c - a;
              const float len_r = std::sqrt(rr);
              /* A cut that retraces the face edge is a second sampling of that edge. The
               * classifier cannot put a witness in the crack between them. Interior cuts
               * stay crossings: the band applies only when one path is the boundary. */
              /* Just wider than the witness step. A second sampling of the boundary sits
               * in that crack; a real cut does not. */
              const float band = 8.0f * tol;
              const bool retrace = pa != pb && paths[pa].boundary != paths[pb].boundary &&
                                   fabsf(sheet_arrangement_cross(ca, r)) <= band * len_r &&
                                   fabsf(sheet_arrangement_cross(ca + s, r)) <= band * len_r;
              if (retrace || fabsf(den) <= 1.0e-6f * std::sqrt(rr * ss)) {
                if (!retrace && fabsf(sheet_arrangement_cross(ca, r)) >
                                    coordinate_epsilon * std::sqrt(rr))
                {
                  continue;
                }
                const float t0 = math::dot(ca, r) / rr;
                const float t1 = t0 + math::dot(s, r) / rr;
                const float overlap = std::min(1.0f, std::max(t0, t1)) -
                                      std::max(0.0f, std::min(t0, t1));
                if (overlap > (retrace ? band : coordinate_epsilon) / len_r) {
                  /* Two paths sampled the same edge. Split both at the overlap and keep
                   * one connection; a path overlapping itself is still corrupt. */
                  if (pa == pb) {
                    return fail("collinear segments overlap over a non-zero interval");
                  }
                  const float t_lo = std::max(0.0f, std::min(t0, t1));
                  const float t_hi = std::min(1.0f, std::max(t0, t1));
                  const float allow = retrace ? band : coordinate_epsilon;
                  auto share_end = [&](const float t_on_a) {
                    const float2 p = a + r * t_on_a;
                    const float u = std::clamp(math::dot(p - c, s) / ss, 0.0f, 1.0f);
                    const float2 q = c + s * u;
                    if (math::distance(p, q) > allow) {
                      return false;
                    }
                    return add_intersection(pa, ia, pb, ib, t_on_a, u, p, q);
                  };
                  if (!share_end(t_lo) || !share_end(t_hi)) {
                    return fail(identity_error != nullptr ? identity_error :
                                                             "collinear segments overlap over a non-zero interval");
                  }
                  continue;
                }
                if (overlap >= -coordinate_epsilon / std::sqrt(rr)) {
                  const float t = std::clamp(t0, 0.0f, 1.0f);
                  const float2 p = a + r * t;
                  const float u = std::clamp(math::dot(p - c, s) / ss, 0.0f, 1.0f);
                  if (math::distance(p, c + s * u) <= coordinate_epsilon) {
                    if (!add_intersection(pa, ia, pb, ib, t, u, p, c + s * u)) {
                      return fail(identity_error != nullptr ? identity_error :
                                                               "failed to reconcile a shared endpoint");
                    }
                  }
                }
                continue;
              }
              const float t = sheet_arrangement_cross(ca, s) / den;
              const float u = sheet_arrangement_cross(ca, r) / den;
              const float peps = coordinate_epsilon / std::min(std::sqrt(rr), std::sqrt(ss));
              if (t < -peps || t > 1.0f + peps || u < -peps || u > 1.0f + peps) {
                continue;
              }
              const float clamped_t = std::clamp(t, 0.0f, 1.0f);
              const float clamped_u = std::clamp(u, 0.0f, 1.0f);
              if (!add_intersection(pa,
                                    ia,
                                    pb,
                                    ib,
                                    clamped_t,
                                    clamped_u,
                                    a + r * clamped_t,
                                    c + s * clamped_u))
              {
                return fail(identity_error != nullptr ? identity_error :
                                                         "failed to reconcile an intersection node");
              }
            }
        }
      }
    }
  }
  }

  /* Collapsed intervals merge their end tokens before any token gets a node. A merge after one
   * end already had a node would leave the edges emitted so far on that node and give the
   * merged token a second one, so a path ending there would not meet the next path. */
  for (int p = 0; p < paths.size(); p++) {
    Vector<SheetArrangementSplit> &path_splits = splits[p];
    std::sort(path_splits.begin(), path_splits.end(), [](const SheetArrangementSplit &a,
                                                         const SheetArrangementSplit &b) {
      return a.parameter < b.parameter;
    });
    Vector<SheetArrangementSplit> unique_splits;
    for (const SheetArrangementSplit &split : path_splits) {
      if (!unique_splits.is_empty() &&
          fabsf(split.parameter - unique_splits.last().parameter) <= 1.0e-6f)
      {
        if (find_root(split.token) != find_root(unique_splits.last().token)) {
          return fail("distinct arrangement nodes have the same source parameter");
        }
        continue;
      }
      unique_splits.append(split);
    }
    path_splits = std::move(unique_splits);
    for (int i = 0; i + 1 < path_splits.size(); i++) {
      const float t0 = path_splits[i].parameter;
      const float t1 = path_splits[i + 1].parameter;
      const float2 a = sheet_arrangement_path_point(paths[p], t0);
      const float2 b = sheet_arrangement_path_point(paths[p], t1);
      const float edge_length = math::distance(a, b);
      if (edge_length <= tol) {
        int token_a = find_root(path_splits[i].token);
        int token_b = find_root(path_splits[i + 1].token);
        /* A source path can report the same already-known CurveSheet vertex twice at slightly
         * different parameters. That is a collapsed source interval, not an arrangement edge.
         * Skip it only when topology identity agrees; nearby but distinct vertices still fail. */
        if (token_a == token_b) {
          fprintf(stderr,
                  "ARR_SKIP_COLLAPSED_EDGE path=%d source=%d boundary=%d t=[%.9g,%.9g] "
                  "length=%.9g token=%d vertex=%d\n",
                  p,
                  paths[p].source_id,
                  paths[p].boundary,
                  t0,
                  t1,
                  edge_length,
                  token_a,
                  tokens[token_a].vertex_id);
          continue;
        }
        /* Two nodes closer than the arrangement tolerance are one node: no edge between
         * them can survive the commit. They arrive as separate tokens when the crossing that
         * made the second one was computed from a path that does not share the first one's
         * topology vertex, which happens at a rim where a leftover seam vertex and a cut
         * endpoint describe the same point. Merge, then skip the collapsed interval. */
        if (!merge_tokens(token_a, token_b)) {
          return fail(identity_error != nullptr ? identity_error :
                                                   "failed to reconcile a short edge");
        }
        if (std::getenv("SHEET_ARR_SHORT_DEBUG") != nullptr) {
          fprintf(stderr,
                  "ARR_MERGE_SHORT_EDGE path=%d source=%d boundary=%d t=[%.9g,%.9g] "
                  "length=%.9g tol=%.9g uv=(%.9g,%.9g)-(%.9g,%.9g) vertices=(%d,%d)\n",
                  p,
                  paths[p].source_id,
                  paths[p].boundary,
                  t0,
                  t1,
                  edge_length,
                  tol,
                  a.x,
                  a.y,
                  b.x,
                  b.y,
                  tokens[token_a].vertex_id,
                  tokens[token_b].vertex_id);
        }
      }
    }
  }

  Vector<int> node_for_token(tokens.size(), -1);
  for (int p = 0; p < paths.size(); p++) {
    const Vector<SheetArrangementSplit> &path_splits = splits[p];
    for (int i = 0; i + 1 < path_splits.size(); i++) {
      const float t0 = path_splits[i].parameter;
      const float t1 = path_splits[i + 1].parameter;
      const float2 a = sheet_arrangement_path_point(paths[p], t0);
      const float2 b = sheet_arrangement_path_point(paths[p], t1);
      if (math::distance(a, b) <= tol) {
        /* Its ends were merged above. */
        continue;
      }
      auto node_for = [&](const int token) {
        const int root = find_root(token);
        int &node = node_for_token[root];
        if (node < 0) {
          node = int(r_arrangement.nodes.size());
          r_arrangement.nodes.append(tokens[root].uv);
          r_arrangement.vertex_ids.append(tokens[root].vertex_id);
        }
        return node;
      };
      const int node_a = node_for(path_splits[i].token);
      const int node_b = node_for(path_splits[i + 1].token);
      if (node_a == node_b) {
        /* The other sampling of this edge already merged the two ends into one node.
         * There is no edge between a point and itself. */
        continue;
      }
      bool already = false;
      for (const SheetArrangementEdge &edge : r_arrangement.edges) {
        if ((edge.node_a == node_a && edge.node_b == node_b) ||
            (edge.node_a == node_b && edge.node_b == node_a))
        {
          /* The overlapping sample of an edge already recorded. */
          already = true;
          break;
        }
      }
      if (already) {
        continue;
      }
      r_arrangement.edges.append({p, node_a, node_b, t0, t1});
    }
  }
  if (r_arrangement.edges.is_empty()) {
    return fail("arrangement has no edges");
  }

  struct HalfEdge {
    int edge = -1;
    int origin = -1;
    int destination = -1;
    int twin = -1;
    int next = -1;
  };
  Vector<HalfEdge> half_edges;
  Vector<Vector<int>> outgoing(r_arrangement.nodes.size());
  for (int e = 0; e < r_arrangement.edges.size(); e++) {
    const SheetArrangementEdge &edge = r_arrangement.edges[e];
    const int forward = int(half_edges.size());
    half_edges.append({e, edge.node_a, edge.node_b, forward + 1, -1});
    half_edges.append({e, edge.node_b, edge.node_a, forward, -1});
    outgoing[edge.node_a].append(forward);
    outgoing[edge.node_b].append(forward + 1);
  }
  auto angle = [&](const int h) {
    const HalfEdge &half = half_edges[h];
    const SheetArrangementEdge &edge = r_arrangement.edges[half.edge];
    const float span = std::fabs(edge.t1 - edge.t0);
    const float dt = std::min(1.0e-3f, span * 0.1f);
    const float t = (half.origin == edge.node_a) ? edge.t0 : edge.t1;
    const float next_t = (half.origin == edge.node_a) ? t + dt : t - dt;
    const float2 d = sheet_arrangement_path_point(paths[edge.path], next_t) -
                     sheet_arrangement_path_point(paths[edge.path], t);
    return std::atan2(d.y, d.x);
  };
  for (Vector<int> &fan : outgoing) {
    std::sort(fan.begin(), fan.end(), [&](const int a, const int b) { return angle(a) < angle(b); });
  }
  for (int h = 0; h < half_edges.size(); h++) {
    const HalfEdge &half = half_edges[h];
    const Vector<int> &fan = outgoing[half.destination];
    int twin_at = -1;
    for (int i = 0; i < fan.size(); i++) {
      if (fan[i] == half.twin) {
        twin_at = i;
        break;
      }
    }
    if (twin_at < 0 || fan.is_empty()) {
      return fail("half-edge twin is missing from its vertex fan");
    }
    half_edges[h].next = fan[(twin_at + fan.size() - 1) % fan.size()];
  }
  Vector<bool> used(half_edges.size(), false);
  for (int start = 0; start < half_edges.size(); start++) {
    if (used[start]) {
      continue;
    }
    SheetArrangementCycle cycle;
    int h = start;
    bool closed = false;
    for (int guard = 0; guard <= half_edges.size(); guard++) {
      if (h < 0 || h >= half_edges.size()) {
        return fail("half-edge walk left the arrangement");
      }
      if (used[h]) {
        if (h != start) {
          return fail("half-edge walks merged before closing");
        }
        break;
      }
      used[h] = true;
      const HalfEdge &half = half_edges[h];
      const SheetArrangementEdge &edge = r_arrangement.edges[half.edge];
      const bool reversed = half.origin != edge.node_a;
      cycle.uses.append({half.edge, reversed});
      float2 point = sheet_arrangement_path_point(paths[edge.path], reversed ? edge.t1 : edge.t0);
      if (!cycle.polygon.is_empty()) {
        for (int axis = 0; axis < 2; axis++) {
          if (cyclic[axis]) {
            point[axis] -= roundf(point[axis] - cycle.polygon.last()[axis]);
          }
        }
      }
      cycle.polygon.append(point);
      h = half.next;
      if (h == start) {
        closed = true;
        break;
      }
    }
    if (!closed) {
      return fail("half-edge walk did not close");
    }
    if (cycle.polygon.size() < 3) {
      continue;
    }
    for (int i = 0; i < cycle.polygon.size(); i++) {
      const float2 &a = cycle.polygon[i];
      const float2 &b = cycle.polygon[(i + 1) % cycle.polygon.size()];
      cycle.area += 0.5 * (double(a.x) * b.y - double(b.x) * a.y);
    }
    if (fabs(cycle.area) > double(tol) * tol) {
      r_arrangement.cycles.append(std::move(cycle));
    }
  }
  if (r_arrangement.cycles.is_empty()) {
    return fail("arrangement has no non-degenerate cycles");
  }
  return true;
}
