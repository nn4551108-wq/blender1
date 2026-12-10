/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** Mesh sections used by the sketch's linked Intersect command. Included by the feature code. */
static bool sketch_mesh_section(const Depsgraph *depsgraph,
                                const Object *ob,
                                const float sketch_to_world[4][4],
                                Vector<SheetOutlineLoop> &r_loops,
                                Vector<int> &r_identity)
{
  r_loops.clear();
  r_identity.clear();
  const Object *evaluated = DEG_get_evaluated(depsgraph, ob);
  const Mesh *mesh = evaluated ? BKE_object_get_evaluated_mesh(evaluated) : nullptr;
  if (mesh == nullptr || mesh->faces_num == 0) {
    return false;
  }
  const float4x4 to_world(sketch_to_world);
  const float4x4 to_sketch = math::invert(to_world);
  const float4x4 from_mesh = to_sketch * evaluated->object_to_world();
  Vector<double3> positions;
  double scale = 0.0;
  for (const float3 &p : mesh->vert_positions()) {
    const double3 q(math::transform_point(from_mesh, p));
    positions.append(q);
    scale = std::max({scale, std::fabs(q.x), std::fabs(q.y), std::fabs(q.z)});
  }
  const double epsilon = std::max(scale * 1.0e-7, 1.0e-10);
  auto key = [](const int a, const int b) {
    return (int64_t(std::min(a, b)) << 32) | uint32_t(std::max(a, b));
  };
  /* Every cut point belongs to a source vertex or triangle edge. Coincident but disconnected
   * vertices must keep separate identities; no distance-based welding across components. */
  Map<int64_t, int> node_by_edge;
  Vector<int2> node_sources;
  Vector<double3> nodes;
  auto node = [&](int a, int b) {
    if (std::fabs(positions[a].z) <= epsilon) {
      b = a;
    }
    else if (std::fabs(positions[b].z) <= epsilon) {
      a = b;
    }
    if (a > b) {
      std::swap(a, b);
    }
    const int64_t id = key(a, b);
    if (const int *found = node_by_edge.lookup_ptr(id)) {
      return *found;
    }
    double3 p = positions[a];
    if (a != b) {
      const double t = p.z / (p.z - positions[b].z);
      p = math::interpolate(p, positions[b], t);
    }
    p.z = 0.0;
    const int index = int(nodes.size());
    node_by_edge.add(id, index);
    node_sources.append(int2(a, b));
    nodes.append(p);
    return index;
  };
  Vector<int2> segments;
  Set<int64_t> segment_keys;
  auto segment = [&](const int a, const int b) {
    if (a != b && math::distance_squared(nodes[a], nodes[b]) > epsilon * epsilon &&
        segment_keys.add(key(a, b)))
    {
      segments.append(int2(a, b));
    }
  };
  Map<int64_t, int> coplanar_uses;
  const Span<int> corner_verts = mesh->corner_verts();
  for (const int3 &tri : mesh->corner_tris()) {
    const int3 verts(corner_verts[tri[0]], corner_verts[tri[1]], corner_verts[tri[2]]);
    int signs[3];
    for (int i = 0; i < 3; i++) {
      const double z = positions[verts[i]].z;
      signs[i] = z > epsilon ? 1 : z < -epsilon ? -1 : 0;
    }
    if (signs[0] == 0 && signs[1] == 0 && signs[2] == 0) {
      for (int i = 0; i < 3; i++) {
        const int a = node(verts[i], verts[i]);
        const int b = node(verts[(i + 1) % 3], verts[(i + 1) % 3]);
        coplanar_uses.lookup_or_add(key(a, b), 0)++;
      }
      continue;
    }
    Vector<int, 3> hits;
    for (int i = 0; i < 3; i++) {
      if (signs[i] == 0) {
        const int index = node(verts[i], verts[i]);
        if (!hits.contains(index)) {
          hits.append(index);
        }
      }
      const int j = (i + 1) % 3;
      if (signs[i] * signs[j] < 0) {
        hits.append(node(verts[i], verts[j]));
      }
    }
    if (hits.size() == 2) {
      segment(hits[0], hits[1]);
    }
  }
  /* A face in the plane contributes its boundary, never its triangulation diagonals. */
  for (const auto item : coplanar_uses.items()) {
    if (item.value == 1) {
      segment(int(item.key >> 32), int(uint32_t(item.key)));
    }
  }
  if (segments.is_empty()) {
    return false;
  }
  /* Persist source identities as well as point counts. If a different set of mesh edges is cut,
   * refresh reports a lost reference and leaves the old geometry instead of swapping contours. */
  r_identity.append(mesh->verts_num);
  for (const int2 &s : segments) {
    for (const int n : {s[0], s[1]}) {
      r_identity.append(node_sources[n][0]);
      r_identity.append(node_sources[n][1]);
    }
  }
  Vector<Vector<int>> at(nodes.size());
  for (const int i : segments.index_range()) {
    at[segments[i][0]].append(i);
    at[segments[i][1]].append(i);
  }
  Vector<bool> used(segments.size(), false);
  auto walk = [&](const int start, const int first) {
    Vector<int> chain = {start};
    int current = start;
    int edge = first;
    while (edge >= 0 && !used[edge]) {
      used[edge] = true;
      const int2 &s = segments[edge];
      current = s[0] == current ? s[1] : s[0];
      chain.append(current);
      if (current == start || at[current].size() != 2) {
        break;
      }
      edge = at[current][0] == edge ? at[current][1] : at[current][0];
    }
    const bool closed = chain.last() == start;
    /* Remove straight triangulation stations without rounding corners. */
    bool changed = true;
    while (changed && chain.size() > (closed ? 4 : 2)) {
      changed = false;
      const int count = int(chain.size()) - (closed ? 1 : 0);
      for (int i = closed ? 0 : 1; i < (closed ? count : count - 1); i++) {
        const double3 a = nodes[chain[(i + count - 1) % count]];
        const double3 b = nodes[chain[i]];
        const double3 c = nodes[chain[(i + 1) % count]];
        const double3 ab = b - a, bc = c - b;
        if (math::dot(ab, bc) >= 0.0 &&
            math::length(math::cross(ab, bc)) <= epsilon * (math::length(ab) + math::length(bc)))
        {
          chain.remove(i);
          if (closed) {
            chain.last() = chain.first();
          }
          changed = true;
          break;
        }
      }
    }
    SheetOutlineLoop loop;
    loop.open = !closed;
    for (int i = 1; i < chain.size(); i++) {
      SheetOutlinePiece piece;
      piece.kind = SheetOutlinePiece::LINE;
      piece.pts.append(math::transform_point(to_world, float3(nodes[chain[i - 1]])));
      piece.pts.append(math::transform_point(to_world, float3(nodes[chain[i]])));
      loop.pieces.append(std::move(piece));
    }
    r_loops.append(std::move(loop));
  };
  /* Stop at branch vertices, so a non-manifold intersection never gets an arbitrary join. */
  for (const int n : at.index_range()) {
    if (at[n].size() != 2) {
      for (const int edge : at[n]) {
        if (!used[edge]) {
          walk(n, edge);
        }
      }
    }
  }
  for (const int edge : segments.index_range()) {
    if (!used[edge]) {
      walk(segments[edge][0], edge);
    }
  }
  return !r_loops.is_empty();
}
