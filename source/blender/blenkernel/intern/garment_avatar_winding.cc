/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Winding check for a body mesh. Cloth contact uses the face winding as the
 * outward side, so a body must be consistently wound with every part outward.
 */

#include "BLI_disjoint_set.hh"
#include "BLI_map.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_ordered_edge.hh"

#include "BKE_garment.hh"
#include "BKE_mesh.hh"

namespace blender {

GarmentAvatarWinding BKE_garment_avatar_winding(const Mesh &mesh)
{
  GarmentAvatarWinding result;
  const Span<float3> positions = mesh.vert_positions();
  const OffsetIndices faces = mesh.faces();
  const Span<int> corner_verts = mesh.corner_verts();

  /* Per edge: x counts faces that walk it from the lower to the higher vertex, y the reverse. */
  Map<OrderedEdge, int2> walks;
  DisjointSet<int> parts(positions.size());
  for (const int face : faces.index_range()) {
    const Span<int> verts = corner_verts.slice(faces[face]);
    for (const int i : verts.index_range()) {
      const int a = verts[i];
      const int b = verts[(i + 1) % verts.size()];
      int2 &walk = walks.lookup_or_add(OrderedEdge(a, b), int2(0));
      walk[a < b ? 0 : 1]++;
      parts.join(a, b);
    }
  }
  for (const int2 &walk : walks.values()) {
    const int count = walk.x + walk.y;
    if (count == 1) {
      result.boundary_edges++;
    }
    else if (count > 2) {
      result.nonmanifold_edges++;
    }
    else if (walk.x != 1) {
      result.flipped_edges++;
    }
  }

  /* Signed volume of each part about its own centroid. An open ring leaves a
   * hole, but the missing cap is small next to the enclosed volume. */
  Map<int, int> part_of_root;
  Vector<double3> centroid;
  Vector<int> count;
  Vector<int> part_of_vert(positions.size(), -1);
  for (const int v : positions.index_range()) {
    const int root = parts.find_root(v);
    const int part = part_of_root.lookup_or_add_cb(root, [&]() {
      centroid.append(double3(0.0));
      count.append(0);
      return int(centroid.size()) - 1;
    });
    part_of_vert[v] = part;
    centroid[part] += double3(positions[v]);
    count[part]++;
  }
  for (const int part : centroid.index_range()) {
    centroid[part] /= double(count[part]);
  }
  Vector<double> volume(centroid.size(), 0.0);
  Vector<bool> has_face(centroid.size(), false);
  for (const int face : faces.index_range()) {
    const Span<int> verts = corner_verts.slice(faces[face]);
    if (verts.size() < 3) {
      continue;
    }
    const int part = part_of_vert[verts[0]];
    has_face[part] = true;
    const double3 o = centroid[part];
    const double3 a = double3(positions[verts[0]]) - o;
    for (const int k : IndexRange(1, verts.size() - 2)) {
      const double3 b = double3(positions[verts[k]]) - o;
      const double3 c = double3(positions[verts[k + 1]]) - o;
      volume[part] += math::dot(a, math::cross(b, c)) / 6.0;
    }
  }
  for (const int part : volume.index_range()) {
    if (!has_face[part]) {
      continue;
    }
    result.parts++;
    if (volume[part] < 0.0) {
      result.inward_parts++;
    }
  }
  return result;
}

}  // namespace blender
