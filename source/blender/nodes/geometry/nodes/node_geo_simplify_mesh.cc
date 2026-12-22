/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <algorithm>
#include <cmath>
#include <functional>
#include <mutex>

#include <fmt/format.h>

#include "BKE_anonymous_attribute_id.hh"
#include "BKE_attribute.hh"
#include "BKE_attribute_filter.hh"
#include "BKE_deform.hh"
#include "BKE_mesh.hh"
#include "BKE_mesh_mapping.hh"
#include "BLI_array_utils.hh"
#include "BLI_color_types.hh"
#include "BLI_disjoint_set.hh"
#include "BLI_group_values.hh"
#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_mutex.hh"
#include "BLI_ordered_edge.hh"
#include "BLI_set.hh"
#include "BLI_task.hh"
#include "BLI_vector_set.hh"
#include "DNA_mesh_types.h"
#include "DNA_meshdata_types.h"

#include "GEO_foreach_geometry.hh"
#include "GEO_randomize.hh"

#include "node_geometry_util.hh"

#ifdef WITH_MESHOPTIMIZER
#  include <meshoptimizer.h>
#endif

namespace blender::nodes::node_geo_simplify_mesh_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.use_custom_socket_order();
  b.allow_any_socket_order();

  b.add_input<decl::Geometry>("Mesh"_ustr)
      .supported_type(GeometryComponent::Type::Mesh)
      .is_default_link_socket()
      .description("Mesh to simplify");
  b.add_output<decl::Geometry>("Mesh"_ustr).propagate_all().align_with_previous();
  b.add_input<decl::Bool>("Selection"_ustr)
      .default_value(true)
      .evaluated_geometry_field()
      .hide_value()
      .description("Faces to simplify. Other faces are kept as they are");
  b.add_input<decl::Float>("Ratio"_ustr)
      .default_value(0.5f)
      .min(0.0f)
      .max(1.0f)
      .subtype(PROP_FACTOR)
      .description(
          "Share of the triangles of the selected faces to keep. The result can have more when "
          "the Error limit is reached first or when locked and protected parts cannot be "
          "simplified further");
  b.add_input<decl::Float>("Error"_ustr)
      .default_value(1.0f)
      .min(0.0f)
      .subtype(PROP_DISTANCE)
      .description(
          "Largest allowed change of the shape. Simplification stops before the change gets "
          "larger, even when Ratio is not reached. UV distortion from UV Weight counts too");
  b.add_input<decl::Float>("UV Weight"_ustr)
      .default_value(4.0f)
      .min(0.0f)
      .max(10.0f)
      .description(
          "How strongly to avoid UV distortion compared to shape error. Zero ignores the UV "
          "maps when choosing which edges to collapse");
  b.add_input<decl::Bool>("Lock Vertex"_ustr)
      .default_value(false)
      .evaluated_geometry_field()
      .hide_value()
      .description("Vertices that are not moved or removed");
  b.add_input<decl::Bool>("Protected Edge"_ustr)
      .default_value(false)
      .evaluated_geometry_field()
      .hide_value()
      .description(
          "Edges that keep their place, like UV seams (see Is UV Split), material borders (see "
          "Face Group Boundaries), sharp edges or creases. They are only simplified along their "
          "own lines, and the ends of the lines do not move");
  b.add_input<decl::Bool>("Regularize"_ustr)
      .description(
          "Prefer triangles of even size and shape, at the cost of a slightly less accurate "
          "shape and UV maps");
}

#ifdef WITH_MESHOPTIMIZER

/**
 * Corners of a vertex that are in the same fan (see #calc_corner_fans) share a corner fan.
 * meshoptimizer gets one vertex per corner fan.
 * It treats vertices with the same position as one vertex with an attribute discontinuity, so
 * protected edges are kept, and every result corner can copy its values from an input corner.
 */
struct CornerFans {
  /** The corner fan of every corner. */
  Array<int> corner_to_fan;
  /** The corner every corner fan gets its values from, of a selected face when it has one. */
  Vector<int> fan_to_corner;
};

/**
 * For every corner, an identifier of its fan, which is one of its corners: the corners of a vertex
 * between two protected edges. Corners in different fans get different corner fans, so
 * meshoptimizer keeps protected edges like borders.
 */
static Array<int> calc_corner_fans(const Mesh &mesh, const Span<bool> edge_protected)
{
  const OffsetIndices<int> faces = mesh.faces();
  const Span<int> corner_verts = mesh.corner_verts();
  const Span<int> corner_edges = mesh.corner_edges();
  const Span<int2> edges = mesh.edges();
  DisjointSet<int> fans(mesh.corners_num);
  /* The first corner found at each end of each unprotected edge. */
  Array<int> edge_end_corner(int64_t(mesh.edges_num) * 2, -1);
  for (const int face : faces.index_range()) {
    for (const int corner : faces[face]) {
      const int vert = corner_verts[corner];
      const int prev_corner = bke::mesh::face_corner_prev(faces[face], corner);
      for (const int edge : {corner_edges[corner], corner_edges[prev_corner]}) {
        if (edge_protected[edge]) {
          continue;
        }
        int &first = edge_end_corner[int64_t(edge) * 2 + (edges[edge][0] == vert ? 0 : 1)];
        if (first == -1) {
          first = corner;
        }
        else {
          fans.join(first, corner);
        }
      }
    }
  }
  Array<int> corner_fans(mesh.corners_num);
  for (const int corner : corner_fans.index_range()) {
    corner_fans[corner] = fans.find_root(corner);
  }
  return corner_fans;
}

/**
 * Without protected edges, all corners of a vertex share a corner fan. Result corners and the UVs
 * that meshoptimizer gets come from selected faces, so corner fans at the selection border use a
 * corner of a selected face.
 */
static CornerFans build_corner_fans(const Mesh &mesh,
                                    const Span<int> protected_fans,
                                    const Span<bool> corner_selected)
{
  const GroupedSpan<int> vert_to_corner = mesh.vert_to_corner_map();
  CornerFans fans;
  fans.corner_to_fan.reinitialize(mesh.corners_num);
  /* The corner fan of every fan identifier, so vertices with many fans stay fast. */
  Array<int> fan_by_id(protected_fans.is_empty() ? 0 : mesh.corners_num, -1);
  for (const int vert : IndexRange(mesh.verts_num)) {
    const int first_fan = fans.fan_to_corner.size();
    for (const int corner : vert_to_corner[vert]) {
      int fan = first_fan;
      if (!protected_fans.is_empty()) {
        int &id_fan = fan_by_id[protected_fans[corner]];
        if (id_fan == -1) {
          id_fan = fans.fan_to_corner.size();
        }
        fan = id_fan;
      }
      if (fan == fans.fan_to_corner.size()) {
        fans.fan_to_corner.append(corner);
      }
      else if (!corner_selected[fans.fan_to_corner[fan]] && corner_selected[corner]) {
        fans.fan_to_corner[fan] = corner;
      }
      fans.corner_to_fan[corner] = fan;
    }
  }
  return fans;
}

/**
 * The names of the UV maps that are kept, in storage order. UV maps that are not copied to the
 * result (anonymous attributes that nothing reads later) must not change it.
 */
static Vector<StringRefNull> uv_map_names(const Mesh &mesh,
                                          const bke::AttributeFilter &attribute_filter)
{
  /* meshoptimizer supports up to 32 attribute values per vertex. */
  constexpr int max_uv_maps = 16;
  Vector<StringRefNull> names;
  for (const StringRefNull name : mesh.uv_map_names()) {
    if (attribute_filter.allow_skip(name)) {
      continue;
    }
    names.append(name);
  }
  names.resize(std::min<int64_t>(names.size(), max_uv_maps));
  return names;
}

static bool uvs_are_finite(const Span<float2> uv)
{
  return threading::parallel_reduce(
      uv.index_range(),
      4096,
      true,
      [&](const IndexRange range, bool finite) {
        for (const float2 &value : uv.slice(range)) {
          finite &= std::isfinite(value.x) && std::isfinite(value.y);
        }
        return finite;
      },
      std::logical_and<>());
}

/** The length on the surface of one unit of the UV map, from the areas of all triangles. */
static float uv_length_scale(const Span<float3> positions,
                             const Span<int> corner_verts,
                             const Span<int3> corner_tris,
                             const Span<float2> uv)
{
  const double2 areas = threading::parallel_deterministic_reduce(
      corner_tris.index_range(),
      4096,
      double2(0.0),
      [&](const IndexRange range, double2 sum) {
        for (const int3 &tri : corner_tris.slice(range)) {
          sum[0] += area_tri_v3(positions[corner_verts[tri[0]]],
                                positions[corner_verts[tri[1]]],
                                positions[corner_verts[tri[2]]]);
          sum[1] += area_tri_v2(uv[tri[0]], uv[tri[1]], uv[tri[2]]);
        }
        return sum;
      },
      [](const double2 &a, const double2 &b) { return a + b; });
  if (areas[1] < 1e-30) {
    return 0.0f;
  }
  return float(std::sqrt(areas[0] / areas[1]));
}

/**
 * Result triangles that cover an unselected face: together they are a triangulation of the face,
 * on its vertices. meshoptimizer does not see unselected faces, so it can collapse selected faces
 * that close an unselected one onto its vertices, which gives a second layer on the face.
 * Triangles that only cover a part of an unselected face are kept, because removing them would
 * open a hole. Triangles on the vertices of a selected face are kept too, because they are not
 * new: the node does not fix a second layer that is already in the input.
 *
 * \param sorted_verts: The vertices of every result triangle, in ascending order.
 * \param tris: The result triangles to check.
 */
static Set<int> find_tris_covering_kept_faces(const Mesh &mesh,
                                              const IndexMask &kept_faces,
                                              const Span<int3> sorted_verts,
                                              const Span<int> tris)
{
  const OffsetIndices<int> faces = mesh.faces();
  const Span<int> corner_verts = mesh.corner_verts();
  const GroupedSpan<int> vert_to_face = mesh.vert_to_face_map();
  Array<bool> face_kept(faces.size(), false);
  kept_faces.to_bools(face_kept);

  /* Searches the shorter list, so large faces and vertices with many faces stay fast. */
  const auto face_has_vert = [&](const int face, const int vert) {
    const Span<int> face_verts = corner_verts.slice(faces[face]);
    const Span<int> vert_faces = vert_to_face[vert];
    return face_verts.size() < vert_faces.size() ? face_verts.contains(vert) :
                                                   vert_faces.contains(face);
  };
  /* An unselected face that has all vertices of the triangle, or -1 when there is none or when a
   * selected face has them too. */
  Array<int> tri_to_kept_face(tris.size(), -1);
  threading::parallel_for(tris.index_range(), 4096, [&](const IndexRange range) {
    for (const int i : range) {
      const int3 &verts = sorted_verts[tris[i]];
      /* Faces with all vertices of the triangle are around the vertex with the fewest faces. */
      const int vert = *std::min_element(&verts[0], &verts[0] + 3, [&](const int a, const int b) {
        return vert_to_face[a].size() < vert_to_face[b].size();
      });
      for (const int face : vert_to_face[vert]) {
        if (!face_has_vert(face, verts[0]) || !face_has_vert(face, verts[1]) ||
            !face_has_vert(face, verts[2]))
        {
          continue;
        }
        if (!face_kept[face]) {
          tri_to_kept_face[i] = -1;
          break;
        }
        tri_to_kept_face[i] = face;
      }
    }
  });
  Map<int, Vector<int>> kept_face_tris;
  for (const int i : tris.index_range()) {
    if (tri_to_kept_face[i] != -1) {
      kept_face_tris.lookup_or_add_default(tri_to_kept_face[i]).append(tris[i]);
    }
  }

  /* The triangles cover the face when they are as many as in a triangulation of it, use every
   * edge of the face once, and every other edge twice. */
  Set<int> covering_tris;
  for (const auto item : kept_face_tris.items()) {
    const IndexRange face_corners = faces[item.key];
    const Span<int> face_tris = item.value;
    if (face_tris.size() != face_corners.size() - 2) {
      continue;
    }
    Map<OrderedEdge, int> edge_uses;
    for (const int tri : face_tris) {
      const int3 &verts = sorted_verts[tri];
      for (const int i : IndexRange(3)) {
        edge_uses.lookup_or_add(OrderedEdge(verts[i], verts[(i + 1) % 3]), 0)++;
      }
    }
    bool covers = true;
    for (const int corner : face_corners) {
      const int next_corner = bke::mesh::face_corner_next(face_corners, corner);
      covers &= edge_uses.pop_default(OrderedEdge(corner_verts[corner], corner_verts[next_corner]),
                                      0) == 1;
    }
    for (const int uses : edge_uses.values()) {
      covers &= uses == 2;
    }
    if (covers) {
      covering_tris.add_multiple(face_tris);
    }
  }
  return covering_tris;
}

/**
 * Skip triangles with the same vertices as an earlier one, and triangles that cover an unselected
 * face (see #find_tris_covering_kept_faces). meshoptimizer only sees corner fans, so it can create
 * a pair of triangles with opposite winding on different fans of the same vertices. It never
 * creates triangles with a repeated vertex, because it removes triangles with a repeated position.
 * They can only come through from an invalid input face that repeats a vertex, which is not
 * supported.
 */
static IndexMask find_unique_triangles(const Mesh &mesh,
                                       const IndexMask &kept_faces,
                                       const Span<int3> new_corner_tris,
                                       IndexMaskMemory &memory)
{
  const Span<int> corner_verts = mesh.corner_verts();
  Array<int3> sorted_verts(new_corner_tris.size());
  threading::parallel_for(new_corner_tris.index_range(), 4096, [&](const IndexRange range) {
    for (const int tri : range) {
      const int3 &corners = new_corner_tris[tri];
      int3 verts(corner_verts[corners[0]], corner_verts[corners[1]], corner_verts[corners[2]]);
      BLI_assert(verts[0] != verts[1] && verts[1] != verts[2] && verts[2] != verts[0]);
      std::sort(&verts[0], &verts[0] + 3);
      sorted_verts[tri] = verts;
    }
  });
  Array<int> tri_groups(new_corner_tris.size());
  Vector<int> unique_tris;
  array_utils::group_values_to_indices(sorted_verts.as_span(),
                                       sorted_verts.index_range(),
                                       tri_groups.as_mutable_span(),
                                       &unique_tris);

  if (!kept_faces.is_empty()) {
    const Set<int> covering_tris = find_tris_covering_kept_faces(
        mesh, kept_faces, sorted_verts, unique_tris);
    unique_tris.remove_if([&](const int tri) { return covering_tris.contains(tri); });
  }
  return IndexMask::from_indices(unique_tris.as_span(), memory);
}

/** Vertices used by the result faces, and the loose vertices and loose edges of the input. */
static Array<bool> calc_used_verts(const Mesh &mesh,
                                   const IndexMask &kept_faces,
                                   const Span<int3> new_corner_tris,
                                   const IndexMask &new_tris)
{
  const OffsetIndices<int> faces = mesh.faces();
  const Span<int> corner_verts = mesh.corner_verts();
  Array<bool> vert_used(mesh.verts_num, false);
  mesh.verts_no_face().to_bools(vert_used);
  const Span<int2> edges = mesh.edges();
  mesh.loose_edges().foreach_index([&](const int edge) {
    vert_used[edges[edge][0]] = true;
    vert_used[edges[edge][1]] = true;
  });
  kept_faces.foreach_index([&](const int face) {
    for (const int vert : corner_verts.slice(faces[face])) {
      vert_used[vert] = true;
    }
  });
  new_tris.foreach_index([&](const int tri) {
    for (const int i : IndexRange(3)) {
      vert_used[corner_verts[new_corner_tris[tri][i]]] = true;
    }
  });
  return vert_used;
}

/** Unselected faces come first, followed by the new triangles. */
static void fill_face_offsets(const OffsetIndices<int> src_faces,
                              const IndexMask &kept_faces,
                              const int kept_corners,
                              MutableSpan<int> dst_offsets)
{
  offset_indices::gather_selected_offsets(
      src_faces, kept_faces, dst_offsets.take_front(kept_faces.size() + 1));
  offset_indices::fill_constant_group_size(
      3, kept_corners, dst_offsets.drop_front(kept_faces.size()));
}

/** The input face of every result face, the source of its attributes. */
static Array<int> calc_dst_to_src_face(const IndexMask &kept_faces,
                                       const Span<int> new_tri_faces,
                                       const IndexMask &new_tris)
{
  Array<int> dst_to_src_face(kept_faces.size() + new_tris.size());
  kept_faces.to_indices(dst_to_src_face.as_mutable_span().take_front(kept_faces.size()));
  array_utils::gather(
      new_tri_faces, new_tris, dst_to_src_face.as_mutable_span().drop_front(kept_faces.size()));
  return dst_to_src_face;
}

/** The input corner of every result corner, the source of its vertex and attributes. */
static Array<int> calc_dst_to_src_corner(const OffsetIndices<int> src_faces,
                                         const OffsetIndices<int> dst_faces,
                                         const IndexMask &kept_faces,
                                         const Span<int3> new_corner_tris,
                                         const IndexMask &new_tris)
{
  Array<int> dst_to_src_corner(dst_faces.total_size());
  kept_faces.foreach_index(
      [&](const int face, const int pos) {
        array_utils::fill_index_range<int>(
            dst_to_src_corner.as_mutable_span().slice(dst_faces[pos]), src_faces[face].start());
      },
      exec_mode::grain_size(1024));
  array_utils::gather(
      new_corner_tris,
      new_tris,
      dst_to_src_corner.as_mutable_span().take_back(new_tris.size() * 3).cast<int3>());
  return dst_to_src_corner;
}

/**
 * Edges that meshoptimizer keeps as lines and only simplifies along their own direction: borders,
 * non-manifold edges and edges between different corner fans (protected edges).
 */
static IndexMask calc_line_edges(const Mesh &mesh,
                                 const Span<int> corner_to_fan,
                                 IndexMaskMemory &memory)
{
  const OffsetIndices<int> faces = mesh.faces();
  const Span<int> corner_verts = mesh.corner_verts();
  const Span<int> corner_edges = mesh.corner_edges();
  const Span<int2> edges = mesh.edges();
  /* The corner fans at both ends of the edge in its first face. */
  Array<int2> edge_fans(mesh.edges_num, int2(-1));
  Array<int> edge_faces_num(mesh.edges_num, 0);
  Array<bool> is_line(mesh.edges_num, false);
  for (const int face : faces.index_range()) {
    for (const int corner : faces[face]) {
      const int edge = corner_edges[corner];
      const int next_corner = bke::mesh::face_corner_next(faces[face], corner);
      const int2 fans = corner_verts[corner] == edges[edge][0] ?
                            int2(corner_to_fan[corner], corner_to_fan[next_corner]) :
                            int2(corner_to_fan[next_corner], corner_to_fan[corner]);
      if (edge_faces_num[edge] == 0) {
        edge_fans[edge] = fans;
      }
      else if (edge_fans[edge] != fans) {
        is_line[edge] = true;
      }
      edge_faces_num[edge]++;
    }
  }
  return IndexMask::from_predicate(
      edges.index_range(),
      memory,
      [&](const int edge) { return is_line[edge] || edge_faces_num[edge] != 2; },
      exec_mode::grain_size(4096));
}

/**
 * The input edge of every result edge, or -1 for new edges. Edges between kept vertices keep
 * their input edge. A new edge that replaces a line is matched with the line's first edge: from
 * each kept vertex, the line edges are followed through removed vertices to the next kept vertex.
 */
static Array<int> calc_dst_to_src_edge(const Span<int2> src_edges,
                                       const IndexMask &line_edges,
                                       const Span<bool> vert_used,
                                       const Span<int> src_to_dst_vert,
                                       const Span<int2> dst_edges)
{
  Map<OrderedEdge, int> dst_verts_to_dst_edge;
  dst_verts_to_dst_edge.reserve(dst_edges.size());
  for (const int edge : dst_edges.index_range()) {
    dst_verts_to_dst_edge.add(OrderedEdge(dst_edges[edge]), edge);
  }
  Array<int> dst_to_src_edge(dst_edges.size(), -1);
  for (const int edge : src_edges.index_range()) {
    const int2 verts = src_edges[edge];
    if (vert_used[verts[0]] && vert_used[verts[1]]) {
      const int *dst_edge = dst_verts_to_dst_edge.lookup_ptr(
          OrderedEdge(src_to_dst_vert[verts[0]], src_to_dst_vert[verts[1]]));
      if (dst_edge) {
        dst_to_src_edge[*dst_edge] = edge;
      }
    }
  }

  Array<int2> lines(line_edges.size());
  array_utils::gather(src_edges, line_edges, lines.as_mutable_span());
  Array<int> offsets;
  Array<int> indices;
  const GroupedSpan<int> vert_to_line = bke::mesh::build_vert_to_edge_map(
      lines, vert_used.size(), offsets, indices);
  for (const int line_edge : lines.index_range()) {
    for (const int side : IndexRange(2)) {
      const int start = lines[line_edge][side];
      int vert = lines[line_edge][1 - side];
      if (!vert_used[start] || vert_used[vert]) {
        continue;
      }
      int prev_edge = line_edge;
      int steps = 0;
      while (!vert_used[vert]) {
        const Span<int> around = vert_to_line[vert];
        if (around.size() != 2 || ++steps > lines.size()) {
          break;
        }
        prev_edge = around[0] == prev_edge ? around[1] : around[0];
        vert = bke::mesh::edge_other_vert(lines[prev_edge], vert);
      }
      if (!vert_used[vert] || vert == start) {
        continue;
      }
      const int *dst_edge = dst_verts_to_dst_edge.lookup_ptr(
          OrderedEdge(src_to_dst_vert[start], src_to_dst_vert[vert]));
      if (dst_edge && dst_to_src_edge[*dst_edge] == -1) {
        dst_to_src_edge[*dst_edge] = line_edges[line_edge];
      }
    }
  }
  return dst_to_src_edge;
}

/** Result edges with an input edge get its attributes, other edges get default values. */
static void copy_edge_attributes(const Mesh &src_mesh,
                                 const Span<int> dst_to_src_edge,
                                 const bke::AttributeFilter &attribute_filter,
                                 Mesh &dst_mesh)
{
  IndexMaskMemory memory;
  const IndexMask matched = array_utils::indices_non_negative(
      dst_to_src_edge.index_range(), dst_to_src_edge, memory);
  const IndexMask unmatched = matched.complement(dst_to_src_edge.index_range(), memory);
  bke::MutableAttributeAccessor dst_attributes = dst_mesh.attributes_for_write();
  src_mesh.attributes().foreach_attribute([&](const bke::AttributeIter &iter) {
    if (iter.domain != bke::AttrDomain::Edge || iter.name == ".edge_verts" ||
        attribute_filter.allow_skip(iter.name))
    {
      return;
    }
    bke::GSpanAttributeWriter dst = dst_attributes.lookup_or_add_for_write_only_span(
        iter.name, bke::AttrDomain::Edge, iter.data_type);
    array_utils::gather(*iter.get(), dst_to_src_edge, matched, dst.span);
    const CPPType &type = dst.span.type();
    type.fill_assign_indices(type.default_value(), dst.span.data(), unmatched);
    dst.finish();
  });
}

/**
 * Build the result mesh: unselected faces are copied as they are, followed by the simplified
 * triangles (as corners of the input, with the input face of each). Vertices of the input that are
 * not used by any face are kept, with the loose edges.
 */
static Mesh *build_result(const Mesh &src_mesh,
                          const IndexMask &kept_faces,
                          const Span<int3> new_corner_tris,
                          const Span<int> new_tri_faces,
                          const Span<int> corner_to_fan,
                          const bke::AttributeFilter &attribute_filter)
{
  const OffsetIndices<int> src_faces = src_mesh.faces();
  const Span<int> src_corner_verts = src_mesh.corner_verts();
  const Span<int2> src_edges = src_mesh.edges();
  const bke::AttributeAccessor src_attributes = src_mesh.attributes();

  IndexMaskMemory memory;
  const IndexMask new_tris = find_unique_triangles(src_mesh, kept_faces, new_corner_tris, memory);
  const Array<bool> vert_used = calc_used_verts(src_mesh, kept_faces, new_corner_tris, new_tris);
  const IndexMask vert_mask = IndexMask::from_bools(vert_used, memory);
  Array<int> src_to_dst_vert(src_mesh.verts_num);
  index_mask::build_reverse_map<int>(vert_mask, src_to_dst_vert);
  const IndexMask &loose_edges = src_mesh.loose_edges();

  const int kept_corners = offset_indices::sum_group_sizes(src_faces, kept_faces);
  Mesh *dst_mesh = bke::mesh_new_no_attributes(vert_mask.size(),
                                               loose_edges.size(),
                                               kept_faces.size() + new_tris.size(),
                                               kept_corners + new_tris.size() * 3);
  BKE_mesh_copy_parameters_for_eval(dst_mesh, &src_mesh);
  bke::MutableAttributeAccessor dst_attributes = dst_mesh->attributes_for_write();
  fill_face_offsets(src_faces, kept_faces, kept_corners, dst_mesh->face_offsets_for_write());
  const OffsetIndices<int> dst_faces = dst_mesh->faces();
  const Array<int> dst_to_src_face = calc_dst_to_src_face(kept_faces, new_tri_faces, new_tris);
  const Array<int> dst_to_src_corner = calc_dst_to_src_corner(
      src_faces, dst_faces, kept_faces, new_corner_tris, new_tris);

  dst_attributes.add<int>(".corner_vert", bke::AttrDomain::Corner, bke::AttributeInitConstruct());
  MutableSpan<int> dst_corner_verts = dst_mesh->corner_verts_for_write();
  threading::parallel_for(dst_corner_verts.index_range(), 4096, [&](const IndexRange range) {
    for (const int corner : range) {
      dst_corner_verts[corner] = src_to_dst_vert[src_corner_verts[dst_to_src_corner[corner]]];
    }
  });
  dst_attributes.add<int2>(".edge_verts", bke::AttrDomain::Edge, bke::AttributeInitConstruct());
  MutableSpan<int2> dst_edges = dst_mesh->edges_for_write();
  loose_edges.foreach_index([&](const int src_edge, const int dst_edge) {
    dst_edges[dst_edge] = int2(src_to_dst_vert[src_edges[src_edge][0]],
                               src_to_dst_vert[src_edges[src_edge][1]]);
  });
  bke::mesh_calc_edges(*dst_mesh, true, false);

  /* Vertex groups are copied separately, like in #geometry::mesh_copy_selection. */
  Set<std::string> vertex_group_names;
  for (const bDeformGroup &group : src_mesh.vertex_group_names) {
    vertex_group_names.add(group.name);
  }
  const Span<MDeformVert> src_dverts = src_mesh.deform_verts();
  if (!vertex_group_names.is_empty() && !src_dverts.is_empty()) {
    bke::gather_deform_verts(src_dverts, vert_mask, dst_mesh->deform_verts_for_write());
  }
  bke::gather_attributes(src_attributes,
                         bke::AttrDomain::Point,
                         bke::AttrDomain::Point,
                         bke::attribute_filter_with_skip_ref(attribute_filter, vertex_group_names),
                         vert_mask,
                         dst_attributes);
  bke::gather_attributes(src_attributes,
                         bke::AttrDomain::Face,
                         bke::AttrDomain::Face,
                         attribute_filter,
                         dst_to_src_face,
                         dst_attributes);
  bke::gather_attributes(
      src_attributes,
      bke::AttrDomain::Corner,
      bke::AttrDomain::Corner,
      bke::attribute_filter_with_skip_ref(attribute_filter, {".corner_vert", ".corner_edge"}),
      dst_to_src_corner,
      dst_attributes);
  const Array<int> dst_to_src_edge = calc_dst_to_src_edge(
      src_edges,
      calc_line_edges(src_mesh, corner_to_fan, memory),
      vert_used,
      src_to_dst_vert,
      dst_mesh->edges());
  copy_edge_attributes(src_mesh, dst_to_src_edge, attribute_filter, *dst_mesh);
  return dst_mesh;
}

/**
 * The triangles of the selected faces, as corners. When all faces are selected, these are the
 * triangles of the mesh, otherwise they are copied to \a r_data.
 */
static Span<int3> calc_selected_tris(const OffsetIndices<int> src_faces,
                                     const Span<int3> corner_tris,
                                     const IndexMask &selection,
                                     Array<int3> &r_data)
{
  if (selection.size() == src_faces.size()) {
    return corner_tris;
  }
  Array<int> tri_offsets_data(selection.size() + 1);
  selection.foreach_index(
      [&](const int face, const int pos) {
        tri_offsets_data[pos] = bke::mesh::face_triangles_num(src_faces[face].size());
      },
      exec_mode::grain_size(4096));
  const OffsetIndices<int> tri_offsets = offset_indices::accumulate_counts_to_offsets(
      tri_offsets_data);
  r_data.reinitialize(tri_offsets.total_size());
  selection.foreach_index(
      [&](const int face, const int pos) {
        r_data.as_mutable_span()
            .slice(tri_offsets[pos])
            .copy_from(corner_tris.slice(bke::mesh::face_triangles_range(src_faces, face)));
      },
      exec_mode::grain_size(1024));
  return r_data;
}

/**
 * How well a selected triangle matches a result triangle, both with corner fans as their
 * vertices: two points for every shared corner fan, and one more when they share an edge in the
 * same direction, which puts them on the same side of that edge.
 */
static int calc_match_score(const int3 &src_fans, const int3 &new_fans)
{
  int score = 0;
  bool same_edge = false;
  for (const int i : IndexRange(3)) {
    for (const int j : IndexRange(3)) {
      if (new_fans[i] == src_fans[j]) {
        score += 2;
        same_edge |= new_fans[(i + 1) % 3] == src_fans[(j + 1) % 3];
      }
    }
  }
  return same_edge ? score + 1 : score;
}

/**
 * The selected triangle that every result triangle replaces, the source of its attributes: the
 * one with the best #calc_match_score, or the one with the lowest index among equally good ones.
 * meshoptimizer only moves vertices onto other vertices, so triangles that it did not change find
 * themselves, and other triangles find one they could have come from, on the same side of a
 * shared edge when there is one.
 */
static Array<int> find_source_tris(const Span<int3> fan_tris,
                                   const int fans_num,
                                   const Span<int3> new_fan_tris)
{
  /* The selected triangles of every corner fan, as positions in the #fan_tris values. */
  Array<int> offsets;
  Array<int> indices;
  const GroupedSpan<int> fan_to_tri_corners = offset_indices::build_groups_from_indices(
      fan_tris.cast<int>(), fans_num, offsets, indices);
  Array<int> src_tris(new_fan_tris.size());
  threading::parallel_for(new_fan_tris.index_range(), 1024, [&](const IndexRange range) {
    for (const int new_tri : range) {
      const int3 &new_fans = new_fan_tris[new_tri];
      int best_tri = -1;
      int best_score = 0;
      int3 fans_by_size = new_fans;
      std::sort(&fans_by_size[0], &fans_by_size[0] + 3, [&](const int a, const int b) {
        return fan_to_tri_corners[a].size() < fan_to_tri_corners[b].size();
      });
      for (const int i : IndexRange(3)) {
        /* Triangles that share two corner fans have one of the two fans with the fewest
         * triangles, so once one of them is found, the last fan only has worse matches. Skipping
         * it keeps corner fans with many triangles fast. */
        if (i == 2 && best_score >= 4) {
          break;
        }
        for (const int tri_corner : fan_to_tri_corners[fans_by_size[i]]) {
          const int tri = tri_corner / 3;
          const int score = calc_match_score(fan_tris[tri], new_fans);
          if (score > best_score || (score == best_score && tri < best_tri)) {
            best_tri = tri;
            best_score = score;
          }
        }
      }
      /* meshoptimizer only uses corner fans of the selected triangles. */
      BLI_assert(best_tri != -1);
      src_tris[new_tri] = best_tri;
    }
  });
  return src_tris;
}

static Mesh *simplify_mesh(const Mesh &src_mesh,
                           const IndexMask &selection,
                           const bke::AttributeFilter &attribute_filter,
                           const float ratio,
                           const float error,
                           const float uv_weight,
                           const IndexMask &locked_vertices,
                           const IndexMask &protected_edges,
                           const bool regularize,
                           Vector<std::string> &r_invalid_uv_maps)
{
  const Span<float3> positions = src_mesh.vert_positions();
  const OffsetIndices<int> src_faces = src_mesh.faces();
  const Span<int> corner_verts = src_mesh.corner_verts();
  const Span<int3> corner_tris = src_mesh.corner_tris();

  /* Protected edges split corner fans like borders, and the ends of their lines are locked so
   * the lines do not get shorter. */
  Array<int> corner_fans;
  Array<int> vert_protected_edges(src_mesh.verts_num, 0);
  if (!protected_edges.is_empty()) {
    Array<bool> edge_protected(src_mesh.edges_num, false);
    protected_edges.to_bools(edge_protected);
    corner_fans = calc_corner_fans(src_mesh, edge_protected);
    const Span<int2> edges = src_mesh.edges();
    protected_edges.foreach_index([&](const int edge) {
      vert_protected_edges[edges[edge][0]]++;
      vert_protected_edges[edges[edge][1]]++;
    });
  }
  Array<bool> corner_selected(src_mesh.corners_num, false);
  selection.foreach_index(
      [&](const int face) { corner_selected.as_mutable_span().slice(src_faces[face]).fill(true); },
      exec_mode::grain_size(4096));
  const CornerFans fans = build_corner_fans(src_mesh, corner_fans, corner_selected);
  const int fans_num = fans.fan_to_corner.size();

  Array<float3> fan_positions(fans_num);
  for (const int fan : IndexRange(fans_num)) {
    fan_positions[fan] = positions[corner_verts[fans.fan_to_corner[fan]]];
  }
  /* Only the triangles of selected faces are simplified, so the ratio applies to them. */
  Array<int3> selected_tris_data;
  const Span<int3> selected_tris = calc_selected_tris(
      src_faces, corner_tris, selection, selected_tris_data);
  Array<int3> fan_tris(selected_tris.size());
  array_utils::gather(fans.corner_to_fan.as_span(),
                      selected_tris.cast<int>(),
                      fan_tris.as_mutable_span().cast<int>());

  /* The vertices of unselected faces stay where they are, so their faces stay connected. */
  IndexMaskMemory memory;
  const IndexMask kept_faces = selection.complement(src_faces.index_range(), memory);
  Array<bool> vert_locked(src_mesh.verts_num, false);
  locked_vertices.to_bools(vert_locked);
  kept_faces.foreach_index([&](const int face) {
    for (const int vert : corner_verts.slice(src_faces[face])) {
      vert_locked[vert] = true;
    }
  });
  /* The ends of loose edges stay, so the edges stay connected to the surface. */
  const IndexMask &loose_edges = src_mesh.loose_edges();
  const Span<int2> src_edges = src_mesh.edges();
  loose_edges.foreach_index([&](const int edge) {
    vert_locked[src_edges[edge][0]] = true;
    vert_locked[src_edges[edge][1]] = true;
  });

  Array<uchar> fan_flags;
  if (!locked_vertices.is_empty() || !kept_faces.is_empty() || !protected_edges.is_empty() ||
      !loose_edges.is_empty())
  {
    fan_flags = Array<uchar>(fans_num, 0);
    for (const int fan : IndexRange(fans_num)) {
      const int vert = corner_verts[fans.fan_to_corner[fan]];
      if (vert_locked[vert] || vert_protected_edges[vert] == 1) {
        fan_flags[fan] |= meshopt_SimplifyVertex_Lock;
      }
      if (vert_protected_edges[vert] > 0) {
        fan_flags[fan] |= meshopt_SimplifyVertex_Protect;
      }
    }
  }

  /* UV error counts like shape error: UVs are scaled to lengths on the surface. meshoptimizer
   * measures attributes relative to the mesh size, so they are divided by it. All UV maps count
   * the same. */
  Vector<float> uv_weights;
  Array<float> fan_uvs;
  if (uv_weight > 0.0f && !fan_tris.is_empty()) {
    const float extent = std::max(
        meshopt_simplifyScale(
            reinterpret_cast<const float *>(fan_positions.data()), fans_num, sizeof(float3)),
        1e-12f);
    const bke::AttributeAccessor attributes = src_mesh.attributes();
    Vector<VArraySpan<float2>> maps;
    for (const StringRefNull name : uv_map_names(src_mesh, attribute_filter)) {
      VArraySpan<float2> map = *attributes.lookup<float2>(name, bke::AttrDomain::Corner);
      /* meshoptimizer needs finite values. */
      if (!uvs_are_finite(map)) {
        r_invalid_uv_maps.append(name);
        continue;
      }
      const float weight = uv_weight * uv_length_scale(positions, corner_verts, corner_tris, map) /
                           extent;
      /* The weight is not finite when positions are not. Maps without area add nothing. */
      if (std::isfinite(weight) && weight > 0.0f) {
        maps.append(std::move(map));
        uv_weights.append_n_times(weight, 2);
      }
    }
    fan_uvs.reinitialize(int64_t(fans_num) * uv_weights.size());
    for (const int fan : IndexRange(fans_num)) {
      for (const int map : maps.index_range()) {
        const float2 uv = maps[map][fans.fan_to_corner[fan]];
        fan_uvs[int64_t(fan) * uv_weights.size() + map * 2] = uv.x;
        fan_uvs[int64_t(fan) * uv_weights.size() + map * 2 + 1] = uv.y;
      }
    }
  }

  int options = meshopt_SimplifyErrorAbsolute;
  if (regularize) {
    options |= meshopt_SimplifyRegularize;
  }

  /* With Ratio 0 and a large Error, all selected faces can be removed, so the result can be empty.
   * This is intended, no triangle is kept just so that something is left. */
  Array<int3> new_fan_tris(fan_tris.size());
  const int new_indices_num = meshopt_simplifyWithAttributes(
      new_fan_tris.as_mutable_span().cast<int>().data(),
      fan_tris.as_span().cast<int>().data(),
      fan_tris.size() * 3,
      reinterpret_cast<const float *>(fan_positions.data()),
      fans_num,
      sizeof(float3),
      uv_weights.is_empty() ? nullptr : fan_uvs.data(),
      sizeof(float) * uv_weights.size(),
      uv_weights.is_empty() ? nullptr : uv_weights.data(),
      uv_weights.size(),
      fan_flags.is_empty() ? nullptr : fan_flags.data(),
      3 * int64_t(std::round(ratio * fan_tris.size())),
      error,
      options,
      nullptr);
  const int new_tris_num = new_indices_num / 3;

  const Span<int3> result_fan_tris = new_fan_tris.as_span().take_front(new_tris_num);
  Array<int3> new_corner_tris(new_tris_num);
  array_utils::gather(fans.fan_to_corner.as_span(),
                      result_fan_tris.cast<int>(),
                      new_corner_tris.as_mutable_span().cast<int>());

  /* Result triangles get the attributes of the selected triangle they replace: of its face, and
   * of its corners in the same corner fans. */
  const Array<int> src_tris = find_source_tris(fan_tris, fans_num, result_fan_tris);
  const RankedBitSpan corner_to_face = src_mesh.corner_to_face_map();
  Array<int> new_tri_faces(new_tris_num);
  threading::parallel_for(new_tri_faces.index_range(), 4096, [&](const IndexRange range) {
    for (const int tri : range) {
      const int3 &src_corners = selected_tris[src_tris[tri]];
      new_tri_faces[tri] = corner_to_face.rank(src_corners[0]);
      for (const int i : IndexRange(3)) {
        for (const int j : IndexRange(3)) {
          if (fans.corner_to_fan[src_corners[j]] == result_fan_tris[tri][i]) {
            new_corner_tris[tri][i] = src_corners[j];
          }
        }
      }
    }
  });
  return build_result(
      src_mesh, kept_faces, new_corner_tris, new_tri_faces, fans.corner_to_fan, attribute_filter);
}

#endif /* WITH_MESHOPTIMIZER */

static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry_set = params.extract_input<GeometrySet>("Mesh"_ustr);
#ifdef WITH_MESHOPTIMIZER
  const Field<bool> selection_field = params.extract_input<Field<bool>>("Selection"_ustr);
  const AttributeFilter &attribute_filter = params.get_attribute_filter("Mesh"_ustr);
  const float ratio = std::clamp(params.extract_input<float>("Ratio"_ustr), 0.0f, 1.0f);
  const float error = std::max(0.0f, params.extract_input<float>("Error"_ustr));
  const float uv_weight = std::max(0.0f, params.extract_input<float>("UV Weight"_ustr));
  const Field<bool> lock_vertex_field = params.extract_input<Field<bool>>("Lock Vertex"_ustr);
  const Field<bool> protected_edges_field = params.extract_input<Field<bool>>(
      "Protected Edge"_ustr);
  const bool regularize = params.extract_input<bool>("Regularize"_ustr);

  Mutex invalid_uv_maps_mutex;
  VectorSet<std::string> invalid_uv_maps;
  geometry::foreach_real_geometry(geometry_set, [&](GeometrySet &geometry_set) {
    const Mesh *src_mesh = geometry_set.get_mesh();
    if (!src_mesh || src_mesh->faces_num == 0) {
      return;
    }

    const bke::MeshFieldContext face_context(*src_mesh, AttrDomain::Face);
    FieldEvaluator face_evaluator{face_context, src_mesh->faces_num};
    face_evaluator.add(selection_field);
    face_evaluator.evaluate();
    const IndexMask selection = face_evaluator.get_evaluated_as_mask(0);
    if (selection.is_empty()) {
      return;
    }

    const bke::MeshFieldContext point_context(*src_mesh, AttrDomain::Point);
    FieldEvaluator point_evaluator{point_context, src_mesh->verts_num};
    point_evaluator.add(lock_vertex_field);
    point_evaluator.evaluate();
    const IndexMask locked_vertices = point_evaluator.get_evaluated_as_mask(0);
    if (locked_vertices.size() == src_mesh->verts_num) {
      return;
    }

    const bke::MeshFieldContext edge_context(*src_mesh, AttrDomain::Edge);
    FieldEvaluator edge_evaluator{edge_context, src_mesh->edges_num};
    edge_evaluator.add(protected_edges_field);
    edge_evaluator.evaluate();
    const IndexMask protected_edges = edge_evaluator.get_evaluated_as_mask(0);

    Vector<std::string> mesh_invalid_uv_maps;
    Mesh *mesh = simplify_mesh(*src_mesh,
                               selection,
                               attribute_filter,
                               ratio,
                               error,
                               uv_weight,
                               locked_vertices,
                               protected_edges,
                               regularize,
                               mesh_invalid_uv_maps);
    geometry::debug_randomize_mesh_order(mesh);

    geometry_set.replace_mesh(mesh);
    if (!mesh_invalid_uv_maps.is_empty()) {
      std::scoped_lock lock(invalid_uv_maps_mutex);
      invalid_uv_maps.add_multiple(mesh_invalid_uv_maps);
    }
  });
  for (const std::string &name : invalid_uv_maps) {
    params.error_message_add(
        NodeWarningType::Warning,
        fmt::format(fmt::runtime(TIP_("UV map \"{}\" has invalid values and is ignored")), name));
  }
#else
  params.error_message_add(NodeWarningType::Error,
                           TIP_("Disabled, Blender was compiled without meshoptimizer"));
#endif /* WITH_MESHOPTIMIZER */

  params.set_output("Mesh"_ustr, std::move(geometry_set));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSimplifyMesh"_ustr);
  ntype.ui_name = "Simplify Mesh";
  ntype.ui_description = "Reduce the number of triangles in a mesh";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_simplify_mesh_cc
