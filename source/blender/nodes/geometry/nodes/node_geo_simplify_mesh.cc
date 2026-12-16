/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <algorithm>
#include <cfloat>
#include <cmath>

#include "BKE_anonymous_attribute_id.hh"
#include "BKE_attribute.hh"
#include "BKE_attribute_filter.hh"
#include "BKE_deform.hh"
#include "BKE_mesh.hh"
#include "BKE_mesh_mapping.hh"
#include "BLI_array_utils.hh"
#include "BLI_color_types.hh"
#include "BLI_disjoint_set.hh"
#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_ordered_edge.hh"
#include "BLI_set.hh"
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
      .max(1.0f)
      .description(
          "Largest allowed change of the shape, as a fraction of the mesh size (0.1 is 10% of "
          "the longest side of its bounding box). Simplification stops before the change gets "
          "larger, even when Ratio is not reached. Texture distortion from UV Weight counts too");
  b.add_input<decl::Float>("UV Weight"_ustr)
      .default_value(4.0f)
      .min(0.0f)
      .max(10.0f)
      .description(
          "How strongly to avoid texture distortion compared to shape error. Zero ignores the "
          "texture when choosing which edges to collapse");
  b.add_input<decl::Bool>("Selection"_ustr)
      .default_value(true)
      .evaluated_geometry_field()
      .hide_value()
      .description("Faces to simplify. Other faces are kept as they are");
  b.add_input<decl::Bool>("Lock Vertex"_ustr)
      .default_value(false)
      .evaluated_geometry_field()
      .hide_value()
      .description("Vertices that are not moved or removed");
  b.add_input<decl::Bool>("Protected Edges"_ustr)
      .default_value(false)
      .evaluated_geometry_field()
      .hide_value()
      .description(
          "Edges that keep their place, like UV seams, sharp edges or creases. They are only "
          "simplified along their own lines, and the ends of the lines do not move");
  b.add_input<decl::Bool>("Regularize"_ustr)
      .description(
          "Prefer triangles of even size and shape, at the cost of a slightly less accurate "
          "shape and texture");
  b.add_input<decl::Bool>("Keep UV Islands"_ustr)
      .default_value(true)
      .description(
          "Do not merge faces across the borders of UV islands, materials and other face corner "
          "data. When disabled, the mesh can be simplified further, but the texture can stretch "
          "where islands are merged. Protected Edges are kept either way");
  b.add_input<decl::Bool>("Absolute Error"_ustr)
      .description(
          "Measure Error as a distance in the units of the mesh instead of as a fraction of its "
          "size. Values above 1 can be typed in");
}

#ifdef WITH_MESHOPTIMIZER

/**
 * Corners of a vertex that have the same values in all corner attributes (floats within
 * #wedge_float_tolerance), the same material and the same fan (see #calc_corner_fans) share a
 * "wedge". meshoptimizer gets one vertex per wedge.
 * It treats vertices with the same position as one vertex with an attribute discontinuity, so UV
 * seams, material borders and protected edges are kept, and every result corner can copy its
 * values from an input corner.
 */
struct Wedges {
  /** The wedge of every corner. */
  Array<int> corner_to_wedge;
  /** One corner of every wedge, the source of its values. */
  Vector<int> wedge_to_corner;
};

/**
 * For every corner, an identifier of its fan: the corners of a vertex between two protected
 * edges. Corners in different fans get different wedges, so meshoptimizer treats protected edges
 * like UV seams.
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

static Vector<GVArraySpan> wedge_values(const Mesh &mesh,
                                        const bke::AttributeFilter &attribute_filter,
                                        const Span<int> corner_fans)
{
  const bke::AttributeAccessor attributes = mesh.attributes();
  Vector<GVArraySpan> values;
  attributes.foreach_attribute([&](const bke::AttributeIter &iter) {
    if (iter.domain != bke::AttrDomain::Corner) {
      return;
    }
    /* Skip the topology, but not anonymous attributes, which are user data. */
    if (iter.name.startswith(".") && !bke::attribute_name_is_anonymous(iter.name)) {
      return;
    }
    if (attribute_filter.allow_skip(iter.name)) {
      return;
    }
    values.append(*iter.get());
  });
  if (GVArray material = *attributes.lookup("material_index", bke::AttrDomain::Corner)) {
    values.append(std::move(material));
  }
  if (!corner_fans.is_empty()) {
    values.append(GVArraySpan(VArray<int>::from_span(corner_fans)));
  }
  return values;
}

/**
 * Float values that differ by at most this are the same wedge. Imported meshes often have UVs that
 * differ only by rounding noise at a vertex, which would count as seams and prevent most of the
 * simplification. Every corner of a wedge gets the values of its first corner.
 */
static constexpr float wedge_float_tolerance = 1e-5f;

static bool values_match(const GVArraySpan &values, const int a, const int b)
{
  const CPPType &type = values.type();
  if (type.is_equal_or_false(values[a], values[b])) {
    return true;
  }
  if (!type.is_any<float, float2, float3, ColorGeometry4f>()) {
    return false;
  }
  const float *value_a = static_cast<const float *>(values[a]);
  const float *value_b = static_cast<const float *>(values[b]);
  for (const int i : IndexRange(type.size / sizeof(float))) {
    /* Written so that NaN never matches. */
    if (!(std::abs(value_a[i] - value_b[i]) <= wedge_float_tolerance)) {
      return false;
    }
  }
  return true;
}

static Wedges build_wedges(const Mesh &mesh, const Span<GVArraySpan> values)
{
  const GroupedSpan<int> vert_to_corner = mesh.vert_to_corner_map();
  auto corners_match = [&](const int a, const int b) {
    return std::all_of(values.begin(), values.end(), [&](const GVArraySpan &attribute) {
      return values_match(attribute, a, b);
    });
  };
  Wedges wedges;
  wedges.corner_to_wedge.reinitialize(mesh.corners_num);
  for (const int vert : IndexRange(mesh.verts_num)) {
    const int first_wedge = wedges.wedge_to_corner.size();
    for (const int corner : vert_to_corner[vert]) {
      int wedge = first_wedge;
      while (wedge < wedges.wedge_to_corner.size() &&
             !corners_match(corner, wedges.wedge_to_corner[wedge]))
      {
        wedge++;
      }
      if (wedge == wedges.wedge_to_corner.size()) {
        wedges.wedge_to_corner.append(corner);
      }
      wedges.corner_to_wedge[corner] = wedge;
    }
  }
  return wedges;
}

/**
 * The UV maps whose texture is kept, the active one first. UV maps that are not copied to the
 * result (anonymous attributes that nothing reads later) must not change it.
 */
static Vector<VArraySpan<float2>> uv_maps(const Mesh &mesh,
                                          const bke::AttributeFilter &attribute_filter)
{
  /* meshoptimizer supports up to 32 attribute values per vertex. */
  constexpr int max_uv_maps = 16;
  const StringRefNull active_name = mesh.active_uv_map_name();
  Vector<StringRefNull> names;
  for (const StringRefNull name : mesh.uv_map_names()) {
    const bool is_internal = name.startswith(".") && !bke::attribute_name_is_anonymous(name);
    if (is_internal || attribute_filter.allow_skip(name)) {
      continue;
    }
    if (name == active_name) {
      names.insert(0, name);
    }
    else {
      names.append(name);
    }
  }
  Vector<VArraySpan<float2>> maps;
  for (const StringRefNull name : names.as_span().take_front(max_uv_maps)) {
    maps.append(*mesh.attributes().lookup<float2>(name, bke::AttrDomain::Corner));
  }
  return maps;
}

/** The length on the surface of one unit of the UV map, from the areas of all triangles. */
static float uv_length_scale(const Mesh &mesh, const Span<float2> uv)
{
  const Span<float3> positions = mesh.vert_positions();
  const Span<int> corner_verts = mesh.corner_verts();
  double area_3d = 0.0;
  double area_uv = 0.0;
  for (const int3 &tri : mesh.corner_tris()) {
    area_3d += area_tri_v3(positions[corner_verts[tri[0]]],
                           positions[corner_verts[tri[1]]],
                           positions[corner_verts[tri[2]]]);
    area_uv += area_tri_v2(uv[tri[0]], uv[tri[1]], uv[tri[2]]);
  }
  if (area_uv < 1e-30) {
    return 0.0f;
  }
  return float(std::sqrt(area_3d / area_uv));
}

/** Skip degenerate triangles and triangles with the same vertices as an earlier one. */
static IndexMask find_unique_triangles(const Span<int> corner_verts,
                                       const Span<int3> new_corner_tris,
                                       IndexMaskMemory &memory)
{
  Set<int3> added;
  added.reserve(new_corner_tris.size());
  return IndexMask::from_predicate(
      new_corner_tris.index_range(),
      memory,
      [&](const int tri) {
        const int3 &corners = new_corner_tris[tri];
        int3 verts(corner_verts[corners[0]], corner_verts[corners[1]], corner_verts[corners[2]]);
        if (verts[0] == verts[1] || verts[1] == verts[2] || verts[2] == verts[0]) {
          return false;
        }
        std::sort(&verts[0], &verts[0] + 3);
        return added.add(verts);
      },
      exec_mode::serial);
}

/** Vertices used by the result faces, and loose vertices of the input. */
static Array<bool> calc_used_verts(const Mesh &mesh,
                                   const IndexMask &kept_faces,
                                   const Span<int3> new_corner_tris,
                                   const IndexMask &new_tris)
{
  const OffsetIndices<int> faces = mesh.faces();
  const Span<int> corner_verts = mesh.corner_verts();
  Array<bool> vert_used(mesh.verts_num, false);
  mesh.verts_no_face().to_bools(vert_used);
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
static Array<int> calc_dst_to_src_face(const Mesh &mesh,
                                       const IndexMask &kept_faces,
                                       const Span<int3> new_corner_tris,
                                       const IndexMask &new_tris)
{
  const RankedBitSpan corner_to_face = mesh.corner_to_face_map();
  Array<int> dst_to_src_face(kept_faces.size() + new_tris.size());
  kept_faces.to_indices(dst_to_src_face.as_mutable_span().take_front(kept_faces.size()));
  MutableSpan<int> tri_to_src_face = dst_to_src_face.as_mutable_span().drop_front(
      kept_faces.size());
  new_tris.foreach_index(
      [&](const int tri, const int pos) {
        tri_to_src_face[pos] = corner_to_face.index_of(new_corner_tris[tri][0]);
      },
      exec_mode::grain_size(4096));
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
 * A new edge that replaces a line of marked edges (with values other than the default, like
 * seams or sharp edges) gets the value of the line. From each kept vertex, the marked edges are
 * followed through removed vertices to the next kept vertex.
 */
static void copy_values_along_lines(const GVArraySpan &src,
                                    const Span<int2> src_edges,
                                    const Span<bool> vert_used,
                                    const Span<int> src_to_dst_vert,
                                    const Map<OrderedEdge, int> &dst_verts_to_dst_edge,
                                    const Span<int> dst_to_src_edge,
                                    GMutableSpan dst)
{
  const CPPType &type = src.type();
  Vector<int> marked;
  for (const int edge : src_edges.index_range()) {
    if (!type.is_equal_or_false(src[edge], type.default_value())) {
      marked.append(edge);
    }
  }
  if (marked.is_empty()) {
    return;
  }
  Array<int2> marked_edges(marked.size());
  for (const int i : marked.index_range()) {
    marked_edges[i] = src_edges[marked[i]];
  }
  Array<int> offsets;
  Array<int> indices;
  const GroupedSpan<int> vert_to_marked = bke::mesh::build_vert_to_edge_map(
      marked_edges, vert_used.size(), offsets, indices);

  for (const int line_edge : marked_edges.index_range()) {
    for (const int side : IndexRange(2)) {
      const int start = marked_edges[line_edge][side];
      int vert = marked_edges[line_edge][1 - side];
      if (!vert_used[start] || vert_used[vert]) {
        continue;
      }
      int prev_edge = line_edge;
      int steps = 0;
      while (!vert_used[vert]) {
        const Span<int> around = vert_to_marked[vert];
        if (around.size() != 2 || ++steps > marked_edges.size()) {
          break;
        }
        prev_edge = around[0] == prev_edge ? around[1] : around[0];
        vert = bke::mesh::edge_other_vert(marked_edges[prev_edge], vert);
      }
      if (!vert_used[vert] || vert == start) {
        continue;
      }
      const int *dst_edge = dst_verts_to_dst_edge.lookup_ptr(
          OrderedEdge(src_to_dst_vert[start], src_to_dst_vert[vert]));
      if (dst_edge && dst_to_src_edge[*dst_edge] == -1) {
        type.copy_assign(src[marked[line_edge]], dst[*dst_edge]);
      }
    }
  }
}

/**
 * Edges that existed in the input keep their attributes. New edges along marked lines get the
 * value of the line, other new edges get default values.
 */
static void copy_edge_attributes(const Mesh &src_mesh,
                                 const Span<int> src_to_dst_vert,
                                 const Span<bool> vert_used,
                                 const bke::AttributeFilter &attribute_filter,
                                 Mesh &dst_mesh)
{
  const Span<int2> src_edges = src_mesh.edges();
  Map<OrderedEdge, int> dst_verts_to_src_edge;
  for (const int edge : src_edges.index_range()) {
    const int2 verts = src_edges[edge];
    if (vert_used[verts[0]] && vert_used[verts[1]]) {
      dst_verts_to_src_edge.add(OrderedEdge(src_to_dst_vert[verts[0]], src_to_dst_vert[verts[1]]),
                                edge);
    }
  }
  const Span<int2> dst_edges = dst_mesh.edges();
  Array<int> dst_to_src_edge(dst_edges.size());
  Map<OrderedEdge, int> dst_verts_to_dst_edge;
  for (const int edge : dst_edges.index_range()) {
    dst_to_src_edge[edge] = dst_verts_to_src_edge.lookup_default(OrderedEdge(dst_edges[edge]), -1);
    dst_verts_to_dst_edge.add(OrderedEdge(dst_edges[edge]), edge);
  }

  bke::MutableAttributeAccessor dst_attributes = dst_mesh.attributes_for_write();
  src_mesh.attributes().foreach_attribute([&](const bke::AttributeIter &iter) {
    if (iter.domain != bke::AttrDomain::Edge || iter.name == ".edge_verts" ||
        attribute_filter.allow_skip(iter.name))
    {
      return;
    }
    const GVArraySpan src = *iter.get();
    bke::GSpanAttributeWriter dst = dst_attributes.lookup_or_add_for_write_span(
        iter.name, bke::AttrDomain::Edge, iter.data_type);
    for (const int edge : dst_edges.index_range()) {
      if (dst_to_src_edge[edge] != -1) {
        src.type().copy_assign(src[dst_to_src_edge[edge]], dst.span[edge]);
      }
    }
    copy_values_along_lines(src,
                            src_edges,
                            vert_used,
                            src_to_dst_vert,
                            dst_verts_to_dst_edge,
                            dst_to_src_edge,
                            dst.span);
    dst.finish();
  });
}

/**
 * Build the result mesh: unselected faces are copied as they are, followed by the simplified
 * triangles (as corners of the input). Vertices of the input that are not used by any face are
 * kept, with the loose edges.
 */
static Mesh *build_result(const Mesh &src_mesh,
                          const IndexMask &kept_faces,
                          const Span<int3> new_corner_tris,
                          const bke::AttributeFilter &attribute_filter)
{
  const OffsetIndices<int> src_faces = src_mesh.faces();
  const Span<int> src_corner_verts = src_mesh.corner_verts();
  const Span<int2> src_edges = src_mesh.edges();
  const bke::AttributeAccessor src_attributes = src_mesh.attributes();

  IndexMaskMemory memory;
  const IndexMask new_tris = find_unique_triangles(src_corner_verts, new_corner_tris, memory);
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
  const Array<int> dst_to_src_face = calc_dst_to_src_face(
      src_mesh, kept_faces, new_corner_tris, new_tris);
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
  copy_edge_attributes(src_mesh, src_to_dst_vert, vert_used, attribute_filter, *dst_mesh);
  return dst_mesh;
}

/** The triangles of the selected faces, with wedges as their vertices. */
static Array<int3> calc_wedge_tris(const OffsetIndices<int> src_faces,
                                   const Span<int3> corner_tris,
                                   const Span<int> corner_to_wedge,
                                   const IndexMask &selection)
{
  if (selection.size() == src_faces.size()) {
    Array<int3> wedge_tris(corner_tris.size());
    array_utils::gather(
        corner_to_wedge, corner_tris.cast<int>(), wedge_tris.as_mutable_span().cast<int>());
    return wedge_tris;
  }
  Array<int> tri_offsets_data(selection.size() + 1);
  selection.foreach_index(
      [&](const int face, const int pos) {
        tri_offsets_data[pos] = bke::mesh::face_triangles_num(src_faces[face].size());
      },
      exec_mode::grain_size(4096));
  const OffsetIndices<int> tri_offsets = offset_indices::accumulate_counts_to_offsets(
      tri_offsets_data);
  Array<int3> wedge_tris(tri_offsets.total_size());
  selection.foreach_index(
      [&](const int face, const int pos) {
        const IndexRange src_range = bke::mesh::face_triangles_range(src_faces, face);
        MutableSpan<int3> dst = wedge_tris.as_mutable_span().slice(tri_offsets[pos]);
        for (const int i : src_range.index_range()) {
          const int3 &tri = corner_tris[src_range[i]];
          dst[i] = int3(corner_to_wedge[tri[0]], corner_to_wedge[tri[1]], corner_to_wedge[tri[2]]);
        }
      },
      exec_mode::grain_size(1024));
  return wedge_tris;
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
                           const bool keep_uv_islands,
                           const bool absolute_error)
{
  const Span<float3> positions = src_mesh.vert_positions();
  const OffsetIndices<int> src_faces = src_mesh.faces();
  const Span<int> corner_verts = src_mesh.corner_verts();
  const Span<int3> corner_tris = src_mesh.corner_tris();

  /* Protected edges split wedges like UV seams. Their vertices keep that split with
   * #meshopt_SimplifyPermissive (Keep UV Islands disabled), and the ends of their lines are locked
   * so the lines do not get shorter. */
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
  const Wedges wedges = build_wedges(src_mesh,
                                     wedge_values(src_mesh, attribute_filter, corner_fans));
  const int wedges_num = wedges.wedge_to_corner.size();

  Array<float3> wedge_positions(wedges_num);
  for (const int wedge : IndexRange(wedges_num)) {
    wedge_positions[wedge] = positions[corner_verts[wedges.wedge_to_corner[wedge]]];
  }
  /* Only the triangles of selected faces are simplified, so the ratio applies to them. */
  const Array<int3> wedge_tris = calc_wedge_tris(
      src_faces, corner_tris, wedges.corner_to_wedge, selection);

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

  Array<uchar> wedge_flags;
  if (!locked_vertices.is_empty() || !kept_faces.is_empty() || !protected_edges.is_empty()) {
    wedge_flags = Array<uchar>(wedges_num, 0);
    for (const int wedge : IndexRange(wedges_num)) {
      const int vert = corner_verts[wedges.wedge_to_corner[wedge]];
      if (vert_locked[vert] || vert_protected_edges[vert] == 1) {
        wedge_flags[wedge] |= meshopt_SimplifyVertex_Lock;
      }
      if (vert_protected_edges[vert] > 0) {
        wedge_flags[wedge] |= meshopt_SimplifyVertex_Protect;
      }
    }
  }

  /* UV error counts like shape error: UVs are scaled to lengths on the surface, relative to the
   * size of the simplified part like positions in meshoptimizer. UV maps after the active one
   * count less. */
  Vector<float> uv_weights;
  Array<float> wedge_uvs;
  if (uv_weight > 0.0f && !wedge_tris.is_empty()) {
    float3 min(FLT_MAX);
    float3 max(-FLT_MAX);
    for (const int wedge : wedge_tris.as_span().cast<int>()) {
      min = math::min(min, wedge_positions[wedge]);
      max = math::max(max, wedge_positions[wedge]);
    }
    const float extent = std::max(math::reduce_max(max - min), 1e-12f);
    const Vector<VArraySpan<float2>> maps = uv_maps(src_mesh, attribute_filter);
    for (const int map : maps.index_range()) {
      const float map_weight = map == 0 ? 1.0f : 0.25f;
      uv_weights.append_n_times(
          map_weight * uv_weight * uv_length_scale(src_mesh, maps[map]) / extent, 2);
    }
    wedge_uvs.reinitialize(int64_t(wedges_num) * uv_weights.size());
    for (const int wedge : IndexRange(wedges_num)) {
      for (const int map : maps.index_range()) {
        const float2 uv = maps[map][wedges.wedge_to_corner[wedge]];
        wedge_uvs[int64_t(wedge) * uv_weights.size() + map * 2] = uv.x;
        wedge_uvs[int64_t(wedge) * uv_weights.size() + map * 2 + 1] = uv.y;
      }
    }
  }

  int options = 0;
  if (regularize) {
    options |= meshopt_SimplifyRegularize;
  }
  if (!keep_uv_islands) {
    options |= meshopt_SimplifyPermissive;
  }
  if (absolute_error) {
    options |= meshopt_SimplifyErrorAbsolute;
  }

  Array<int3> new_wedge_tris(wedge_tris.size());
  const int new_indices_num = meshopt_simplifyWithAttributes(
      new_wedge_tris.as_mutable_span().cast<int>().data(),
      wedge_tris.as_span().cast<int>().data(),
      wedge_tris.size() * 3,
      reinterpret_cast<const float *>(wedge_positions.data()),
      wedges_num,
      sizeof(float3),
      uv_weights.is_empty() ? nullptr : wedge_uvs.data(),
      sizeof(float) * uv_weights.size(),
      uv_weights.is_empty() ? nullptr : uv_weights.data(),
      uv_weights.size(),
      wedge_flags.is_empty() ? nullptr : wedge_flags.data(),
      3 * int64_t(std::round(ratio * wedge_tris.size())),
      error,
      options,
      nullptr);
  const int new_tris_num = new_indices_num / 3;

  Array<int3> new_corner_tris(new_tris_num);
  array_utils::gather(wedges.wedge_to_corner.as_span(),
                      new_wedge_tris.as_span().take_front(new_tris_num).cast<int>(),
                      new_corner_tris.as_mutable_span().cast<int>());
  return build_result(src_mesh, kept_faces, new_corner_tris, attribute_filter);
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
      "Protected Edges"_ustr);
  const bool regularize = params.extract_input<bool>("Regularize"_ustr);
  const bool keep_uv_islands = params.extract_input<bool>("Keep UV Islands"_ustr);
  const bool absolute_error = params.extract_input<bool>("Absolute Error"_ustr);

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

    Mesh *mesh = simplify_mesh(*src_mesh,
                               selection,
                               attribute_filter,
                               ratio,
                               error,
                               uv_weight,
                               locked_vertices,
                               protected_edges,
                               regularize,
                               keep_uv_islands,
                               absolute_error);
    geometry::debug_randomize_mesh_order(mesh);

    geometry_set.replace_mesh(mesh);
  });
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
