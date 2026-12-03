/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Mesh decimation that keeps the texture in place, built on the meshoptimizer simplifier.
 *
 * The simplifier works on "wedges": a wedge is one vertex together with the values of all its
 * corner attributes (UV maps, colors, ...) and the material of its face. A vertex on a UV seam has
 * one wedge per side. Every collapse moves one wedge onto another existing wedge, so all UVs of
 * the result are original UVs at original vertex positions and the two sides of a seam always
 * stay together.
 *
 * Optionally (the default), vertices away from seams and borders are then moved to where they fit
 * the original shape best and their UVs are sampled from the original surface at the new
 * position, within the same UV island.
 *
 * Steps (see #simplify): build the wedges, give the triangles to the simplifier, move vertices,
 * mirror the result (symmetry), sample UVs of moved vertices, join triangles back into faces and
 * build the result mesh.
 */

#include <algorithm>
#include <cfloat>
#include <cstring>
#include <functional>
#include <optional>

#include "BLI_array.hh"
#include "BLI_bounds.hh"
#include "BLI_disjoint_set.hh"
#include "BLI_generic_virtual_array.hh"
#include "BLI_kdopbvh.hh"
#include "BLI_kdtree_new.hh"
#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_math_base.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_noise.hh"
#include "BLI_offset_indices.hh"
#include "BLI_ordered_edge.hh"
#include "BLI_set.hh"
#include "BLI_task.hh"
#include "BLI_vector.hh"
#include "BLI_virtual_array.hh"

#include "DNA_mesh_types.h"
#include "DNA_meshdata_types.h"
#include "DNA_object_types.h"

#include "BKE_anonymous_attribute_id.hh"
#include "BKE_attribute.hh"
#include "BKE_bvhutils.hh"
#include "BKE_customdata.hh"
#include "BKE_deform.hh"
#include "BKE_mesh.hh"
#include "BKE_mesh_mapping.hh"

#include "GEO_mesh_simplify.hh"

#ifdef WITH_MESHOPTIMIZER
#  include <meshoptimizer.h>
#endif

namespace blender::geometry {

#ifdef WITH_MESHOPTIMIZER

/* -------------------------------------------------------------------- */
/** \name Wedges
 * \{ */

/** An attribute whose values separate wedges. */
struct WedgeAttribute {
  GVArraySpan values;
  /**
   * Number of float components of a value for float based types, compared with
   * #wedge_float_tolerance. Zero for other types, which are compared exactly.
   */
  int float_num = 0;
};

/**
 * Float values that differ by at most this are the same wedge. Imported meshes often have UVs
 * that differ only by floating-point noise at a vertex (and -0.0 differs from 0.0 in bytes), which
 * would count as seams and restrict the collapses. Each wedge takes its values from its first
 * corner, so corners only snap to values within the tolerance.
 */
static constexpr float wedge_float_tolerance = 1e-5f;

/** What makes two corners of the same vertex the same wedge. */
struct WedgeKey {
  Span<int> corner_to_face;
  Vector<WedgeAttribute> corner_attributes;
  Vector<WedgeAttribute> face_attributes;
  /**
   * With symmetry: the corner of the mirrored face at the mirrored vertex (-1 if none). The
   * decimated half must respect the seams of both sides, so the mirrored values are compared too.
   */
  Span<int> mirror_corner;
  /** With #MeshSimplifyParams::keep_marked_edges: corners on both sides of a line differ. */
  Span<int> corner_fans;
};

/**
 * True if elements \a a and \a b have the same value in all \a attributes. Wedges are built by
 * comparing with the first corner of each wedge, so the tolerance does not have to be transitive.
 */
static bool values_equal(const Span<WedgeAttribute> attributes, const int a, const int b)
{
  return std::all_of(attributes.begin(), attributes.end(), [&](const WedgeAttribute &attribute) {
    const int64_t size = attribute.values.type().size;
    const char *data = static_cast<const char *>(attribute.values.data());
    const char *value_a = data + size * a;
    const char *value_b = data + size * b;
    if (memcmp(value_a, value_b, size_t(size)) == 0) {
      return true;
    }
    if (attribute.float_num == 0) {
      return false;
    }
    const Span<float> floats_a(reinterpret_cast<const float *>(value_a), attribute.float_num);
    const Span<float> floats_b(reinterpret_cast<const float *>(value_b), attribute.float_num);
    /* Written so that NaN is never within the tolerance. */
    return std::equal(floats_a.begin(), floats_a.end(), floats_b.begin(), [](float x, float y) {
      return math::abs(x - y) <= wedge_float_tolerance;
    });
  });
}

/** The number of float components of a value of \a type, zero if it is not float based. */
static int float_components_num(const bke::AttrType type)
{
  switch (type) {
    case bke::AttrType::Float:
      return 1;
    case bke::AttrType::Float2:
      return 2;
    case bke::AttrType::Float3:
      return 3;
    case bke::AttrType::Float4:
    case bke::AttrType::ColorFloat:
    case bke::AttrType::Quaternion:
      return 4;
    case bke::AttrType::Float4x4:
      return 16;
    default:
      return 0;
  }
}

static bool corners_match(const WedgeKey &key, const int a, const int b)
{
  if (!values_equal(key.corner_attributes, a, b) ||
      !values_equal(key.face_attributes, key.corner_to_face[a], key.corner_to_face[b]))
  {
    return false;
  }
  if (!key.corner_fans.is_empty() && key.corner_fans[a] != key.corner_fans[b]) {
    return false;
  }
  if (key.mirror_corner.is_empty()) {
    return true;
  }
  const int mirror_a = key.mirror_corner[a];
  const int mirror_b = key.mirror_corner[b];
  if (mirror_a == -1 || mirror_b == -1) {
    return mirror_a == mirror_b;
  }
  if (!key.corner_fans.is_empty() && key.corner_fans[mirror_a] != key.corner_fans[mirror_b]) {
    return false;
  }
  return values_equal(key.corner_attributes, mirror_a, mirror_b);
}

struct Wedges {
  Array<int> corner_to_wedge;
  /** One corner of each wedge, all corner attributes are copied from it. */
  Array<int> wedge_to_corner;
  Array<int> wedge_to_vert;
};

static Wedges build_wedges(const Mesh &mesh, const WedgeKey &key)
{
  const GroupedSpan<int> vert_to_corner = mesh.vert_to_corner_map();
  Wedges wedges;
  wedges.corner_to_wedge.reinitialize(mesh.corners_num);
  Array<int> offsets(mesh.verts_num + 1);

  /* First the index of the wedge within its vertex. */
  threading::parallel_for(IndexRange(mesh.verts_num), 1024, [&](const IndexRange range) {
    Vector<int, 16> first_corners;
    for (const int vert : range) {
      first_corners.clear();
      for (const int corner : vert_to_corner[vert]) {
        int index = first_corners.size();
        for (const int i : first_corners.index_range()) {
          if (corners_match(key, first_corners[i], corner)) {
            index = i;
            break;
          }
        }
        if (index == first_corners.size()) {
          first_corners.append(corner);
        }
        wedges.corner_to_wedge[corner] = index;
      }
      offsets[vert] = first_corners.size();
    }
  });
  const OffsetIndices<int> vert_wedges = offset_indices::accumulate_counts_to_offsets(offsets);

  wedges.wedge_to_corner.reinitialize(vert_wedges.total_size());
  wedges.wedge_to_vert.reinitialize(vert_wedges.total_size());
  threading::parallel_for(IndexRange(mesh.verts_num), 1024, [&](const IndexRange range) {
    for (const int vert : range) {
      const int start = vert_wedges[vert].start();
      int next_new = 0;
      for (const int corner : vert_to_corner[vert]) {
        const int index = wedges.corner_to_wedge[corner];
        if (index == next_new) {
          /* Corners are visited in the same order as above, so this is the first corner. */
          wedges.wedge_to_corner[start + index] = corner;
          wedges.wedge_to_vert[start + index] = vert;
          next_new++;
        }
        wedges.corner_to_wedge[corner] = start + index;
      }
    }
  });
  return wedges;
}

/** The vertices of a triangle of wedges, sorted: equal for triangles on the same vertices. */
static int3 sorted_tri_verts(const int3 &tri, const Span<int> wedge_to_vert)
{
  int3 verts(wedge_to_vert[tri[0]], wedge_to_vert[tri[1]], wedge_to_vert[tri[2]]);
  std::sort(&verts[0], &verts[0] + 3);
  return verts;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Symmetry
 * \{ */

static Array<int> calc_mirror_verts(const Span<float3> positions, const int axis, const float eps)
{
  const KDTree<float3> tree(positions);
  Array<int> mirror(positions.size());
  threading::parallel_for(positions.index_range(), 1024, [&](const IndexRange range) {
    for (const int vert : range) {
      float3 co = positions[vert];
      co[axis] = -co[axis];
      mirror[vert] = tree.find_nearest(co, eps * eps);
    }
  });
  return mirror;
}

static Array<int> calc_mirror_corners(const Mesh &mesh, const Span<int> mirror_verts)
{
  const OffsetIndices<int> faces = mesh.faces();
  const Span<int> corner_verts = mesh.corner_verts();
  const GroupedSpan<int> vert_to_face = mesh.vert_to_face_map();
  Array<int> mirror(mesh.corners_num, -1);

  /* The corner of the face at the vertex, or -1. */
  auto find_corner = [&](const IndexRange face, const int vert) {
    const int64_t index = corner_verts.slice(face).first_index_try(vert);
    return index == -1 ? -1 : int(face[index]);
  };

  threading::parallel_for(faces.index_range(), 1024, [&](const IndexRange range) {
    for (const int face_i : range) {
      const IndexRange face = faces[face_i];
      const int first_mirror = mirror_verts[corner_verts[face.first()]];
      if (first_mirror == -1) {
        continue;
      }
      for (const int other_i : vert_to_face[first_mirror]) {
        const IndexRange other = faces[other_i];
        if (other.size() != face.size()) {
          continue;
        }
        const bool all_found = std::all_of(face.begin(), face.end(), [&](const int corner) {
          const int vert = mirror_verts[corner_verts[corner]];
          return vert != -1 && find_corner(other, vert) != -1;
        });
        if (all_found) {
          for (const int corner : face) {
            mirror[corner] = find_corner(other, mirror_verts[corner_verts[corner]]);
          }
          break;
        }
      }
    }
  });

  /* Only keep faces that are each other's mirror. With vertices closer together than the
   * tolerance, the mirror of a face's mirror can be another face. One side would then be rebuilt
   * from the other while also being kept as it is. */
  Array<int> mutual(mesh.corners_num, -1);
  threading::parallel_for(faces.index_range(), 1024, [&](const IndexRange range) {
    for (const int face_i : range) {
      const IndexRange face = faces[face_i];
      const bool is_mutual = std::all_of(face.begin(), face.end(), [&](const int corner) {
        return mirror[corner] != -1 && mirror[mirror[corner]] == corner;
      });
      if (is_mutual) {
        mutual.as_mutable_span().slice(face).copy_from(mirror.as_span().slice(face));
      }
    }
  });
  return mutual;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Marked Edges
 *
 * Seams, sharp edges, creases and bevel weights form lines on the surface. A collapse along such
 * a line replaces its edges with new ones, which get the value of the line (see
 * #copy_marks_along_lines). With #MeshSimplifyParams::keep_marked_edges the lines also keep their
 * place: they split wedges like UV seams and their vertices are protected, so they only collapse
 * along themselves.
 * \{ */

/** Edge attributes that mark lines. Values other than the default count as marked. */
static constexpr StringRef mark_attribute_names[] = {
    "uv_seam", "sharp_edge", "crease_edge", "bevel_weight_edge"};

/** Edges where any of the edge \a attributes has a value other than its default. */
static Array<bool> calc_marked_edges(const Span<GVArraySpan> attributes, const int edges_num)
{
  Array<bool> marked(edges_num);
  threading::parallel_for(marked.index_range(), 4096, [&](const IndexRange range) {
    for (const int edge : range) {
      marked[edge] = std::any_of(
          attributes.begin(), attributes.end(), [&](const GVArraySpan &values) {
            return !values.type().is_equal_or_false(values[edge], values.type().default_value());
          });
    }
  });
  return marked;
}

/**
 * For every corner an identifier of its fan: the corners of a vertex between two marked edges.
 * Corners of a vertex are in the same fan when their faces share an unmarked edge at the vertex.
 */
static Array<int> calc_corner_fans(const Mesh &mesh, const Span<bool> marked_edges)
{
  const OffsetIndices<int> faces = mesh.faces();
  const Span<int> corner_verts = mesh.corner_verts();
  const Span<int> corner_edges = mesh.corner_edges();
  const Span<int2> edges = mesh.edges();
  DisjointSet<int> fans(mesh.corners_num);
  /* The first corner found at each end of each unmarked edge. */
  Array<int> edge_end_corner(int64_t(mesh.edges_num) * 2, -1);
  for (const int face : faces.index_range()) {
    for (const int corner : faces[face]) {
      const int vert = corner_verts[corner];
      const int prev_corner = bke::mesh::face_corner_prev(faces[face], corner);
      for (const int edge : {corner_edges[corner], corner_edges[prev_corner]}) {
        if (marked_edges[edge]) {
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
 * Give new edges the value of the marked line they replace. From each kept vertex, follow each
 * marked edge through removed vertices (with exactly two marked edges) to the next kept vertex.
 * When the result has a new edge between the two (\a result_edge_map, by original vertices), it
 * gets the value of the line.
 */
static void copy_marks_along_lines(const GVArraySpan &src,
                                   const Span<int2> src_edges,
                                   const Span<int> vert_src_to_dst,
                                   const Map<OrderedEdge, int> &result_edge_map,
                                   const Span<int> edge_src,
                                   GMutableSpan dst)
{
  IndexMaskMemory memory;
  const IndexMask marked_mask = IndexMask::from_bools(
      calc_marked_edges(Span<GVArraySpan>(&src, 1), src_edges.size()), memory);
  Array<int2> marked_edges(marked_mask.size());
  marked_mask.foreach_index(
      [&](const int edge, const int pos) { marked_edges[pos] = src_edges[edge]; });
  Array<int> offsets;
  Array<int> indices;
  const GroupedSpan<int> vert_to_marked = bke::mesh::build_vert_to_edge_map(
      marked_edges, vert_src_to_dst.size(), offsets, indices);
  auto is_kept = [&](const int vert) { return vert_src_to_dst[vert] != -1; };

  for (const int line_edge : marked_edges.index_range()) {
    for (const int side : IndexRange(2)) {
      const int start = marked_edges[line_edge][side];
      int vert = marked_edges[line_edge][1 - side];
      if (!is_kept(start) || is_kept(vert)) {
        continue;
      }
      int prev_edge = line_edge;
      int steps = 0;
      while (!is_kept(vert)) {
        const Span<int> around = vert_to_marked[vert];
        if (around.size() != 2 || ++steps > marked_edges.size()) {
          break;
        }
        prev_edge = around[0] == prev_edge ? around[1] : around[0];
        vert = bke::mesh::edge_other_vert(marked_edges[prev_edge], vert);
      }
      if (!is_kept(vert) || vert == start) {
        continue;
      }
      const int *result_edge = result_edge_map.lookup_ptr({start, vert});
      if (result_edge && edge_src[*result_edge] == -1) {
        dst.type().copy_assign(src[marked_mask[line_edge]], dst[*result_edge]);
      }
    }
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Context
 * \{ */

/** Data shared by the steps below. */
struct SimplifyContext {
  const Mesh &mesh;
  const MeshSimplifyParams &params;
  Span<float3> positions;
  Span<int> corner_verts;
  Span<int3> corner_tris;
  Span<int> tri_faces;
  Span<int> corner_to_face;
  /**
   * Largest side of the bounding box, for tolerances. The weights of the simplifier use the extent
   * of its own input instead, see #build_simplifier_input.
   */
  float extent;
  bool use_symmetry;
  bool use_vertex_weights;
  Array<int> mirror_verts;
  Array<int> mirror_corners;
  /** With #MeshSimplifyParams::keep_marked_edges, otherwise empty. */
  Array<bool> marked_edges;
  Array<int> corner_fans;
  /** UV maps, the active one first. */
  Vector<StringRefNull> uv_names;
  Vector<VArraySpan<float2>> uv_maps;
  Wedges wedges;
};

static WedgeKey wedge_key_from_attributes(const SimplifyContext &ctx,
                                          const bke::AttributeFilter &attribute_filter)
{
  const bke::AttributeAccessor attributes = ctx.mesh.attributes();
  WedgeKey key;
  key.corner_to_face = ctx.corner_to_face;
  key.mirror_corner = ctx.mirror_corners;
  key.corner_fans = ctx.corner_fans;
  attributes.foreach_attribute([&](const bke::AttributeIter &iter) {
    if (iter.domain != bke::AttrDomain::Corner || iter.data_type == bke::AttrType::String) {
      return;
    }
    /* Internal data like UV selection does not separate wedges. Anonymous attributes do (for
     * example UVs captured in geometry nodes), they are only hidden by their name. Custom normals
     * do not either: they are only approximate after decimation anyway, and as wedge splits they
     * would restrict the collapses the texture needs (they are copied from one corner of the
     * wedge). */
    const bool is_internal = iter.name.startswith(".") &&
                             !bke::attribute_name_is_anonymous(iter.name);
    if (is_internal || iter.name == "custom_normal" || attribute_filter.allow_skip(iter.name)) {
      return;
    }
    key.corner_attributes.append({GVArraySpan(*iter.get()), float_components_num(iter.data_type)});
  });
  /* Faces of different materials do not share wedges, so material borders act like UV seams.
   * Other face attributes are copied from the original face and need no wedge split. */
  if (const bke::GAttributeReader reader = attributes.lookup("material_index",
                                                             bke::AttrDomain::Face))
  {
    key.face_attributes.append({GVArraySpan(*reader)});
  }
  return key;
}

static void build_context(SimplifyContext &ctx, const bke::AttributeFilter &attribute_filter)
{
  const Mesh &mesh = ctx.mesh;
  const MeshSimplifyParams &params = ctx.params;
  ctx.positions = mesh.vert_positions();
  ctx.corner_verts = mesh.corner_verts();
  ctx.corner_tris = mesh.corner_tris();
  ctx.tri_faces = mesh.corner_tri_faces();
  ctx.corner_to_face = mesh.corner_to_face_map();
  const Bounds<float3> bounds = mesh.bounds_min_max().value_or(Bounds<float3>(float3(0.0f)));
  ctx.extent = math::max(math::reduce_max(bounds.max - bounds.min), 1e-12f);
  ctx.use_symmetry = params.symmetry_axis != -1;
  ctx.use_vertex_weights = !params.vertex_weights.is_empty() && params.vertex_weight_factor > 0.0f;
  if (ctx.use_symmetry) {
    ctx.mirror_verts = calc_mirror_verts(ctx.positions, params.symmetry_axis, params.symmetry_eps);
    ctx.mirror_corners = calc_mirror_corners(mesh, ctx.mirror_verts);
  }
  if (params.keep_marked_edges) {
    Vector<GVArraySpan> marks;
    for (const StringRef name : mark_attribute_names) {
      if (const bke::GAttributeReader reader = mesh.attributes().lookup(name,
                                                                        bke::AttrDomain::Edge))
      {
        marks.append(GVArraySpan(*reader));
      }
    }
    ctx.marked_edges = calc_marked_edges(marks, mesh.edges_num);
    ctx.corner_fans = calc_corner_fans(mesh, ctx.marked_edges);
  }
  /* UV maps that are not copied to the result (anonymous attributes that nothing reads later)
   * must not change it, and internal data is not a UV map. */
  auto is_used_uv_map = [&](const StringRef name) {
    const bool is_internal = name.startswith(".") && !bke::attribute_name_is_anonymous(name);
    return !is_internal && !attribute_filter.allow_skip(name);
  };
  const VectorSet<StringRefNull> uv_names = mesh.uv_map_names();
  const StringRefNull active_uv = mesh.active_uv_map_name();
  if (uv_names.contains(active_uv) && is_used_uv_map(active_uv)) {
    ctx.uv_names.append(active_uv);
  }
  for (const StringRefNull name : uv_names) {
    if (name != active_uv && is_used_uv_map(name)) {
      ctx.uv_names.append(name);
    }
  }
  for (const StringRefNull name : ctx.uv_names) {
    ctx.uv_maps.append(*mesh.attributes().lookup<float2>(name, bke::AttrDomain::Corner));
  }
  ctx.wedges = build_wedges(mesh, wedge_key_from_attributes(ctx, attribute_filter));
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Simplifier Input
 * \{ */

struct InputTriangles {
  /** Triangles given to the simplifier, as wedges. */
  Vector<int3> simplify;
  /** Triangles kept as they are (symmetry: crossing the plane or without a mirror). */
  Vector<int3> fixed;
  /** Faces that are not selected, they are copied to the result as they are. */
  Vector<int> kept_faces;
  int64_t target_num;
};

static InputTriangles input_triangles(const SimplifyContext &ctx)
{
  const int axis = ctx.params.symmetry_axis;
  const float eps = ctx.params.symmetry_eps;
  const Span<bool> face_selection = ctx.params.face_selection;
  auto is_selected = [&](const int face) {
    return face_selection.is_empty() || face_selection[face];
  };
  auto tri_wedges = [&](const int tri) {
    const int3 &corners = ctx.corner_tris[tri];
    return int3(ctx.wedges.corner_to_wedge[corners[0]],
                ctx.wedges.corner_to_wedge[corners[1]],
                ctx.wedges.corner_to_wedge[corners[2]]);
  };

  InputTriangles result;
  if (!face_selection.is_empty()) {
    for (const int face : face_selection.index_range()) {
      if (!face_selection[face]) {
        result.kept_faces.append(face);
      }
    }
  }
  if (!ctx.use_symmetry) {
    result.simplify.reserve(ctx.corner_tris.size());
    for (const int tri : ctx.corner_tris.index_range()) {
      if (is_selected(ctx.tri_faces[tri])) {
        result.simplify.append(tri_wedges(tri));
      }
    }
    result.target_num = int64_t(math::round(double(ctx.params.ratio) * result.simplify.size()));
    return result;
  }
  /* Simplify the positive half, the negative half is rebuilt from it. */
  int64_t selected_tris_num = 0;
  for (const int tri : ctx.corner_tris.index_range()) {
    if (!is_selected(ctx.tri_faces[tri])) {
      continue;
    }
    selected_tris_num++;
    bool positive = false;
    bool negative = false;
    bool matched = true;
    for (const int i : IndexRange(3)) {
      const int corner = ctx.corner_tris[tri][i];
      const float co = ctx.positions[ctx.corner_verts[corner]][axis];
      positive |= co > eps;
      negative |= co < -eps;
      /* Check the corners, not only the vertices: #mirror_half rebuilds the negative half from
       * the corners of the mirrored faces. Where the vertices are symmetric but the faces are not
       * (a quad on one side, two triangles on the other), both sides have to be kept as they are,
       * otherwise the dropped negative side would leave a hole. The mirrored face has to be
       * selected as well, otherwise one side would be decimated and the other kept. */
      const int mirror_corner = ctx.mirror_corners[corner];
      matched &= mirror_corner != -1 && is_selected(ctx.corner_to_face[mirror_corner]);
    }
    if (matched && positive && !negative) {
      result.simplify.append(tri_wedges(tri));
    }
    else if (!(matched && negative && !positive)) {
      result.fixed.append(tri_wedges(tri));
    }
  }
  /* Overlapping faces in the input (an n-gon and triangles on the same vertices) would give
   * duplicate faces in the result: keep one triangle per set of vertices. */
  Set<int3> fixed_verts;
  fixed_verts.reserve(result.fixed.size());
  result.fixed.remove_if([&](const int3 &tri) {
    return !fixed_verts.add(sorted_tri_verts(tri, ctx.wedges.wedge_to_vert));
  });
  result.target_num = math::max<int64_t>(
      0,
      int64_t(math::round((double(ctx.params.ratio) * selected_tris_num - result.fixed.size()) /
                          2.0)));
  return result;
}

/** 3D length per UV unit, so that UV error can be compared with position error. */
static float uv_length_scale(const SimplifyContext &ctx, const Span<float2> uv)
{
  double area_3d = 0.0;
  double area_uv = 0.0;
  for (const int3 &tri : ctx.corner_tris) {
    area_3d += area_tri_v3(ctx.positions[ctx.corner_verts[tri[0]]],
                           ctx.positions[ctx.corner_verts[tri[1]]],
                           ctx.positions[ctx.corner_verts[tri[2]]]);
    area_uv += area_tri_v2(uv[tri[0]], uv[tri[1]], uv[tri[2]]);
  }
  if (area_uv < 1e-30) {
    return 0.0f;
  }
  return float(math::sqrt(area_3d / area_uv));
}

/**
 * #meshopt_SimplifyVertex_Lock and #meshopt_SimplifyVertex_Protect flags. They are decided per
 * vertex, all wedges of a vertex get the same flags.
 */
static Array<uint8_t> calc_vert_flags(const SimplifyContext &ctx, const InputTriangles &input)
{
  const Mesh &mesh = ctx.mesh;
  Array<uint8_t> flags(mesh.verts_num, 0);

  if (ctx.use_vertex_weights) {
    /* Like the classic method: edges with a vertex of zero weight are never collapsed. */
    const Span<float> weights = ctx.params.vertex_weights;
    for (const int2 &edge : mesh.edges()) {
      if (weights[edge[0]] <= 0.0f || weights[edge[1]] <= 0.0f) {
        flags[edge[0]] |= uint8_t(meshopt_SimplifyVertex_Lock);
        flags[edge[1]] |= uint8_t(meshopt_SimplifyVertex_Lock);
      }
    }
  }

  if (!ctx.marked_edges.is_empty()) {
    /* Keep the wedge split of marked lines (see #calc_corner_fans), so they only collapse along
     * themselves. */
    const Span<int2> edges = mesh.edges();
    Array<int> marked_num(mesh.verts_num, 0);
    for (const int edge : edges.index_range()) {
      if (ctx.marked_edges[edge]) {
        flags[edges[edge][0]] |= uint8_t(meshopt_SimplifyVertex_Protect);
        flags[edges[edge][1]] |= uint8_t(meshopt_SimplifyVertex_Protect);
        marked_num[edges[edge][0]]++;
        marked_num[edges[edge][1]]++;
      }
    }
    /* The ends of lines do not split wedges, lock them so lines do not get shorter. */
    for (const int vert : flags.index_range()) {
      if (marked_num[vert] == 1) {
        flags[vert] |= uint8_t(meshopt_SimplifyVertex_Lock);
      }
    }
  }

  if (const bke::AttributeReader<int> material_reader = mesh.attributes().lookup<int>(
          "material_index", bke::AttrDomain::Face))
  {
    /* Never merge across material boundaries. */
    const VArraySpan<int> material(*material_reader);
    const GroupedSpan<int> vert_to_face = mesh.vert_to_face_map();
    for (const int vert : flags.index_range()) {
      const Span<int> faces = vert_to_face[vert];
      if (std::any_of(faces.begin(),
                      faces.end(),
                      [&](const int face) { return material[face] != material[faces.first()]; }))
      {
        flags[vert] |= uint8_t(meshopt_SimplifyVertex_Protect);
      }
    }
  }

  /* The wedges of the kept triangles and faces are not given to the simplifier, only the other
   * wedges of the same vertices are. */
  for (const int3 &tri : input.fixed) {
    for (const int i : IndexRange(3)) {
      flags[ctx.wedges.wedge_to_vert[tri[i]]] |= uint8_t(meshopt_SimplifyVertex_Lock);
    }
  }
  const OffsetIndices<int> faces = mesh.faces();
  for (const int face : input.kept_faces) {
    for (const int vert : ctx.corner_verts.slice(faces[face])) {
      flags[vert] |= uint8_t(meshopt_SimplifyVertex_Lock);
    }
  }
  return flags;
}

/** Everything the simplifier is given, in its own indices ("local" wedges). */
struct SimplifierInput {
  /** The wedges given to the simplifier. */
  Vector<int> wedges;
  /** Index in #wedges for every wedge of the mesh, -1 if it is not given to the simplifier. */
  Array<int> wedge_to_local;
  Vector<uint32_t> indices;
  Array<float3> positions;
  /**
   * Values for the error metric, one row of #weights.size() values per local wedge: the UV maps,
   * the UVs of the mirrored side and the vertex group resistance (see #build_simplifier_input).
   */
  Array<float> values;
  /** How much each value counts. */
  Vector<float> weights;
  Array<uint8_t> flags;
};

static SimplifierInput build_simplifier_input(const SimplifyContext &ctx,
                                              const InputTriangles &input)
{
  constexpr int max_attributes = 32;
  /* UV maps after the active one count less. */
  constexpr float secondary_uv_map_weight = 0.25f;
  const MeshSimplifyParams &params = ctx.params;
  const Wedges &wedges = ctx.wedges;

  /* Only pass the referenced wedges: the simplifier matches vertices by position over the whole
   * buffer and could otherwise collapse onto a wedge of the other half. */
  SimplifierInput result;
  result.wedge_to_local = Array<int>(wedges.wedge_to_vert.size(), -1);
  result.indices.reserve(input.simplify.size() * 3);
  for (const int3 &tri : input.simplify) {
    for (const int i : IndexRange(3)) {
      if (result.wedge_to_local[tri[i]] == -1) {
        result.wedge_to_local[tri[i]] = result.wedges.size();
        result.wedges.append(tri[i]);
      }
      result.indices.append(uint32_t(result.wedge_to_local[tri[i]]));
    }
  }
  const int locals_num = result.wedges.size();
  result.positions.reinitialize(locals_num);
  for (const int local : IndexRange(locals_num)) {
    result.positions[local] = ctx.positions[wedges.wedge_to_vert[result.wedges[local]]];
  }

  /* UV error is scaled to the same unit as the shape error: 3D length on the surface, relative to
   * the extent of the positions given to the simplifier, like the shape error. With symmetry or a
   * selection they are only a part of the mesh, and loose vertices are never part of them. The UVs
   * of the mirrored side count as well. */
  const std::optional<Bounds<float3>> local_bounds = bounds::min_max(result.positions.as_span());
  const float extent = local_bounds ?
                           math::max(math::reduce_max(local_bounds->max - local_bounds->min),
                                     1e-12f) :
                           ctx.extent;
  const bool use_uvs = params.uv_weight > 0.0f && !ctx.uv_maps.is_empty();
  const bool use_mirror_uvs = use_uvs && ctx.use_symmetry;
  const int reserved = (ctx.use_symmetry ? 2 : 0) + (ctx.use_vertex_weights ? 2 : 0);
  const int uv_maps_num = use_uvs ?
                              math::min<int>(ctx.uv_maps.size(), (max_attributes - reserved) / 2) :
                              0;
  float active_uv_scale = 0.0f;
  for (const int map_i : IndexRange(uv_maps_num)) {
    const float scale = uv_length_scale(ctx, ctx.uv_maps[map_i]);
    const float weight = (map_i == 0 ? 1.0f : secondary_uv_map_weight) * params.uv_weight * scale /
                         extent;
    result.weights.append_n_times(weight, 2);
    if (map_i == 0) {
      active_uv_scale = scale;
    }
  }
  if (use_mirror_uvs) {
    result.weights.append_n_times(params.uv_weight * active_uv_scale / extent, 2);
  }
  if (ctx.use_vertex_weights) {
    result.weights.append_n_times(params.vertex_weight_factor, 2);
  }
  if (result.weights.is_empty()) {
    /* The simplifier needs at least one value. */
    result.weights.append(0.0f);
  }

  const int values_num = result.weights.size();
  result.values = Array<float>(int64_t(locals_num) * values_num, 0.0f);
  result.flags.reinitialize(locals_num);
  const Array<uint8_t> vert_flags = calc_vert_flags(ctx, input);
  threading::parallel_for(IndexRange(locals_num), 1024, [&](const IndexRange range) {
    for (const int local : range) {
      const int wedge = result.wedges[local];
      const int vert = wedges.wedge_to_vert[wedge];
      const int corner = wedges.wedge_to_corner[wedge];
      result.flags[local] = vert_flags[vert];
      MutableSpan<float> row = result.values.as_mutable_span().slice(int64_t(local) * values_num,
                                                                     values_num);
      int column = 0;
      for (const int map_i : IndexRange(uv_maps_num)) {
        row[column++] = ctx.uv_maps[map_i][corner].x;
        row[column++] = ctx.uv_maps[map_i][corner].y;
      }
      if (use_mirror_uvs) {
        const int mirror_corner = ctx.mirror_corners[corner];
        const float2 uv = ctx.uv_maps[0][mirror_corner == -1 ? corner : mirror_corner];
        row[column++] = uv.x;
        row[column++] = uv.y;
      }
      if (ctx.use_vertex_weights) {
        /* A value no neighbor can reproduce, scaled by how much the vertex resists collapsing,
         * so that every collapse of a vertex costs about `((1 - weight) * factor)^2`. A value
         * that changes linearly over the surface would cost nothing: collapses only move a
         * vertex onto a neighbor, which already has the value the linear change predicts. */
        const float resistance = 1.0f - math::clamp(params.vertex_weights[vert], 0.0f, 1.0f);
        for (const int component : IndexRange(2)) {
          row[column++] = resistance *
                          (noise::hash_to_float(uint32_t(vert), uint32_t(component)) - 0.5f);
        }
      }
    }
  });
  return result;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Simplification
 * \{ */

/** Remove back-to-back triangle pairs (same vertices, opposite winding) left by collapses. */
static void remove_fins(Vector<int3> &tris, const Span<int> wedge_to_vert)
{
  Map<int3, int> count;
  for (const int3 &tri : tris) {
    count.add_or_modify(
        sorted_tri_verts(tri, wedge_to_vert),
        [](int *value) { *value = 1; },
        [](int *value) { (*value)++; });
  }
  tris.remove_if(
      [&](const int3 &tri) { return count.lookup(sorted_tri_verts(tri, wedge_to_vert)) > 1; });
}

struct SimplifierOutput {
  /** The remaining triangles, as wedges of the mesh. */
  Vector<int3> tris;
  /** Positions of the local wedges (#SimplifierInput::wedges) after simplification. */
  Array<float3> positions;
};

static SimplifierOutput run_simplifier(const SimplifyContext &ctx,
                                       const SimplifierInput &input,
                                       const int64_t target_num,
                                       const uint32_t extra_options)
{
  SimplifierOutput output;
  if (input.indices.is_empty()) {
    return output;
  }
  const int locals_num = input.wedges.size();
  const int values_num = input.weights.size();
  output.positions = input.positions;

  /* Permissive: collapses may cross attribute seams (pricing the UV error) unless protected.
   * Without it, every seam junction is locked, which ruins meshes with many small UV islands. */
  const uint32_t options = meshopt_SimplifyPermissive | extra_options;
  /* The collapses are the same as with #meshopt_simplifyWithAttributes, then vertices away from
   * seams and borders move to their best position. The values the simplifier solves for are not
   * used, see #resample_moved_uvs. */
  Array<uint32_t> result(input.indices.as_span());
  Array<float> values = input.values;
  const size_t result_num = meshopt_simplifyWithUpdate(result.data(),
                                                       result.size(),
                                                       &output.positions.first().x,
                                                       locals_num,
                                                       sizeof(float3),
                                                       values.data(),
                                                       sizeof(float) * values_num,
                                                       input.weights.data(),
                                                       values_num,
                                                       input.flags.data(),
                                                       size_t(target_num) * 3,
                                                       FLT_MAX,
                                                       options,
                                                       nullptr);
  if (ctx.params.keep_vertex_positions) {
    output.positions = input.positions;
  }
  output.tris.reserve(result_num / 3);
  for (int64_t i = 0; i + 2 < int64_t(result_num); i += 3) {
    output.tris.append(
        int3(input.wedges[result[i]], input.wedges[result[i + 1]], input.wedges[result[i + 2]]));
  }
  remove_fins(output.tris, ctx.wedges.wedge_to_vert);
  return output;
}

/**
 * Number of result triangles that face away from the original surface, counted only where the
 * original vertex normals of the three corners agree (so folds in the original do not count).
 *
 * The simplifier only rejects a collapse that turns a triangle by more than about 75 degrees. On
 * large flat areas made of many triangles (a subdivided mesh) every collapse is free and thin
 * triangles can turn over in several steps.
 */
static int64_t count_flipped_triangles(const SimplifyContext &ctx,
                                       const SimplifierInput &input,
                                       const SimplifierOutput &output)
{
  /* Cosine of the largest angle between the normals of the corners (60 degrees). */
  constexpr float min_normal_agreement = 0.5f;
  const Span<float3> vert_normals = ctx.mesh.vert_normals();
  const Span<int> wedge_to_vert = ctx.wedges.wedge_to_vert;
  return threading::parallel_reduce(
      output.tris.index_range(),
      4096,
      int64_t(0),
      [&](const IndexRange range, int64_t count) {
        for (const int3 &tri : output.tris.as_span().slice(range)) {
          const float3 n0 = vert_normals[wedge_to_vert[tri[0]]];
          const float3 n1 = vert_normals[wedge_to_vert[tri[1]]];
          const float3 n2 = vert_normals[wedge_to_vert[tri[2]]];
          if (math::dot(n0, n1) < min_normal_agreement ||
              math::dot(n1, n2) < min_normal_agreement || math::dot(n0, n2) < min_normal_agreement)
          {
            continue;
          }
          const float3 &p0 = output.positions[input.wedge_to_local[tri[0]]];
          const float3 &p1 = output.positions[input.wedge_to_local[tri[1]]];
          const float3 &p2 = output.positions[input.wedge_to_local[tri[2]]];
          if (math::dot(math::cross(p1 - p0, p2 - p0), n0 + n1 + n2) < 0.0f) {
            count++;
          }
        }
        return count;
      },
      std::plus<>());
}

/**
 * Simplify, and if triangles turn over (see #count_flipped_triangles) more than on an ordinary
 * mesh (which has a handful at most), simplify again with the options that favor well shaped
 * triangles. They cost some shape accuracy, so they are not the default.
 */
static SimplifierOutput simplify_triangles(const SimplifyContext &ctx,
                                           const SimplifierInput &input,
                                           const int64_t target_num)
{
  constexpr int64_t min_flipped_allowed = 16;
  constexpr int64_t tris_per_flipped_allowed = 2000;
  SimplifierOutput output;
  for (const uint32_t extra_options : {uint32_t(0),
                                       uint32_t(meshopt_SimplifyRegularizeLight),
                                       uint32_t(meshopt_SimplifyRegularize)})
  {
    output = run_simplifier(ctx, input, target_num, extra_options);
    const int64_t max_flipped = math::max<int64_t>(min_flipped_allowed,
                                                   output.tris.size() / tris_per_flipped_allowed);
    if (count_flipped_triangles(ctx, input, output) <= max_flipped) {
      break;
    }
  }
  return output;
}

/**
 * Take the positions the simplifier moved vertices to. A vertex that still has several wedges
 * (it was on a seam that permissive mode crossed) has no single UV island to sample its new UVs
 * from, so it stays where it was.
 */
static void apply_moved_positions(const SimplifyContext &ctx,
                                  const SimplifierInput &input,
                                  const SimplifierOutput &output,
                                  MutableSpan<float3> vert_positions,
                                  MutableSpan<bool> vert_moved)
{
  /* Smaller moves are only rounding. */
  constexpr float min_move_factor = 1e-7f;
  const Span<int> wedge_to_vert = ctx.wedges.wedge_to_vert;
  Array<int> used_wedges_per_vert(ctx.mesh.verts_num, 0);
  Array<bool> wedge_used(wedge_to_vert.size(), false);
  for (const int3 &tri : output.tris) {
    for (const int i : IndexRange(3)) {
      if (!wedge_used[tri[i]]) {
        wedge_used[tri[i]] = true;
        used_wedges_per_vert[wedge_to_vert[tri[i]]]++;
      }
    }
  }
  for (const int local : input.wedges.index_range()) {
    const int wedge = input.wedges[local];
    const int vert = wedge_to_vert[wedge];
    if (!wedge_used[wedge] || used_wedges_per_vert[vert] > 1) {
      continue;
    }
    if (math::distance(output.positions[local], ctx.positions[vert]) >
        min_move_factor * ctx.extent)
    {
      vert_positions[vert] = output.positions[local];
      vert_moved[vert] = true;
    }
  }
}

/** Add the mirror image of the decimated half, with the wedges (UVs) of the other side. */
static void mirror_half(const SimplifyContext &ctx,
                        Vector<int3> &tris,
                        MutableSpan<float3> vert_positions,
                        MutableSpan<bool> vert_moved)
{
  const int axis = ctx.params.symmetry_axis;
  const Wedges &wedges = ctx.wedges;
  /* Collapses along the plane can leave a triangle with all its vertices on the plane. Its mirror
   * image is the same triangle, so the two would form a duplicate face. Such a triangle has no
   * area outside the plane, removing it and its image keeps the surface closed. */
  tris.remove_if([&](const int3 &tri) {
    for (const int i : IndexRange(3)) {
      const int vert = wedges.wedge_to_vert[tri[i]];
      if (ctx.mirror_verts[vert] != vert) {
        return false;
      }
    }
    return true;
  });
  Array<bool> vert_done(ctx.mesh.verts_num, false);
  const int64_t half_num = tris.size();
  for (const int64_t tri_i : IndexRange(half_num)) {
    const int3 tri = tris[tri_i];
    int3 mirrored(-1);
    bool valid = true;
    for (const int i : IndexRange(3)) {
      const int mirror_corner = ctx.mirror_corners[wedges.wedge_to_corner[tri[i]]];
      if (mirror_corner == -1) {
        /* The simplified half only has wedges of mirrored faces (see #input_triangles). */
        BLI_assert_unreachable();
        valid = false;
        break;
      }
      /* Reversed order: mirroring flips the winding. */
      mirrored[2 - i] = wedges.corner_to_wedge[mirror_corner];
      const int vert = wedges.wedge_to_vert[tri[i]];
      const int mirror_vert = ctx.mirror_verts[vert];
      if (!vert_done[vert] && mirror_vert != vert) {
        vert_done[vert] = true;
        float3 co = vert_positions[vert];
        co[axis] = -co[axis];
        vert_positions[mirror_vert] = co;
        vert_moved[mirror_vert] = vert_moved[vert];
      }
    }
    if (valid) {
      tris.append(mirrored);
    }
  }
}

struct IslandNearestData {
  Span<float3> positions;
  Span<int> corner_verts;
  Span<int3> corner_tris;
  Span<int> tri_island;
  int island;
};

static void nearest_in_island_cb(void *userdata,
                                 const int index,
                                 const float co[3],
                                 BVHTreeNearest *nearest)
{
  const IslandNearestData &data = *static_cast<const IslandNearestData *>(userdata);
  if (data.tri_island[index] != data.island) {
    return;
  }
  const int3 &tri = data.corner_tris[index];
  float3 closest;
  closest_on_tri_to_point_v3(closest,
                             co,
                             data.positions[data.corner_verts[tri[0]]],
                             data.positions[data.corner_verts[tri[1]]],
                             data.positions[data.corner_verts[tri[2]]]);
  const float dist_sq = math::distance_squared(float3(co), closest);
  if (dist_sq < nearest->dist_sq) {
    nearest->index = index;
    nearest->dist_sq = dist_sq;
    nearest->co[0] = closest.x;
    nearest->co[1] = closest.y;
    nearest->co[2] = closest.z;
  }
}

struct ResampledUVs {
  /** Index in #uvs for every wedge whose UVs were sampled again, -1 for the others. */
  Array<int> wedge_to_sample;
  /** New UVs per UV map (same order as #SimplifyContext::uv_maps) and sample. */
  Vector<Array<float2>> uvs;
  /** Wedges of moved vertices whose UVs could not be sampled, see #restore_unsampled_verts. */
  Vector<int> failed_wedges;
};

/** UVs of moved vertices: sample the original surface within the same UV island. */
static ResampledUVs resample_moved_uvs(const SimplifyContext &ctx,
                                       const Span<int3> tris,
                                       const Span<float3> vert_positions,
                                       const Span<bool> vert_moved)
{
  /* A vertex further from its island than this factor times the distance to the nearest surface
   * is not sampled, see below and #restore_unsampled_verts. */
  constexpr float max_island_distance_factor = 2.0f;
  constexpr float min_island_distance_extent_factor = 1e-6f;
  const Wedges &wedges = ctx.wedges;
  ResampledUVs result;
  result.wedge_to_sample = Array<int>(wedges.wedge_to_vert.size(), -1);
  if (ctx.uv_maps.is_empty()) {
    return result;
  }

  Vector<int> wedges_to_sample;
  Array<bool> added(wedges.wedge_to_vert.size(), false);
  for (const int3 &tri : tris) {
    for (const int i : IndexRange(3)) {
      if (!added[tri[i]] && vert_moved[wedges.wedge_to_vert[tri[i]]]) {
        added[tri[i]] = true;
        wedges_to_sample.append(tri[i]);
      }
    }
  }
  result.uvs = Vector<Array<float2>>(ctx.uv_maps.size(), Array<float2>(wedges_to_sample.size()));
  if (wedges_to_sample.is_empty()) {
    return result;
  }

  /* Faces that share a wedge are in the same UV island. Resolve the roots up front, because
   * #DisjointSet::find_root is not thread-safe. */
  DisjointSet<int> islands(ctx.mesh.faces_num);
  for (const int corner : IndexRange(ctx.mesh.corners_num)) {
    const int first_corner = wedges.wedge_to_corner[wedges.corner_to_wedge[corner]];
    islands.join(ctx.corner_to_face[corner], ctx.corner_to_face[first_corner]);
  }
  Array<int> face_island(ctx.mesh.faces_num);
  for (const int face : face_island.index_range()) {
    face_island[face] = islands.find_root(face);
  }
  Array<int> tri_island(ctx.corner_tris.size());
  for (const int tri : ctx.corner_tris.index_range()) {
    tri_island[tri] = face_island[ctx.tri_faces[tri]];
  }

  const bke::BVHTreeFromMesh bvh = ctx.mesh.bvh_corner_tris();
  threading::parallel_for(wedges_to_sample.index_range(), 256, [&](const IndexRange range) {
    for (const int sample : range) {
      const int wedge = wedges_to_sample[sample];
      IslandNearestData data{ctx.positions,
                             ctx.corner_verts,
                             ctx.corner_tris,
                             tri_island,
                             face_island[ctx.corner_to_face[wedges.wedge_to_corner[wedge]]]};
      const float3 co = vert_positions[wedges.wedge_to_vert[wedge]];
      BVHTreeNearest nearest_any;
      nearest_any.index = -1;
      nearest_any.dist_sq = FLT_MAX;
      BLI_bvhtree_find_nearest(bvh.tree,
                               co,
                               &nearest_any,
                               bvh.nearest_callback,
                               const_cast<bke::BVHTreeFromMesh *>(&bvh));
      BVHTreeNearest nearest;
      nearest.index = -1;
      nearest.dist_sq = FLT_MAX;
      BLI_bvhtree_find_nearest(bvh.tree, co, &nearest, nearest_in_island_cb, &data);
      if (nearest.index == -1) {
        continue;
      }
      /* The island is not where the vertex is now (a crossed seam moved it over another island):
       * sampling it far away would distort the texture, the vertex goes back instead. */
      const float max_dist = max_island_distance_factor * math::sqrt(nearest_any.dist_sq) +
                             min_island_distance_extent_factor * ctx.extent;
      if (nearest.dist_sq > max_dist * max_dist) {
        continue;
      }
      const int3 &tri = ctx.corner_tris[nearest.index];
      float3 bary;
      interp_weights_tri_v3(bary,
                            ctx.positions[ctx.corner_verts[tri[0]]],
                            ctx.positions[ctx.corner_verts[tri[1]]],
                            ctx.positions[ctx.corner_verts[tri[2]]],
                            nearest.co);
      for (const int map_i : ctx.uv_maps.index_range()) {
        const Span<float2> uv = ctx.uv_maps[map_i];
        result.uvs[map_i][sample] = uv[tri[0]] * bary[0] + uv[tri[1]] * bary[1] +
                                    uv[tri[2]] * bary[2];
      }
      result.wedge_to_sample[wedge] = sample;
    }
  });
  for (const int wedge : wedges_to_sample) {
    if (result.wedge_to_sample[wedge] == -1) {
      result.failed_wedges.append(wedge);
    }
  }
  return result;
}

/**
 * A moved vertex whose UVs could not be sampled again would keep its old UVs at the new position,
 * which shifts the texture. It goes back to its original position instead, where its original UVs
 * are exact. With symmetry its mirror image goes back as well, so the result stays symmetric.
 */
static void restore_unsampled_verts(const SimplifyContext &ctx,
                                    MutableSpan<float3> vert_positions,
                                    MutableSpan<bool> vert_moved,
                                    ResampledUVs &resampled)
{
  if (resampled.failed_wedges.is_empty()) {
    return;
  }
  const Span<int> wedge_to_vert = ctx.wedges.wedge_to_vert;
  Array<bool> restore(ctx.mesh.verts_num, false);
  for (const int wedge : resampled.failed_wedges) {
    const int vert = wedge_to_vert[wedge];
    restore[vert] = true;
    if (ctx.use_symmetry && ctx.mirror_verts[vert] != -1) {
      restore[ctx.mirror_verts[vert]] = true;
    }
  }
  for (const int vert : restore.index_range()) {
    if (restore[vert]) {
      vert_positions[vert] = ctx.positions[vert];
      vert_moved[vert] = false;
    }
  }
  /* Other wedges of the same vertices were sampled at the moved position. */
  for (const int wedge : wedge_to_vert.index_range()) {
    if (restore[wedge_to_vert[wedge]]) {
      resampled.wedge_to_sample[wedge] = -1;
    }
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Joining Triangles
 *
 * Same rule as the classic decimation (`bm_decim_triangulate_end`): two triangles on both sides
 * of a surviving triangulation diagonal of an original face are joined again. A pair that has no
 * other join candidates must form a convex quad. Chains of joins rebuild n-gons.
 * \{ */

struct OutFaces {
  Vector<int> offsets;
  /** Wedge of every corner. */
  Vector<int> corner_wedges;
  /** Original face for the face attributes. */
  Vector<int> src_faces;
};

/** Edges that the triangulation of the original faces added, as vertex pairs. */
static Set<OrderedEdge> triangulation_diagonals(const Mesh &mesh)
{
  const OffsetIndices<int> faces = mesh.faces();
  const Span<int> corner_verts = mesh.corner_verts();
  const Span<int3> corner_tris = mesh.corner_tris();
  const Span<int> tri_faces = mesh.corner_tri_faces();
  Set<OrderedEdge> diagonals;
  for (const int tri_i : corner_tris.index_range()) {
    const IndexRange face = faces[tri_faces[tri_i]];
    const int3 &tri = corner_tris[tri_i];
    for (const int i : IndexRange(3)) {
      const int a = tri[i];
      const int b = tri[(i + 1) % 3];
      const bool is_face_edge = math::abs(a - b) == 1 || (math::min(a, b) == face.first() &&
                                                          math::max(a, b) == face.last());
      if (!is_face_edge) {
        diagonals.add({corner_verts[a], corner_verts[b]});
      }
    }
  }
  return diagonals;
}

/** Two triangles that may be joined across their shared edge. */
struct JoinCandidate {
  int tri_a;
  int tri_b;
  /** Positions in the triangles of the two vertices of the shared edge (low, high). */
  int2 edge_in_a;
  int2 edge_in_b;
};

static Vector<JoinCandidate> find_join_candidates(const Mesh &mesh,
                                                  const Span<int3> tris,
                                                  const Span<int> wedge_to_vert)
{
  const Set<OrderedEdge> diagonals = triangulation_diagonals(mesh);
  auto vert_of = [&](const int tri, const int i) { return wedge_to_vert[tris[tri][i]]; };

  /* Triangles on each output edge. */
  Map<OrderedEdge, int2> edge_tris;
  for (const int tri_i : tris.index_range()) {
    for (const int i : IndexRange(3)) {
      edge_tris.add_or_modify(
          {vert_of(tri_i, i), vert_of(tri_i, (i + 1) % 3)},
          [&](int2 *value) { *value = int2(tri_i, -1); },
          [&](int2 *value) {
            /* More than two triangles: never join. */
            (*value)[1] = (*value)[1] == -1 ? tri_i : -2;
          });
    }
  }

  auto index_in_tri = [&](const int tri, const int vert) {
    for (const int i : IndexRange(3)) {
      if (vert_of(tri, i) == vert) {
        return i;
      }
    }
    return -1;
  };
  Vector<JoinCandidate> candidates;
  for (const auto item : edge_tris.items()) {
    const int tri_a = item.value[0];
    const int tri_b = item.value[1];
    if (tri_b < 0 || !diagonals.contains(item.key)) {
      continue;
    }
    const int2 in_a(index_in_tri(tri_a, item.key.v_low), index_in_tri(tri_a, item.key.v_high));
    const int2 in_b(index_in_tri(tri_b, item.key.v_low), index_in_tri(tri_b, item.key.v_high));
    /* Same direction in both triangles means one of them is flipped. */
    if ((in_a[0] + 1) % 3 == in_a[1] && (in_b[0] + 1) % 3 == in_b[1]) {
      continue;
    }
    if ((in_a[1] + 1) % 3 == in_a[0] && (in_b[1] + 1) % 3 == in_b[0]) {
      continue;
    }
    /* The UVs must be continuous across the diagonal. */
    if (tris[tri_a][in_a[0]] != tris[tri_b][in_b[0]] ||
        tris[tri_a][in_a[1]] != tris[tri_b][in_b[1]])
    {
      continue;
    }
    candidates.append({tri_a, tri_b, in_a, in_b});
  }
  return candidates;
}

/**
 * The corners (wedges) of the polygon covered by a group of joined triangles, in order.
 * \return Nothing when the triangles do not form a disk.
 */
static std::optional<Vector<int>> group_boundary_loop(const Span<int> group,
                                                      const Span<int3> tris,
                                                      const Span<int> wedge_to_vert)
{
  auto vert_of = [&](const int tri, const int i) { return wedge_to_vert[tris[tri][i]]; };
  Set<int2> directed;
  for (const int t : group) {
    for (const int i : IndexRange(3)) {
      directed.add(int2(vert_of(t, i), vert_of(t, (i + 1) % 3)));
    }
  }
  /* Vertex -> (next vertex, wedge at the vertex) along the boundary. */
  Map<int, int2> next;
  for (const int t : group) {
    for (const int i : IndexRange(3)) {
      const int a = vert_of(t, i);
      const int b = vert_of(t, (i + 1) % 3);
      if (!directed.contains(int2(b, a)) && !next.add(a, int2(b, tris[t][i]))) {
        return std::nullopt;
      }
    }
  }
  if (next.is_empty()) {
    return std::nullopt;
  }
  Vector<int> loop_wedges;
  const int start = *next.keys().begin();
  int vert = start;
  do {
    const int2 *step = next.lookup_ptr(vert);
    if (step == nullptr || loop_wedges.size() > next.size()) {
      return std::nullopt;
    }
    loop_wedges.append((*step)[1]);
    vert = (*step)[0];
  } while (vert != start);
  /* A disk of N triangles has N + 2 corners, otherwise the group encloses a vertex and a single
   * polygon would lose its triangles. */
  if (loop_wedges.size() != next.size() || loop_wedges.size() != group.size() + 2) {
    return std::nullopt;
  }
  return loop_wedges;
}

static void add_kept_faces(const SimplifyContext &ctx, const Span<int> kept_faces, OutFaces &out)
{
  const OffsetIndices<int> faces = ctx.mesh.faces();
  for (const int face : kept_faces) {
    for (const int corner : faces[face]) {
      out.corner_wedges.append(ctx.wedges.corner_to_wedge[corner]);
    }
    out.offsets.append(out.corner_wedges.size());
    out.src_faces.append(face);
  }
}

static OutFaces join_triangles(const SimplifyContext &ctx,
                               const Span<int3> tris,
                               const Span<int> kept_faces,
                               const Span<float3> vert_positions)
{
  const Span<int> wedge_to_vert = ctx.wedges.wedge_to_vert;
  auto vert_of = [&](const int tri, const int i) { return wedge_to_vert[tris[tri][i]]; };

  OutFaces out;
  out.offsets.append(0);
  auto add_face = [&](const Span<int> corner_wedges) {
    out.corner_wedges.extend(corner_wedges);
    out.offsets.append(out.corner_wedges.size());
    out.src_faces.append(ctx.corner_to_face[ctx.wedges.wedge_to_corner[corner_wedges.first()]]);
  };
  if (ctx.params.triangulate) {
    for (const int3 &tri : tris) {
      add_face({tri[0], tri[1], tri[2]});
    }
    add_kept_faces(ctx, kept_faces, out);
    return out;
  }

  const Vector<JoinCandidate> candidates = find_join_candidates(ctx.mesh, tris, wedge_to_vert);
  Array<int> candidate_count(tris.size(), 0);
  for (const JoinCandidate &candidate : candidates) {
    candidate_count[candidate.tri_a]++;
    candidate_count[candidate.tri_b]++;
  }
  DisjointSet<int> groups(tris.size());
  for (const JoinCandidate &candidate : candidates) {
    if (candidate_count[candidate.tri_a] == 1 && candidate_count[candidate.tri_b] == 1) {
      const int2 in_a = candidate.edge_in_a;
      const int2 in_b = candidate.edge_in_b;
      /* Start the quad at the edge that leaves `tri_a` (winding of `tri_a`). */
      const bool low_first = (in_a[0] + 1) % 3 == in_a[1];
      const int first = vert_of(candidate.tri_a, low_first ? in_a[0] : in_a[1]);
      const int second = vert_of(candidate.tri_a, low_first ? in_a[1] : in_a[0]);
      const int other_a = vert_of(candidate.tri_a, 3 - in_a[0] - in_a[1]);
      const int other_b = vert_of(candidate.tri_b, 3 - in_b[0] - in_b[1]);
      if (!is_quad_convex_v3(vert_positions[first],
                             vert_positions[other_b],
                             vert_positions[second],
                             vert_positions[other_a]))
      {
        continue;
      }
    }
    groups.join(candidate.tri_a, candidate.tri_b);
  }

  Map<int, Vector<int>> members;
  for (const int tri_i : tris.index_range()) {
    members.lookup_or_add_default(groups.find_root(tri_i)).append(tri_i);
  }
  /* Keep the output order stable: visit groups in the order of their first triangle. */
  for (const int tri_i : tris.index_range()) {
    const Vector<int> &group = members.lookup(groups.find_root(tri_i));
    if (group.first() != tri_i) {
      continue;
    }
    const std::optional<Vector<int>> loop = group.size() == 1 ?
                                                std::nullopt :
                                                group_boundary_loop(group, tris, wedge_to_vert);
    if (loop) {
      add_face(*loop);
      continue;
    }
    for (const int t : group) {
      add_face({tris[t][0], tris[t][1], tris[t][2]});
    }
  }
  add_kept_faces(ctx, kept_faces, out);
  return out;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Result Mesh
 * \{ */

/** The decimated surface, before it is turned into a mesh. */
struct DecimatedSurface {
  /** Triangles as wedges, joined into the faces of #faces. */
  OutFaces faces;
  /** Positions of all original vertices, moved where #vert_moved is set. */
  Array<float3> vert_positions;
  Array<bool> vert_moved;
  ResampledUVs resampled;
};

static void gather_origindex(const CustomData &src,
                             const Span<int> src_indices,
                             CustomData &dst,
                             const int dst_size)
{
  if (!CustomData_has_layer(&src, CD_ORIGINDEX)) {
    return;
  }
  const int *src_data = static_cast<const int *>(CustomData_get_layer(&src, CD_ORIGINDEX));
  int *dst_data = static_cast<int *>(
      CustomData_add_layer(&dst, CD_ORIGINDEX, CD_CONSTRUCT, dst_size));
  for (const int i : src_indices.index_range()) {
    dst_data[i] = src_indices[i] == -1 ? ORIGINDEX_NONE : src_data[src_indices[i]];
  }
}

/**
 * The kept vertex that a removed vertex was most likely merged into: the closest one in the
 * nearest ring of face neighbors that has a kept vertex. The simplifier does not report its
 * collapses, but each one merges a vertex into a neighbor.
 *
 * \return -1 when no kept vertex is connected to \a vert through faces.
 */
static int find_collapse_target(const Mesh &mesh, const int vert, const Span<int> vert_src_to_dst)
{
  const OffsetIndices<int> faces = mesh.faces();
  const Span<int> corner_verts = mesh.corner_verts();
  const Span<float3> positions = mesh.vert_positions();
  const GroupedSpan<int> vert_to_face = mesh.vert_to_face_map();
  Set<int> visited = {vert};
  Vector<int> ring = {vert};
  while (!ring.is_empty()) {
    Vector<int> next_ring;
    for (const int ring_vert : ring) {
      for (const int face : vert_to_face[ring_vert]) {
        const int2 neighbors = bke::mesh::face_find_adjacent_verts(
            faces[face], corner_verts, ring_vert);
        for (const int i : IndexRange(2)) {
          if (visited.add(neighbors[i])) {
            next_ring.append(neighbors[i]);
          }
        }
      }
    }
    int best = -1;
    float best_dist_sq = FLT_MAX;
    for (const int neighbor : next_ring) {
      const float dist_sq = math::distance_squared(positions[neighbor], positions[vert]);
      if (vert_src_to_dst[neighbor] != -1 && dist_sq < best_dist_sq) {
        best = neighbor;
        best_dist_sq = dist_sq;
      }
    }
    if (best != -1) {
      return best;
    }
    ring = std::move(next_ring);
  }
  return -1;
}

/** Which original vertices and loose edges the result has. */
struct ResultVerts {
  Array<int> src_to_dst;
  Vector<int> dst_to_src;
  /** Loose edges as original vertices, and the original edge of each. */
  Vector<int2> loose_edges;
  Vector<int> loose_edge_src;
};

static ResultVerts map_result_verts(const SimplifyContext &ctx, const OutFaces &faces)
{
  const Mesh &mesh = ctx.mesh;
  const Span<int2> src_edges = mesh.edges();
  ResultVerts result;
  result.src_to_dst = Array<int>(mesh.verts_num, -1);
  auto use_vert = [&](const int vert) {
    if (result.src_to_dst[vert] == -1) {
      result.src_to_dst[vert] = result.dst_to_src.size();
      result.dst_to_src.append(vert);
    }
  };
  /* The vertices used by faces, plus all vertices that are not used by faces. */
  for (const int wedge : faces.corner_wedges) {
    use_vert(ctx.wedges.wedge_to_vert[wedge]);
  }
  mesh.verts_no_face().foreach_index([&](const int vert) { use_vert(vert); });

  /* Loose edges are kept. An end on a face vertex that was collapsed follows that collapse and
   * moves to the vertex it was merged into. Edges that shrink to a point or become a copy of
   * another loose edge are removed. */
  Set<OrderedEdge> loose_edges_added;
  mesh.loose_edges().foreach_index([&](const int edge) {
    int2 verts = src_edges[edge];
    for (const int i : IndexRange(2)) {
      if (result.src_to_dst[verts[i]] != -1) {
        continue;
      }
      const int target = find_collapse_target(mesh, verts[i], result.src_to_dst);
      if (target == -1) {
        use_vert(verts[i]);
      }
      else {
        verts[i] = target;
      }
    }
    if (verts[0] != verts[1] && loose_edges_added.add({verts[0], verts[1]})) {
      result.loose_edges.append(verts);
      result.loose_edge_src.append(edge);
    }
  });
  return result;
}

/**
 * Copy edge attributes from the original edge of each edge, edges without one get defaults.
 * Lines marked by #mark_attribute_names also give their value to new edges along them.
 */
static void copy_edge_attributes(const Mesh &mesh,
                                 const ResultVerts &verts,
                                 const Span<int> edge_src,
                                 const bke::AttributeFilter &attribute_filter,
                                 Mesh &result)
{
  bke::MutableAttributeAccessor dst_attributes = result.attributes_for_write();
  /* Edges of the result by their original vertices, only needed for marked lines. */
  std::optional<Map<OrderedEdge, int>> result_edge_map;
  mesh.attributes().foreach_attribute([&](const bke::AttributeIter &iter) {
    if (iter.domain != bke::AttrDomain::Edge || iter.data_type == bke::AttrType::String) {
      return;
    }
    if (iter.name == ".edge_verts" || attribute_filter.allow_skip(iter.name)) {
      return;
    }
    const GVArraySpan src(*iter.get());
    bke::GSpanAttributeWriter dst = dst_attributes.lookup_or_add_for_write_only_span(
        iter.name, bke::AttrDomain::Edge, iter.data_type);
    if (!dst) {
      return;
    }
    const CPPType &type = dst.span.type();
    threading::parallel_for(edge_src.index_range(), 4096, [&](const IndexRange range) {
      for (const int edge : range) {
        type.copy_assign(edge_src[edge] == -1 ? type.default_value() : src[edge_src[edge]],
                         dst.span[edge]);
      }
    });
    if (Span<StringRef>(mark_attribute_names).contains(iter.name)) {
      if (!result_edge_map) {
        const Span<int2> result_edges = result.edges();
        result_edge_map.emplace();
        result_edge_map->reserve(result_edges.size());
        for (const int edge : result_edges.index_range()) {
          result_edge_map->add(
              {verts.dst_to_src[result_edges[edge][0]], verts.dst_to_src[result_edges[edge][1]]},
              edge);
        }
      }
      copy_marks_along_lines(
          src, mesh.edges(), verts.src_to_dst, *result_edge_map, edge_src, dst.span);
    }
    dst.finish();
  });
}

static Mesh *build_result(const SimplifyContext &ctx,
                          const DecimatedSurface &surface,
                          const bke::AttributeFilter &attribute_filter)
{
  const Mesh &mesh = ctx.mesh;
  const Wedges &wedges = ctx.wedges;
  const OutFaces &faces = surface.faces;
  const bke::AttributeAccessor src_attributes = mesh.attributes();
  const ResultVerts verts = map_result_verts(ctx, faces);

  const int corners_num = faces.corner_wedges.size();
  Mesh *result = bke::mesh_new_no_attributes(
      verts.dst_to_src.size(), verts.loose_edges.size(), faces.src_faces.size(), corners_num);
  BKE_mesh_copy_parameters_for_eval(result, &mesh);
  bke::MutableAttributeAccessor dst_attributes = result->attributes_for_write();

  result->face_offsets_for_write().copy_from(faces.offsets);
  dst_attributes.add<int>(".corner_vert", bke::AttrDomain::Corner, bke::AttributeInitConstruct());
  MutableSpan<int> dst_corner_verts = result->corner_verts_for_write();
  Array<int> corner_src(corners_num);
  for (const int corner : IndexRange(corners_num)) {
    const int wedge = faces.corner_wedges[corner];
    dst_corner_verts[corner] = verts.src_to_dst[wedges.wedge_to_vert[wedge]];
    corner_src[corner] = wedges.wedge_to_corner[wedge];
  }
  dst_attributes.add<int2>(".edge_verts", bke::AttrDomain::Edge, bke::AttributeInitConstruct());
  MutableSpan<int2> dst_edges = result->edges_for_write();
  for (const int edge : verts.loose_edges.index_range()) {
    dst_edges[edge] = int2(verts.src_to_dst[verts.loose_edges[edge][0]],
                           verts.src_to_dst[verts.loose_edges[edge][1]]);
    BLI_assert(dst_edges[edge][0] != -1 && dst_edges[edge][1] != -1);
  }
  bke::mesh_calc_edges(*result, true, false);

  /* Points (vertex groups separately, they are not generic attributes). */
  Set<StringRef> vertex_group_names;
  for (const bDeformGroup &group : mesh.vertex_group_names) {
    vertex_group_names.add(group.name);
  }
  if (!vertex_group_names.is_empty() && !mesh.deform_verts().is_empty()) {
    bke::gather_deform_verts(
        mesh.deform_verts(), verts.dst_to_src.as_span(), result->deform_verts_for_write());
  }
  bke::gather_attributes(src_attributes,
                         bke::AttrDomain::Point,
                         bke::AttrDomain::Point,
                         bke::attribute_filter_with_skip_ref(attribute_filter, vertex_group_names),
                         verts.dst_to_src.as_span(),
                         dst_attributes);
  bke::gather_attributes(src_attributes,
                         bke::AttrDomain::Face,
                         bke::AttrDomain::Face,
                         attribute_filter,
                         faces.src_faces.as_span(),
                         dst_attributes);
  bke::gather_attributes(
      src_attributes,
      bke::AttrDomain::Corner,
      bke::AttrDomain::Corner,
      bke::attribute_filter_with_skip_ref(attribute_filter, {".corner_vert", ".corner_edge"}),
      corner_src.as_span(),
      dst_attributes);

  /* Edges: the original edge between the same vertices, if there is one. The loose edges stay
   * first (#mesh_calc_edges keeps existing edges), also when they moved. */
  const Span<int2> src_edges = mesh.edges();
  Map<OrderedEdge, int> src_edge_map;
  src_edge_map.reserve(src_edges.size());
  for (const int edge : src_edges.index_range()) {
    src_edge_map.add(src_edges[edge], edge);
  }
  const Span<int2> result_edges = result->edges();
  Array<int> edge_src(result_edges.size());
  threading::parallel_for(result_edges.index_range(), 4096, [&](const IndexRange range) {
    for (const int edge : range) {
      edge_src[edge] = src_edge_map.lookup_default(
          {verts.dst_to_src[result_edges[edge][0]], verts.dst_to_src[result_edges[edge][1]]}, -1);
    }
  });
  edge_src.as_mutable_span()
      .take_front(verts.loose_edge_src.size())
      .copy_from(verts.loose_edge_src);
  copy_edge_attributes(mesh, verts, edge_src, attribute_filter, *result);

  gather_origindex(mesh.vert_data, verts.dst_to_src, result->vert_data, result->verts_num);
  gather_origindex(mesh.edge_data, edge_src, result->edge_data, result->edges_num);
  gather_origindex(mesh.face_data, faces.src_faces, result->face_data, result->faces_num);

  /* Moved vertices and their resampled UVs. */
  MutableSpan<float3> dst_positions = result->vert_positions_for_write();
  for (const int vert : verts.dst_to_src.index_range()) {
    if (surface.vert_moved[verts.dst_to_src[vert]]) {
      dst_positions[vert] = surface.vert_positions[verts.dst_to_src[vert]];
    }
  }
  const ResampledUVs &resampled = surface.resampled;
  for (const int map_i : ctx.uv_names.index_range()) {
    bke::SpanAttributeWriter<float2> uv = dst_attributes.lookup_for_write_span<float2>(
        ctx.uv_names[map_i]);
    if (!uv) {
      continue;
    }
    for (const int corner : IndexRange(corners_num)) {
      const int sample = resampled.wedge_to_sample[faces.corner_wedges[corner]];
      if (sample != -1) {
        uv.span[corner] = resampled.uvs[map_i][sample];
      }
    }
    uv.finish();
  }
  result->tag_positions_changed();
  return result;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Main Function
 * \{ */

static Mesh *simplify(const Mesh &mesh,
                      const MeshSimplifyParams &params,
                      const bke::AttributeFilter &attribute_filter)
{
  SimplifyContext ctx{mesh, params};
  build_context(ctx, attribute_filter);

  const InputTriangles triangles = input_triangles(ctx);
  const SimplifierInput input = build_simplifier_input(ctx, triangles);
  SimplifierOutput output = simplify_triangles(ctx, input, triangles.target_num);

  DecimatedSurface surface;
  surface.vert_positions = ctx.positions;
  surface.vert_moved = Array<bool>(mesh.verts_num, false);
  if (!params.keep_vertex_positions) {
    apply_moved_positions(ctx, input, output, surface.vert_positions, surface.vert_moved);
  }
  Vector<int3> &tris = output.tris;
  if (ctx.use_symmetry) {
    mirror_half(ctx, tris, surface.vert_positions, surface.vert_moved);
  }
  tris.extend(triangles.fixed);
  surface.resampled = resample_moved_uvs(ctx, tris, surface.vert_positions, surface.vert_moved);
  restore_unsampled_verts(ctx, surface.vert_positions, surface.vert_moved, surface.resampled);
  surface.faces = join_triangles(ctx, tris, triangles.kept_faces, surface.vert_positions);
  return build_result(ctx, surface, attribute_filter);
}

/** \} */

#endif /* WITH_MESHOPTIMIZER */

std::optional<Mesh *> mesh_simplify(const Mesh &mesh,
                                    const MeshSimplifyParams &params,
                                    const bke::AttributeFilter &attribute_filter)
{
#ifdef WITH_MESHOPTIMIZER
  return simplify(mesh, params, attribute_filter);
#else
  UNUSED_VARS(mesh, params, attribute_filter);
  return std::nullopt;
#endif
}

}  // namespace blender::geometry
