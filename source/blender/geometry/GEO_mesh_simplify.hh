/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <optional>

#include "BLI_span.hh"

struct Mesh;
namespace blender::bke {
struct AttributeFilter;
}

namespace blender::geometry {

struct MeshSimplifyParams {
  /** Ratio of triangles to keep, in [0, 1]. */
  float ratio = 1.0f;
  /**
   * How much texture distortion counts compared to shape error when choosing collapses. UV seams
   * stay closed and the UVs at vertices stay exact for any value.
   */
  float uv_weight = 4.0f;
  /**
   * Keep every remaining vertex where it was. Otherwise vertices away from UV seams and borders
   * move to where they fit the original shape best, and their UVs are sampled from the original
   * surface at the new position.
   */
  bool keep_vertex_positions = false;
  /** Keep the triangles instead of joining them back into the faces they came from. */
  bool triangulate = false;
  /**
   * Keep seams, sharp edges, creases and bevel weights as continuous lines: they only collapse
   * along themselves. Without it, new edges along a line still get its value where the result
   * follows the line.
   */
  bool keep_marked_edges = false;
  /** Mirror the result of one half over this axis (0, 1, 2), or -1 for no symmetry. */
  int symmetry_axis = -1;
  /** Largest distance between a vertex and the mirror image of its counterpart. */
  float symmetry_eps = 0.00002f;
  /**
   * Optional weight per vertex in [0, 1]. Vertices with a lower weight are collapsed later, zero
   * means the vertex and its neighbors are not collapsed at all.
   */
  Span<float> vertex_weights;
  /** Strength of #vertex_weights, zero ignores them. */
  float vertex_weight_factor = 1.0f;
  /**
   * Optional selection per face. Faces that are not selected are kept as they are (also when
   * #triangulate is set), and the vertices they share with selected faces stay in place.
   * #ratio applies to the triangles of the selected faces. Empty means all faces.
   */
  Span<bool> face_selection;
};

/**
 * Reduce the number of triangles of a mesh with edge collapses that keep the texture in place:
 * every vertex of the result has the UVs of the original surface at its position, so UV seams
 * cannot open and texture lines are only bent by the larger triangles.
 *
 * Point, corner and face attributes are copied from the original elements. Edge attributes are
 * copied for edges that existed in the original mesh, other edges get default values.
 * Loose edges and vertices are kept unchanged.
 *
 * \return The new mesh, or nothing when Blender was built without the meshoptimizer library.
 */
std::optional<Mesh *> mesh_simplify(const Mesh &mesh,
                                    const MeshSimplifyParams &params,
                                    const bke::AttributeFilter &attribute_filter);

}  // namespace blender::geometry
