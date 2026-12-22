/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Texture filtering at UV island borders reads pixels outside the island. To avoid visible seams
 * these margin pixels are painted along with the surface. Each one is assigned to the closest UV
 * border edge, and maps to the surface of the triangle on the other side of the seam. Where there
 * is no such triangle, it maps to the closest point on the edge.
 */

#pragma once

#include "BLI_array.hh"
#include "BLI_map.hh"
#include "BLI_math_matrix_types.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_offset_indices.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

namespace blender::bke::pbvh::pixels {

/** Mesh data needed to map pixels to the surface. */
struct MeshData {
  OffsetIndices<int> faces;
  Span<int3> corner_tris;
  Span<int> corner_tri_faces;
  Span<int> corner_verts;
  Span<int> corner_edges;
  Span<int2> edges;
  Span<float2> uv_map;
  Span<float3> vert_positions;
};

/** Compute affine map from image pixel coordinate to object space position. */
float3x3 calc_pixel_to_position_map(
    const MeshData &mesh_data, int tri, const float2 uvs[3], float inv_w, float inv_h);

/** Edge of a triangle on the border of a UV island, or where the UV map folds over. */
struct BorderEdge {
  int tri;
  /** Index of the edge in the triangle. */
  int tri_edge;
  /** Border edge of the neighboring triangle that shares the mesh edge, or -1. */
  int neighbor = -1;
};

/** Border edges, in order of triangles. */
struct BorderEdges {
  Array<BorderEdge> edges;
  /** Offsets into #edges for each triangle. */
  Array<int> tri_offsets;
  /** Index of the UV island each face is part of. */
  Array<int> face_islands;

  IndexRange edges_of_tri(const int tri) const
  {
    return IndexRange::from_begin_end(tri_offsets[tri], tri_offsets[tri + 1]);
  }
};

/** Part of a border edge that a margin pixel maps to. */
enum class EdgeRegion : uint8_t {
  Start,
  Middle,
  End,
  /** Not on the edge, but continuing over it onto the neighboring triangle. */
  Neighbor,
};

/** Sequential margin pixels assigned to the same part of a border edge. */
struct MarginRow {
  int border_edge;
  EdgeRegion region;
  ushort2 start_image_coordinate;
  ushort num_pixels;
};

/** Margin pixels in one image UDIM tile. */
struct TileMargin {
  float2 udim_offset;
  int2 resolution;
  /** Sorted by border edge and region. */
  Vector<MarginRow> rows;
  /** Offsets into #rows for each border edge. */
  Array<int> edge_offsets;
  /** Map from pixel to position for border edges with rows in #EdgeRegion::Neighbor. */
  Map<int, float3x3> neighbor_maps;

  Span<MarginRow> rows_of_edge(const int border_edge) const
  {
    return rows.as_span().slice(
        IndexRange::from_begin_end(edge_offsets[border_edge], edge_offsets[border_edge + 1]));
  }

  /** Affine map from image pixel coordinate to object space position, for rows of an edge. */
  float3x3 pixel_to_position(const MeshData &mesh_data,
                             const BorderEdges &border_edges,
                             int border_edge,
                             EdgeRegion region) const;
};

BorderEdges find_border_edges(const MeshData &mesh_data);

/**
 * Find margin pixels up to a distance of \a margin pixels from UV islands.
 * \param tile: Must have the offset and resolution set, the rest is filled in.
 */
void find_tile_margin(const MeshData &mesh_data,
                      const BorderEdges &border_edges,
                      float margin,
                      TileMargin &tile);

}  // namespace blender::bke::pbvh::pixels
