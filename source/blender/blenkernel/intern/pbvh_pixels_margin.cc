/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include "pbvh_pixels_margin.hh"

#include "BKE_mesh.hh"
#include "BKE_mesh_mapping.hh"

#include "BLI_atomic_disjoint_set.hh"
#include "BLI_function_ref.hh"
#include "BLI_math_vector.hh"
#include "BLI_sort.hh"
#include "BLI_task.hh"

#include "PRF_profile.hh"

#include "pbvh_pixels_rasterize.hh"

#include <algorithm>
#include <cmath>
#include <optional>
#include <tuple>

namespace blender::bke::pbvh::pixels {

/* Border edges shorter than this in pixel units are handled as a point, for
 * numerical stability. */
constexpr float BORDER_EDGE_MIN_LENGTH = 0.1f;

/** The corner in face whose outgoing edge is edge_i. */
static int face_corner_of_edge(const MeshData &mesh_data, const int face, const int edge_i)
{
  for (const int corner : mesh_data.faces[face]) {
    if (mesh_data.corner_edges[corner] == edge_i) {
      return corner;
    }
  }
  return -1;
}

static bool faces_have_shared_uv_edge(const MeshData &mesh_data,
                                      const int face_0,
                                      const int face_1,
                                      const int edge_i)
{
  const int c0 = face_corner_of_edge(mesh_data, face_0, edge_i);
  const int c1 = face_corner_of_edge(mesh_data, face_1, edge_i);
  if (c0 == -1 || c1 == -1) {
    return false;
  }
  const int c0_next = mesh::face_corner_next(mesh_data.faces[face_0], c0);
  const int c1_next = mesh::face_corner_next(mesh_data.faces[face_1], c1);

  const Span<float2> uv_map = mesh_data.uv_map;
  if (mesh_data.corner_verts[c0] == mesh_data.corner_verts[c1]) {
    return uv_map[c0] == uv_map[c1] && uv_map[c0_next] == uv_map[c1_next];
  }
  return uv_map[c0] == uv_map[c1_next] && uv_map[c0_next] == uv_map[c1];
}

/** Check if the UV map is folded over at an edge with shared UVs, so that they overlap. */
static bool is_uv_fold(const MeshData &mesh_data,
                       const int face_0,
                       const int face_1,
                       const int edge_i)
{
  const int2 edge = mesh_data.edges[edge_i];

  const auto calc_side = [&](const int face) {
    for (const int tri : mesh::face_triangles_range(mesh_data.faces, face)) {
      const int3 &corner_tri = mesh_data.corner_tris[tri];
      const int3 real_edges = mesh::corner_tri_get_real_edges(
          mesh_data.edges, mesh_data.corner_verts, mesh_data.corner_edges, corner_tri);
      for (const int i : IndexRange(3)) {
        if (real_edges[i] != edge_i) {
          continue;
        }
        const int corner = corner_tri[i];
        const float2 a = mesh_data.uv_map[corner];
        const float2 b = mesh_data.uv_map[corner_tri[(i + 1) % 3]];
        const float2 c = mesh_data.uv_map[corner_tri[(i + 2) % 3]];
        const float side = math::cross(b - a, c - a);
        return mesh_data.corner_verts[corner] == edge[0] ? side : -side;
      }
    }
    return 0.0f;
  };

  const float side_0 = calc_side(face_0);
  const float side_1 = calc_side(face_1);
  return (side_0 > 0.0f && side_1 > 0.0f) || (side_0 < 0.0f && side_1 < 0.0f);
}

BorderEdges find_border_edges(const MeshData &mesh_data)
{
  PRF_scope(ProfileCategory::Editor);

  Array<int> edge_to_face_offsets;
  Array<int> edge_to_face_indices;
  const GroupedSpan<int> edge_to_face_map = mesh::build_edge_to_face_map(mesh_data.faces,
                                                                         mesh_data.corner_edges,
                                                                         mesh_data.edges.size(),
                                                                         edge_to_face_offsets,
                                                                         edge_to_face_indices);

  Array<bool> is_border(mesh_data.edges.size());
  threading::parallel_for(is_border.index_range(), 1024, [&](const IndexRange range) {
    for (const int edge : range) {
      const Span<int> faces = edge_to_face_map[edge];
      is_border[edge] = !(faces.size() == 2 &&
                          faces_have_shared_uv_edge(mesh_data, faces[0], faces[1], edge) &&
                          !is_uv_fold(mesh_data, faces[0], faces[1], edge));
    }
  });

  AtomicDisjointSet islands(mesh_data.faces.size());
  threading::parallel_for(is_border.index_range(), 1024, [&](const IndexRange range) {
    for (const int edge : range) {
      if (!is_border[edge]) {
        const Span<int> faces = edge_to_face_map[edge];
        islands.join(faces[0], faces[1]);
      }
    }
  });

  const auto foreach_border_edge = [&](const int tri, const auto &fn) {
    const int3 real_edges = mesh::corner_tri_get_real_edges(mesh_data.edges,
                                                            mesh_data.corner_verts,
                                                            mesh_data.corner_edges,
                                                            mesh_data.corner_tris[tri]);
    for (const int i : IndexRange(3)) {
      /* Edges inside a face are -1. */
      if (real_edges[i] != -1 && is_border[real_edges[i]]) {
        fn(i, real_edges[i]);
      }
    }
  };

  BorderEdges result;
  result.face_islands.reinitialize(mesh_data.faces.size());
  islands.calc_reduced_ids(result.face_islands);

  const IndexRange tris = mesh_data.corner_tris.index_range();
  result.tri_offsets = Array<int>(tris.size() + 1, 0);
  threading::parallel_for(tris, 2048, [&](const IndexRange range) {
    for (const int tri : range) {
      foreach_border_edge(tri, [&](const int /*tri_edge*/, const int /*mesh_edge*/) {
        result.tri_offsets[tri]++;
      });
    }
  });
  const OffsetIndices<int> offsets = offset_indices::accumulate_counts_to_offsets(
      result.tri_offsets);

  result.edges.reinitialize(offsets.total_size());
  Array<int> mesh_edges(offsets.total_size());
  threading::parallel_for(tris, 2048, [&](const IndexRange range) {
    for (const int tri : range) {
      int index = offsets[tri].start();
      foreach_border_edge(tri, [&](const int tri_edge, const int mesh_edge) {
        mesh_edges[index] = mesh_edge;
        result.edges[index++] = {tri, tri_edge};
      });
    }
  });

  /* Link border edges on both sides of a seam. */
  Array<int> other_side(mesh_data.edges.size(), -1);
  for (const int i : result.edges.index_range()) {
    const int mesh_edge = mesh_edges[i];
    if (edge_to_face_map[mesh_edge].size() != 2) {
      continue;
    }
    const int other = other_side[mesh_edge];
    if (other == -1) {
      other_side[mesh_edge] = i;
      continue;
    }
    result.edges[i].neighbor = other;
    result.edges[other].neighbor = i;
  }
  return result;
}

/** Range of pixels with their center possibly between min and max, clamped to the image. */
static IndexRange pixel_range(const float min, const float max, const int size)
{
  const float start = std::floor(std::max(0.0f, min));
  const float end = std::ceil(std::min(float(size), max));
  return start < end ? IndexRange::from_begin_end(int(start), int(end)) : IndexRange();
}

/** Border edge in pixel space of an image tile. */
struct PixelEdge {
  float2 start;
  float2 end;

  PixelEdge(const MeshData &mesh_data,
            const BorderEdge &border_edge,
            const float2 &udim_offset,
            const int2 &resolution)
  {
    const int3 &corner_tri = mesh_data.corner_tris[border_edge.tri];
    const float2 scale(resolution);
    start = (mesh_data.uv_map[corner_tri[border_edge.tri_edge]] - udim_offset) * scale;
    end = (mesh_data.uv_map[corner_tri[(border_edge.tri_edge + 1) % 3]] - udim_offset) * scale;
  }

  EdgeRegion closest_region(const float2 &point) const
  {
    const float2 direction = end - start;
    const float length_sq = math::length_squared(direction);
    const float projection = math::dot(point - start, direction);
    if (projection <= 0.0f || length_sq < math::square(BORDER_EDGE_MIN_LENGTH)) {
      return EdgeRegion::Start;
    }
    return projection >= length_sq ? EdgeRegion::End : EdgeRegion::Middle;
  }

  /** Rows that can have pixels within a distance of the edge. */
  IndexRange rows_within_distance(const float distance, const int2 &resolution) const
  {
    return pixel_range(
        std::min(start.y, end.y) - distance, std::max(start.y, end.y) + distance, resolution.y);
  }

  /**
   * Range that includes all pixels within a distance of the edge, for the given rows. This only
   * considers the part of the edge close to the rows, as the bounds of long diagonal edges can
   * cover much of the image.
   */
  IndexRange columns_within_distance(const IndexRange rows,
                                     const float distance,
                                     const int2 &resolution) const
  {
    const float2 delta = end - start;
    float x_min = std::min(start.x, end.x);
    float x_max = std::max(start.x, end.x);
    if (std::abs(delta.y) > 1.0f) {
      const float slope = delta.x / delta.y;
      const float y_center = float(rows.start()) + 0.5f * float(rows.size());
      const float y_extent = 0.5f * float(rows.size() - 1) + distance;
      const float x_center = start.x + (y_center - start.y) * slope;
      const float x_extent = std::abs(slope) * y_extent;
      x_min = std::max(x_min, x_center - x_extent);
      x_max = std::min(x_max, x_center + x_extent);
    }
    return pixel_range(x_min - distance, x_max + distance, resolution.x);
  }

  float distance_squared(const float2 &point) const
  {
    switch (this->closest_region(point)) {
      case EdgeRegion::Start:
        return math::distance_squared(point, start);
      case EdgeRegion::End:
        return math::distance_squared(point, end);
      case EdgeRegion::Middle:
      case EdgeRegion::Neighbor:
        break;
    }
    const float2 direction = end - start;
    return math::square(math::cross(direction, point - start)) / math::length_squared(direction);
  }
};

/** Compute affine map from image pixel coordinate to the closest position on a border edge. */
static float3x3 calc_margin_pixel_to_position_map(const MeshData &mesh_data,
                                                  const BorderEdge &border_edge,
                                                  const EdgeRegion region,
                                                  const PixelEdge &pixel_edge)
{
  const int3 &corner_tri = mesh_data.corner_tris[border_edge.tri];
  const float3 start =
      mesh_data.vert_positions[mesh_data.corner_verts[corner_tri[border_edge.tri_edge]]];
  const float3 end =
      mesh_data.vert_positions[mesh_data.corner_verts[corner_tri[(border_edge.tri_edge + 1) % 3]]];

  if (region != EdgeRegion::Middle) {
    return float3x3(float3(0.0f), float3(0.0f), region == EdgeRegion::Start ? start : end);
  }

  /* Project the pixel center on the edge. */
  const float2 direction = pixel_edge.end - pixel_edge.start;
  const float2 factor = direction / math::length_squared(direction);
  const float3 delta = end - start;
  return float3x3(delta * factor.x,
                  delta * factor.y,
                  start + delta * math::dot(float2(0.5f) - pixel_edge.start, factor));
}

float3x3 TileMargin::pixel_to_position(const MeshData &mesh_data,
                                       const BorderEdges &border_edges,
                                       const int border_edge,
                                       const EdgeRegion region) const
{
  if (region == EdgeRegion::Neighbor) {
    return neighbor_maps.lookup(border_edge);
  }
  const BorderEdge &edge = border_edges.edges[border_edge];
  return calc_margin_pixel_to_position_map(
      mesh_data, edge, region, PixelEdge(mesh_data, edge, udim_offset, resolution));
}

/** Radius in pixels used by #fit_pixel_to_position_map. */
constexpr float FIT_RADIUS = 2.5f;
/** Border edges longer than this in pixels are not represented well by a single fit. */
constexpr float FIT_MAX_EDGE_LENGTH = 16.0f;

/**
 * Fit an affine map from pixel coordinate to position, to the pixels around the center of a border
 * edge. It averages the UV map of many triangles, for when the mesh is dense  a single one is too
 * small.
 *
 * \param get_position: Position at a pixel, or nullopt if it is not covered by the UV island.
 */
static std::optional<float3x3> fit_pixel_to_position_map(
    const PixelEdge &pixel_edge,
    const float3 &edge_center,
    const FunctionRef<std::optional<float3>(int2)> get_position)
{
  const float2 pixel_center = math::midpoint(pixel_edge.start, pixel_edge.end);
  const int2 min(math::floor(pixel_center - FIT_RADIUS));
  const int2 max(math::ceil(pixel_center + FIT_RADIUS));

  /* Linear least squares, with the map fixed to go through the center of the edge. */
  float xx = 0.0f;
  float xy = 0.0f;
  float yy = 0.0f;
  float3 x_position(0.0f);
  float3 y_position(0.0f);
  for (int y = min.y; y <= max.y; y++) {
    for (int x = min.x; x <= max.x; x++) {
      const float2 offset = float2(x, y) + 0.5f - pixel_center;
      if (math::length_squared(offset) > math::square(FIT_RADIUS)) {
        continue;
      }
      const std::optional<float3> position = get_position(int2(x, y));
      if (!position) {
        continue;
      }
      xx += offset.x * offset.x;
      xy += offset.x * offset.y;
      yy += offset.y * offset.y;
      x_position += (*position - edge_center) * offset.x;
      y_position += (*position - edge_center) * offset.y;
    }
  }

  /* Pixels must be spread out in two directions, unlike for example a very thin island. */
  const float det = xx * yy - xy * xy;
  if (xx + yy < 1.0f || det < 0.0125f * math::square(xx + yy)) {
    return std::nullopt;
  }

  const float3 delta_x = (x_position * yy - y_position * xy) / det;
  const float3 delta_y = (y_position * xx - x_position * xy) / det;
  const float2 origin = 0.5f - pixel_center;
  return float3x3(delta_x, delta_y, edge_center + delta_x * origin.x + delta_y * origin.y);
}

/**
 * Continuation of the UV map of a triangle over a border edge, onto the plane of the neighboring
 * triangle. As if the neighbor was part of the same UV island.
 *
 * With this, texture filtering on both sides of a seam averages to nearly the same position.
 */
struct NeighborMap {
  bool is_valid = false;
  float3x3 pixel_to_position;

 private:
  /** Affine map from pixel coordinate to distance from the edge, away from the triangle. */
  float3 pixel_to_distance_;

 public:
  NeighborMap() = default;
  NeighborMap(const MeshData &mesh_data,
              const BorderEdges &border_edges,
              const BorderEdge &border_edge,
              const float2 &udim_offset,
              const int2 &resolution,
              const FunctionRef<std::optional<float3>(int2)> get_position)
  {
    if (border_edge.neighbor == -1) {
      return;
    }
    const auto vert_position = [&](const BorderEdge &edge, const int i) {
      const int3 &corner_tri = mesh_data.corner_tris[edge.tri];
      return mesh_data.vert_positions[mesh_data.corner_verts[corner_tri[(edge.tri_edge + i) % 3]]];
    };
    const float3 start = vert_position(border_edge, 0);
    const float3 end = vert_position(border_edge, 1);
    float length;
    const float3 along = math::normalize_and_get_length(end - start, length);

    /* Directions perpendicular to the edge, out of the triangle and into the neighbor. */
    const auto perpendicular = [&](const float3 &v) { return v - along * math::dot(v, along); };
    float height;
    float neighbor_height;
    const float3 out = math::normalize_and_get_length(
        -perpendicular(vert_position(border_edge, 2) - start), height);
    const float3 into = math::normalize_and_get_length(
        perpendicular(vert_position(border_edges.edges[border_edge.neighbor], 2) - start),
        neighbor_height);
    if (length == 0.0f || height == 0.0f || neighbor_height == 0.0f) {
      return;
    }

    const int3 &corner_tri = mesh_data.corner_tris[border_edge.tri];
    float2 uvs[3];
    for (const int i : IndexRange(3)) {
      uvs[i] = mesh_data.uv_map[corner_tri[i]] - udim_offset;
    }

    const PixelEdge pixel_edge(mesh_data, border_edge, udim_offset, resolution);
    const float2 pixel_direction = pixel_edge.end - pixel_edge.start;
    const float2 pixel_opposite = uvs[(border_edge.tri_edge + 2) % 3] * float2(resolution);
    const float pixel_length = math::length(pixel_direction);
    const float pixel_height = math::safe_divide(
        std::abs(math::cross(pixel_direction, pixel_opposite - pixel_edge.start)), pixel_length);

    float3x3 map;
    if (pixel_length >= 1.0f && pixel_height >= 1.0f) {
      map = calc_pixel_to_position_map(
          mesh_data, border_edge.tri, uvs, 1.0f / resolution.x, 1.0f / resolution.y);
      pixel_to_distance_ = float3(
          math::dot(map[0], out), math::dot(map[1], out), math::dot(map[2] - start, out));
    }
    else {
      /* The UV map of triangles smaller than a pixel is too noisy to continue. */
      if (!(pixel_length <= FIT_MAX_EDGE_LENGTH)) {
        return;
      }
      const std::optional<float3x3> fit = fit_pixel_to_position_map(
          pixel_edge, math::midpoint(start, end), get_position);
      if (!fit) {
        return;
      }
      map = *fit;
      /* The direction of the edge is just as noisy, so use this for all pixels. */
      pixel_to_distance_ = float3(0.0f);
    }

    /* Unfold around the edge. */
    const auto unfold = [&](const float3 &v) {
      return along * math::dot(v, along) + into * math::dot(v, out);
    };
    pixel_to_position = float3x3(unfold(map[0]), unfold(map[1]), start + unfold(map[2] - start));
    is_valid = true;
  }

  /** Test if a pixel is on the other side of the edge. */
  bool contains(const int2 &pixel) const
  {
    return is_valid &&
           math::dot(pixel_to_distance_, float3(float(pixel.x), float(pixel.y), 1.0f)) >= 0.0f;
  }
};

void find_tile_margin(const MeshData &mesh_data,
                      const BorderEdges &border_edges,
                      const float margin,
                      TileMargin &tile)
{
  PRF_scope(ProfileCategory::Editor);

  const int2 resolution = tile.resolution;
  const IndexRange image_rows(resolution.y);
  const int64_t pixels_num = int64_t(resolution.x) * resolution.y;

  /* Distance from an edge where pixels are directly tested, others are found by propagation. This
   * must be at least sqrt(2) to reach the pixels next to those covered by triangles. */
  constexpr float seed_distance = 1.5f;

  const auto get_pixel_edge = [&](const int edge) {
    return PixelEdge(mesh_data, border_edges.edges[edge], tile.udim_offset, resolution);
  };
  const auto pixel_index = [&](const int x, const int y) { return int64_t(y) * resolution.x + x; };

  /* Find pixels covered by triangles, these are not part of the margin. */
  Array<int> covering_tri(pixels_num, -1);
  for (const int tri : mesh_data.corner_tris.index_range()) {
    const int3 &corner_tri = mesh_data.corner_tris[tri];
    const TriRasterizer rasterizer(mesh_data.uv_map[corner_tri[0]] - tile.udim_offset,
                                   mesh_data.uv_map[corner_tri[1]] - tile.udim_offset,
                                   mesh_data.uv_map[corner_tri[2]] - tile.udim_offset,
                                   resolution);
    const Bounds<int2> bounds = rasterizer.bounds;
    for (int y = bounds.min.y; y < bounds.max.y; y++) {
      for (int x = bounds.min.x; x < bounds.max.x; x++) {
        if (rasterizer.inside(x, y)) {
          covering_tri[pixel_index(x, y)] = tri;
        }
      }
    }
  }

  Array<float> closest_distance_sq(pixels_num);
  Array<int> closest_edge(pixels_num);
  closest_distance_sq.fill(math::square(margin));
  closest_edge.fill(-1);

  Vector<int2> pixels;
  Vector<int2> next_pixels;

  const auto test_edge = [&](const int edge,
                             const PixelEdge &pixel_edge,
                             const int2 pixel,
                             Vector<int2> &r_changed_pixels) {
    const int64_t index = pixel_index(pixel.x, pixel.y);
    if (covering_tri[index] != -1) {
      return;
    }
    const float distance_sq = pixel_edge.distance_squared(float2(pixel) + 0.5f);
    if (distance_sq < closest_distance_sq[index]) {
      closest_distance_sq[index] = distance_sq;
      closest_edge[index] = edge;
      r_changed_pixels.append(pixel);
    }
  };

  /* Find the closest edge for pixels right next to edges. */
  for (const int edge : border_edges.edges.index_range()) {
    const PixelEdge pixel_edge = get_pixel_edge(edge);
    for (const int y : pixel_edge.rows_within_distance(seed_distance, resolution)) {
      for (const int x :
           pixel_edge.columns_within_distance(IndexRange(y, 1), seed_distance, resolution))
      {
        test_edge(edge, pixel_edge, int2(x, y), pixels);
      }
    }
  }

  /* Propagate the closest edge to neighboring pixels, until reaching the margin distance or
   * pixels that are closer to another edge. Compared to testing all pixels in the margin of
   * each edge, this is efficient for dense UV maps with many edges per pixel. */
  while (!pixels.is_empty()) {
    next_pixels.clear();
    for (const int2 &pixel : pixels) {
      const int edge = closest_edge[pixel_index(pixel.x, pixel.y)];
      const PixelEdge pixel_edge = get_pixel_edge(edge);
      for (int y = std::max(pixel.y - 1, 0); y < std::min(pixel.y + 2, resolution.y); y++) {
        for (int x = std::max(pixel.x - 1, 0); x < std::min(pixel.x + 2, resolution.x); x++) {
          if (closest_edge[pixel_index(x, y)] != edge) {
            test_edge(edge, pixel_edge, int2(x, y), next_pixels);
          }
        }
      }
    }
    std::swap(pixels, next_pixels);
  }

  const auto get_island = [&](const int tri) {
    return border_edges.face_islands[mesh_data.corner_tri_faces[tri]];
  };
  const auto get_island_position = [&](const int island,
                                       const int2 pixel) -> std::optional<float3> {
    if (!IndexRange(resolution.x).contains(pixel.x) || !image_rows.contains(pixel.y)) {
      return std::nullopt;
    }
    const int tri = covering_tri[pixel_index(pixel.x, pixel.y)];
    if (tri == -1 || get_island(tri) != island) {
      return std::nullopt;
    }
    const int3 &corner_tri = mesh_data.corner_tris[tri];
    const float2 uvs[3] = {mesh_data.uv_map[corner_tri[0]] - tile.udim_offset,
                           mesh_data.uv_map[corner_tri[1]] - tile.udim_offset,
                           mesh_data.uv_map[corner_tri[2]] - tile.udim_offset};
    return calc_pixel_to_position_map(
               mesh_data, tri, uvs, 1.0f / resolution.x, 1.0f / resolution.y) *
           float3(float(pixel.x), float(pixel.y), 1.0f);
  };

  /* Gather rows of pixels. */
  Vector<MarginRow> &rows = tile.rows;
  NeighborMap neighbor_map;
  int neighbor_map_edge = -1;
  for (const int y : image_rows) {
    bool extend_row = false;
    for (const int x : IndexRange(resolution.x)) {
      const int edge = closest_edge[pixel_index(x, y)];
      if (edge == -1) {
        extend_row = false;
        continue;
      }
      if (edge != neighbor_map_edge) {
        neighbor_map_edge = edge;
        const BorderEdge &border_edge = border_edges.edges[edge];
        const int island = get_island(border_edge.tri);
        neighbor_map = NeighborMap(
            mesh_data,
            border_edges,
            border_edge,
            tile.udim_offset,
            resolution,
            [&](const int2 pixel) { return get_island_position(island, pixel); });
      }
      const EdgeRegion region = neighbor_map.contains(int2(x, y)) ?
                                    EdgeRegion::Neighbor :
                                    get_pixel_edge(edge).closest_region(
                                        float2(float(x) + 0.5f, float(y) + 0.5f));
      if (extend_row && rows.last().border_edge == edge && rows.last().region == region) {
        rows.last().num_pixels++;
        continue;
      }
      if (region == EdgeRegion::Neighbor) {
        tile.neighbor_maps.add(edge, neighbor_map.pixel_to_position);
      }
      rows.append({edge, region, ushort2(x, y), 1});
      extend_row = true;
    }
  }

  /* Group rows by edge. */
  parallel_sort(tile.rows.begin(), tile.rows.end(), [](const MarginRow &a, const MarginRow &b) {
    return std::tie(
               a.border_edge, a.region, a.start_image_coordinate.y, a.start_image_coordinate.x) <
           std::tie(
               b.border_edge, b.region, b.start_image_coordinate.y, b.start_image_coordinate.x);
  });
  tile.edge_offsets = Array<int>(border_edges.edges.size() + 1, 0);
  for (const MarginRow &row : tile.rows) {
    tile.edge_offsets[row.border_edge]++;
  }
  offset_indices::accumulate_counts_to_offsets(tile.edge_offsets);
}

}  // namespace blender::bke::pbvh::pixels
