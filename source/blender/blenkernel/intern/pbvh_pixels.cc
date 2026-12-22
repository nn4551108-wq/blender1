/* SPDX-FileCopyrightText: 2022 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <fmt/format.h>

#include "BKE_attribute.hh"
#include "BKE_customdata.hh"
#include "BKE_mesh.hh"
#include "BKE_paint_bvh.hh"
#include "BKE_paint_bvh_pixels.hh"

#include "DNA_image_types.h"
#include "DNA_object_types.h"

#include "BLI_array_utils.hh"
#include "BLI_bit_vector.hh"
#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_matrix_types.hh"
#include "BLI_math_vector.hh"
#include "BLI_offset_indices.hh"
#include "BLI_task.hh"

#include "BKE_image_wrappers.hh"
#include "BKE_paint.hh"

#include "IMB_partial_update.hh"

#include "PRF_profile.hh"

#include "pbvh_intern.hh"
#include "pbvh_pixels_margin.hh"
#include "pbvh_pixels_rasterize.hh"

#include <algorithm>
#include <limits>
#include <optional>

namespace blender {

namespace bke::pbvh::pixels {

float3x3 calc_pixel_to_position_map(const MeshData &mesh_data,
                                    const int tri,
                                    const float2 uvs[3],
                                    const float inv_w,
                                    const float inv_h)
{
  const int3 &corner_tri = mesh_data.corner_tris[tri];
  const float3 v0 = mesh_data.vert_positions[mesh_data.corner_verts[corner_tri[0]]];
  const float3 v1 = mesh_data.vert_positions[mesh_data.corner_verts[corner_tri[1]]];
  const float3 v2 = mesh_data.vert_positions[mesh_data.corner_verts[corner_tri[2]]];

  /* Solve for coefficient so that:
   * P = pixel_to_position * (pixel_x, pixel_y, 1) */
  const float3 e0 = v0 - v2;
  const float3 e1 = v1 - v2;
  const float2 a = uvs[0] - uvs[2];
  const float2 b = uvs[1] - uvs[2];
  const float det = a.x * b.y - a.y * b.x;
  if (det == 0.0f) {
    /* Degenerate UV triangle. */
    return float3x3(float3(0.0f), float3(0.0f), v2);
  }

  const float3 dP_du = (b.y * e0 - a.y * e1) / det;
  const float3 dP_dv = (a.x * e1 - b.x * e0) / det;

  /* Per-pixel steps, and the position at pixel (0, 0), i.e. uv (0.5 / w, 0.5 / h). */
  const float3 delta_x = dP_du * inv_w;
  const float3 delta_y = dP_dv * inv_h;
  const float3 start_position = dP_du * (0.5f * inv_w - uvs[2].x) +
                                dP_dv * (0.5f * inv_h - uvs[2].y) + v2;

  return float3x3(delta_x, delta_y, start_position);
}

/**
 * During debugging this check could be enabled.
 * It will write to each image pixel that is covered by the Tree.
 */
constexpr bool USE_WATERTIGHT_CHECK = false;

/** A pixel row with its image coordinate. Used while building before it is packed into runs. */
struct BuildPixelRow {
  ushort2 start_image_coordinate;
  ushort num_pixels;
  ushort uv_primitive_index;
};

static void extract_barycentric_pixels(Vector<BuildPixelRow> &build_rows,
                                       const int2 resolution,
                                       const int uv_primitive_index,
                                       const float2 uvs[3])
{
  const TriRasterizer rasterizer(uvs[0], uvs[1], uvs[2], resolution);
  const Bounds<int2> bounds = rasterizer.bounds;

  for (int y = bounds.min.y; y < bounds.max.y; y++) {
    int x_start = bounds.min.x;
    while (x_start < bounds.max.x && !rasterizer.inside(x_start, y)) {
      x_start++;
    }
    int x_end = x_start;
    while (x_end < bounds.max.x && rasterizer.inside(x_end, y)) {
      x_end++;
    }
    if (x_start == x_end) {
      continue;
    }
    build_rows.append({ushort2(x_start, y), ushort(x_end - x_start), ushort(uv_primitive_index)});
  }
}

static void build_pixel_row_runs(Vector<BuildPixelRow> &build_rows, UDIMTilePixels &tile_data)
{
  const int n = build_rows.size();

  /* Sort pixel rows by (y, x), to group contiguous pixel rows runs from adjacent triangles.
   * Stable sort for deterministic results with overlapping triangles. */
  std::ranges::stable_sort(build_rows, [](const BuildPixelRow &a, const BuildPixelRow &b) {
    if (a.start_image_coordinate.y != b.start_image_coordinate.y) {
      return a.start_image_coordinate.y < b.start_image_coordinate.y;
    }
    return a.start_image_coordinate.x < b.start_image_coordinate.x;
  });

  /* Build runs of packed rows from build rows. */
  tile_data.pixel_rows.reserve(n);
  tile_data.pixel_row_run_starts.clear();
  tile_data.pixel_row_run_start_coords.clear();
  for (const int i : build_rows.index_range()) {
    const BuildPixelRow &build_row = build_rows[i];
    if (i == 0) {
      tile_data.pixel_row_run_starts.append(0);
      tile_data.pixel_row_run_start_coords.append(build_row.start_image_coordinate);
    }
    else {
      const BuildPixelRow &prev = build_rows[i - 1];
      const bool contiguous = build_row.start_image_coordinate.y ==
                                  prev.start_image_coordinate.y &&
                              build_row.start_image_coordinate.x ==
                                  prev.start_image_coordinate.x + prev.num_pixels;
      if (!contiguous) {
        tile_data.pixel_row_run_starts.append(i);
        tile_data.pixel_row_run_start_coords.append(build_row.start_image_coordinate);
      }
    }
    tile_data.pixel_rows.append({build_row.num_pixels, build_row.uv_primitive_index});
  }
  tile_data.pixel_row_run_starts.append(n);
}

static void do_encode_pixels(const MeshData &mesh_data,
                             const BorderEdges &border_edges,
                             const Map<image::TileNumber, TileMargin> &tile_margins,
                             Image &image,
                             MeshNode &node,
                             PixelNode &pixel_node)
{
  PRF_scope(ProfileCategory::Editor);
  BLI_assert(pixel_node.flags.rebuild || (pixel_node.uv_primitives.tri_indices.is_empty() &&
                                          pixel_node.uv_primitives.pixel_to_position.is_empty() &&
                                          pixel_node.tiles.is_empty()));

  Vector<int> tri_indices;
  Vector<float3x3> pixel_to_position;
  BitVector<> original_tris;

  /* Assuming a quad mesh, we'll have at least 2 * faces entries. */
  tri_indices.reserve(node.faces().size() * 2);
  pixel_to_position.reserve(node.faces().size() * 2);
  original_tris.reserve(node.faces().size() * 2);

  /* For multiple UDIM tiles, compute which ones this node overlaps with. */
  const bool multi_tile = BLI_listbase_count(&image.tiles) > 1;
  Vector<int2, 8> node_tiles;
  if (multi_tile) {
    int2 tiles_min(INT_MAX);
    int2 tiles_max(INT_MIN);
    for (ImageTile &tile : image.tiles) {
      math::min_max(image::ImageTileWrapper(&tile).get_tile_offset(), tiles_min, tiles_max);
    }

    for (const int face : node.faces()) {
      for (const int tri : bke::mesh::face_triangles_range(mesh_data.faces, face)) {
        const auto add_tiles = [&](const int uv_tri) {
          const int3 &corner_tri = mesh_data.corner_tris[uv_tri];
          float2 uv_min(FLT_MAX);
          float2 uv_max(-FLT_MAX);
          for (const int i : IndexRange(3)) {
            math::min_max(mesh_data.uv_map[corner_tri[i]], uv_min, uv_max);
          }
          /* Bound by UDIM tiles to guard against very large UV coordinates. */
          const int2 tile_min = math::clamp(int2(math::floor(uv_min)), tiles_min, tiles_max);
          const int2 tile_max = math::clamp(int2(math::floor(uv_max)), tiles_min, tiles_max);
          for (int ty = tile_min.y; ty <= tile_max.y; ty++) {
            for (int tx = tile_min.x; tx <= tile_max.x; tx++) {
              node_tiles.append_non_duplicates(int2(tx, ty));
            }
          }
        };
        add_tiles(tri);

        /* Margin on the other side of a seam can be in another tile. */
        for (const int border_edge : border_edges.edges_of_tri(tri)) {
          const int neighbor = border_edges.edges[border_edge].neighbor;
          if (neighbor != -1) {
            add_tiles(border_edges.edges[neighbor].tri);
          }
        }
      }
    }
  }

  for (ImageTile &tile : image.tiles) {
    image::ImageTileWrapper image_tile(&tile);

    /* Skip UDIM tiles none of the node's primitives cover. */
    if (multi_tile && !node_tiles.contains(image_tile.get_tile_offset())) {
      continue;
    }

    /* Skip UDIM tiles that have no image buffer. */
    const TileMargin *tile_margin = tile_margins.lookup_ptr(image_tile.get_tile_number());
    if (tile_margin == nullptr) {
      continue;
    }
    const float2 tile_offset = tile_margin->udim_offset;
    const int2 resolution = tile_margin->resolution;

    UDIMTilePixels tile_data;
    tile_data.tile_number = image_tile.get_tile_number();
    Vector<BuildPixelRow> build_rows;

    /* Rows refer to primitives with 16 bits. */
    const auto has_free_primitive = [&]() {
      return tri_indices.size() <= std::numeric_limits<ushort>::max();
    };

    for (const int face : node.faces()) {
      for (const int tri : bke::mesh::face_triangles_range(mesh_data.faces, face)) {
        const int3 &corner_tri = mesh_data.corner_tris[tri];
        const float2 uvs[3] = {
            mesh_data.uv_map[corner_tri[0]] - tile_offset,
            mesh_data.uv_map[corner_tri[1]] - tile_offset,
            mesh_data.uv_map[corner_tri[2]] - tile_offset,
        };
        const int64_t build_rows_num = build_rows.size();
        if (has_free_primitive()) {
          extract_barycentric_pixels(build_rows, resolution, tri_indices.size(), uvs);
        }

        /* Don't append primitive if no pixels were written to this tile. */
        if (build_rows.size() != build_rows_num) {
          tri_indices.append(tri);
          pixel_to_position.append(calc_pixel_to_position_map(
              mesh_data, tri, uvs, 1.0f / resolution.x, 1.0f / resolution.y));
          original_tris.append(true);
        }

        /* Add a primitive for each part of a border edge that has margin pixels. */
        const auto add_margin_rows = [&](const int edge_index, const bool use_neighbor) {
          std::optional<EdgeRegion> last_region;
          for (const MarginRow &row : tile_margin->rows_of_edge(edge_index)) {
            if ((row.region == EdgeRegion::Neighbor) != use_neighbor) {
              continue;
            }
            if (row.region != last_region) {
              if (!has_free_primitive()) {
                break;
              }
              tri_indices.append(tri);
              pixel_to_position.append(
                  tile_margin->pixel_to_position(mesh_data, border_edges, edge_index, row.region));
              original_tris.append(false);
              last_region = row.region;
            }
            build_rows.append(
                {row.start_image_coordinate, row.num_pixels, ushort(tri_indices.size() - 1)});
          }
        };
        for (const int border_edge : border_edges.edges_of_tri(tri)) {
          add_margin_rows(border_edge, false);
          /* Pixels in the margin of the other side of the seam, that map to this triangle. */
          const int neighbor = border_edges.edges[border_edge].neighbor;
          if (neighbor != -1) {
            add_margin_rows(neighbor, true);
          }
        }
      }
    }

    if (build_rows.is_empty()) {
      continue;
    }

    build_pixel_row_runs(build_rows, tile_data);

    BLI_assert(pixel_to_position.size() == tri_indices.size());
    BLI_assert(original_tris.size() == tri_indices.size());

    pixel_node.tiles.append(tile_data);
  }

  /* Assign to Array, to avoid wasting reserved space. */
  pixel_node.uv_primitives.tri_indices = tri_indices.as_span();
  pixel_node.uv_primitives.pixel_to_position = pixel_to_position.as_span();
  pixel_node.uv_primitives.original_tris = original_tris;
}

/**
 * Find the nodes that needs to be updated.
 *
 * The nodes that require updated are added to the r_nodes_to_update parameter.
 * Will fill in r_visited_polygons with polygons that are owned by nodes that do not require
 * updates.
 *
 * returns if there were any nodes found (true).
 */
static IndexMask find_nodes_to_update(Tree &pbvh, IndexMaskMemory &memory)
{
  MutableSpan<MeshNode> nodes = pbvh.nodes<MeshNode>();
  if (pbvh.pixels_ == nullptr) {
    pbvh.pixels_ = MEM_new<PixelData>(__func__);
    pbvh.pixels_->nodes.reinitialize(nodes.size());
  }

  PixelData &pixel_data = *pbvh.pixels_;
  MutableSpan<PixelNode> pixel_nodes = pixel_data.nodes;
  IndexMask leaf_nodes = all_leaf_nodes(pbvh, memory);
  IndexMask nodes_to_update = pbvh.pixels_->flags.dirty ?
                                  leaf_nodes :
                                  IndexMask::from_predicate(leaf_nodes, memory, [&](const int i) {
                                    return pixel_nodes[i].flags.rebuild;
                                  });

  if (nodes_to_update.is_empty()) {
    return nodes_to_update;
  }

  nodes_to_update.foreach_index([&](const int i) { pixel_nodes[i].clear_data(); });

  return nodes_to_update;
}

static void apply_watertight_check(Tree &pbvh, Image &image, const ImageUser &image_user)
{
  ImageUser watertight = image_user;
  for (ImageTile &tile_data : image.tiles) {
    image::ImageTileWrapper image_tile(&tile_data);
    watertight.tile = image_tile.get_tile_number();
    ImBuf *image_buffer = BKE_image_acquire_ibuf(&image, &watertight, nullptr);
    if (image_buffer == nullptr) {
      continue;
    }

    float *data_float = image_buffer->float_data_for_write();
    uint8_t *data_byte = image_buffer->byte_data_for_write();

    IndexMaskMemory memory;
    IndexMask leaf_nodes = all_leaf_nodes(pbvh, memory);
    PixelData &pixel_data = *pbvh.pixels_;
    leaf_nodes.foreach_index([&](const int i) {
      PixelNode &pixel_node = pixel_data.nodes[i];
      UDIMTilePixels *tile_node_data = pixel_node.find_tile_data(image_tile);
      if (tile_node_data == nullptr) {
        return;
      }

      const int num_runs = tile_node_data->pixel_row_run_starts.size() - 1;
      for (int run_i = 0; run_i < num_runs; run_i++) {
        int run_x = tile_node_data->pixel_row_run_start_coords[run_i].x;
        const int run_y = tile_node_data->pixel_row_run_start_coords[run_i].y;
        const int run_begin = tile_node_data->pixel_row_run_starts[run_i];
        const int run_end = tile_node_data->pixel_row_run_starts[run_i + 1];
        for (int k = run_begin; k < run_end; k++) {
          const PackedPixelRow &pixel_row = tile_node_data->pixel_rows[k];
          int pixel_offset = run_y * image_buffer->x + run_x;
          for (int x = 0; x < pixel_row.num_pixels; x++) {
            if (data_float) {
              copy_v4_fl(&data_float[pixel_offset * 4], 1.0);
            }
            if (data_byte) {
              uint8_t *dest = &data_byte[pixel_offset * 4];
              dest[0] = dest[1] = dest[2] = dest[3] = 255;
            }
            pixel_offset += 1;
          }
          run_x += pixel_row.num_pixels;
        }
      }
    });
    IMB_partial_update_mark_full(image_buffer);
    IMB_mark_dirty(image_buffer);
    BKE_image_release_ibuf(&image, image_buffer, nullptr);
  }
}

static bool update_pixels(const Depsgraph &depsgraph,
                          const Object &object,
                          Tree &pbvh,
                          Image &image,
                          const ImageUser &image_user)
{
  IndexMaskMemory memory;
  const IndexMask nodes_to_update = find_nodes_to_update(pbvh, memory);
  if (nodes_to_update.is_empty()) {
    return false;
  }

  const Mesh &mesh = *id_cast<const Mesh *>(object.data);
  const StringRef active_uv_name = mesh.active_uv_map_name();
  if (active_uv_name.is_empty()) {
    return false;
  }

  const AttributeAccessor attributes = mesh.attributes();
  const VArraySpan uv_map = *attributes.lookup<float2>(active_uv_name, AttrDomain::Corner);

  const MeshData mesh_data{mesh.faces(),
                           mesh.corner_tris(),
                           mesh.corner_tri_faces(),
                           mesh.corner_verts(),
                           mesh.corner_edges(),
                           mesh.edges(),
                           uv_map,
                           bke::pbvh::vert_positions_eval(depsgraph, object)};

  Map<image::TileNumber, TileMargin> tile_margins;
  ImageUser tile_user = image_user;
  for (ImageTile &tile_data : image.tiles) {
    image::ImageTileWrapper image_tile(&tile_data);
    tile_user.tile = image_tile.get_tile_number();
    ImBuf *tile_buffer = BKE_image_acquire_ibuf(&image, &tile_user, nullptr);
    if (tile_buffer == nullptr) {
      continue;
    }
    TileMargin tile_margin;
    tile_margin.udim_offset = float2(image_tile.get_tile_offset());
    tile_margin.resolution = int2(tile_buffer->x, tile_buffer->y);
    tile_margins.add(image_tile.get_tile_number(), std::move(tile_margin));
    BKE_image_release_ibuf(&image, tile_buffer, nullptr);
  }

  /* Always include the pixels needed for bilinear filtering, which needs up to
   * a distance of sqrt(2). For bicubic we assume the seam marging is used. */
  const float margin = std::max(float(image.seam_margin), 1.5f);
  const BorderEdges border_edges = find_border_edges(mesh_data);
  for (TileMargin &tile_margin : tile_margins.values()) {
    find_tile_margin(mesh_data, border_edges, margin, tile_margin);
  }

  MutableSpan<MeshNode> nodes = pbvh.nodes<MeshNode>();
  MutableSpan<PixelNode> pixel_nodes = pbvh.pixels_->nodes;

  nodes_to_update.foreach_index(
      [&](const int i) {
        do_encode_pixels(mesh_data, border_edges, tile_margins, image, nodes[i], pixel_nodes[i]);
      },
      exec_mode::grain_size(1));
  if (USE_WATERTIGHT_CHECK) {
    apply_watertight_check(pbvh, image, image_user);
  }

  /* Clear the UpdatePixels flag. */
  nodes_to_update.foreach_index([&](const int i) { pixel_nodes[i].flags.rebuild = false; });

  pbvh.pixels_->flags.dirty = false;

// #define DO_PRINT_STATISTICS
#ifdef DO_PRINT_STATISTICS
  /* Print statistics about the pixel row encoding size. */
  {
    int64_t rows_bytes = 0;
    int64_t num_pixels = 0;
    for (const PixelNode &pixel_node : pbvh.pixels_->nodes) {
      rows_bytes += int64_t(pixel_node.uv_primitives.pixel_to_position.size()) * sizeof(float3x3);
      for (const UDIMTilePixels &tile : pixel_node.tiles) {
        rows_bytes += int64_t(tile.pixel_rows.size()) * sizeof(PackedPixelRow);
        for (const PackedPixelRow &row : tile.pixel_rows) {
          num_pixels += row.num_pixels;
        }
      }
    }
    fmt::print("Encoded {} pixels in {} bytes ({} bytes per pixel)\n",
               num_pixels,
               rows_bytes,
               double(rows_bytes) / double(num_pixels));
  }
#endif

  return true;
}

PixelData &data_get(Tree &pbvh)
{
  BLI_assert(pbvh.pixels_ != nullptr);
  PixelData *data = pbvh.pixels_;
  return *data;
}

void mark_image_dirty(bke::pbvh::Node & /*node*/,
                      PixelNode &pixel_node,
                      Map<image::TileNumber, ImBuf *> &buffers)
{
  PRF_scope(ProfileCategory::Editor);
  if (pixel_node.flags.dirty) {
    for (UDIMTilePixels &tile : pixel_node.tiles) {
      ImBuf *image_buffer = buffers.lookup_default(tile.tile_number, nullptr);
      if (image_buffer == nullptr) {
        continue;
      }

      pixel_node.mark_region(tile, *image_buffer);
    }
    pixel_node.flags.dirty = false;
  }
}

void collect_dirty_tiles(PixelNode &node, Vector<image::TileNumber> &r_dirty_tiles)
{
  node.collect_dirty_tiles(r_dirty_tiles);
}

}  // namespace bke::pbvh::pixels

namespace bke::pbvh {

void build_pixels(const Depsgraph &depsgraph,
                  Object &object,
                  Image &image,
                  const ImageUser &image_user)
{
  PRF_scope(ProfileCategory::Editor);
  Tree &pbvh = *object::pbvh_get(object);
  pixels::update_pixels(depsgraph, object, pbvh, image, image_user);
}

void pixels_free(Tree *pbvh)
{
  pixels::PixelData *pbvh_data = pbvh->pixels_;
  MEM_delete(pbvh_data);
  pbvh->pixels_ = nullptr;
}

}  // namespace bke::pbvh
}  // namespace blender
