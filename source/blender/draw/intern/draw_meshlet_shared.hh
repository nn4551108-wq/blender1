/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup draw
 *
 * Meshlet-culling shared data: the dense per-meshlet bounds (#DrawMeshlet), the
 * per-(resource, meshlet) #MeshletInstance, the bounds quantization constants, and the
 * #MeshletID alias. Shared between the host and the culling shaders. Kept out of
 * #draw_shader_shared.hh so it is not compiled into unrelated shaders.
 */

#pragma once

#include "GPU_shader_shared_utils.hh"

#include "draw_shader_shared.hh"

#ifndef GPU_SHADER
#  include "BLI_assert.hh"
#endif

namespace blender::draw {

/** Quantization of a meshlet's object-space bounds: six endpoints (min/max xyz) packed in one
 * uint, #DRW_MESHLET_BOUNDS_BITS bits per value (x = bits 0-9, y = 10-19, z = 20-29), and the
 * six endpoints must fit in 32 bits. */
static constexpr uint DRW_MESHLET_BOUNDS_BITS = 5u;
static constexpr uint DRW_MESHLET_BOUNDS_MASK = (1u << DRW_MESHLET_BOUNDS_BITS) - 1u;
/* Full-span placeholder packed bounds: a meshlet covering the object's whole bounds (min = 0,
 * max = mask on every axis) that decodes against the resource's own bounds. */
static constexpr uint DRW_MESHLET_BOUNDS_FULL =
    (DRW_MESHLET_BOUNDS_MASK << DRW_MESHLET_BOUNDS_BITS) |
    ((DRW_MESHLET_BOUNDS_MASK << DRW_MESHLET_BOUNDS_BITS) << (DRW_MESHLET_BOUNDS_BITS * 2u)) |
    ((DRW_MESHLET_BOUNDS_MASK << DRW_MESHLET_BOUNDS_BITS) << (DRW_MESHLET_BOUNDS_BITS * 4u));

/** World-space AABB corners of a decoded meshlet. */
struct MeshletBounds {
  float3 min;
  float3 max;
};

struct DrawMeshlet {
  /** First index, or vertex for a non-indexed batch, of this meshlet inside its batch. */
  int vertex_start;
  /** Number of indices, or vertices, in this meshlet. Zero marks an empty meshlet. */
  int vertex_count;
  /** Added to every index read, or -1 for a non-indexed batch. */
  int base_index;
  /** Object-space AABB, packed as #DRW_MESHLET_BOUNDS_BITS bits per axis value, quantized
   * against the object's bounds. */
  uint packed_bounds;

  /** Decode packed bounds against the object's bounds. */
  MeshletBounds bounds(const ObjectBounds &object) const
  {
    const uint bits = DRW_MESHLET_BOUNDS_BITS;
    const float mask = float(DRW_MESHLET_BOUNDS_MASK);
    const float3 object_min = object.bounding_min();
    const float3 object_max = object.bounding_max();
    MeshletBounds result;
    result.min = float3(
        object_min.x + float(packed_bounds & DRW_MESHLET_BOUNDS_MASK) *
                           ((object_max.x - object_min.x) / mask),
        object_min.y + float((packed_bounds >> (bits * 2u)) & DRW_MESHLET_BOUNDS_MASK) *
                           ((object_max.y - object_min.y) / mask),
        object_min.z + float((packed_bounds >> (bits * 4u)) & DRW_MESHLET_BOUNDS_MASK) *
                           ((object_max.z - object_min.z) / mask));
    result.max = float3(
        object_min.x + float((packed_bounds >> bits) & DRW_MESHLET_BOUNDS_MASK) *
                           ((object_max.x - object_min.x) / mask),
        object_min.y + float((packed_bounds >> (bits * 3u)) & DRW_MESHLET_BOUNDS_MASK) *
                           ((object_max.y - object_min.y) / mask),
        object_min.z + float((packed_bounds >> (bits * 5u)) & DRW_MESHLET_BOUNDS_MASK) *
                           ((object_max.z - object_min.z) / mask));
    return result;
  }
};

/** One entry per (resource, meshlet) pair, the unit of per-meshlet visibility. */
struct [[host_shared]] MeshletInstance {
  /** First #MeshletID of this instance's meshlet in the dense meshlet array. */
  uint meshlet_id;
  /** Resource this instance (meshlet) belongs to, and recovers its bounds and matrix. */
  uint resource_id;
};

#ifndef GPU_SHADER
BLI_STATIC_ASSERT(sizeof(DrawMeshlet) == 16, "DrawMeshlet must be exactly 16 bytes")
BLI_STATIC_ASSERT(sizeof(MeshletInstance) == 8, "MeshletInstance must be exactly 8 bytes")
using MeshletID = uint;
#endif

}  // namespace blender::draw
