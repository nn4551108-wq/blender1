/* SPDX-FileCopyrightText: 2022-2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup draw
 *
 * Compute the visibility of each registered #MeshletInstance (batch, resource pair) against its
 * meshlet's own bounds. A full-span meshlet decodes to the resource's world AABB, so the
 * fallback whole-mesh instances cull at object level.
 */

/* TODO(fclem): This could be augmented by a 2 pass occlusion culling system. */

#pragma once

#include "draw_intersect.bsl.hh"
#include "draw_meshlet_shared.hh"

namespace draw {

struct Visibility {
  [[storage(0, read)]] ObjectBounds (&bounds_buf)[];
  [[storage(1, read_write)]] uint (&visibility_buf)[];
  [[storage(2, read)]] blender::draw::DrawMeshlet (&meshlet_buf)[];
  [[storage(3, read)]] blender::draw::MeshletInstance (&meshlet_instance_buf)[];

  [[push_constant]] int view_len;
  [[push_constant]] int visibility_word_per_draw;
  /** Number of registered #MeshletInstance this frame, the per-instance cull's grid. */
  [[push_constant]] int meshlet_instance_len;

  /* Mask the instance's culled bit: a packed single bit in single-view, or one bit per view
   * word in multi-view. */
  void mask_visibility_bit(uint instance_id, uint view_id)
  {
    if (visibility_word_per_draw > 0) {
      uint index = instance_id * uint(visibility_word_per_draw) + (view_id / 32u);
      visibility_buf[index] &= ~(1u << (view_id & 31u));
    }
    else {
      atomicAnd(visibility_buf[instance_id / 32u], ~(1u << (instance_id % 32u)));
    }
  }

  /* Mask the bits of the disabled views: they never count as visible, even for instances
   * that are otherwise kept visible (invalid bounds, empty meshlet). */
  void mask_disabled_views(const ViewCulling &culling, uint instance_id)
  {
    for (uint view_id = 0u; view_id < uint(view_len); view_id++) {
      if (culling.get(view_id).bound_sphere.w == -1.0f) {
        mask_visibility_bit(instance_id, view_id);
      }
    }
  }
};

/** Cull one meshlet against a single view using its pre-decoded world-space bounding volumes,
 * returning true when it intersects. The volumes are view-independent, so the caller decodes them
 * once and reuses them across views. */
bool meshlet_visible_in_view(const Sphere &world_sphere,
                             const IsectBox &box,
                             const ViewCulling &culling,
                             uint view_id)
{
  if (culling.get(view_id).bound_sphere.w == -1.0f) {
    /* View disabled. */
    return false;
  }

  if (culling.intersect_view(world_sphere, view_id) == false) {
    return false;
  }

  if (culling.intersect_view(box, view_id) == false) {
    return false;
  }

  return true;
}

[[compute, local_size(DRW_VISIBILITY_GROUP_SIZE)]]
void visibility([[resource_table]] Visibility &srt,
                [[resource_table]] const ViewCulling &culling,
                [[global_invocation_id]] const uint3 global_id)
{
  /* Each instance culls its own meshlet, and a full-span meshlet decodes to the resource's world
   * AABB, so the fallback whole-mesh instance carries object-level visibility. */
  if (int(global_id.x) >= srt.meshlet_instance_len) {
    return;
  }
  const uint instance_id = global_id.x;
  blender::draw::MeshletInstance instance = srt.meshlet_instance_buf[instance_id];
  const uint resource_id = instance.resource_id;
  const uint meshlet_id = instance.meshlet_id;

  ObjectBounds bounds = srt.bounds_buf[resource_id];
  blender::draw::DrawMeshlet meshlet = srt.meshlet_buf[meshlet_id];

  if (drw_bounds_are_valid(bounds) == false || meshlet.vertex_count == 0) {
    srt.mask_disabled_views(culling, instance_id);
    return;
  }

  /* Decode the meshlet's world-space bounding volumes once: they do not depend on the view. The
   * bounding sphere's radius is the half-diagonal of the decoded box, and a full-span meshlet
   * decodes to the resource's world AABB. */
  auto [box_min, box_max] = meshlet.bounds(bounds);
  float3 center = (box_min + box_max) * 0.5f;
  float radius = length((box_max - box_min) * 0.5f);
  const Sphere world_sphere = shape_sphere(center, radius);
  const IsectBox box = isect_box_setup(box_min,
                                       float3(box_max.x - box_min.x, 0.0f, 0.0f),
                                       float3(0.0f, box_max.y - box_min.y, 0.0f),
                                       float3(0.0f, 0.0f, box_max.z - box_min.z));

  for (uint view_id = 0u; view_id < uint(srt.view_len); view_id++) {
    if (meshlet_visible_in_view(world_sphere, box, culling, view_id) == false) {
      srt.mask_visibility_bit(instance_id, view_id);
    }
  }
}

PipelineCompute visibility_compute(visibility);

}  // namespace draw
