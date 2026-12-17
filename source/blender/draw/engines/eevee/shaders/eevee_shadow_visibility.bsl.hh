/* SPDX-FileCopyrightText: 2022-2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/**
 * Compute the visibility of each meshlet instance against the shadow views.
 * Checks for shadow linking properties and issue one draw call for each view.
 */
/* TODO(fclem): Could reject bounding boxes that are covering only invalid tiles. */

#pragma once

#include "draw_intersect.bsl.hh"
#include "draw_meshlet_shared.hh"
#include "draw_model.bsl.hh"
#include "gpu_shader_utildefines.bsl.hh"

#include "eevee_defines.hh"
#include "eevee_shadow_shared.hh"

namespace eevee::shadow {

struct ViewVisibility {
  [[resource_table]] draw::ViewCulling view_culling;

  [[resource_table]] draw::Infos infos;

  [[storage(0, read)]] const ObjectBounds (&bounds_buf)[];
  [[storage(1, read_write)]] uint (&visibility_buf)[];
  [[storage(2, read)]] const ShadowRenderView (&render_view_buf)[SHADOW_VIEW_MAX];
  [[storage(3, read)]] const blender::draw::MeshletInstance (&meshlet_instance_buf)[];
  [[storage(4, read)]] const blender::draw::DrawMeshlet (&meshlet_buf)[];

  /* Size of meshlet_instance_buf. */
  [[push_constant]] const int meshlet_instance_len;

  bool shadow_linking_affects_caster(uint view_id, uint resource_id)
  {
    ObjectInfos object_infos = infos.get(resource_id);
    return bitmask64_test(render_view_buf[view_id].shadow_set_membership,
                          blocker_shadow_set_get(object_infos));
  }

  void mask_visibility_bit(uint view_id, uint3 global_id)
  {
    constexpr uint visibility_word_per_draw = uint(SHADOW_VIEW_MAX) / 32u;
    uint index = global_id.x * visibility_word_per_draw + (view_id / 32u);
    visibility_buf[index] &= ~(1u << (view_id & 31u));
  }

  /* Returns true if visibility needs to be disabled. */
  bool non_culling_tests(uint view_id, uint resource_id)
  {
    if (shadow_linking_affects_caster(view_id, resource_id) == false) {
      /* Object doesn't cast shadow from this light. */
      return true;
    }
    if (view_culling.get(view_id).bound_sphere.w == -1.0f) {
      /* View disabled. */
      return true;
    }
    return false;
  }
};

[[compute, local_size(DRW_VISIBILITY_GROUP_SIZE)]]
void comp_main([[resource_table]] ViewVisibility &srt,
               [[global_invocation_id]] const uint3 global_id)
{
  draw::ViewCulling &culling = srt.view_culling;

  if (int(global_id.x) >= srt.meshlet_instance_len) {
    return;
  }

  const blender::draw::MeshletInstance instance = srt.meshlet_instance_buf[global_id.x];
  const uint resource_id = instance.resource_id;
  ObjectBounds bounds = srt.bounds_buf[resource_id];
  const blender::draw::DrawMeshlet meshlet = srt.meshlet_buf[instance.meshlet_id];

  if (drw_bounds_are_valid(bounds) && meshlet.vertex_count != 0) {
    /* World-space bounding sphere whose radius is the half-diagonal of the decoded box. */
    auto [box_min, box_max] = meshlet.bounds(bounds);
    Sphere bounding_sphere = shape_sphere((box_min + box_max) * 0.5f,
                                          length((box_max - box_min) * 0.5f));
    IsectBox box = isect_box_setup(box_min,
                                   float3(box_max.x - box_min.x, 0.0f, 0.0f),
                                   float3(0.0f, box_max.y - box_min.y, 0.0f),
                                   float3(0.0f, 0.0f, box_max.z - box_min.z));

    for (uint view_id = 0u; view_id < uint(SHADOW_VIEW_MAX); view_id++) {
      if (srt.non_culling_tests(view_id, resource_id)) {
        srt.mask_visibility_bit(view_id, global_id);
      }
      else if (culling.get(view_id).bound_sphere.w == -1.0f) {
        /* View disabled. */
        srt.mask_visibility_bit(view_id, global_id);
      }
      else if (culling.intersect_view(bounding_sphere, view_id) == false) {
        /* Not visible. */
        srt.mask_visibility_bit(view_id, global_id);
      }
      else if (culling.intersect_view(box, view_id) == false) {
        /* Not visible. */
        srt.mask_visibility_bit(view_id, global_id);
      }
    }
  }
  else {
    /* Culling is disabled, but we need to mask the bits for disabled views. */
    for (uint view_id = 0u; view_id < uint(SHADOW_VIEW_MAX); view_id++) {
      if (srt.non_culling_tests(view_id, resource_id)) {
        srt.mask_visibility_bit(view_id, global_id);
      }
    }
  }
}

PipelineCompute view_visibility(eevee::shadow::comp_main);

}  // namespace eevee::shadow
