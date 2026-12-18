/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "gpu_shader_compat.hh"

#include "gpu_shader_compositor_texture_utilities.glsl"

namespace compositor::box_mask {

/* TODO(fclem): deduplicate. Keep in sync with CMPNodeMaskType from DNA_node_types.h. */
enum MaskType : int {
  CMP_NODE_MASKTYPE_ADD = 0,
  CMP_NODE_MASKTYPE_SUBTRACT = 1,
  CMP_NODE_MASKTYPE_MULTIPLY = 2,
  CMP_NODE_MASKTYPE_NOT = 3,
};

struct Resources {
  [[compilation_constant]] const MaskType node_type;

  [[push_constant]] int2 display_size;
  [[push_constant]] int2 data_offset;
  [[push_constant]] float2 location;
  [[push_constant]] float2 size;
  [[push_constant]] float cos_angle;
  [[push_constant]] float sin_angle;

  [[sampler(0)]] sampler2D base_mask_tx;
  [[sampler(1)]] sampler2D mask_value_tx;
  [[image(0, write, SFLOAT_16)]] image2D output_mask_img;
};

/** Combine a box-shaped mask with a base mask using the given mask type operation. */
[[compute, local_size(16, 16)]]
void compute_main([[resource_table]] Resources &srt,
                  [[global_invocation_id]] const uint3 global_id)
{
  const int2 texel = int2(global_id.xy);

  float2 uv = float2(texel + srt.data_offset) / float2(srt.display_size - int2(1));
  uv -= srt.location;
  uv.y *= float(srt.display_size.y) / float(srt.display_size.x);
  uv = float2x2(srt.cos_angle, -srt.sin_angle, srt.sin_angle, srt.cos_angle) * uv;
  const bool is_inside = all(lessThan(abs(uv), srt.size));

  const float base_mask_value = texture_load(srt.base_mask_tx, texel).x;
  const float value = texture_load(srt.mask_value_tx, texel).x;

  float output_mask_value = 0.0f;
  if (srt.node_type == CMP_NODE_MASKTYPE_ADD) [[static_branch]] {
    output_mask_value = is_inside ? max(base_mask_value, value) : base_mask_value;
  }
  else if (srt.node_type == CMP_NODE_MASKTYPE_SUBTRACT) [[static_branch]] {
    output_mask_value = is_inside ? clamp(base_mask_value - value, 0.0f, 1.0f) : base_mask_value;
  }
  else if (srt.node_type == CMP_NODE_MASKTYPE_MULTIPLY) [[static_branch]] {
    output_mask_value = is_inside ? base_mask_value * value : 0.0f;
  }
  else if (srt.node_type == CMP_NODE_MASKTYPE_NOT) [[static_branch]] {
    output_mask_value = is_inside ? (base_mask_value > 0.0f ? 0.0f : value) : base_mask_value;
  }

  imageStore(srt.output_mask_img, texel, float4(output_mask_value));
}

}  // namespace compositor::box_mask

PipelineCompute compositor_box_mask_add(
    compositor::box_mask::compute_main,
    compositor::box_mask::Resources{.node_type = compositor::box_mask::CMP_NODE_MASKTYPE_ADD});
PipelineCompute compositor_box_mask_subtract(
    compositor::box_mask::compute_main,
    compositor::box_mask::Resources{
        .node_type = compositor::box_mask::CMP_NODE_MASKTYPE_SUBTRACT});
PipelineCompute compositor_box_mask_multiply(
    compositor::box_mask::compute_main,
    compositor::box_mask::Resources{
        .node_type = compositor::box_mask::CMP_NODE_MASKTYPE_MULTIPLY});
PipelineCompute compositor_box_mask_not(
    compositor::box_mask::compute_main,
    compositor::box_mask::Resources{.node_type = compositor::box_mask::CMP_NODE_MASKTYPE_NOT});
