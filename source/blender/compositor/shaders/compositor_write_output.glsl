/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "infos/compositor_write_output_infos.hh"

COMPUTE_SHADER_CREATE_INFO(compositor_write_output_shared)

#include "gpu_shader_compositor_texture_utilities.glsl"

void main()
{
  int2 texel = int2(gl_GlobalInvocationID.xy);
  int2 output_texel = texel + lower_bound;
  if (any(greaterThan(output_texel, upper_bound))) {
    return;
  }

  float4 color = texture_load(input_tx, texel);

#if defined(ACCUMULATE)
  /* Don't mix the first sample, even if the weight is 1.0f,
   * since accumulated_img may contain infs or nans. */
  if (weight != 1.0f) {
    color = mix(imageLoad(accumulated_img, texel), color, weight);
  }
  if (store_accumulation) {
    imageStore(accumulated_img, texel, color);
  }
#endif

  imageStore(output_img, output_texel, color);
}
