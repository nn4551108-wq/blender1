/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "infos/compositor_sample_accumulation_infos.hh"

COMPUTE_SHADER_CREATE_INFO(compositor_sample_accumulation)

#include "gpu_shader_compositor_texture_utilities.glsl"

void main()
{
  int2 texel = int2(gl_GlobalInvocationID.xy);

  float4 input_color = texture_load(input_tx, texel);

  /* Don't mix the first sample, even if the weight is 1.0f,
   * since accumulated_img may contain infs or nans. */
  float4 accumulated = weight == 1.0f ?
                           input_color :
                           mix(imageLoad(accumulated_img, texel), input_color, weight);
  imageStore(accumulated_img, texel, accumulated);
}
