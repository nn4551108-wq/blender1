/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "infos/compositor_glare_infos.hh"

COMPUTE_SHADER_CREATE_INFO(compositor_glare_streaks_accumulate_sheared)

#include "gpu_shader_compositor_texture_utilities.glsl"

void main()
{
  const int2 texel = int2(gl_GlobalInvocationID.xy);
  if (any(greaterThanEqual(texel, imageSize(accumulated_streaks_img)))) {
    return;
  }

  const int2 axis_texel = swap_axes ? texel.yx : texel;
  const float line = float(axis_texel.y) - slope * float(axis_texel.x) - float(line_origin);
  const int2 lower = int2(axis_texel.x, int(floor(line)));
  const int2 upper = lower + int2(0, 1);
  const float3 streak = mix(
      texture_load(sheared_tx, lower).rgb, texture_load(sheared_tx, upper).rgb, fract(line));
  const float3 accumulated = imageLoad(accumulated_streaks_img, texel).rgb;
  imageStore(accumulated_streaks_img, texel, float4(accumulated + gain * streak, 1.0f));
}
