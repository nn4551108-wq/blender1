/* SPDX-FileCopyrightText: 2022-2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "infos/compositor_glare_infos.hh"

COMPUTE_SHADER_CREATE_INFO(compositor_glare_streaks_accumulate_rotated)

#include "gpu_shader_compositor_texture_utilities.glsl"
#include "gpu_shader_math_matrix_transform.bsl.hh"

void main()
{
  const int2 texel = int2(gl_GlobalInvocationID.xy);
  const float2 coordinates = transform_point(to_float3x3(transformation), float2(texel));
  const float4 streak = texture(streak_tx, coordinates);
  const float4 current_accumulated_streaks = imageLoad(accumulated_streaks_img, texel);
  const float4 combined_streaks = current_accumulated_streaks + streak;
  imageStore(accumulated_streaks_img, texel, float4(combined_streaks.rgb, 1.0f));
}
