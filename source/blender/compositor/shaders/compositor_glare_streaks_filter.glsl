/* SPDX-FileCopyrightText: 2022-2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "infos/compositor_glare_infos.hh"

COMPUTE_SHADER_CREATE_INFO(compositor_glare_streaks_filter)

#include "gpu_shader_compositor_texture_utilities.glsl"

void main()
{
  const int line_index = int(gl_GlobalInvocationID.x);
  const int2 input_size = texture_size(input_streak_tx);
  const bool is_horizontal = scan_direction.x != 0;

  int line_count;
  int line_length;
  int dir_sign;

  if (is_horizontal) {
    line_count = input_size.y;
    line_length = input_size.x;
    dir_sign = scan_direction.x;
  }
  else {
    line_count = input_size.x;
    line_length = input_size.y;
    dir_sign = scan_direction.y;
  }

  if (line_index >= line_count) {
    return;
  }

  int start = 0;
  if (dir_sign <= 0) {
    start = line_length - 1;
  }

  int2 start_texel;
  if (is_horizontal) {
    start_texel = int2(start, line_index);
  }
  else {
    start_texel = int2(line_index, start);
  }

  const int2 step_vec = scan_direction;
  const int2 out_offset = step_vec * radius;

  if (curve_extent == 0.0f) {
    const float inv_N = 1.0f / float(radius);
    float3 S = float3(0.0f);
    float3 linear_value = float3(0.0f);

    int2 texel = start_texel;
    for (int i = 0; i < line_length; i++) {
      const float3 incoming = texture_load(input_streak_tx, texel).rgb;
      const float3 outgoing = texture_load(input_streak_tx, texel - out_offset, float4(0.0f)).rgb;

      linear_value += incoming - S * inv_N;
      S += incoming - outgoing;

      float3 out_color = linear_value;
      if (accumulate) {
        out_color += imageLoad(output_streak_img, texel).rgb;
      }
      imageStore(output_streak_img, texel, float4(out_color, 1.0f));
      texel += step_vec;
    }

    return;
  }

  float3 E0 = float3(0.0f);
  float3 E1 = float3(0.0f);
  float3 E2 = float3(0.0f);
  float3 S = float3(0.0f);

  int2 texel = start_texel;
  for (int i = 0; i < line_length; i++) {
    const float3 incoming = texture_load(input_streak_tx, texel).rgb;
    const float3 outgoing = texture_load(input_streak_tx, texel - out_offset, float4(0.0f)).rgb;

    E0 = q_vec.x * E0 + incoming - qN_vec.x * outgoing;
    E1 = q_vec.y * E1 + incoming - qN_vec.y * outgoing;
    E2 = q_vec.z * E2 + incoming - qN_vec.z * outgoing;
    S += incoming - outgoing;

    float3 value = w_vec.x * (E0 - qN_vec.x * S) + w_vec.y * (E1 - qN_vec.y * S) +
                   w_vec.z * (E2 - qN_vec.z * S);
    if (accumulate) {
      value += imageLoad(output_streak_img, texel).rgb;
    }
    imageStore(output_streak_img, texel, float4(value, 1.0f));
    texel += step_vec;
  }
}
