/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "infos/compositor_glare_infos.hh"

COMPUTE_SHADER_CREATE_INFO(compositor_glare_streaks_filter_sheared)

#include "gpu_shader_compositor_texture_utilities.glsl"

float3 sample_streak(const int major, const float line, const float2 inverse_size)
{
  const float2 position = float2(float(major), line + slope * float(major));
  const float2 texel = swap_axes ? position.yx : position;
  return texture(input_streak_tx, (texel + 0.5f) * inverse_size).rgb;
}

void main()
{
  const int line_index = int(gl_GlobalInvocationID.x);
  const int2 output_size = imageSize(sheared_img);
  if (line_index >= output_size.y) {
    return;
  }

  const int2 input_size = texture_size(input_streak_tx);
  const int minor_size = swap_axes ? input_size.x : input_size.y;
  const float line = float(line_origin + line_index);
  /* Include every sample in the input rectangle plus the interpolation footprint of both
   * coordinate transforms. Round outwards so inverse sampling only reads written texels. */
  const float2 intersections = (float2(-1.01f, float(minor_size) + 0.01f) - line) / slope;
  const float lower = max(0.0f, min(intersections.x, intersections.y));
  const float upper = min(float(output_size.x - 1), max(intersections.x, intersections.y));
  if (lower > upper) {
    return;
  }
  const int first = int(floor(lower));
  const int last = int(ceil(upper));
  const int length = last - first + 1;
  const float2 inverse_size = 1.0f / float2(input_size);
  const int outgoing_offset = scan_sign * window;
  int major = scan_sign > 0 ? first : last;

  float3 sum = float3(0.0f);
  if (linear_coefficients.x != 0.0f) {
    float3 value = float3(0.0f);
    for (int i = 0; i < length; i++, major += scan_sign) {
      const float3 incoming = sample_streak(major, line, inverse_size);
      const float3 outgoing = i < window ? float3(0.0f) :
                                           sample_streak(major - outgoing_offset, line, inverse_size);
      value += incoming - linear_coefficients.x * sum + linear_coefficients.y * outgoing;
      sum += incoming - outgoing;
      imageStore(sheared_img, int2(major, line_index), float4(value, 1.0f));
    }
    return;
  }

  float3 e0 = float3(0.0f);
  float3 e1 = float3(0.0f);
  float3 e2 = float3(0.0f);
  for (int i = 0; i < length; i++, major += scan_sign) {
    const float3 incoming = sample_streak(major, line, inverse_size);
    const float3 outgoing = i < window ? float3(0.0f) :
                                         sample_streak(major - outgoing_offset, line, inverse_size);
    e0 = q_step.x * e0 + incoming - q_window.x * outgoing;
    e1 = q_step.y * e1 + incoming - q_window.y * outgoing;
    e2 = q_step.z * e2 + incoming - q_window.z * outgoing;
    sum += incoming - outgoing;
    const float3 value = weights.x * (e0 - q_end.x * sum) + weights.y * (e1 - q_end.y * sum) +
                         weights.z * (e2 - q_end.z * sum);
    imageStore(sheared_img, int2(major, line_index), float4(value, 1.0f));
  }
}
