/* SPDX-FileCopyrightText: 2022 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "gpu_shader_compat.hh"

#include "gpu_shader_compositor_texture_utilities.glsl"

namespace compositor::defocus_radius_from_scale {

struct Resources {
  [[push_constant]] float scale;
  [[push_constant]] float max_radius;

  [[sampler(0)]] sampler2D radius_tx;
  [[image(0, write, SFLOAT_16)]] image2D radius_img;
};

[[compute, local_size(16, 16)]]
void compute_main([[resource_table]] Resources &srt,
                  [[global_invocation_id]] const uint3 global_id)
{
  const int2 texel = int2(global_id.xy);
  float radius = texture_load(srt.radius_tx, texel).x;
  imageStore(srt.radius_img, texel, float4(clamp(radius * srt.scale, 0.0f, srt.max_radius)));
}

}  // namespace compositor::defocus_radius_from_scale

PipelineCompute compositor_defocus_radius_from_scale(
    compositor::defocus_radius_from_scale::compute_main);
