/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "gpu_shader_compat.hh"

#include "gpu_shader_compositor_texture_utilities.glsl"

namespace compositor::alpha_crop {

struct Resources {
  [[push_constant]] int2 lower_bound;
  [[push_constant]] int2 upper_bound;

  [[sampler(0)]] sampler2D input_tx;
  [[image(0, write, SFLOAT_16_16_16_16)]] image2D output_img;
};

/** Copy the pixels inside the cropping bounds to the output image, writing zero outside. */
[[compute, local_size(16, 16)]]
void compute_main([[resource_table]] Resources &srt,
                  [[global_invocation_id]] const uint3 global_id)
{
  const int2 texel = int2(global_id.xy);
  /* The lower bound is inclusive and upper bound is exclusive. */
  const bool is_inside = all(greaterThanEqual(texel, srt.lower_bound)) &&
                         all(lessThan(texel, srt.upper_bound));
  /* Write the pixel color if it is inside the cropping region, otherwise, write zero. */
  const float4 color = is_inside ? texture_load(srt.input_tx, texel) : float4(0.0f);
  imageStore(srt.output_img, texel, color);
}

}  // namespace compositor::alpha_crop

PipelineCompute compositor_alpha_crop(compositor::alpha_crop::compute_main);
