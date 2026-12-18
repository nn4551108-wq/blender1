/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "gpu_shader_compat.hh"

#include "gpu_shader_compositor_texture_utilities.glsl"

namespace compositor::cryptomatte_image {

struct Resources {
  [[sampler(0)]] sampler2D input_tx;
  [[sampler(1)]] sampler2D matte_tx;
  [[image(0, write, SFLOAT_16_16_16_16)]] image2D output_img;
};

/** Apply the Cryptomatte matte onto the Cryptomatte image. */
[[compute, local_size(16, 16)]]
void compute_main([[resource_table]] Resources &srt,
                  [[global_invocation_id]] const uint3 global_id)
{
  const int2 texel = int2(global_id.xy);
  const float4 input_color = texture_load(srt.input_tx, texel);
  const float input_matte = texture_load(srt.matte_tx, texel).x;

  /* Premultiply the alpha to the image. */
  imageStore(srt.output_img, texel, input_color * float4(input_matte));
}

}  // namespace compositor::cryptomatte_image

PipelineCompute compositor_cryptomatte_image(compositor::cryptomatte_image::compute_main);
