/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "gpu_shader_compat.hh"

#include "gpu_shader_compositor_texture_utilities.glsl"

namespace compositor::cryptomatte_matte {

struct Resources {
  [[push_constant]] int identifiers_count;
  [[push_constant]] float identifiers[32];

  [[sampler(0)]] sampler2D layer_tx;
  [[image(0, read_write, SFLOAT_16)]] image2D matte_img;
};

/** Loops over all identifiers selected by the user, and accumulate the coverage of ranks whose
 * identifiers match that of the user selected identifiers.
 *
 * This is described in section "Matte Extraction: Implementation Details" in the original
 * Cryptomatte publication:
 *
 *   Friedman, Jonah, and Andrew C. Jones. "Fully automatic id mattes with support for motion blur
 *   and transparency." ACM SIGGRAPH 2015 Posters. 2015. 1-1.
 */
[[compute, local_size(16, 16)]]
void compute_main([[resource_table]] Resources &srt,
                  [[global_invocation_id]] const uint3 global_id)
{
  const int2 texel = int2(global_id.xy);
  const float4 layer = texture_load(srt.layer_tx, texel);

  /* Each Cryptomatte layer stores two ranks. */
  const float2 first_rank = layer.xy;
  const float2 second_rank = layer.zw;

  /* Each Cryptomatte rank stores a pair of an identifier and the coverage of the entity identified
   * by that identifier. */
  const float identifier_of_first_rank = first_rank.x;
  const float coverage_of_first_rank = first_rank.y;
  const float identifier_of_second_rank = second_rank.x;
  const float coverage_of_second_rank = second_rank.y;

  /* Loop over all identifiers selected by the user, if the identifier of either of the ranks match
   * it, accumulate its coverage. */
  float total_coverage = 0.0f;
  for (int i = 0; i < srt.identifiers_count; i++) {
    const float identifier = srt.identifiers[i];
    if (identifier_of_first_rank == identifier) {
      total_coverage += coverage_of_first_rank;
    }
    if (identifier_of_second_rank == identifier) {
      total_coverage += coverage_of_second_rank;
    }
  }

  /* Add the total coverage to the coverage accumulated by previous layers. */
  imageStore(srt.matte_img, texel, imageLoad(srt.matte_img, texel) + float4(total_coverage));
}

}  // namespace compositor::cryptomatte_matte

PipelineCompute compositor_cryptomatte_matte(compositor::cryptomatte_matte::compute_main);
