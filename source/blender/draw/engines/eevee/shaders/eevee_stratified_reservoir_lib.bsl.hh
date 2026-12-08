/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/**
 * Pick up to LIGHT_SAMPLE_COUNT lights using Stratified Reservoir Sampling (SRS).
 *
 * Based on "Stochastic Tile-Based Lighting in HypeHype" (page 19)
 * by Jarkko Lempiäinen
 * https://advances.realtimerendering.com/s2025/content/s2025_stb_lighting_v1.1_notes.pdf
 */

#pragma once

#include "eevee_defines.hh"
#include "gpu_shader_math_safe.bsl.hh"
#include "gpu_shader_sampling.bsl.hh"

namespace eevee {

struct StratifiedReservoirSlots {
  /* Light chosen in each slot. */
  uint chosen_id[LIGHT_SAMPLE_COUNT];
  /* Weight of the chosen light. Zero if the slot is empty. */
  float chosen_weight[LIGHT_SAMPLE_COUNT];
  /* Sum of the weights of all lights added to the slot. */
  float total_weight[LIGHT_SAMPLE_COUNT];
};

struct StratifiedReservoir {
  /* Number of lights added with a positive weight. */
  uint count;
  /* Slot of the first light of the current batch. */
  uint offset;
  /* Hashed again by every random_next() call. Starts at the seed given to create(). */
  uint rng;
  StratifiedReservoirSlots slots;

  static StratifiedReservoir create(uint seed)
  {
    StratifiedReservoir reservoir = {.count = 0u, .offset = 0u, .rng = seed};
    return reservoir;
  }

  /* Return a random number in [0..1). */
  float random_next()
  {
    rng = random::detail::pcg(rng);
    return float(rng >> 8u) * (1.0f / 16777216.0f);
  }

  void add(uint light_index, float light_weight)
  {
    assert(!compatible_isinf(light_weight) && !compatible_isnan(light_weight));
    if (light_weight <= 0.0f) {
      return;
    }
    if (count % uint(LIGHT_SAMPLE_COUNT) == 0u && count > 0u) {
      offset = uint(random_next() * float(LIGHT_SAMPLE_COUNT));
    }
    uint slot = (count + offset) % uint(LIGHT_SAMPLE_COUNT);
    float rand = random_next();
    count++;
    /* Go through all slots to avoid non-constant indexing. */
    for (int i = 0; i < LIGHT_SAMPLE_COUNT; i++) [[unroll]] {
      if (uint(i) == slot) {
        slots.total_weight[i] += light_weight;
        if (rand * slots.total_weight[i] <= light_weight) {
          slots.chosen_id[i] = light_index;
          slots.chosen_weight[i] = light_weight;
        }
      }
    }
  }

  /* Zero if \a slot is empty. */
  float inv_chance(int slot) const
  {
    float chosen_weight = slots.chosen_weight[slot];
    return (chosen_weight > 0.0f) ? slots.total_weight[slot] / chosen_weight : 0.0f;
  }
};

}  // namespace eevee
