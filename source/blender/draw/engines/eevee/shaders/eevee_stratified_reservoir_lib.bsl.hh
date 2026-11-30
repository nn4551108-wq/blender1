/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/**
 * Pick up to LIGHT_SAMPLE_COUNT candidates using Stratified Reservoir Sampling (SRS).
 *
 * Based on "Stochastic Tile-Based Lighting in HypeHype" (page 19)
 * by Jarkko Lempiäinen
 * https://advances.realtimerendering.com/s2025/content/s2025_stb_lighting_v1.1_notes.pdf
 */

#pragma once

#include "eevee_defines.hh"
#include "eevee_sampling_lib.bsl.hh"

namespace eevee {

struct StratifiedReservoirSlots {
  uint chosen_id[LIGHT_SAMPLE_COUNT];
  /* Zero if the slot is empty. */
  float chosen_weight[LIGHT_SAMPLE_COUNT];
  float total_weight[LIGHT_SAMPLE_COUNT];
};

struct StratifiedReservoir {
  uint count;
  uint offset;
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

  void add(uint candidate, float candidate_weight)
  {
    /* `!(candidate_weight > 0.0f)` lets NaN through on NVIDIA OpenGL. */
    if (floatBitsToUint(candidate_weight) - 0x00800000u >= 0x7F000000u) {
      return;
    }
    uint index = count % uint(LIGHT_SAMPLE_COUNT);
    if (index == 0u && count > 0u) {
      offset = uint(random_next() * float(LIGHT_SAMPLE_COUNT));
    }
    uint slot = (index + offset) % uint(LIGHT_SAMPLE_COUNT);
    float rand = random_next();
    count++;
    /* Go through all slots to avoid non-constant indexing. */
    for (int i = 0; i < LIGHT_SAMPLE_COUNT; i++) [[unroll]] {
      if (uint(i) == slot) {
        slots.total_weight[i] += candidate_weight;
        if (rand * slots.total_weight[i] <= candidate_weight) {
          slots.chosen_id[i] = candidate;
          slots.chosen_weight[i] = candidate_weight;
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
