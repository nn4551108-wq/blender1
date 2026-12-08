/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "eevee_stratified_reservoir_lib.bsl.hh"
#include "gpu_shader_test_lib.bsl.hh"

[[compute, local_size(1)]]
void eevee_test_stratified_reservoir_main(
    [[resource_table]] [[maybe_unused]] const ShaderTestOutput &srt)
{
  TEST(eevee_stratified_reservoir, NonPositiveWeights)
  {
    eevee::StratifiedReservoir reservoir = eevee::StratifiedReservoir::create(0u);
    reservoir.add(0u, 0.0f);
    reservoir.add(1u, -1.0f);
    EXPECT_EQ(reservoir.count, 0u);
    EXPECT_EQ(reservoir.inv_chance(0), 0.0f);

    reservoir.add(2u, 1.0f);
    reservoir.add(3u, 2.0f);
    EXPECT_EQ(reservoir.count, 2u);
    EXPECT_EQ(uint2(reservoir.slots.chosen_id[0], reservoir.slots.chosen_id[1]), uint2(2u, 3u));
    EXPECT_NEAR(float2(reservoir.inv_chance(0), reservoir.inv_chance(1)), float2(1.0f), 1e-5f);
  }

  TEST(eevee_stratified_reservoir, FewLights)
  {
    eevee::StratifiedReservoir reservoir = eevee::StratifiedReservoir::create(1u);
    reservoir.add(10u, 0.5f);
    reservoir.add(11u, 4.0f);
    reservoir.add(12u, 0.001f);
    EXPECT_EQ(uint3(reservoir.slots.chosen_id[0],
                    reservoir.slots.chosen_id[1],
                    reservoir.slots.chosen_id[2]),
              uint3(10u, 11u, 12u));
    EXPECT_NEAR(float3(reservoir.inv_chance(0), reservoir.inv_chance(1), reservoir.inv_chance(2)),
                float3(1.0f),
                1e-5f);
    EXPECT_NEAR(float4(reservoir.inv_chance(3),
                       reservoir.inv_chance(4),
                       reservoir.inv_chance(5),
                       reservoir.inv_chance(6)),
                float4(0.0f),
                1e-5f);
    EXPECT_EQ(reservoir.inv_chance(7), 0.0f);
  }

  TEST(eevee_stratified_reservoir, SlotAssignment)
  {
    uint added_twice = 0u;
    uint first_batch_in_order = 0xFFu;
    uint one_per_batch = 0xFFu;
    uint chosen_from_slot = 0xFFu;
    for (uint seed = 0u; seed < 16u; seed++) {
      eevee::StratifiedReservoir reservoir = eevee::StratifiedReservoir::create(seed);
      for (int i = 0; i < 3 * LIGHT_SAMPLE_COUNT; i++) {
        reservoir.add(uint(i), float(1u << uint(i)));
      }
      uint added = 0u;
      for (int i = 0; i < LIGHT_SAMPLE_COUNT; i++) {
        /* Bit `n` of `mask` is set if light `n` was added to slot `i`. */
        uint mask = uint(reservoir.slots.total_weight[i]);
        added_twice |= added & mask;
        added |= mask;
        if ((mask & 0xFFu) != (1u << uint(i))) {
          first_batch_in_order &= ~(1u << uint(i));
        }
        if (bitCount((mask >> 8u) & 0xFFu) != 1 || bitCount((mask >> 16u) & 0xFFu) != 1) {
          one_per_batch &= ~(1u << uint(i));
        }
        if (((mask >> reservoir.slots.chosen_id[i]) & 1u) == 0u) {
          chosen_from_slot &= ~(1u << uint(i));
        }
      }
    }
    EXPECT_EQ(added_twice, 0u);
    EXPECT_EQ(first_batch_in_order, 0xFFu);
    EXPECT_EQ(one_per_batch, 0xFFu);
    EXPECT_EQ(chosen_from_slot, 0xFFu);
  }

  TEST(eevee_stratified_reservoir, SlotOffset)
  {
    /* First light of the second batch. Its slot should be uniformly random. */
    constexpr int seed_count = 8192;
    float slot_frequency[LIGHT_SAMPLE_COUNT];
    for (int i = 0; i < LIGHT_SAMPLE_COUNT; i++) {
      slot_frequency[i] = 0.0f;
    }
    for (int seed = 0; seed < seed_count; seed++) {
      eevee::StratifiedReservoir reservoir = eevee::StratifiedReservoir::create(uint(seed));
      for (int i = 0; i < LIGHT_SAMPLE_COUNT + 1; i++) {
        reservoir.add(uint(i), 1.0f);
      }
      for (int i = 0; i < LIGHT_SAMPLE_COUNT; i++) {
        if (reservoir.slots.total_weight[i] == 2.0f) {
          slot_frequency[i] += 1.0f / float(seed_count);
        }
      }
    }
    float max_error = 0.0f;
    for (int i = 0; i < LIGHT_SAMPLE_COUNT; i++) {
      max_error = max(max_error, abs(slot_frequency[i] - 1.0f / float(LIGHT_SAMPLE_COUNT)));
    }
    EXPECT_NEAR(max_error, 0.0f, 0.015f);
  }

  TEST(eevee_stratified_reservoir, Unbiased)
  {
    /* The values of the chosen lights times `inv_chance()` should sum to the total value on
     * average. */
    constexpr int light_count = 20;
    constexpr int seed_count = 8192;
    float total_value = 0.0f;
    for (int i = 0; i < light_count; i++) {
      total_value += (1.0f + float((i * 7) % 10)) * (0.5f + float((i * 3) % 10) / 10.0f);
    }
    float average = 0.0f;
    for (int seed = 0; seed < seed_count; seed++) {
      eevee::StratifiedReservoir reservoir = eevee::StratifiedReservoir::create(uint(seed));
      for (int i = 0; i < light_count; i++) {
        reservoir.add(uint(i), 1.0f + float((i * 7) % 10));
      }
      float sum = 0.0f;
      for (int i = 0; i < LIGHT_SAMPLE_COUNT; i++) {
        uint id = reservoir.slots.chosen_id[i];
        float value = (1.0f + float((id * 7u) % 10u)) * (0.5f + float((id * 3u) % 10u) / 10.0f);
        sum += value * reservoir.inv_chance(i);
      }
      average += sum / float(seed_count);
    }
    EXPECT_NEAR(average / total_value, 1.0f, 0.005f);
  }
}

PipelineCompute eevee_test_stratified_reservoir(eevee_test_stratified_reservoir_main);
