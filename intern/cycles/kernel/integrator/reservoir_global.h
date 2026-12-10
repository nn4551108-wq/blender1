/* SPDX-FileCopyrightText: 2026 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

// #include "util/types_normal.h"
// #include "util/types_rgbe.h" // TODO(Tri): Make sure it doesn't conflict with spectral rendering...

CCL_NAMESPACE_BEGIN

// MARK: - Must be user-faced?

/* Cap on the sample count a merged reservoir may bring, so old samples cannot dominate. */
#define RESTIR_GI_SPATIAL_M_CAP 100

/* A pixel counts as support for the selected gather sample only if its own BSDF can produce
 * that direction. */
#define RESTIR_GI_SUPPORT_USES_BSDF 1 // !!!(Tri): An addition beyond Falcor, for glossy lobes

// MARK: - ReSTIR GI (PT) reservor pass layout.

#define RESTIR_PT_X2_P 0
#define RESTIR_PT_X2_N 3
#define RESTIR_PT_GATHER_RADIANCE 4
#define RESTIR_PT_WEIGHT 7
#define RESTIR_PT_MC 8
#define RESTIR_PT_FLAG 9
#define RESTIR_PT_PDF 10
#define RESTIR_PT_PREFIX 11
#define RESTIR_PT_TARGET 14
#define RESTIR_PT_STRIDE 15

#define RESTIR_PT_AGE_SHIFT 12
#define RESTIR_PT_M_MASK ((1u << RESTIR_PT_AGE_SHIFT) - 1u)


// /* 1: Cycles' packed_normal (16 bits per axis), stored in the pass slot by bit-cast, like rgbe.f.
//  * 0: the 12-bit variant, an exact integer in the slot. */
// #define RESTIR_PT_USE_PACKED_NORMAL 1 // !!!: DEBUG ONLY

// /* The 32-bit value goes into a float slot by bit-cast, instead of being an exact integer. */
// #if RESTIR_PT_USE_PACKED_NORMAL /* Falcor uses 16 bits as well. */
// ccl_device_inline float restir_pt_encode_normal(const float3 N)
// {
//   return __uint_as_float(packed_normal(N).value);
// }

// ccl_device_inline float3 restir_pt_decode_normal(const float slot)
// {
//   packed_normal packed;
//   packed.value = __float_as_uint(slot);
//   return packed.decode();
// }

// #else /* 12-bit */

ccl_device_inline float2 restir_octahedral_wrap(const float2 v)
{
  return make_float2((1.0f - fabsf(v.y)) * (v.x >= 0.0f ? 1.0f : -1.0f),
                     (1.0f - fabsf(v.x)) * (v.y >= 0.0f ? 1.0f : -1.0f));
}

/* Octahedral encoding, the same scheme as packed_normal (types_normal.h),
 * but with 12 bits per axis instead of 16. The code is an integer below 2^24, so it round-trips
 * exactly through a float pass slot. The worst angular error is about 1e-3 rad. */
ccl_device_inline uint32_t restir_pack_normal(const float3 N)
{
  const float3 n = N / (fabsf(N.x) + fabsf(N.y) + fabsf(N.z));
  const float2 e = (n.z >= 0.0f) ? make_float2(n.x, n.y) :
                                   restir_octahedral_wrap(make_float2(n.x, n.y));
  const uint32_t x = (uint32_t)(saturatef(e.x * 0.5f + 0.5f) * 4095.0f + 0.5f);
  const uint32_t y = (uint32_t)(saturatef(e.y * 0.5f + 0.5f) * 4095.0f + 0.5f);

  return x | (y << 12);
}

ccl_device_inline float3 restir_unpack_normal(const uint32_t packed)
{
  const float2 e = make_float2((float)(packed & 0xfffu) * (2.0f / 4095.0f) - 1.0f,
                               (float)((packed >> 12) & 0xfffu) * (2.0f / 4095.0f) - 1.0f);
  float3 n = make_float3(e.x, e.y, 1.0f - fabsf(e.x) - fabsf(e.y));
  const float t = fmaxf(-n.z, 0.0f);

  n.x += (n.x >= 0.0f) ? -t : t;
  n.y += (n.y >= 0.0f) ? -t : t;
  return normalize(n);
}

// ccl_device_inline float restir_pt_encode_normal(const float3 N)
// {
//   return (float)restir_pack_normal(N);
// }

// ccl_device_inline float3 restir_pt_decode_normal(const float slot)
// {
//   return restir_unpack_normal((uint32_t)slot);
// }
// #endif



struct GlobalReservoir {
  /* The selected candidate as a final-image contribution. With a gather sample this is
   * gather_radiance * prefix, so the resampling code never needs to know about the gather point. */
  Spectrum radiance;
  float total_weight = 0.0f;
  /* Target (luminance of the radiance times the receiver's f * cos) of the selected sample.
   * total_weight / (M * target) is the contribution weight W. */
  float target;
  uint32_t path_flag;

  /* Gather point x2, the first surface hit after the primary scatter (at x1). */
  float3 x2_P;
  /* Octahedral-compressed normal. Could be a plain float3 at the cost of two more floats. */
  uint32_t x2_N;

  /* `pdf` is the BSDF pdf of that x1 scatter. pdf == 0 means BSDF pdf of the x1 scatter.
   * Always positive in a stored reservoir. */
  float pdf;

  /* Confidence weight and age in frames, for temporal & spatial reuse. */
  int M   = 1;
  /* Number of frames the sample has survived. */
  int age = 0;

  float3 rgb_to_y;
};

ccl_device_inline void global_reservoir_init(KernelGlobals kg,
                                             ccl_private GlobalReservoir *reservoir)
{
  reservoir->radiance = zero_spectrum();
  reservoir->total_weight = 0.0f;
  reservoir->target = 0.0f;
  reservoir->path_flag = 0;
  reservoir->x2_P = zero_float3();
  reservoir->x2_N = 0;
  reservoir->pdf = 0.0f;
  reservoir->M = 1;
  reservoir->age = 0;
  reservoir->rgb_to_y = float4_to_float3(kernel_data.film.rgb_to_y);
}

ccl_device_inline float global_reservoir_compute_luminance( // TODO(Tri): Remove?
    ccl_private const GlobalReservoir *reservoir, const ccl_private Spectrum &radiance)
{
  return dot(spectrum_to_rgb(radiance), reservoir->rgb_to_y);
}

ccl_device_inline bool global_reservoir_add_sample(ccl_private GlobalReservoir *reservoir,
                                                   const ccl_private Spectrum &radiance,
                                                   const float rand,
                                                   const float weight,
                                                   const float target)
{
  /* Also rejects NaN, which the comparison below would let through. */
  if (!(weight > 0.0f)) {
ccl_debug_printf("global_reservoir_add_sample() early returned false, 1!\n");
    return false;
  }

ccl_debug_printf("global_reservoir_add_sample() ADD: radiance=(%f,%f,%f) weight=%f total_before=%f rand=%f\n",
       (double)radiance.x, (double)radiance.y, (double)radiance.z,
       (double)weight, (double)reservoir->total_weight, (double)rand);

  reservoir->total_weight += weight;

  if (rand * reservoir->total_weight > weight) {
ccl_debug_printf("global_reservoir_add_sample() early returned false, 2!\n");
    return false;
  }

  reservoir->radiance = radiance;
  reservoir->target = target;

// // !!!: just enough to establish whether the path is entering it.
// ccl_debug_printf("global_reservoir_add_sample() TOTAL=%f path_flag=%d\n\n\n",
//        (double)reservoir->total_weight, reservoir->path_flag);

  return true;
}

ccl_device_inline bool global_reservoir_is_empty(
    ccl_private const GlobalReservoir *reservoir)
{
  return reservoir->total_weight == 0.0f;
  // return !(reservoir->total_weight > 0.0f);
}

ccl_device_inline bool global_reservoir_finalize(ccl_private GlobalReservoir *reservoir)
{
  if (global_reservoir_is_empty(reservoir)) {
ccl_debug_printf("global_reservoir_finalize() early returned; reservoir is empty\n");
    return false;
  }

  if (!(reservoir->target > 0.0f)) {
    reservoir->total_weight = 0.0f; return false;
  }
  /* Contribution weight W = (sum of weights) / (M * target of the selected sample).
   * `radiance` keeps the radiance leaving x2, so the final shading applies W. */
  reservoir->total_weight /= reservoir->target * (float)max(reservoir->M, 1);

  return true;
}

ccl_device_inline void global_reservoir_add_reservoir(ccl_private GlobalReservoir *reservoir,
                                                      const ccl_private GlobalReservoir &other,
                                                      const float rand,
                                                      const float target,
                                                      const float jacobian = 1.0f)
{
  /* Every merged reservoir counts its candidates, including those that found no light. */
  const int other_M = min(other.M, RESTIR_GI_SPATIAL_M_CAP);
  reservoir->M += other_M;

  if (global_reservoir_is_empty(&other)) {
ccl_debug_printf("global_reservoir_add_reservoir() early returned! other res is empty!\n\n");
    return;
  }

  /* Resampling weight: target at the receiver * contribution weight of the donor * its count
   * * Jacobian of the changed visible point. */
  const float weight = target * other.total_weight * (float)other_M * jacobian;

  if (global_reservoir_add_sample(reservoir, other.radiance, rand, weight, target)) {
    reservoir->path_flag = other.path_flag;
    reservoir->x2_P = other.x2_P;
    reservoir->x2_N = other.x2_N;
    /* Kept for the checks that need a positive scatter pdf. */
    reservoir->pdf = other.pdf;
  }
}

ccl_device_inline bool restir_unpack_reservoir_pt(KernelGlobals kg,
                                                  ccl_private GlobalReservoir *reservoir,
                                                  ccl_global float *buffer)
{
  PROFILING_INIT(kg, PROFILING_RESTIR_RESERVOIR_PASSES);

  reservoir->x2_P = make_float3(kernel_read_pass_float(buffer + RESTIR_PT_X2_P),
                                kernel_read_pass_float(buffer + RESTIR_PT_X2_P + 1),
                                kernel_read_pass_float(buffer + RESTIR_PT_X2_P + 2));
  reservoir->x2_N = (uint32_t)kernel_read_pass_float(buffer + RESTIR_PT_X2_N);

  reservoir->total_weight = kernel_read_pass_float(buffer + RESTIR_PT_WEIGHT);

  const uint32_t mc = (uint32_t)kernel_read_pass_float(buffer + RESTIR_PT_MC);
  reservoir->M = (int)(mc & RESTIR_PT_M_MASK);
  reservoir->age = (int)(mc >> RESTIR_PT_AGE_SHIFT);

  reservoir->path_flag = (uint32_t)kernel_read_pass_float(buffer + RESTIR_PT_FLAG);
  reservoir->pdf = kernel_read_pass_float(buffer + RESTIR_PT_PDF);

  const Spectrum gather_radiance = rgb_to_spectrum(make_float3(
              kernel_read_pass_float(buffer + RESTIR_PT_GATHER_RADIANCE),
              kernel_read_pass_float(buffer + RESTIR_PT_GATHER_RADIANCE + 1),
              kernel_read_pass_float(buffer + RESTIR_PT_GATHER_RADIANCE + 2)));
              
  reservoir->target = kernel_read_pass_float(buffer + RESTIR_PT_TARGET);

  /* A gather sample keeps radiance per unit throughput; the final evaluation applies the receiver's
   * own BSDF. A path without a gather sample stores its finished contribution. */
  reservoir->radiance = gather_radiance;

  /* Every reservoir holds a gather sample. A zero pdf means the slot was never written. */
  return !global_reservoir_is_empty(reservoir) && reservoir->pdf > 0.0f;
}

CCL_NAMESPACE_END