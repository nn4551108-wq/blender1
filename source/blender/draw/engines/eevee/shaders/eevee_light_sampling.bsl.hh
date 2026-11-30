/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/**
 * Stochastic light sampling (see #133449).
 */

#pragma once

#include "eevee_closure.bsl.hh"
#include "eevee_light_eval.bsl.hh"
#include "eevee_light_iter.bsl.hh"
#include "eevee_light_lib.bsl.hh"
#include "eevee_stratified_reservoir_lib.bsl.hh"

namespace eevee::light {

/**
 * Stores a closure as one lobe around its dominant direction. Closure color is ignored.
 */
struct SampleLobe {
  /* Normal defining the horizon in the LTC evaluation of this closure. */
  float3 N;
  /* Dominant BxDF direction. */
  float3 axis;
  /* GGX alpha, 1 for cosine lobes. */
  float alpha;
  /* False if the closure is empty or its reflected light is overwritten by transmission. */
  bool has_lighting;
  /* Lower bound of the horizon term since the LTC evaluation leaks light under the horizon. */
  float horizon_floor;
  LightingType type;
};

/* `!(dot(v, v) > 0.25f)` lets NaN through on NVIDIA OpenGL. */
bool is_valid_direction(float3 v)
{
  uint length_squared_bits = floatBitsToUint(dot(v, v));
  /* Squared length in (0.25..inf). */
  return length_squared_bits > 0x3E800000u && length_squared_bits < 0x7F800000u;
}

SampleLobe sample_lobe_create(const UtilityTexture &util_tx,
                              BsdfClosure cl,
                              LightEvalContext cl_light,
                              float3 P,
                              float3 V,
                              Thickness thickness,
                              bool is_used)
{
  const bool is_ggx = cl.type == CLOSURE_BSDF_MICROFACET_GGX_REFLECTION_ID ||
                      cl.type == CLOSURE_BSDF_MICROFACET_GGX_REFRACTION_ID ||
                      cl.type == CLOSURE_BSDF_THIN_GLASS_TRANSMISSION_ID;
  float3 N = float3(cl_light.N);
  float3 axis = N;
  float alpha = 1.0f;
  if (is_ggx) {
    LightProbeRay ray = bxdf_lightprobe_ray(util_tx, cl, P, V, thickness);
    axis = normalize(ray.dominant_direction);
    alpha = clamp(square(ray.perceptual_roughness), 1e-3f, 1.0f);
  }
  /* Refraction past total internal reflection gives a NaN direction. */
  if (!is_valid_direction(N)) {
    N = float3(0.0f, 0.0f, 1.0f);
  }
  if (!is_valid_direction(axis)) {
    axis = N;
  }
  return {
      .N = N,
      .axis = axis,
      .alpha = alpha,
      .has_lighting = is_used && cl.type != CLOSURE_NONE_ID,
      .horizon_floor = (cl_light.type == LIGHT_TRANSLUCENT_WITH_THICKNESS) ? 1.0f : 0.1f,
      .type = cl_light.type,
  };
}

float sample_lobe_eval(SampleLobe lobe, LightData light, float3 L, float sin_angular_radius)
{
  float horizon = saturate((dot(lobe.N, L) + sin_angular_radius) / max(lobe.alpha, 0.125f));
  horizon = max(horizon, lobe.horizon_floor);
  /* Increase roughness with the light size as per "Real Shading in Unreal Engine 4" equation 10.
   * https://blog.selfshadow.com/publications/s2013-shading-course/karis/s2013_pbs_epic_notes_v2.pdf
   */
  float a2 = square(min(1.0f, lobe.alpha + 0.5f * sin_angular_radius));
  float NH2 = 0.5f + 0.5f * dot(lobe.axis, L);
  float D = a2 / (M_PI * square(1.0f + (a2 - 1.0f) * NH2));
  /* Polynomial fit so that a lobe along the normal integrates to about 1 for a small light. */
  float norm = 0.25f + a2 * (0.33f + 0.26f * a2);
  /* Mask anything above 3. See LIGHT_TRANSLUCENT_WITH_THICKNESS. */
  return float(lobe.has_lighting) * light.power_factor[lobe.type & 3u] * horizon * D * norm;
}

struct SampleSurface {
  float3 P;
  uchar receiver_light_set;
  bool use_transmission;
  SampleLobe lobe0;
  SampleLobe lobe1;
  SampleLobe lobe2;
  /* Transmission side of the first closure. */
  SampleLobe lobe_tr;
};

/**
 * Cheap estimate of the contribution of \a light to the closures of \a surf.
 * Must be positive wherever the light contributes to get picked.
 */
float sample_weight(LightEvalData &srt,
                    LightData light,
                    const bool is_directional,
                    SampleSurface surf)
{
  if (!light_linking_affects_receiver(light.light_set_membership, surf.receiver_light_set)) {
    return 0.0f;
  }
  LightVector lv = LightVector::get(light, is_directional, surf.P);
  float attenuation = light_attenuation_surface(light, is_directional, lv);
  if (attenuation < LIGHT_ATTENUATION_THRESHOLD) {
    return 0.0f;
  }
  float sin_angular_radius;
  if (is_directional) {
    float r = light.sun.shape_radius;
    sin_angular_radius = r * inversesqrt(1.0f + r * r);
  }
  else {
    sin_angular_radius = min(1.0f, light_shape_radius(light) / lv.dist);
  }
  float lobe_sum = 1e-3f + sample_lobe_eval(surf.lobe0, light, lv.L, sin_angular_radius);
  if (srt.constants.light_closure_eval_count_reflect > 1) [[static_branch]] {
    lobe_sum += sample_lobe_eval(surf.lobe1, light, lv.L, sin_angular_radius);
  }
  if (srt.constants.light_closure_eval_count_reflect > 2) [[static_branch]] {
    lobe_sum += sample_lobe_eval(surf.lobe2, light, lv.L, sin_angular_radius);
  }
  if (surf.use_transmission) {
    lobe_sum += sample_lobe_eval(surf.lobe_tr, light, lv.L, sin_angular_radius);
  }
  /* Irradiance on a surface facing the light, summed over RGB, treating the light as a point.
   * Area lights are also scaled by their size (see `Light::point_radiance_get()`).
   * Based on "Stochastic Tile-Based Lighting in HypeHype" (page 18). */
  float irradiance = reduce_add(light.color) * light.point_power * attenuation *
                     light_point_light(light, is_directional, lv);
  return irradiance * lobe_sum;
}

struct LightSample {
  uint light_id;
  /* Zero if nothing was picked. */
  float inv_chance;
};

struct LightSampleList {
  LightSample samples[LIGHT_SAMPLE_COUNT];
};

struct SampleCtx {
  SampleSurface surf;
  StratifiedReservoir reservoir;

  void eval_directional(LightEvalData &srt, uint l_idx, LightData light)
  {
    reservoir.add(l_idx, sample_weight(srt, light, true, surf));
  }

  void eval_local(LightEvalData &srt, uint l_idx, LightData light)
  {
    reservoir.add(l_idx, sample_weight(srt, light, false, surf));
  }
};

template void foreach_visible<SampleCtx, LightEvalData>(
    const LightRenderData &, float2, float, SampleCtx &, LightEvalData &);

/* \a rand must be different for each pixel and sample. */
LightSampleList sample(LightRenderData &lrd,
                       LightEvalData &lrt,
                       float2 pixel,
                       float linear_view_z,
                       SampleSurface surf,
                       float rand)
{
  SampleCtx ctx = {.surf = surf, .reservoir = StratifiedReservoir::create(floatBitsToUint(rand))};
  foreach_visible(lrd, pixel, linear_view_z, ctx, lrt);

  LightSampleList list = {};
  for (int i = 0; i < LIGHT_SAMPLE_COUNT; i++) [[unroll]] {
    LightSample picked = {.light_id = ctx.reservoir.slots.chosen_id[i],
                          .inv_chance = ctx.reservoir.inv_chance(i)};
    list.samples[i] = picked;
  }
  return list;
}

/* Same as eval_reflection() and eval_transmission() but only for the picked lights. */
template<bool is_transmission>
void eval_samples(EvalCtx<is_transmission> &ctx,
                  LightEvalData &lrt,
                  LightRenderData &lrd,
                  LightSampleList list)
{
  for (int i = 0; i < LIGHT_SAMPLE_COUNT; i++) {
    LightSample light_sample = list.samples[i];
    if (light_sample.inv_chance == 0.0f) {
      continue;
    }
    LightData light = lrd.light_buf[light_sample.light_id];
    /* Directional lights are stored after the local ones. */
    const bool is_directional = light_sample.light_id >= lrd.light_cull_buf.local_lights_len;
    light.color *= light_sample.inv_chance;
    ctx.light_eval_single(lrt, light, is_directional);
  }
}

template void eval_samples<true>(EvalCtx<true> &,
                                 LightEvalData &,
                                 LightRenderData &,
                                 LightSampleList);
template void eval_samples<false>(EvalCtx<false> &,
                                  LightEvalData &,
                                  LightRenderData &,
                                  LightSampleList);

}  // namespace eevee::light
