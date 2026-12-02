/* SPDX-FileCopyrightText: 2011-2022 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "kernel/film/light_passes.h"

#include "kernel/integrator/path_state.h"
#include "kernel/integrator/state_flow.h"
#include "kernel/light/light.h"
#include "kernel/light/sample.h"

#include "kernel/geom/object.h"
#include "kernel/types.h"

CCL_NAMESPACE_BEGIN

ccl_device_inline ShaderEvalResult integrate_light_forward(
    KernelGlobals kg, IntegratorState state, ccl_global float *ccl_restrict render_buffer)
{
  /* Setup light sample. */
  Intersection isect ccl_optional_struct_init;
  integrator_state_read_isect(state, &isect);

  guiding_record_light_surface_segment(kg, state, &isect);

  const float3 ray_P = INTEGRATOR_STATE(state, ray, P);
  const float3 ray_D = INTEGRATOR_STATE(state, ray, D);
  const float ray_time = INTEGRATOR_STATE(state, ray, time);
  const PathRayVisibility path_visibility = INTEGRATOR_STATE(state, path, visibility);
  const uint32_t path_flag = INTEGRATOR_STATE(state, path, flag);
  const float3 N = INTEGRATOR_STATE(state, path, mis_origin_n);

  /* Advance ray to new start distance. */
  INTEGRATOR_STATE_WRITE(state, ray, tmin) = intersection_t_offset(isect.t);

  // TODO(Tri): Change to `light_sample_from_intersection()`? No
  LightEval light_eval = light_eval_from_intersection(kg, &isect, ray_P, ray_D, N, path_flag);
  if (light_eval.eval_fac == 0.0f) {
    return SHADER_EVAL_EMPTY;
  }

// ccl_debug_printf("\n=== integrate_light_forward ENTER ===\n");
// ccl_debug_printf("bounce=%d\n", INTEGRATOR_STATE(state, path, bounce));

  /* Use visibility flag to skip lights. */
#ifdef __PASSES__
  {
    const ccl_global KernelLight *klight = &kernel_data_fetch(lights, isect.prim);
    if (!is_light_shader_visible_to_path(klight->shader_id, path_visibility, path_flag)) {
      return SHADER_EVAL_EMPTY;
    }
  }
#endif

  /* Evaluate light shader. */
  Spectrum shader_eval;
  const ShaderEvalResult eval_result = light_sample_shader_eval_forward(
      kg, state, isect.prim, ray_P, ray_D, isect.t, ray_time, shader_eval);

  if (eval_result == SHADER_EVAL_CACHE_MISS) {
    ccl_debug_printf("integrate_light_forward() early returned; eval_result == SHADER_EVAL_CACHE_MISS\n\n");
    return SHADER_EVAL_CACHE_MISS;
  }

  const float3 eval = shader_eval * light_eval.eval_fac;
  if (is_zero(eval)) {
    return SHADER_EVAL_EMPTY;
  }

// ccl_debug_printf("integrate_light_forward: light_sample_shader_eval_forward()'s eval=(%f,%f,%f)\n",
//        (double)eval.x, (double)eval.y, (double)eval.z);

  /* MIS weighting. */
  const float forward_pdf = INTEGRATOR_STATE(state, path, mis_ray_pdf);
  const float nee_pdf = light_sample_pdf_lamp(kg,
                                              state,
                                              path_visibility,
                                              path_flag,
                                              isect.prim,
                                              light_eval.pdf,
                                              ray_P);
  const float mis_weight = light_sample_mis_weight_forward(kg, forward_pdf, nee_pdf);

  guiding_record_surface_emission(kg, state, eval, mis_weight);

  const bool use_di = INTEGRATOR_STATE(state, path, bounce) == 1 &&
                      !INTEGRATOR_STATE(state, path, restir_path_diverted);
  const bool use_gi = !use_di && path_use_restir_gi(kg, state);

  /* Write to render buffer. */
  if (use_di || use_gi) {
    /* Load random number state. */
    RNGState rng_state;
    path_state_rng_load(state, &rng_state);

    /* TODO(Weizhen): TODO(Tri): this has artifacts when `num_hits > 1` due to transparent lights. */
    if (use_di) { // ???: A mirror lobe is a delta, so its evaluation is zero and the candidate contributes nothing.
      /* Reconstruct both LightSample and the ReSTIR reference */
      LightSample ls ccl_optional_struct_init;
      LightSampleReference ref = light_reference_empty();

      /* Construct LightSample and its persistent reference together. The reference
       * retains emitter-local parameters formerly stored in LightSample::u/v and is
       * the authoritative representation serialized into the ReSTIR reservoir. */
      if (light_sample_from_intersection(kg, &isect, ray_P, ray_D, N, path_flag, &ls, &ref)) {
        /* Set final PDF computed during NEE integration. */
        ls.pdf = nee_pdf;

        /* Add to DI Reservoir. */
        /* TODO(weizhen): this has artifacts when `num_hits > 1` due to transparent lights. */
        film_add_reservoir_di(kg, state, eval, ls, ref, &rng_state, render_buffer);
      }
    }
    /* GI: film_add_reservoir_pt() handles the path->ray->emissive-geometry here.
     * path->ray->miss->World/background is contained inside integrate_background(). */
    else if (use_gi) {
// ccl_debug_printf("integrate_light_forward: ABOUT TO PT INSERT, bounce=%d\n",
//        INTEGRATOR_STATE(state, path, bounce));

      const Spectrum contribution = INTEGRATOR_STATE(state, path, throughput) * eval * mis_weight;

// !!!: integrate_light_forward() insertion is evidently operating on a buffer 
// whose address does not map to the pixel that the later integrator_restir() pass considers pixel 234.
// See Buffer of `film_write_direct_light()`...

      ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer); // !!!
      /* Add to GI Reservoir. */
      film_add_reservoir_pt(kg, path_flag, contribution, &rng_state, buffer);

// ccl_debug_printf("integrate_light_forward: PT INSERT RETURNED\n");
ccl_debug_printf("integrate_light_forward: PT INSERT pixel=%u buffer=%p ptr not accessible\n",
       INTEGRATOR_STATE(state, path, render_pixel_index), buffer);
    }
  }
  /* Legacy non-ReSTIR path. */
  else {
    const ccl_global KernelLight *klight = &kernel_data_fetch(lights, isect.prim);

    film_write_surface_emission( 
        kg, state, eval, mis_weight, render_buffer, object_lightgroup(kg, klight->object_id));
  }

  return SHADER_EVAL_OK;
}

// TODO: Ensure Correctness
/* Evaluate light shader at intersection in forward path tracing. */
ccl_device void integrator_shade_light_forward(KernelGlobals kg,
                                               IntegratorState state,
                                               ccl_global float *ccl_restrict render_buffer)
{
  PROFILING_INIT(kg, PROFILING_SHADE_LIGHT_SETUP);

  const ShaderEvalResult result = integrate_light_forward(kg, state, render_buffer);
  if (result == SHADER_EVAL_CACHE_MISS) {
    integrator_path_cache_miss(state, DEVICE_KERNEL_INTEGRATOR_SHADE_LIGHT_FORWARD);
    return;
  }

  /* TODO: we could get stuck in an infinite loop if there are precision issues
   * and the same light is hit again.
   *
   * As a workaround count this as a transparent bounce. It makes some sense
   * to interpret lights as transparent surfaces (and support making them opaque),
   * but this needs to be revisited. */
  const int transparent_bounce = INTEGRATOR_STATE(state, path, transparent_bounce) + 1;
  INTEGRATOR_STATE_WRITE(state, path, transparent_bounce) = transparent_bounce;

  if (transparent_bounce >= kernel_data.integrator.transparent_max_bounce) {
    integrator_finalize_reservoir(kg, state, render_buffer); // !!!: DI Only!

    integrator_path_terminate(
        kg, state, render_buffer, DEVICE_KERNEL_INTEGRATOR_SHADE_LIGHT_FORWARD);
    return;
  }

  integrator_path_next(state,
                       DEVICE_KERNEL_INTEGRATOR_SHADE_LIGHT_FORWARD,
                       DEVICE_KERNEL_INTEGRATOR_INTERSECT_CLOSEST);

  /* TODO: in some cases we could continue directly to SHADE_BACKGROUND, but
   * probably that optimization is probably not practical if we add lights to
   * scene geometry. */
}

ccl_device ShaderEvalResult integrate_light_nee(KernelGlobals kg, IntegratorShadowState state)
{
  /* Read intersection and ray. */
  ccl_debug_printf("integrate_light_nee() ran!\n\n\n");

  Ray ray ccl_optional_struct_init;
  integrator_state_read_shadow_ray(state, &ray);
  integrator_state_read_shadow_ray_self(state, &ray);

  Intersection isect = {};
  isect.object = ray.self.light_object;
  isect.prim = ray.self.light_prim;
  isect.type = kernel_data_fetch(objects, isect.object).primitive_type;
  isect.t = ray.tmax;

  kernel_assert(isect.object != OBJECT_NONE);
  kernel_assert(isect.prim != PRIM_NONE);

  float3 eval = zero_spectrum();
  bool is_background = false;

  /* Setup shader data */
  ShaderDataCausticsStorage emission_sd_storage;
  ccl_private ShaderData *emission_sd = AS_SHADER_DATA(&emission_sd_storage);

  PROFILING_INIT_FOR_SHADER(kg, PROFILING_SHADE_LIGHT_SETUP);
  if (isect.type == PRIMITIVE_LAMP) {
    /* Lights. */
    const ccl_global KernelLight *klight = &kernel_data_fetch(lights, isect.prim);
    const LightType light_type = LightType(klight->type);

    if (light_type == LIGHT_BACKGROUND) {
      /* Background light. */
#ifdef __RAY_DIFFERENTIALS__
      const float ray_dD = ray.dD;
#else
      const float ray_dD = 0.0f;
#endif
      shader_setup_from_background(kg, emission_sd, ray.P, ray.D, ray_dD, ray.time); // !!!
      is_background = true;
    }
    else {
      /* Other light types.
       * Compute Ng and UV on demand so we don't have to store it in integrator state. */
      const float3 P = (ray.tmax == FLT_MAX) ? -ray.D : ray.P + ray.tmax * ray.D;
      float3 Ng = zero_float3();
      float2 uv = zero_float2();
      light_normal_uv_from_position(kg, klight, P, ray.D, Ng, uv);

      shader_setup_from_sample(kg,
                               emission_sd,
                               P,
                               Ng,
                               -ray.D,
                               klight->shader_id,
                               isect.object,
                               isect.prim,
                               uv.x,
                               uv.y,
                               ray.tmax,
                               ray.time,
                               false,
                               true);
    }
  }
  else {
    /* Triangles.
     * Compute UV on demand so we don't have to store it in integrator state. */
    const float2 uv = triangle_light_uv(kg, isect.object, isect.prim, ray.time, ray.P, ray.D);
    isect.u = uv.x;
    isect.v = uv.y;

    shader_setup_from_ray(kg, emission_sd, &ray, &isect);
  }

  /* Evaluate shader. */
  PROFILING_SHADER(emission_sd->object, emission_sd->shader);
  PROFILING_EVENT(PROFILING_SHADE_LIGHT_EVAL);

  /* No proper path flag, we're evaluating this for all closures. that's
   * weak but we'd have to do multiple evaluations otherwise. */
  surface_shader_eval<KERNEL_FEATURE_NODE_MASK_SURFACE_LIGHT>(
      kg, state, emission_sd, nullptr, PATH_RAY_VISIBILITY_NONE, PATH_RAY_EMISSION);

  if (emission_sd->flag & SD_CACHE_MISS) {
    return SHADER_EVAL_CACHE_MISS;
  }

  /* Evaluate emission closures. */
  eval = (is_background) ? surface_shader_background(emission_sd) :
                           surface_shader_emission(emission_sd);

  /* Probabilistic light termination.
   * Light threshold is only used without light tree. */
  if (!(kernel_data.kernel_features & KERNEL_FEATURE_LIGHT_TREE)) {
    RNGState rng_state;
    shadow_path_state_rng_load(state, &rng_state);
    const float rand_terminate = path_state_rng_light_termination(kg, &rng_state);
    const float bsdf_eval_average = INTEGRATOR_STATE(state, shadow_path, bsdf_eval_average);
    if (light_sample_terminate(kg, eval, bsdf_eval_average, rand_terminate)) {
      return SHADER_EVAL_EMPTY;
    }
  }
  else if (is_zero(eval)) {
    return SHADER_EVAL_EMPTY;
  }

  /* Update throughput. */
  INTEGRATOR_STATE(state, shadow_path, throughput) *= eval;

  return SHADER_EVAL_OK;
}

/* Evaluate light shader for next event estimation, after shade_surface and shade_volume and before
 * shadow ray intersection. Only when the light has non-constant emission. */
ccl_device void integrator_shade_light_nee(KernelGlobals kg,
                                           IntegratorShadowState state,
                                           ccl_global float *ccl_restrict /*render_buffer*/)
{
  PROFILING_INIT(kg, PROFILING_SHADE_LIGHT_SETUP);

  const ShaderEvalResult result = integrate_light_nee(kg, state);

  if (result == SHADER_EVAL_CACHE_MISS) {
    integrator_shadow_path_cache_miss(state, DEVICE_KERNEL_INTEGRATOR_SHADE_LIGHT_NEE);
  }
  else if (result == SHADER_EVAL_EMPTY) {
    integrator_shadow_path_terminate(state, DEVICE_KERNEL_INTEGRATOR_SHADE_LIGHT_NEE);
  }
  else {
    integrator_shadow_path_next(state,
                                DEVICE_KERNEL_INTEGRATOR_SHADE_LIGHT_NEE,
                                DEVICE_KERNEL_INTEGRATOR_INTERSECT_SHADOW);
  }
}

CCL_NAMESPACE_END
