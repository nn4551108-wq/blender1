/* SPDX-FileCopyrightText: 2011-2022 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "kernel/film/data_passes.h"
#include "kernel/film/denoising_passes.h"
#include "kernel/film/light_passes.h"

#include "kernel/integrator/guiding.h"
#include "kernel/integrator/intersect_closest.h"
#include "kernel/integrator/state_flow.h"
#include "kernel/integrator/surface_shader.h"

#include "kernel/light/light.h"
#include "kernel/light/sample.h"

#include "kernel/geom/object.h"
#include "kernel/geom/shader_data.h"

#include "kernel/types.h"

CCL_NAMESPACE_BEGIN

ccl_device void integrator_shade_background_cache_miss_set_resume_offset(IntegratorState state,
                                                                         const int resume_offset)
{
  /* Abuse prim field that is not used by shade_background. */
  INTEGRATOR_STATE_WRITE(state, isect, prim) = resume_offset;
}

ccl_device int integrator_shade_background_cache_miss_get_resume_offset(IntegratorState state)
{
  /* Abuse prim field that is not used by shade_background. */
  const int resume_offset = INTEGRATOR_STATE_WRITE(state, isect, prim);
  return (resume_offset == PRIM_NONE) ? 0 : resume_offset;
}

ccl_device Spectrum integrator_eval_background_shader(KernelGlobals kg,
                                                      IntegratorState state,
                                                      ccl_global float *ccl_restrict render_buffer,
                                                      ccl_private ShaderEvalResult &result)
{
  const int shader = kernel_data.background.surface_shader;
  const PathRayVisibility path_visibility = INTEGRATOR_STATE(state, path, visibility);
  const uint32_t path_flag = INTEGRATOR_STATE(state, path, flag);

  /* Use visibility flag to skip lights. */
  if (!is_light_shader_visible_to_path(shader, path_visibility, path_flag)) {
    result = SHADER_EVAL_EMPTY;
    return zero_spectrum();
  }

  /* Use fast constant background color if available. */
  Spectrum L = zero_spectrum();
  if (surface_shader_constant_emission(kg, shader, &L)) {
    result = SHADER_EVAL_OK;
    return L;
  }

  /* Evaluate background shader. */

  /* TODO: does aliasing like this break automatic SoA in CUDA?
   * Should we instead store closures separate from ShaderData? */
  ShaderDataTinyStorage emission_sd_storage;
  ccl_private ShaderData *emission_sd = AS_SHADER_DATA(&emission_sd_storage);

  PROFILING_INIT_FOR_SHADER(kg, PROFILING_SHADE_LIGHT_SETUP);
  shader_setup_from_background(kg,
                               emission_sd,
                               INTEGRATOR_STATE(state, ray, P),
                               INTEGRATOR_STATE(state, ray, D),
                               INTEGRATOR_STATE(state, ray, dD),
                               INTEGRATOR_STATE(state, ray, time));

  PROFILING_SHADER(emission_sd->object, emission_sd->shader);
  PROFILING_EVENT(PROFILING_SHADE_LIGHT_EVAL);
  surface_shader_eval<KERNEL_FEATURE_NODE_MASK_SURFACE_BACKGROUND>(
      kg, state, emission_sd, render_buffer, path_visibility, path_flag | PATH_RAY_EMISSION);

  result = (emission_sd->flag & SD_CACHE_MISS) ? SHADER_EVAL_CACHE_MISS : SHADER_EVAL_OK;
  return surface_shader_background(emission_sd);
}

ccl_device_inline ShaderEvalResult integrate_background(
    KernelGlobals kg, IntegratorState state, ccl_global float *ccl_restrict render_buffer)
{
  /* Accumulate transparency for transparent background. We can skip background
   * shader evaluation unless a background pass is used. */
  bool eval_background = true;
  float transparent = 0.0f;

  const PathRayVisibility path_visibility = INTEGRATOR_STATE(state, path, visibility);
  const uint32_t path_flag = INTEGRATOR_STATE(state, path, flag);
  const bool is_transparent_background_ray = kernel_data.background.transparent &&
                                             (path_flag & PATH_RAY_TRANSPARENT_BACKGROUND);

  if (is_transparent_background_ray) {
    transparent = average(INTEGRATOR_STATE(state, path, throughput));

#ifdef __PASSES__
    eval_background = (kernel_data.film.light_pass_flag & PASSMASK(BACKGROUND));
#else
    eval_background = false;
#endif
  }

#ifdef __MNEE__
  if (INTEGRATOR_STATE(state, path, mnee) & PATH_MNEE_CULL_LIGHT_CONNECTION) {
    if (kernel_data.background.use_mis) {
      for (int lamp = 0; lamp < kernel_data.integrator.num_lights; lamp++) {
        /* This path should have been resolved with mnee, it will
         * generate a firefly for small lights since it is improbable. */
        const ccl_global KernelLight *klight = &kernel_data_fetch(lights, lamp);
        if (klight->type == LIGHT_BACKGROUND && klight->use_caustics) {
          eval_background = false;
          break;
        }
      }
    }
  }
#endif /* __MNEE__ */

  /* Evaluate background shader. */
  Spectrum L = zero_spectrum();

  if (eval_background) {
    ShaderEvalResult result = SHADER_EVAL_EMPTY;
    L = integrator_eval_background_shader(kg, state, render_buffer, result);
    if (result == SHADER_EVAL_CACHE_MISS) {
      integrator_shade_background_cache_miss_set_resume_offset(state,
                                                               kernel_data.integrator.num_lights);
      return SHADER_EVAL_CACHE_MISS;
    }

    /* When using the ao bounces approximation, adjust background
     * shader intensity with ao factor. */
    if (path_state_ao_bounce(kg, state)) {
      L *= kernel_data.integrator.ao_bounces_factor;
    }

    /* Background MIS weights. */
    const float mis_weight = light_sample_mis_weight_forward_background(
        kg, state, path_visibility, path_flag);

/* TODO(Tri): ReSTIR-GI radiance is currently written only to Combined via
   integrator_evaluate_restir_pt() -> film_write_combined_pass(). It is NOT
   decomposed into pass_diffuse_indirect / pass_glossy_indirect.

 * Reason: that decomposition requires the diffuse/glossy lobe weight of the
 * *candidate-generating* bounce. GlobalReservoir::rcv_index and ::sd exist
 * as placeholders for this but are currently dead: global_reservoir_add_sample()
 * never assigns either field, so rcv_index round-trips as -1 through storage
 * and sd is never populated. There is no reconnection-vertex mechanism to
 * "wire up" yet — it would need to be built:
 *   1. a render-buffer pass to persist a shading-point snapshot at
 *      candidate-generation time (this file, in film_add_reservoir_pt callers),
 *   2. global_reservoir_add_sample() extended to write that snapshot's slot
 *      index into rcv_index only on the accept branch,
 *   3. a lobe-classification helper to re-derive diffuse/glossy weight from
 *      the stored closures at reconstruction time in integrator_evaluate_restir_pt().
 * This is a nontrivial feature addition (extra per-pixel storage and
 * bandwidth), and is deferred to a follow-up patch.
 *
 * Storing the two lobe-weight float3s directly in GlobalReservoir is
 * still considered: But it would grow the reservoir ~50%, which is
 * unacceptable for a struct resampled and copied per spatial neighbor.
 *
 * Until one of the above lands, Combined is correct but
 * diffuse_indirect/glossy_indirect AOVs will undercount ReSTIR-GI
 * contributions for affected pixels. */

// TODO(Tri): Change this, So the relevant distinction should eventually be something like: "Is this a PT candidate vertex?"
  const bool use_initial_resampling = kernel_data.integrator.use_initial_resampling &&
                                      (INTEGRATOR_STATE(state, path, bounce) > 0);

    if (use_initial_resampling) {
      /* candidate = already-integrated final pixel contribution. */
      Spectrum contribution = INTEGRATOR_STATE(state, path, throughput) * L * mis_weight;

// What bounce should we regard as the first PT candidate?
if (contribution.x > 0 || contribution.y > 0 || contribution.z > 0) {
ccl_debug_printf("BACKGROUND PT CANDIDATE pixel=%u bounce=%d L=(%f, %f, %f)\n" 
        "contribution=(%f, %f, %f)\n\n",
        INTEGRATOR_STATE(state, path, render_pixel_index), 0, // !!!: Prints for every pixel!
        (double)L.x, (double)L.y, (double)L.z, 
        (double)contribution.x, (double)contribution.y, (double)contribution.z);
}

      RNGState rng_state;
      path_state_rng_load(state, &rng_state);

      ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);
ccl_debug_printf("integrate_background() running film_add_reservoir_pt()!\n\n");
      film_add_reservoir_pt(kg, path_flag, contribution, &rng_state, buffer);

      guiding_record_background(kg, state, L, mis_weight);

      /* The reservoir now owns this contribution. Zero L so film_write_background() below does
       * not add it a second time (and without the MIS weight). */
      L = zero_spectrum();
    }
// <<<
    else {
      guiding_record_background(kg, state, L, mis_weight);
      L *= mis_weight;
    }
  }

  /* Write to render buffer. */
  // !!!: runs unconditionally & adds throughput * L to Combined
  // So indirect background light is counted twice: 1. through the reservoir with MIS 2. directly without the MIS
  // FIXED: L = zero_spectrum();
  film_write_background(kg, state, L, transparent, is_transparent_background_ray, render_buffer);
  film_write_data_passes_background(kg, state, render_buffer);

#ifdef __DENOISING_FEATURES__
  film_write_denoising_features_background(kg, state, render_buffer);
#endif

  return SHADER_EVAL_OK;
}

ccl_device_inline ShaderEvalResult integrate_sun_lights(
    KernelGlobals kg, IntegratorState state, ccl_global float *ccl_restrict render_buffer)
{
  const float3 ray_D = INTEGRATOR_STATE(state, ray, D);
  const float ray_time = INTEGRATOR_STATE(state, ray, time);
  const int lamp_offset = integrator_shade_background_cache_miss_get_resume_offset(state);

  for (int lamp = lamp_offset; lamp < kernel_data.integrator.num_lights; lamp++) {
    const ccl_global KernelLight *klight = &kernel_data_fetch(lights, lamp);

    if (klight->type != LIGHT_SUN || !(klight->shader_id & SHADER_USE_MIS)) {
      continue;
    }

    LightEval light_eval = sun_light_eval_from_intersection(klight, ray_D);
    if (light_eval.eval_fac == 0.0f) {
      continue;
    }

    /* Use visibility flag to skip lights. */
#ifdef __PASSES__
    const PathRayVisibility path_visibility = INTEGRATOR_STATE(state, path, visibility);
    const uint32_t path_flag = INTEGRATOR_STATE(state, path, flag);
    if (!is_light_shader_visible_to_path(klight->shader_id, path_visibility, path_flag)) {
      continue;
    }
#endif

#ifdef __LIGHT_LINKING__
    if (!(path_visibility & PATH_RAY_VISIBILITY_CAMERA) &&
        !light_link_object_match(kg, light_link_receiver_forward(kg, state), klight->object_id))
    {
      continue;
    }
#endif
#ifdef __SHADOW_LINKING__
    if (kernel_data_fetch(objects, klight->object_id).shadow_set_membership != LIGHT_LINK_MASK_ALL)
    {
      continue;
    }
#endif

#ifdef __MNEE__
    if (INTEGRATOR_STATE(state, path, mnee) & PATH_MNEE_CULL_LIGHT_CONNECTION) {
      /* This path should have been resolved with mnee, it will
       * generate a firefly for small lights since it is improbable. */
      if (klight->use_caustics) {
        continue;
      }
    }
#endif /* __MNEE__ */

    /* Evaluate light shader. */
    Spectrum shader_eval;
    const ShaderEvalResult eval_result = light_sample_shader_eval_forward(
        kg, state, lamp, zero_float3(), ray_D, FLT_MAX, ray_time, shader_eval);

    if (eval_result == SHADER_EVAL_CACHE_MISS) {
      integrator_shade_background_cache_miss_set_resume_offset(state, lamp);
      return SHADER_EVAL_CACHE_MISS;
    }

    const float3 eval = shader_eval * light_eval.eval_fac;
    if (is_zero(eval)) {
      continue;
    }

    /* MIS weighting. */
    const float mis_weight = light_sample_mis_weight_forward_distant(
        kg, state, path_visibility, path_flag, klight->object_id, light_eval.pdf);

    /* Write to render buffer. */
    guiding_record_background(kg, state, eval, mis_weight);
    film_write_surface_emission(
        kg, state, eval, mis_weight, render_buffer, object_lightgroup(kg, klight->object_id));
  }

  return SHADER_EVAL_OK;
}

ccl_device void integrator_shade_background(KernelGlobals kg,
                                            IntegratorState state,
                                            ccl_global float *ccl_restrict render_buffer)
{
  PROFILING_INIT(kg, PROFILING_SHADE_LIGHT_SETUP);

  /* TODO: unify these in a single loop to only have a single shader evaluation call. */
  ShaderEvalResult result = integrate_sun_lights(kg, state, render_buffer);
  if (result == SHADER_EVAL_CACHE_MISS) {
    integrator_path_cache_miss(state, DEVICE_KERNEL_INTEGRATOR_SHADE_BACKGROUND);
    return;
  }
  result = integrate_background(kg, state, render_buffer);
  if (result == SHADER_EVAL_CACHE_MISS) {
    integrator_path_cache_miss(state, DEVICE_KERNEL_INTEGRATOR_SHADE_BACKGROUND);
    return;
  }

#ifdef __SHADOW_CATCHER__
  if (INTEGRATOR_STATE(state, path, flag) & PATH_RAY_SHADOW_CATCHER_BACKGROUND) {
    /* Special case for shadow catcher where we want to fill the background pass
     * behind the shadow catcher but also continue tracing the path. */
    INTEGRATOR_STATE_WRITE(state, path, flag) &= ~PATH_RAY_SHADOW_CATCHER_BACKGROUND;
    integrator_intersect_next_kernel_after_shadow_catcher_background<
        DEVICE_KERNEL_INTEGRATOR_SHADE_BACKGROUND>(kg, state);
    return;
  }
#endif

  integrator_finalize_reservoir(kg, state, render_buffer);
  integrator_path_terminate(kg, state, render_buffer, DEVICE_KERNEL_INTEGRATOR_SHADE_BACKGROUND);
}

CCL_NAMESPACE_END
