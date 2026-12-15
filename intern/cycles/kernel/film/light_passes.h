/* SPDX-FileCopyrightText: 2011-2022 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "util/types_rgbe.h"

#include "kernel/integrator/path_state.h" // RNGState
#include "kernel/film/write.h"

#include "kernel/integrator/reservoir.h"
#include "kernel/integrator/shadow_catcher.h"

#include "kernel/sample/pattern.h"
#include "kernel/light/common.h" // light_reference helpers
#include "kernel/types.h"
#include "util/atomic.h"

CCL_NAMESPACE_BEGIN

/* --------------------------------------------------------------------
 * BSDF Evaluation
 *
 * BSDF evaluation result, split between diffuse and glossy. This is used to
 * accumulate render passes separately. Note that reflection, transmission
 * and volume scattering are written to different render passes, but we assume
 * that only one of those can happen at a bounce, and so do not need to accumulate
 * them separately. */

ccl_device_inline void bsdf_eval_init(ccl_private BsdfEval *eval,
                                      const ccl_private ShaderClosure *sc,
                                      const float3 wo,
                                      Spectrum value)
{
  eval->diffuse = zero_spectrum();
  eval->glossy = zero_spectrum();

  if (CLOSURE_IS_BSDF_DIFFUSE(sc->type)) {
    eval->diffuse = value;
  }
  else if (CLOSURE_IS_BSDF_GLOSSY(sc->type)) {
    eval->glossy = value;
  }
  else if (CLOSURE_IS_GLASS(sc->type)) {
    /* Glass can count as glossy or transmission, depending on which side we end up on. */
    if (dot(sc->N, wo) > 0.0f) {
      eval->glossy = value;
    }
  }

  eval->sum = value;
}

ccl_device_inline void bsdf_eval_init(ccl_private BsdfEval *eval, Spectrum value)
{
  eval->diffuse = zero_spectrum();
  eval->glossy = zero_spectrum();
  eval->sum = value;
}

ccl_device_inline void bsdf_eval_accum(ccl_private BsdfEval *eval,
                                       const ccl_private ShaderClosure *sc,
                                       const float3 wo,
                                       Spectrum value)
{
  if (CLOSURE_IS_BSDF_DIFFUSE(sc->type)) {
    eval->diffuse += value;
  }
  else if (CLOSURE_IS_BSDF_GLOSSY(sc->type)) {
    eval->glossy += value;
  }
  else if (CLOSURE_IS_GLASS(sc->type)) {
    if (dot(sc->N, wo) > 0.0f) {
      eval->glossy += value;
    }
  }

  eval->sum += value;
}

ccl_device_inline void bsdf_eval_accum(ccl_private BsdfEval *eval, Spectrum value)
{
  eval->sum += value;
}

ccl_device_inline bool bsdf_eval_is_zero(ccl_private BsdfEval *eval)
{
  return is_zero(eval->sum);
}

ccl_device_inline void bsdf_eval_mul(ccl_private BsdfEval *eval, const float value)
{
  eval->diffuse *= value;
  eval->glossy *= value;
  eval->sum *= value;
}

ccl_device_inline void bsdf_eval_mul(ccl_private BsdfEval *eval, Spectrum value)
{
  eval->diffuse *= value;
  eval->glossy *= value;
  eval->sum *= value;
}

ccl_device_inline Spectrum bsdf_eval_sum(const ccl_private BsdfEval *eval)
{
  return eval->sum;
}

ccl_device_inline Spectrum bsdf_eval_pass_diffuse_weight(const ccl_private BsdfEval *eval)
{
  /* Ratio of diffuse weight to recover proportions for writing to render pass.
   * We assume reflection, transmission and volume scatter to be exclusive. */
  return safe_divide(eval->diffuse, eval->sum);
}

ccl_device_inline Spectrum bsdf_eval_pass_glossy_weight(const ccl_private BsdfEval *eval)
{
  /* Ratio of glossy weight to recover proportions for writing to render pass.
   * We assume reflection, transmission and volume scatter to be exclusive. */
  return safe_divide(eval->glossy, eval->sum);
}

/* --------------------------------------------------------------------
 * Clamping
 *
 * Clamping is done on a per-contribution basis so that we can write directly
 * to render buffers instead of using per-thread memory, and to avoid the
 * impact of clamping on other contributions. */

ccl_device_forceinline void film_clamp_light(KernelGlobals kg,
                                             ccl_private Spectrum *L,
                                             const int bounce)
{
#ifdef __KERNEL_DEBUG_NAN__
  if (!isfinite_safe(*L)) {
    kernel_assert(!"Cycles sample with non-finite value detected");
  }
#endif
  /* Make sure all components are finite, allowing the contribution to be usable by adaptive
   * sampling convergence check, but also to make it so render result never causes issues with
   * post-processing. */
  *L = ensure_finite(*L);

#ifdef __CLAMP_SAMPLE__
  const float limit = (bounce > 0) ? kernel_data.integrator.sample_clamp_indirect :
                                     kernel_data.integrator.sample_clamp_direct;
  const float sum = reduce_add(fabs(*L));
  if (sum > limit) {
    *L *= limit / sum;
  }
#endif
}

/* --------------------------------------------------------------------
 * Pass accumulation utilities.
 */

/* --------------------------------------------------------------------
 * Adaptive sampling.
 */

// This is where the sample count is incremented in the buffer using an atomic add. This is technically the “commit” of the sample’s existence, rather than its color
ccl_device_inline int film_write_sample(KernelGlobals kg,
                                        ConstIntegratorState state,
                                        ccl_global float *ccl_restrict render_buffer,
                                        const int sample,
                                        const int sample_offset)
{
  if (kernel_data.film.pass_sample_count == PASS_UNUSED) {
    return sample;
  }

  ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);

  return atomic_fetch_and_add_uint32(
             (ccl_global uint *)(buffer) + kernel_data.film.pass_sample_count, 1) +
         sample_offset;
}

/* It must return what the initial dispatch received.
 * The initial dispatch gets old_count + sample_offset, where old_count is the value
 * before its increment. After the increment the current value is old_count + 1. */
ccl_device_inline int film_read_sample(KernelGlobals kg,
                                       ConstIntegratorState state,
                                       ccl_global float *ccl_restrict render_buffer,
                                       const int sample,
                                       const int sample_offset)
{
  if (kernel_data.film.pass_sample_count == PASS_UNUSED) {
    return sample;
  }

  ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);
  const uint count = *((ccl_global uint *)(buffer) + kernel_data.film.pass_sample_count);
  /* Substract the old value by 1. */
  return int(count) - 1 + sample_offset;
}

// This is a secondary commit used for adaptive sampling. It writes the contribution to a separate buffer to help Cycles determine if the pixel has converged.
ccl_device void film_write_adaptive_buffer(KernelGlobals kg, 
                                           const int sample,
                                           const Spectrum contribution,
                                           ccl_global float *ccl_restrict buffer)
{
  /* Adaptive Sampling. Fill the additional buffer with only one half of the samples and
   * calculate our stopping criteria. This is the heuristic from "A hierarchical automatic
   * stopping condition for Monte Carlo global illumination" except that here it is applied
   * per pixel and not in hierarchical tiles. */

  if (kernel_data.film.pass_adaptive_aux_buffer == PASS_UNUSED) {
    return;
  }

  if (sample_is_class_A(kernel_data.integrator.sampling_pattern, sample)) {
    const float3 contribution_rgb = spectrum_to_rgb(contribution);

    film_write_pass_float4(buffer + kernel_data.film.pass_adaptive_aux_buffer,
                           make_float4(contribution_rgb.x * 2.0f,
                                       contribution_rgb.y * 2.0f,
                                       contribution_rgb.z * 2.0f,
                                       0.0f));
  }
}

/* Write the volume and surface contribution for volume scattering probability guiding. */
ccl_device_inline void film_write_volume_scattering_guiding_pass(
    KernelGlobals kg,
    ccl_global float *ccl_restrict buffer,
    const PathRayVisibility path_visibility,
    const uint32_t path_flag,
    const Spectrum contribution)
{
  int pass_offset = PASS_UNUSED;
  if (path_flag & PATH_RAY_VOLUME_PRIMARY_TRANSMIT) {
    pass_offset = kernel_data.film.pass_volume_transmit;
  }
  else if (path_visibility & PATH_RAY_VISIBILITY_VOLUME_SCATTER) {
    pass_offset = kernel_data.film.pass_volume_scatter;
  }

  if (pass_offset != PASS_UNUSED) {
    film_write_pass_spectrum(buffer + pass_offset, contribution);
  }
}

/* --------------------------------------------------------------------
 * Shadow catcher.
 */

#ifdef __SHADOW_CATCHER__

/* Accumulate contribution to the Shadow Catcher pass.
 *
 * Returns truth if the contribution is fully handled here and is not to be added to the other
 * passes (like combined, adaptive sampling). */

ccl_device bool film_write_shadow_catcher(KernelGlobals kg,
                                          const uint32_t path_flag,
                                          const Spectrum contribution,
                                          ccl_global float *ccl_restrict buffer)
{
  if (!kernel_data.integrator.has_shadow_catcher) {
    return false;
  }

  kernel_assert(kernel_data.film.pass_shadow_catcher != PASS_UNUSED);
  kernel_assert(kernel_data.film.pass_shadow_catcher_matte != PASS_UNUSED);

  /* Matte pass. */
  if (kernel_shadow_catcher_is_matte_path(path_flag)) {
    film_write_pass_spectrum(buffer + kernel_data.film.pass_shadow_catcher_matte, contribution);
    /* NOTE: Accumulate the combined pass and to the samples count pass, so that the adaptive
     * sampling is based on how noisy the combined pass is as if there were no catchers in the
     * scene. */
  }

  /* Shadow catcher pass. */
  if (kernel_shadow_catcher_is_object_pass(path_flag)) {
    film_write_pass_spectrum(buffer + kernel_data.film.pass_shadow_catcher, contribution);
    return true;
  }

  return false;
}

ccl_device bool film_write_shadow_catcher_transparent(KernelGlobals kg,
                                                      const uint32_t path_flag,
                                                      const Spectrum contribution,
                                                      const float transparent,
                                                      ccl_global float *ccl_restrict buffer)
{
  if (!kernel_data.integrator.has_shadow_catcher) {
    return false;
  }

  kernel_assert(kernel_data.film.pass_shadow_catcher != PASS_UNUSED);
  kernel_assert(kernel_data.film.pass_shadow_catcher_matte != PASS_UNUSED);

  if (path_flag & PATH_RAY_SHADOW_CATCHER_BACKGROUND) {
    return true;
  }

  /* Matte pass. */
  if (kernel_shadow_catcher_is_matte_path(path_flag)) {
    const float3 contribution_rgb = spectrum_to_rgb(contribution);

    film_write_pass_float4(buffer + kernel_data.film.pass_shadow_catcher_matte,
                           make_float4(contribution_rgb, transparent));
    /* NOTE: Accumulate the combined pass and to the samples count pass, so that the adaptive
     * sampling is based on how noisy the combined pass is as if there were no catchers in the
     * scene. */
  }

  /* Shadow catcher pass. */
  if (kernel_shadow_catcher_is_object_pass(path_flag)) {
    /* NOTE: The transparency of the shadow catcher pass is ignored. It is not needed for the
     * calculation and the alpha channel of the pass contains numbers of samples contributed to a
     * pixel of the pass. */
    film_write_pass_spectrum(buffer + kernel_data.film.pass_shadow_catcher, contribution);
    return true;
  }

  return false;
}

ccl_device void film_write_shadow_catcher_transparent_only(KernelGlobals kg,
                                                           const uint32_t path_flag,
                                                           const float transparent,
                                                           ccl_global float *ccl_restrict buffer)
{
  if (!kernel_data.integrator.has_shadow_catcher) {
    return;
  }

  kernel_assert(kernel_data.film.pass_shadow_catcher_matte != PASS_UNUSED);

  /* Matte pass. */
  if (kernel_shadow_catcher_is_matte_path(path_flag)) {
    film_write_pass_float(buffer + kernel_data.film.pass_shadow_catcher_matte + 3, transparent);
  }
}

/* Write shadow catcher passes on a bounce from the shadow catcher object. */
ccl_device_forceinline void film_write_shadow_catcher_bounce_data(
    KernelGlobals kg, IntegratorState state, ccl_global float *ccl_restrict render_buffer)
{
  kernel_assert(kernel_data.film.pass_shadow_catcher_sample_count != PASS_UNUSED);
  kernel_assert(kernel_data.film.pass_shadow_catcher_matte != PASS_UNUSED);

  ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);

  /* Count sample for the shadow catcher object. */
  film_write_pass_float(buffer + kernel_data.film.pass_shadow_catcher_sample_count, 1.0f);

  /* Since the split is done, the sample does not contribute to the matte, so accumulate it as
   * transparency to the matte. */
  const Spectrum throughput = INTEGRATOR_STATE(state, path, throughput);
  film_write_pass_float(buffer + kernel_data.film.pass_shadow_catcher_matte + 3,
                        average(throughput));
}

#endif /* __SHADOW_CATCHER__ */

/* --------------------------------------------------------------------
 * Render passes.
 */

/* Write combined pass. */
ccl_device_inline void film_write_combined_pass(KernelGlobals kg, // !!!
                                                const PathRayVisibility path_visibility, // !!!
                                                const uint32_t path_flag,
                                                const int sample,
                                                const Spectrum contribution,
                                                ccl_global float *ccl_restrict buffer)
{
#ifdef __SHADOW_CATCHER__
  if (film_write_shadow_catcher(kg, path_flag, contribution, buffer)) {
    return;
  }
#endif

  if (kernel_data.film.light_pass_flag & PASSMASK(COMBINED)) {
    film_write_pass_spectrum(buffer + kernel_data.film.pass_combined, contribution);
  }

  film_write_adaptive_buffer(kg, sample, contribution, buffer);
  film_write_volume_scattering_guiding_pass(kg, buffer, path_visibility, path_flag, contribution);
}

/* Write combined pass with transparency. */
ccl_device_inline void film_write_combined_transparent_pass(
    KernelGlobals kg,
    const PathRayVisibility path_visibility,
    const uint32_t path_flag,
    const int sample,
    const Spectrum contribution,
    const float transparent,
    ccl_global float *ccl_restrict buffer)
{
#ifdef __SHADOW_CATCHER__
  if (film_write_shadow_catcher_transparent(kg, path_flag, contribution, transparent, buffer)) {
    return;
  }
#endif

  if (kernel_data.film.light_pass_flag & PASSMASK(COMBINED)) {
    const float3 contribution_rgb = spectrum_to_rgb(contribution);

    film_write_pass_float4(buffer + kernel_data.film.pass_combined,
                           make_float4(contribution_rgb, transparent));
  }

  film_write_adaptive_buffer(kg, sample, contribution, buffer);
  film_write_volume_scattering_guiding_pass(kg, buffer, path_visibility, path_flag, contribution);
}

/* Write background or emission to appropriate pass. */
ccl_device_inline void film_write_emission_or_background_pass(
    KernelGlobals kg,
    ConstIntegratorState state,
    Spectrum contribution,
    ccl_global float *ccl_restrict buffer,
    const int pass,
    const int lightgroup = LIGHTGROUP_NONE)
{
  if (!(kernel_data.film.light_pass_flag & PASS_ANY)) {
    return;
  }

#ifdef __PASSES__
  const uint32_t path_flag = INTEGRATOR_STATE(state, path, flag);
  int pass_offset = PASS_UNUSED;

  /* Denoising albedo. */
#  ifdef __DENOISING_FEATURES__
  if (path_flag & PATH_RAY_DENOISING_FEATURES) {
    if (kernel_data.film.pass_denoising_albedo != PASS_UNUSED) {
      const Spectrum denoising_feature_throughput = INTEGRATOR_STATE(
          state, path, denoising_feature_throughput);
      const Spectrum denoising_albedo = denoising_feature_throughput * contribution;
      film_write_pass_spectrum(buffer + kernel_data.film.pass_denoising_albedo, denoising_albedo);
    }
  }
#  endif /* __DENOISING_FEATURES__ */

  const bool is_shadowcatcher = (path_flag & PATH_RAY_SHADOW_CATCHER_HIT) != 0;
  if (!is_shadowcatcher && lightgroup != LIGHTGROUP_NONE &&
      kernel_data.film.pass_lightgroup != PASS_UNUSED)
  {
    film_write_pass_spectrum(buffer + kernel_data.film.pass_lightgroup + 3 * lightgroup,
                             contribution);
  }

  if (!(path_flag & PATH_RAY_ANY_PASS)) {
    /* Directly visible, write to emission or background pass. */
    pass_offset = pass;
  }
  else if (is_shadowcatcher) {
    /* Don't write any light passes for shadow catcher, for easier
     * compositing back together of the combined pass. */
    return;
  }
  else if (kernel_data.kernel_features & KERNEL_FEATURE_LIGHT_PASSES) {
    if (path_flag & PATH_RAY_SURFACE_PASS) {
      /* Indirectly visible through reflection. */
      const Spectrum diffuse_weight = INTEGRATOR_STATE(state, path, pass_diffuse_weight);
      const Spectrum glossy_weight = INTEGRATOR_STATE(state, path, pass_glossy_weight);

      /* Glossy */
      const int glossy_pass_offset = ((INTEGRATOR_STATE(state, path, bounce) == 1) ?
                                          kernel_data.film.pass_glossy_direct :
                                          kernel_data.film.pass_glossy_indirect);
      if (glossy_pass_offset != PASS_UNUSED) {
        film_write_pass_spectrum(buffer + glossy_pass_offset, glossy_weight * contribution);
      }

      /* Transmission */
      const int transmission_pass_offset = ((INTEGRATOR_STATE(state, path, bounce) == 1) ?
                                                kernel_data.film.pass_transmission_direct :
                                                kernel_data.film.pass_transmission_indirect);

      if (transmission_pass_offset != PASS_UNUSED) {
        /* Transmission is what remains if not diffuse and glossy, not stored explicitly to save
         * GPU memory. */
        const Spectrum transmission_weight = one_spectrum() - diffuse_weight - glossy_weight;
        film_write_pass_spectrum(buffer + transmission_pass_offset,
                                 transmission_weight * contribution);
      }

      /* Reconstruct diffuse subset of throughput. */
      pass_offset = (INTEGRATOR_STATE(state, path, bounce) == 1) ?
                        kernel_data.film.pass_diffuse_direct :
                        kernel_data.film.pass_diffuse_indirect;
      if (pass_offset != PASS_UNUSED) {
        contribution *= diffuse_weight;
      }
    }
    else if (path_flag & PATH_RAY_VOLUME_PASS) {
      /* Indirectly visible through volume. */
      pass_offset = (INTEGRATOR_STATE(state, path, bounce) == 1) ?
                        kernel_data.film.pass_volume_direct :
                        kernel_data.film.pass_volume_indirect;
    }
  }

  /* Single write call for GPU coherence. */
  if (pass_offset != PASS_UNUSED) {
    film_write_pass_spectrum(buffer + pass_offset, contribution);
  }
#endif /* __PASSES__ */
}

// MARK: - 

/* Zeroes a whole PT reservoir pass, so no stale pdf, prefix or gather point survives into the
 * next sample. */
ccl_device_inline void film_clear_pass_reservoir_pt(ccl_global float *ccl_restrict ptr)
{
  for (int i = 0; i < RESTIR_PT_STRIDE; i++) {
    film_overwrite_pass_float(ptr + i, 0.0f);
  }
}

/* Records the primary scatter at x1. Contributions arriving later are divided by `prefix` to get
 * the radiance leaving x2 towards x1. */
ccl_device_inline void film_write_gi_primary(KernelGlobals kg,
                                             ConstIntegratorState state,
                                             ccl_global float *ccl_restrict render_buffer,
                                             const Spectrum prefix,
                                             const float pdf)
{
  ccl_global float *pixel = film_pass_pixel_render_buffer(kg, state, render_buffer);
  ccl_global float *ptr = pixel + kernel_data.film.pass_restir_pt_reservoir;
  ccl_global float *prefix_ptr = pixel + kernel_data.film.restir_pt_prefix;

  const float3 p = spectrum_to_rgb(prefix);
  film_overwrite_pass_float(ptr + RESTIR_PT_PDF, pdf);
  film_overwrite_pass_float(prefix_ptr, p.x);
  film_overwrite_pass_float(prefix_ptr + 1, p.y);
  film_overwrite_pass_float(prefix_ptr + 2, p.z);
  /* M = 1, age = 0. */
  film_overwrite_pass_float(ptr + RESTIR_PT_MC, 1.0f);
}

/* Records the gather point x2. The last write at bounce 1 wins, which skips transparent hits. */
ccl_device_inline void film_write_gi_x2(KernelGlobals kg,
                                        ConstIntegratorState state,
                                        ccl_global float *ccl_restrict render_buffer,
                                        const float3 P,
                                        const float3 N)
{
  ccl_global float *ptr = film_pass_pixel_render_buffer(kg, state, render_buffer) +
                          kernel_data.film.pass_restir_pt_reservoir;

  film_overwrite_pass_float(ptr + RESTIR_PT_X2_P, P.x);
  film_overwrite_pass_float(ptr + RESTIR_PT_X2_P + 1, P.y);
  film_overwrite_pass_float(ptr + RESTIR_PT_X2_P + 2, P.z);

  film_overwrite_pass_float(ptr + RESTIR_PT_X2_N, (float)restir_pack_normal(N));
}

/* GI/PT counterpart of film_add_reservoir_di(): sums one indirect contribution into the pixel's
 * gather samp. Everything found after the primary scatter (forward hits & NEE) is part of the
 * radiance leaving the gather point x2, so the whole path is ONE candidate. Its selection weight
 * is its luminance, which makes finalize() leave it unscaled. */
ccl_device_inline void film_add_reservoir_pt(KernelGlobals kg,
                                             const uint32_t path_flag,
                                             const ccl_private Spectrum &contribution,
                                             ccl_global float *ccl_restrict buffer,
                                             const bool write_prev = false)
{
  kernel_assert(kernel_data.integrator.use_restir);

  ccl_global float *ptr = buffer + (write_prev ? kernel_data.film.pass_restir_pt_previous_reservoir :
                                                 kernel_data.film.pass_restir_pt_reservoir);
  ccl_global float *prefix_ptr = buffer + kernel_data.film.restir_pt_prefix;

  const float pdf = kernel_read_pass_float(ptr + RESTIR_PT_PDF);
  const Spectrum prefix = rgb_to_spectrum(
      make_float3(kernel_read_pass_float(prefix_ptr),
                  kernel_read_pass_float(prefix_ptr + 1),
                  kernel_read_pass_float(prefix_ptr + 2)));

  /* Callers only reach here on a path with a gather sample, so `pdf` is always positive. */
  kernel_assert(pdf > 0.0f);
  const float3 added = spectrum_to_rgb(safe_divide(contribution, prefix));

ccl_debug_printf("film_add_reservoir_pt(): x2_N_slot=%f: pdf=%f: path_flag=%u\n",
                 (double)kernel_read_pass_float(ptr + RESTIR_PT_X2_N), (double)pdf, path_flag);

  /* TODO(Tri): GPU. A pixel's shadow paths & its main path can reach this read-modify-write at
   * the same time, and a contribution is lost whenever two of them interleave. 
   * Use atomic adds on slots RESTIR_PT_GATHER_RADIANCE..+2, and derive the weight from them at read time? */
  const float3 gather = make_float3(
      kernel_read_pass_float(ptr + RESTIR_PT_GATHER_RADIANCE)     + added.x,
      kernel_read_pass_float(ptr + RESTIR_PT_GATHER_RADIANCE + 1) + added.y,
      kernel_read_pass_float(ptr + RESTIR_PT_GATHER_RADIANCE + 2) + added.z);

  film_overwrite_pass_float(ptr + RESTIR_PT_GATHER_RADIANCE,     gather.x);
  film_overwrite_pass_float(ptr + RESTIR_PT_GATHER_RADIANCE + 1, gather.y);
  film_overwrite_pass_float(ptr + RESTIR_PT_GATHER_RADIANCE + 2, gather.z);

  /* A fresh candidate: weight = target / scatter pdf, with the target being the luminance of the
   * gathered radiance. Finalize turns the pair into W = 1 / pdf. */
  const float target = dot(gather, float4_to_float3(kernel_data.film.rgb_to_y));
  film_overwrite_pass_float(ptr + RESTIR_PT_WEIGHT, target / pdf);
  film_overwrite_pass_float(ptr + RESTIR_PT_TARGET, target);

  /* One flag per sample. The flag of the latest contribution wins. It selects the surface or
   * volume light passes and the shadow catcher test at the final evaluation. It only differs
   * along a path when the path crosses between surface and volume scatter, which is accepted. */
  film_overwrite_pass_float(ptr + RESTIR_PT_FLAG, (float)path_flag);
}

/* Writes the reservoir in the 15-float pass layout at `ptr`. Shared by the ping-pong passes and
 * the temporal history. */
ccl_device_inline void film_write_pass_reservoir_pt_at(
    const ccl_private GlobalReservoir *reservoir, ccl_global float *ccl_restrict ptr)
{
  const float3 gather_radiance = spectrum_to_rgb(reservoir->radiance); // AKA lo

  film_overwrite_pass_float(ptr + RESTIR_PT_X2_P, reservoir->x2_P.x);
  film_overwrite_pass_float(ptr + RESTIR_PT_X2_P + 1, reservoir->x2_P.y);
  film_overwrite_pass_float(ptr + RESTIR_PT_X2_P + 2, reservoir->x2_P.z);
  film_overwrite_pass_float(ptr + RESTIR_PT_X2_N, (float)reservoir->x2_N);

  film_overwrite_pass_float(ptr + RESTIR_PT_GATHER_RADIANCE, gather_radiance.x);
  film_overwrite_pass_float(ptr + RESTIR_PT_GATHER_RADIANCE + 1, gather_radiance.y);
  film_overwrite_pass_float(ptr + RESTIR_PT_GATHER_RADIANCE + 2, gather_radiance.z);

  film_overwrite_pass_float(ptr + RESTIR_PT_WEIGHT, reservoir->total_weight);

  /* M and the age share one float (pass.cpp), so M is clamped to the 12 bits it has. */
  film_overwrite_pass_float(
      ptr + RESTIR_PT_MC,
      (float)((uint32_t)min(reservoir->M, (int)RESTIR_PT_M_MASK) |
              ((uint32_t)reservoir->age << RESTIR_PT_AGE_SHIFT)));

  film_overwrite_pass_float(ptr + RESTIR_PT_FLAG, (float)reservoir->path_flag);
  /* Persist the winner's scatter pdf: zero would turn a gather sample into a finished
   * contribution at the final evaluation. */
  film_overwrite_pass_float(ptr + RESTIR_PT_PDF, reservoir->pdf);

  film_overwrite_pass_float(ptr + RESTIR_PT_TARGET, reservoir->target);
}

ccl_device_inline ccl_global float *film_pass_reservoir_pt_history(
    KernelGlobals kg, ConstIntegratorState state, ccl_global float *ccl_restrict render_buffer)
{
  return film_pass_pixel_render_buffer(kg, state, render_buffer) +
         kernel_data.film.pass_restir_pt_history_reservoir;
}

// TODO(Tri): Bring back RGBE radiance write or not?
/* Persists a reservoir in the ping-pong or spatial pass UNFINALIZED:
 * (total_weight is the sum of weights), with the target and the primary-scatter pdf. */
ccl_device_inline void film_write_pass_reservoir_pt(KernelGlobals kg,
                                                    ConstIntegratorState state,
                                                    ccl_private GlobalReservoir *reservoir,
                                                    ccl_global float *ccl_restrict render_buffer,
                                                    const bool write_prev = false)
{
  kernel_assert(kernel_data.integrator.use_restir);

  ccl_global float *ptr = film_pass_pixel_render_buffer(kg, state, render_buffer) +
                          (write_prev ? kernel_data.film.pass_restir_pt_previous_reservoir :
                                        kernel_data.film.pass_restir_pt_reservoir);

  film_write_pass_reservoir_pt_at(reservoir, ptr);
}

/* Write the indirect light passes of a final GI sample. Mirrors the pass split at the end of
 * `film_write_direct_light`, with the lobe weights taken from the receiver's BSDF evaluated
 * toward the gather point. GI samples always have bounce >= 1, so only indirect passes apply.
 *
 * Lightgroups are not written. The light that produced the sample is not recorded. */
ccl_device_inline void film_write_gi_final_passes(KernelGlobals kg,
                                                  const uint32_t path_flag,
                                                  const Spectrum diffuse_weight,
                                                  const Spectrum glossy_weight,
                                                  Spectrum contribution,
                                                  ccl_global float *ccl_restrict buffer)
{
#ifdef __PASSES__
  if (!(kernel_data.film.light_pass_flag & PASS_ANY) ||
      !(kernel_data.kernel_features & KERNEL_FEATURE_LIGHT_PASSES))
  {
    return;
  }

  /* Like the legacy writer, keep light passes out of the shadow catcher. */
  if (path_flag & PATH_RAY_SHADOW_CATCHER_HIT) {
    return;
  }

  int pass_offset = PASS_UNUSED;

  if (path_flag & PATH_RAY_SURFACE_PASS) {
    if (kernel_data.film.pass_glossy_indirect != PASS_UNUSED) {
      film_write_pass_spectrum(buffer + kernel_data.film.pass_glossy_indirect,
                               glossy_weight * contribution);
    }

    // TODO(Tri) Transmission is what remains after diffuse and glossy
    if (kernel_data.film.pass_transmission_indirect != PASS_UNUSED) {
      const Spectrum transmission_weight = one_spectrum() - diffuse_weight - glossy_weight;
      film_write_pass_spectrum(buffer + kernel_data.film.pass_transmission_indirect,
                               transmission_weight * contribution);
    }

    pass_offset = kernel_data.film.pass_diffuse_indirect;
    if (pass_offset != PASS_UNUSED) {
      contribution *= diffuse_weight;
    }
  }
  else if (path_flag & PATH_RAY_VOLUME_PASS) {
    pass_offset = kernel_data.film.pass_volume_indirect;
  }

  if (pass_offset != PASS_UNUSED) {
    film_write_pass_spectrum(buffer + pass_offset, contribution);
  }
#endif
}

/* Whether the pixel's primary scatter recorded a gather sample. The scatter pdf is only written
 * by film_write_gi_primary(), so a zero means the path belongs to the legacy writers. */
ccl_device_inline bool film_gi_has_gather_sample(KernelGlobals kg,
                                                 ccl_global float *ccl_restrict buffer)
{
  return kernel_read_pass_float(buffer + kernel_data.film.pass_restir_pt_reservoir +
                                RESTIR_PT_PDF) > 0.0f;
}

/* Write light contribution to render buffer. */
ccl_device_inline void film_write_direct_light(KernelGlobals kg,
                                               ConstIntegratorShadowState state,
                                               ccl_global float *ccl_restrict render_buffer)
{
  /* The throughput for shadow paths already contains the light shader evaluation. */
  Spectrum contribution = INTEGRATOR_STATE(state, shadow_path, throughput);

  film_clamp_light(kg, &contribution, INTEGRATOR_STATE(state, shadow_path, bounce)); // TODO: Remove when ReSTIR's integrated

  /* Explicitly derived from the shadow state. */
  ccl_global float *buffer = film_pass_pixel_render_buffer_shadow(kg, state, render_buffer);

  const PathRayVisibility path_visibility = INTEGRATOR_STATE(state, shadow_path, visibility);
  const uint32_t path_flag = INTEGRATOR_STATE(state, shadow_path, flag);
  const int sample = INTEGRATOR_STATE(state, shadow_path, sample);

// ccl_debug_printf(
//     "film_write_direct_light(): shadow_bounce=%d: path_flag=%u: contribution=(%f, %f, %f)\n",
//     (int)INTEGRATOR_STATE(state, shadow_path, bounce),
//     INTEGRATOR_STATE(state, shadow_path, flag),
//     (double)contribution.x,
//     (double)contribution.y,
//     (double)contribution.z);

// !!!(Tri): Wrong! It would feed the legacy shadow results into the PT reservoir as well
// // ???: Wrong? GI/PT reservoir insertion point? Do inside `film_write_background()` instead?
// // !!!: >>> TEMPORARILY DISABLED
//   // TODO: Move before AO for benchmark parity?
//   // TODO(weizhen): bounce number probably doesn't work for volume.
//   if (kernel_data.integrator.use_restir && INTEGRATOR_STATE(state, shadow_path, bounce) > 0)
//   {
//     ccl_debug_printf("film_write_direct_light() Entered ReSTIR Path\n");

//     RNGState rng_state;
//     shadow_path_state_rng_load(state, &rng_state);

//     // ???: Don't need film_clamp_light() here?

//     /* TODO(weizhen): does this result in correlated samples in ReSTIR PT if branched version is
//      * used in DI? */
// // !!!: We've got another hook in integrate_light_forward() as well!!!
//     film_add_reservoir_pt(kg, path_flag, contribution, &rng_state, buffer); // !!!: Internally calls restir_unpack_reservoir_pt()
//   }
//   else {
//     ccl_debug_printf("film_write_direct_light() Entered None-ReSTIR Path\n");
//     // !!!: would call `integrate_light_forward()`:

//     film_clamp_light(kg, &contribution, INTEGRATOR_STATE(state, shadow_path, bounce));
//     /* Direct light shadow. */
//     film_write_combined_pass(kg, path_visibility, path_flag, sample, contribution, buffer);
//   }
// !!!: <<<

  /* Ambient occlusion. */
  if (path_flag & PATH_RAY_SHADOW_FOR_AO) {
    if ((kernel_data.kernel_features & KERNEL_FEATURE_AO_PASS) &&
        (path_visibility & PATH_RAY_VISIBILITY_CAMERA))
    {
      film_write_pass_spectrum(buffer + kernel_data.film.pass_ao, contribution);
    }
    if (kernel_data.kernel_features & KERNEL_FEATURE_AO_ADDITIVE) {
      const Spectrum ao_weight = INTEGRATOR_STATE(state, shadow_path, unshadowed_throughput);
      film_write_combined_pass(
          kg, path_visibility, path_flag, sample, contribution * ao_weight, buffer);
    }
    return;
  }

  /* ReSTIR GI: direct light found after the primary scatter is part of the radiance leaving the
   * gather point x2, so it joins the pixel's gather sample instead of going to the film.
   * Lightgroups are skipped, because the light is not recorded.*/
  if (restir_gi_enabled(kg) && INTEGRATOR_STATE(state, shadow_path, bounce) > 0 &&
      film_gi_has_gather_sample(kg, buffer))
  {
    film_add_reservoir_pt(kg, path_flag, contribution, buffer);
    return;
  }

  /* Paths without a gather sample (singular or transmissive primaries) use the legacy writer. */
  film_write_combined_pass(kg, path_visibility, path_flag, sample, contribution, buffer);

#ifdef __PASSES__
  if (kernel_data.film.light_pass_flag & PASS_ANY) {
    const uint32_t path_flag = INTEGRATOR_STATE(state, shadow_path, flag);

    /* Don't write any light passes for shadow catcher, for easier
     * compositing back together of the combined pass. */
    if (path_flag & PATH_RAY_SHADOW_CATCHER_HIT) {
      return;
    }

    /* Write lightgroup pass. LIGHTGROUP_NONE is ~0 so decode from unsigned to signed */
    const int lightgroup = (int)(INTEGRATOR_STATE(state, shadow_path, lightgroup)) - 1;
    if (lightgroup != LIGHTGROUP_NONE && kernel_data.film.pass_lightgroup != PASS_UNUSED) {
      film_write_pass_spectrum(buffer + kernel_data.film.pass_lightgroup + 3 * lightgroup,
                               contribution);
    }

    if (kernel_data.kernel_features & KERNEL_FEATURE_LIGHT_PASSES) {
      int pass_offset = PASS_UNUSED;

      if (path_flag & PATH_RAY_SURFACE_PASS) {
        /* Indirectly visible through reflection. */
        const Spectrum diffuse_weight = INTEGRATOR_STATE(state, shadow_path, pass_diffuse_weight);
        const Spectrum glossy_weight = INTEGRATOR_STATE(state, shadow_path, pass_glossy_weight);

        /* Glossy */
        const int glossy_pass_offset = ((INTEGRATOR_STATE(state, shadow_path, bounce) == 0) ?
                                            kernel_data.film.pass_glossy_direct :
                                            kernel_data.film.pass_glossy_indirect);
        if (glossy_pass_offset != PASS_UNUSED) {
          film_write_pass_spectrum(buffer + glossy_pass_offset, glossy_weight * contribution);
        }

        /* Transmission */
        const int transmission_pass_offset = ((INTEGRATOR_STATE(state, shadow_path, bounce) == 0) ?
                                                  kernel_data.film.pass_transmission_direct :
                                                  kernel_data.film.pass_transmission_indirect);

        if (transmission_pass_offset != PASS_UNUSED) {
          /* Transmission is what remains if not diffuse and glossy, not stored explicitly to save
           * GPU memory. */
          const Spectrum transmission_weight = one_spectrum() - diffuse_weight - glossy_weight;
          film_write_pass_spectrum(buffer + transmission_pass_offset,
                                   transmission_weight * contribution);
        }

        /* Reconstruct diffuse subset of throughput. */
        pass_offset = (INTEGRATOR_STATE(state, shadow_path, bounce) == 0) ?
                          kernel_data.film.pass_diffuse_direct :
                          kernel_data.film.pass_diffuse_indirect;
        if (pass_offset != PASS_UNUSED) {
          contribution *= diffuse_weight;
        }
      }
      else if (path_flag & PATH_RAY_VOLUME_PASS) {
        /* Indirectly visible through volume. */
        pass_offset = (INTEGRATOR_STATE(state, shadow_path, bounce) == 0) ?
                          kernel_data.film.pass_volume_direct :
                          kernel_data.film.pass_volume_indirect;
      }

      /* Single write call for GPU coherence. */
      if (pass_offset != PASS_UNUSED) {
        film_write_pass_spectrum(buffer + pass_offset, contribution);
      }
    }
  }
#endif
}

/* Write transparency to render buffer.
 *
 * Note that we accumulate transparency = 1 - alpha in the render buffer.
 * Otherwise we'd have to write alpha on path termination, which happens
 * in many places. */
ccl_device_inline void film_write_transparent(KernelGlobals kg,
                                              const uint32_t path_flag,
                                              const float transparent,
                                              ccl_global float *ccl_restrict buffer)
{
  if (kernel_data.film.light_pass_flag & PASSMASK(COMBINED)) {
    film_write_pass_float(buffer + kernel_data.film.pass_combined + 3, transparent);
  }

#ifdef __SHADOW_CATCHER__
  film_write_shadow_catcher_transparent_only(kg, path_flag, transparent, buffer);
#endif

  if (path_flag & PATH_RAY_VOLUME_PRIMARY_TRANSMIT) {
    kernel_assert(kernel_data.film.pass_volume_transmit != PASS_UNUSED);
    film_write_pass_spectrum(buffer + kernel_data.film.pass_volume_transmit,
                             make_spectrum(transparent));
  }
}

/* Write holdout to render buffer. */
ccl_device_inline void film_write_holdout(KernelGlobals kg,
                                          ConstIntegratorState state,
                                          const uint32_t path_flag,
                                          const float transparent,
                                          ccl_global float *ccl_restrict render_buffer)
{
  ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);
  film_write_transparent(kg, path_flag, transparent, buffer);
}

/* Write background contribution to render buffer.
 *
 * Includes transparency, matching film_write_transparent. */
ccl_device_inline void film_write_background(KernelGlobals kg,
                                             ConstIntegratorState state,
                                             const Spectrum L,
                                             const float transparent,
                                             const bool is_transparent_background_ray,
                                             ccl_global float *ccl_restrict render_buffer)
{
  Spectrum contribution = INTEGRATOR_STATE(state, path, throughput) * L;
  film_clamp_light(kg, &contribution, INTEGRATOR_STATE(state, path, bounce) - 1);

  ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);
  const PathRayVisibility path_visibility = INTEGRATOR_STATE(state, path, visibility);
  const uint32_t path_flag = INTEGRATOR_STATE(state, path, flag);

  if (is_transparent_background_ray) {
    film_write_transparent(kg, path_flag, transparent, buffer);
  }
  else {
    const int sample = INTEGRATOR_STATE(state, path, sample);
    film_write_combined_transparent_pass(
        kg, path_visibility, path_flag, sample, contribution, transparent, buffer);
  }

  film_write_emission_or_background_pass(kg,
                                         state,
                                         contribution,
                                         buffer,
                                         kernel_data.film.pass_background,
                                         kernel_data.background.lightgroup);
}

// MARK: - 

/* Shared serialization for both the spatial ping-pong reservoir passes and
 * the temporal history pass. */
ccl_device_inline void film_write_pass_reservoir_at(ccl_private const Reservoir *reservoir,
                                                    ccl_global float *ccl_restrict ptr)
{
  // TODO(weizhen): it is possible to compress the light sample reference. Possibly Not! we don't store any radiance here...

  film_overwrite_pass_float(ptr++, (float)reservoir->reference.type);
  film_overwrite_pass_float(ptr++, (float)reservoir->reference.flags);

  film_overwrite_pass_float(ptr++, (float)reservoir->reference.object);
  film_overwrite_pass_float(ptr++, (float)reservoir->reference.prim);

  film_overwrite_pass_float(ptr++, reservoir->reference.param.x);
  film_overwrite_pass_float(ptr++, reservoir->reference.param.y);

  film_overwrite_pass_float(ptr++, reservoir->total_weight);
  film_overwrite_pass_float(ptr++, reservoir->luminance);
  /* radiance isn't stored but rather derived via radiance_eval(); compute-for-bandwidth tradeoff. */
  film_overwrite_pass_float(ptr,   (float)reservoir->M);

  if (reservoir->luminance > 0) {
    ccl_debug_printf("film_write_pass_reservoir_at(), total_weight=%f luminance=%f, (float)M=%f\n",
          (double)reservoir->total_weight, (double)reservoir->luminance, (double)reservoir->M);
  }
}

ccl_device_inline void film_write_pass_reservoir( 
    KernelGlobals kg,
    ConstIntegratorState state,
    ccl_private const Reservoir *reservoir,
    ccl_global float *ccl_restrict render_buffer,
    const bool write_prev = false)
{
  kernel_assert(kernel_data.integrator.use_restir);

  ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);
  ccl_global float *ptr = buffer + (write_prev ?
                                        kernel_data.film.pass_restir_previous_reservoir :
                                        kernel_data.film.pass_restir_reservoir);

  film_write_pass_reservoir_at(reservoir, ptr);
}

ccl_device_inline void film_write_pass_reservoir_temporal(
    KernelGlobals kg,
    ConstIntegratorState state,
    ccl_private const Reservoir *reservoir,
    ccl_global float *ccl_restrict render_buffer)
{
  kernel_assert(kernel_data.integrator.use_restir);

  ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);
  ccl_global float *ptr = buffer + kernel_data.film.pass_restir_temporal_history_reservoir;

  film_write_pass_reservoir_at(reservoir, ptr);
}

ccl_device_inline void film_write_pass_reservoir_volume(KernelGlobals kg,
                                                        ConstIntegratorState state,
                                                        ccl_private const Reservoir *reservoir,
                                                        const float t_sample,
                                                        ccl_global float *ccl_restrict render_buffer)
{
  ccl_global float *p = film_pass_pixel_render_buffer(kg, state, render_buffer) +
                        kernel_data.film.pass_restir_volume_reservoir;

  film_write_pass_reservoir_at(reservoir, p);
  film_overwrite_pass_float(p + 9, t_sample);
}

// !!!: Called in init_from_camera; Don't we need a `film_clear_pass_reservoir_pt()` as well?
// !!!: It does not clear object prim, u, v, luminance
/* TODO(weizhen): clear data properly. */
ccl_device_inline void film_clear_pass_reservoir(KernelGlobals kg,
                                                 ConstIntegratorState state,
                                                 ccl_global float *ccl_restrict render_buffer)
{
  if (!kernel_data.integrator.use_restir) {
    return;
  }

  ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);

  /* Set DI reservoir weights to zero. */
  ccl_global float *ptr = buffer + kernel_data.film.pass_restir_reservoir + 6;

  film_overwrite_pass_float(ptr, 0.0f);

  ptr = buffer + kernel_data.film.pass_restir_previous_reservoir + 6;
  film_overwrite_pass_float(ptr, 0.0f);

  // ptr = buffer + kernel_data.film.pass_restir_temporal_history_reservoir + 6;
  // film_overwrite_pass_float(ptr, 0.0f);
  /* pass_restir_temporal_history_reservoir is deliberately NOT cleared here.
   * Unlike the DI/PT reservoirs above, this pass is write-once-per-sample
   * and it must survive across every call to integrator_init_from_camera().
   * film_write_pass_reservoir_temporal() fully overwrites all fields.
   */

  /* Clear both PT reservoirs completely. */
  film_clear_pass_reservoir_pt(buffer + kernel_data.film.pass_restir_pt_reservoir);
  film_clear_pass_reservoir_pt(buffer + kernel_data.film.pass_restir_pt_previous_reservoir);

  /* Set sd.type to zero. */
  ptr = buffer + kernel_data.film.pass_surface_data + 3;
  film_overwrite_pass_float(ptr, 0.0f);

  /* Clear the SSS exit marker. The rest is only valid when is_exit == 1. */
  if (kernel_data.film.pass_restir_sss_exit != PASS_UNUSED) {
    ptr = buffer + kernel_data.film.pass_restir_sss_exit;

// ccl_debug_printf("film_clear_pass_reservoir() CLEAR SSS px=%u marker=%f\n",
//     INTEGRATOR_STATE(state, path, render_pixel_index),
//     (double)buffer[kernel_data.film.pass_restir_sss_exit]);

    film_overwrite_pass_float(ptr, 0.0f);
    /* Clears the surface-state flag. */
    film_overwrite_pass_float(ptr + 31, 0.0f);
  }
  /* Clear the volume record & reservoir. */
  if (kernel_data.film.pass_restir_volume_record != PASS_UNUSED) {
    film_overwrite_pass_float(buffer + kernel_data.film.pass_restir_volume_record, 0.0f);
    film_overwrite_pass_float(buffer + kernel_data.film.pass_restir_volume_reservoir + 6, 0.0f);
    film_overwrite_pass_float(buffer + kernel_data.film.pass_restir_volume_previous_reservoir + 6, 0.0f);
  }
}

// MARK: - 

/* TODO(weizhen): this function is called before terminating the path. Better to move this function
   inside of `integrator_path_terminate()`. And what if multiple threads render the same pixel? */
ccl_device_inline void integrator_finalize_reservoir(KernelGlobals kg, // !!!: DI only
                                                     IntegratorState state,
                                                     ccl_global float *ccl_restrict render_buffer)
{
  const bool use_restir = kernel_data.integrator.use_restir;

const uint32_t px = INTEGRATOR_STATE(state, path, render_pixel_index); // DEBUG ONLY
const bool debug = (px % 61) == 0; // DEBUG ONLY

// ccl_debug_printf("integrator_finalize_reservoir() FIN px=%u\n", INTEGRATOR_STATE(state, path, render_pixel_index));

  if (!use_restir) {
    return;
  }

  ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer) +
                             kernel_data.film.pass_restir_reservoir;

  Reservoir reservoir;
  reservoir_init(kg, &reservoir);

  const bool unpack_ok = restir_unpack_reservoir(kg, &reservoir, buffer); // !!!: DI;

  // /* An empty reservoir should simply not be finalized/written. */
  // if (!unpack_ok) { // !!!(Tri): Ensure Correctness
  //   return;
  // }


  // ccl_debug_printf(
  //     "\n=== DI integrator_finalize_reservoir(); FINALIZE: AFTER UNPACK ===\n"
  //     "unpack_ok=%d\n"
  //     "total_weight=%f\n"
  //     "luminance=%f\n"
  //     "prim=%d object=%d flags=%u type=%d\n",
  //     (int)unpack_ok,
  //     (double)reservoir.total_weight,
  //     (double)reservoir.luminance,
  //     reservoir.reference.prim,
  //     reservoir.reference.object,
  //     reservoir.reference.flags,
  //     reservoir.reference.type);

  const bool finalize_ok = reservoir_finalize(&reservoir);

if (finalize_ok) {
  if (debug) {
  ccl_debug_printf(
      "\n=== DI integrator_finalize_reservoir(); AFTER FINALIZE px=%u ===\n\n"
      "finalize_ok=%d\n"
      "total_weight=%f\n"
      "luminance=%f\n"
      "M=%d\n"
      "prim=%d object=%d flags=%u type=%d\n",
      INTEGRATOR_STATE(state, path, render_pixel_index),
      (int)finalize_ok,
      (double)reservoir.total_weight,
      (double)reservoir.luminance,
      reservoir.M,
      reservoir.reference.prim,
      reservoir.reference.object,
      reservoir.reference.flags,
      reservoir.reference.type);
  }
}

  /* Avoid writing junk into the buffer.
   * An empty reservoir should simply not be finalized/written. */
  if (finalize_ok) {
    film_write_pass_reservoir(kg, state, &reservoir, render_buffer);
  }

  /* buffer[4] = safe_divide(buffer[4], buffer[5]); */
}

// MARK: - 

/* Write emission to render buffer. */
ccl_device_inline void film_write_volume_emission(KernelGlobals kg,
                                                  ConstIntegratorState state,
                                                  const Spectrum L,
                                                  ccl_global float *ccl_restrict render_buffer,
                                                  const int lightgroup = LIGHTGROUP_NONE)
{
  Spectrum contribution = L;
  film_clamp_light(kg, &contribution, INTEGRATOR_STATE(state, path, bounce) - 1);

  ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);
  const PathRayVisibility path_visibility = INTEGRATOR_STATE(state, path, visibility);
  const uint32_t path_flag = INTEGRATOR_STATE(state, path, flag);
  const int sample = INTEGRATOR_STATE(state, path, sample);

  film_write_combined_pass(kg, path_visibility, path_flag, sample, contribution, buffer);
  film_write_emission_or_background_pass(
      kg, state, contribution, buffer, kernel_data.film.pass_emission, lightgroup);
}

ccl_device_inline void film_write_surface_emission(KernelGlobals kg, // !!!: GI
                                                   ConstIntegratorState state,
                                                   const Spectrum L,
                                                   const float mis_weight,
                                                   ccl_global float *ccl_restrict render_buffer,
                                                   const int lightgroup = LIGHTGROUP_NONE)
{
  Spectrum contribution = INTEGRATOR_STATE(state, path, throughput) * L * mis_weight;
  film_clamp_light(kg, &contribution, INTEGRATOR_STATE(state, path, bounce) - 1);

  ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);
  const PathRayVisibility path_visibility = INTEGRATOR_STATE(state, path, visibility);
  const uint32_t path_flag = INTEGRATOR_STATE(state, path, flag);
  const int sample = INTEGRATOR_STATE(state, path, sample);

// ccl_debug_printf("film_write_surface_emission: pixel=%u buffer=%p\n",
//        INTEGRATOR_STATE(state, path, render_pixel_index), buffer);

  film_write_combined_pass(kg, path_visibility, path_flag, sample, contribution, buffer);
  film_write_emission_or_background_pass(
      kg, state, contribution, buffer, kernel_data.film.pass_emission, lightgroup);
}

ccl_device_inline void film_add_reservoir_di(
    KernelGlobals kg,
    ConstIntegratorState state,
    const Spectrum L,
    ccl_private const LightSample &ls,
    ccl_private const LightSampleReference &candidate_reference,
    ccl_private const RNGState *rng_state,
    ccl_global float *ccl_restrict render_buffer)
{
  // const bool use_restir = kernel_data.integrator.use_restir;

  /* TODO(weizhen): This might not work correctly with path guiding because
   * the value was assigned using `mis_pdf` instead of `bsdf_pdf`. */
  const float bsdf_pdf = INTEGRATOR_STATE(state, path, mis_ray_pdf);

  const bool is_direct_illumination = (INTEGRATOR_STATE(state, path, bounce) == 1);

  Reservoir reservoir;
  reservoir_init(kg, &reservoir, is_direct_illumination);

  ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer) +
                             kernel_data.film.pass_restir_reservoir;

  restir_unpack_reservoir(kg, &reservoir, buffer);

  /* The caller must supply the persistent reference together with LightSample. */
  if (!light_reference_is_valid(&candidate_reference)) {
    return;
  }

  const float geometry_term = ls.jacobian_solid_angle_to_area();
  Spectrum path_throughput = INTEGRATOR_STATE(state, path, throughput);

  if (kernel_data.film.pass_restir_sss_exit != PASS_UNUSED) {
    const ccl_global float *rec = film_pass_pixel_render_buffer(kg, state, render_buffer) +
                                  kernel_data.film.pass_restir_sss_exit;
for (size_t i = 0; i < 4; ++i) { // !!!: DEBUG ONLY; unsafe
  ccl_debug_printf("film_add_reservoir_di() rec[%d]=%f\n\n", i, (double)rec[i]);
}

    if (rec[0] > 0.0f) {
      path_throughput = safe_divide_color(
          path_throughput, rgb_to_spectrum(make_float3(rec[2], rec[3], rec[4])));

// !!!(Tri): Only runs when a BSDF-sampled bounce from the exit hits an emitter.
ccl_debug_printf("film_add_reservoir_di() path_throughput=(%f,%f,%f)\n\n",
  (double)path_throughput.x, (double)path_throughput.y, (double)path_throughput.z);
    }
    else if (rec[31] > 0.0f) {
      /* Unlike BSDF candidates, NEE candidates don’t multiply by the current path throughput,
       * which includes the volume attenuation. */
      path_throughput = safe_divide_color(
          path_throughput, rgb_to_spectrum(make_float3(rec[32], rec[33], rec[34])));
    }
  }

  const Spectrum contribution = path_throughput * bsdf_pdf * L * geometry_term;

  /* TODO(weizhen): Handle diffuse/glossy pass decomposition properly. */
  BsdfEval radiance;
  bsdf_eval_init(&radiance, contribution);

  const float rand_pick = path_branched_rng_1D(
      kg, rng_state, reservoir.num_light_samples, reservoir.max_samples, PRNG_PICK);

  reservoir_add_bsdf_sample(
      &reservoir, ls, candidate_reference, radiance, bsdf_pdf, rand_pick);

  /* M must still be 1 here (After integrate_surface_nee): unpacked from the NEE pass's reservoir. */
  kernel_assert(reservoir.M == 1);

  film_write_pass_reservoir(kg, state, &reservoir, render_buffer);
}

CCL_NAMESPACE_END
