/* SPDX-FileCopyrightText: 2026 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "kernel/integrator/restir_common.h"
#include "kernel/integrator/reservoir.h"
#include "kernel/integrator/state.h"

CCL_NAMESPACE_BEGIN

/* Jacobian of reusing a gather sample at another visible point. The ratio of the solid angle
 * measures (cos / distance²), taken at the gather point. Zero if the mapping is degenerate. */
ccl_device_inline float restir_gi_jacobian(KernelGlobals kg,
                                           const float3 receiver_x1,
                                           const float3 donor_x1,
                                           const float3 x2,
                                           const float3 x2_N)
{
  const float3 to_receiver = receiver_x1 - x2;
  const float3 to_donor = donor_x1 - x2;

  const float distance_receiver_sq = len_squared(to_receiver);
  const float distance_donor_sq = len_squared(to_donor);
  if (!(distance_receiver_sq > 0.0f) || !(distance_donor_sq > 0.0f)) {
    return 0.0f;
  }

  const float cos_receiver = dot(x2_N, to_receiver) * inversesqrtf(distance_receiver_sq);
  const float cos_donor = dot(x2_N, to_donor) * inversesqrtf(distance_donor_sq);
  /* Either side seeing the **gather point from behind** or **edge-on**, is degenerate mapping. */
  if (!(cos_receiver > 0.0f) || !(cos_donor > 1e-4f)) {
    return 0.0f;
  }

  const float jacobian = (cos_receiver * distance_donor_sq) / (cos_donor * distance_receiver_sq);
  /* Optional cap, 0 disables. */
  const float max_jacobian = kernel_data.integrator.restir_gi_jacobian_clamp;
  return (max_jacobian > 0.0f) ? min(jacobian, max_jacobian) : jacobian;
}

/* Whether the segment from the receiver's visible point to the gather point is occluded.
 * (Excluding transparent shadows & volume bounds)
 * The end is shortened so the surface at gather point itself does not count as an occluder. */
ccl_device_inline bool restir_gi_segment_blocked(KernelGlobals kg,
                                                 const ccl_private ShaderData *receiver_sd,
                                                 const float3 x2_P)
{
  const float3 to_x2 = x2_P - receiver_sd->P;
  const float distance = len(to_x2);
  if (!(distance > 0.0f)) {
    return false;
  }
  const float3 direction = to_x2 / distance;

  Ray ray ccl_optional_struct_init;
  ray.P = integrate_surface_ray_offset(kg, receiver_sd, receiver_sd->P, direction);
  ray.D = direction;
  ray.tmin = 0.0f;
  ray.tmax = 0.999f * len(x2_P - ray.P);
  ray.time = receiver_sd->time;

  ray.self.object = OBJECT_NONE;
  ray.self.prim = PRIM_NONE;
  ray.self.light_object = OBJECT_NONE;
  ray.self.light_prim = PRIM_NONE;

#ifdef __RAY_DIFFERENTIALS__
  ray.dP = differential_zero_compact();
  ray.dD = differential_zero_compact();
#endif

  return light_ray_blocked_for_candidate(kg, &ray);
}

/* Target function of a gather sample at the receiver: luminance of the radiance leaving x2 times
 * the receiver's f * cos toward x2. Zero when the receiver cannot produce that direction. */
ccl_device_inline float restir_gi_target(KernelGlobals kg,
                                         IntegratorState state,
                                         ccl_private ShaderData *receiver_sd,
                                         const ccl_private GlobalReservoir *luminance_weights,
                                         const float3 x2_P,
                                         const Spectrum radiance,
                                         const bool check_visibility)
{
  const float3 to_x2 = x2_P - receiver_sd->P;
  const float distance = len(to_x2);
  if (!(distance > 0.0f)) {
    return 0.0f;
  }

  BsdfEval receiver_eval;
  bsdf_eval_init(&receiver_eval, zero_spectrum());
  /* No light-shader exclusion flags apply to an indirect gather. */
  surface_shader_bsdf_eval(kg, state, receiver_sd, to_x2 / distance, &receiver_eval, 0);

  const float target = global_reservoir_compute_luminance(
      luminance_weights, radiance * bsdf_eval_sum(&receiver_eval));

  /* Visibility costs a ray, so only trace for candidates that can still contribute. */
  if (check_visibility && target > 0.0f && restir_gi_segment_blocked(kg, receiver_sd, x2_P)) {
    return 0.0f;
  }
  return target;
}

// !!!: Experimental: the BSDF test keeps glossy lobes from losing energy under spatial reuse.
/* Whether the pixel could have produced the selected gather sample. */
ccl_device_inline bool restir_gi_pixel_supports_sample(
    KernelGlobals kg,
    IntegratorState state,
    const uint32_t pixel,
    const ccl_private GlobalReservoir *selected,
    ccl_global float *ccl_restrict render_buffer)
{
#if RESTIR_GI_SUPPORT_USES_BSDF
  SpatialReservoir pixel_surface;
  spatial_reservoir_init(kg, &pixel_surface);
  if (!integrator_restir_unpack_shader(kg, &pixel_surface, pixel, render_buffer)) {
    return false;
  }
  shader_data_setup_from_restir(kg, state, &pixel_surface, render_buffer);

  return restir_gi_target(kg, state, &pixel_surface.sd, selected, selected->x2_P,
                          selected->radiance, kernel_data.integrator.restir_unbiased) > 0.0f;
#else
  ShaderData pixel_sd;
  if (!integrator_restir_unpack_shader(kg, &pixel_sd, pixel, render_buffer)) {
    return false;
  }

  /* Facing: the gather point must lie above this pixel's surface. */
  if (!(dot(pixel_sd.N, selected->x2_P - pixel_sd.P) > 0.0f)) {
    return false;
  }

  return !(kernel_data.integrator.restir_unbiased &&
           restir_gi_segment_blocked(kg, &pixel_sd, selected->x2_P));
#endif
}

/* Pairwise MIS of one reused gather sample against the canonical sample. `other_mis` is the
 * reused sample's share. `receiver_sd` is the current visible point
 * and `other_sd` the visible point the reused sample came from. */
ccl_device_inline void restir_gi_pairwise_mis(KernelGlobals kg,
                                              IntegratorState state,
                                              ccl_private ShaderData *receiver_sd,
                                              ccl_private ShaderData *other_sd,
                                              const ccl_private GlobalReservoir &canonical,
                                              const ccl_private GlobalReservoir &other,
                                              const float canonical_target,
                                              const float other_target,
                                              const float jacobian,
                                              ccl_private float *other_mis,
                                              ccl_private float *canonical_mis)
{
  const float other_count = (float)other.M;
  const float canonical_count = (float)max(canonical.M, 1);

  const uint32_t render_pixel_index = INTEGRATOR_STATE(state, path, render_pixel_index);

  /* The reused sample's target at its own visible point, in this pixel's measure
   * (divided by Jacobian) against its target here. */
  const float other_at_other = restir_gi_target(
      kg, state, other_sd, &other, other.x2_P, other.radiance, false);
  *other_mis = reservoir_pairwise_mis_weight(
      other_at_other / jacobian, other_target, other_count, canonical_count);

  /* The canonical sample as the other pixel would see it. */
  float canonical_at_other = 0.0f;
  const float canonical_jacobian = restir_gi_jacobian(
      kg, other_sd->P, receiver_sd->P, canonical.x2_P, restir_unpack_normal(canonical.x2_N));
  if (canonical_jacobian > 0.0f) {
    canonical_at_other = canonical_jacobian * restir_gi_target(kg, state, other_sd, &canonical,
                                                               canonical.x2_P, canonical.radiance,
                                                               false);
  }
  *canonical_mis = 1.0f - reservoir_pairwise_mis_weight(
                              canonical_at_other, canonical_target, other_count, canonical_count);

    ccl_debug_printf(
        "restir_gi_pairwise_mis(): pixel=%u: other_count=%f: canonical_count=%f: \n"
        "other_stored_target=%f: other_at_other=%f: other_target=%f: \n"
        "canonical_at_other=%f: canonical_target=%f \n\n",
        render_pixel_index,
        (double)other_count,
        (double)canonical_count,
        (double)other.target,
        (double)other_at_other,
        (double)other_target,
        (double)canonical_at_other,
        (double)canonical_target);
}


// MARK: - Main

/* Sum of the sample counts of every pixel that could've produced the selected gather sample.
 * Its own BSDF toward the gather point is positive & with restir_unbiased, the gather
 * point is visible from it. The canonical pixel always counts.
 * Dividing the merged weight by this sum instead of the *plain-count* keeps pixels that could not 
 * have produced the sample, from diluting it. */
ccl_device_noinline int streaming_pt_support_count(KernelGlobals kg,
                                                   IntegratorState state,
                                                   const ccl_private SpatialResampling *resampling,
                                                   const ccl_private GlobalReservoir *selected,
                                                   const int canonical_M,
                                                   ccl_private ShaderData *receiver_sd,
                                                   const ccl_private RNGState *rng_state,
                                                   const int samples,
                                                   ccl_global float *ccl_restrict render_buffer)
{
  const bool read_prev = INTEGRATOR_STATE(state, path, spatial_iteration) % 2;

  const int spatial_max_samples = kernel_data.integrator.restir_gi_spatial_max_samples;
  int support = min(canonical_M, spatial_max_samples);

  for (int i = 1; i < samples; i++) {
    const float4 rand = path_branched_rng_4D(
        kg,
        rng_state,
        INTEGRATOR_STATE(state, path, spatial_iteration) * samples + i,
        kernel_data.integrator.restir_spatial_iterations * samples,
        PRNG_SPATIAL_RESAMPLING);

    GlobalReservoir neighbor;
    global_reservoir_init(kg, &neighbor);

    float3 neighbor_x1 = zero_float3();
    uint32_t neighbor_pixel = 0;
    const uint32_t render_pixel_index = INTEGRATOR_STATE(state, path, render_pixel_index);

    if (!restir_unpack_neighbor(kg,
                                resampling,
                                receiver_sd,
                                render_pixel_index,
                                &neighbor,
                                &neighbor_x1,
                                &neighbor_pixel,
                                i,
                                float4_to_float3(rand),
                                render_buffer,
                                read_prev))
    {
      continue;
    }

    /* A neighbor that found light but cannot be mapped was not a candidate, so it is not 
     * part of the support either (Same rule as the merge). */
    global_reservoir_finalize(&neighbor);
    if (!global_reservoir_is_empty(&neighbor) &&
        !(restir_gi_jacobian(kg,
                             receiver_sd->P,
                             neighbor_x1,
                             neighbor.x2_P,
                             restir_unpack_normal(neighbor.x2_N)) > 0.0f))
    {
      continue;
    }

    /* Could this neighbor's own surface have produced the selected sample? */
    if (restir_gi_pixel_supports_sample(kg, state, neighbor_pixel, selected, render_buffer)) {
      support += min(neighbor.M, spatial_max_samples);
    }
  }

  return support;
}

/* Pairwise MIS spatial merge of the gather samples of the neighbors with the canonical one
 * (Falcor's pairwise RMIS). Neighbors are merged first, each weighted by its share against the
 * canonical sample, and the canonical sample is merged last with the weight the neighbors left
 * it. The weights already normalize the sum, so no sample-count division follows. */
ccl_device_noinline void streaming_pt_pairwise(KernelGlobals kg,
                                               IntegratorState state,
                                               const ccl_private SpatialResampling *resampling,
                                               ccl_private SpatialReservoir *receiver,
                                               const ccl_private GlobalReservoir &canonical,
                                               const float canonical_target,
                                               ccl_private GlobalReservoir *reservoir,
                                               const ccl_private RNGState *rng_state,
                                               const int samples,
                                               ccl_global float *ccl_restrict render_buffer)
{
  const int iteration = INTEGRATOR_STATE(state, path, spatial_iteration);
  const bool read_prev = iteration % 2;
  const bool check_visibility = kernel_data.integrator.restir_unbiased;

  const int spatial_max_samples = kernel_data.integrator.restir_gi_spatial_max_samples;
  const float canonical_count = (float)max(min(canonical.M, spatial_max_samples), 1);
  const float neighbor_domains = (float)max(samples - 1, 1);

  int valid_neighbors = 0;
  float canonical_mis = 1.0f;

  const uint32_t render_pixel_index = INTEGRATOR_STATE(state, path, render_pixel_index);

  for (int i = 1; i < samples; i++) {
    const float4 rand = path_branched_rng_4D(kg,
                                             rng_state,
                                             iteration * samples + i,
                                             kernel_data.integrator.restir_spatial_iterations *
                                                 samples,
                                             PRNG_SPATIAL_RESAMPLING);

    GlobalReservoir neighbor;
    global_reservoir_init(kg, &neighbor);
    float3 neighbor_x1 = zero_float3();
    uint32_t neighbor_pixel = 0;
    if (!restir_unpack_neighbor(kg, resampling, &receiver->sd, render_pixel_index,
                                &neighbor, &neighbor_x1, &neighbor_pixel, i,
                                float4_to_float3(rand), render_buffer, read_prev))
    {
      continue;
    }
    valid_neighbors++;

    /* The neighbor's own surface, to evaluate targets as that pixel would. */
    SpatialReservoir neighbor_receiver;
    spatial_reservoir_init(kg, &neighbor_receiver);
    if (!integrator_restir_unpack_shader(kg, &neighbor_receiver, neighbor_pixel, render_buffer)) {
      canonical_mis += 1.0f;
      continue;
    }
    shader_data_setup_from_restir(kg, state, &neighbor_receiver, render_buffer);

    const float neighbor_count = (float)min(neighbor.M, spatial_max_samples);

    /* The canonical sample as the neighbor would see it. */
    float canonical_at_neighbor = 0.0f;
    const float canonical_jacobian = restir_gi_jacobian(kg,
                                                        neighbor_receiver.sd.P,
                                                        receiver->sd.P,
                                                        canonical.x2_P,
                                                        restir_unpack_normal(canonical.x2_N));
    if (canonical_jacobian > 0.0f) {
      canonical_at_neighbor = canonical_jacobian * restir_gi_target(kg,
                                                                    state,
                                                                    &neighbor_receiver.sd,
                                                                    &canonical,
                                                                    canonical.x2_P,
                                                                    canonical.radiance,
                                                                    check_visibility);
    }
    canonical_mis += 1.0f;
    if (canonical_at_neighbor > 0.0f) {
      const float share = neighbor_count * canonical_at_neighbor;
      canonical_mis -= share / (share + canonical_count * canonical_target / neighbor_domains);
    }

    /* The neighbor's sample, as this pixel would see it. */
    global_reservoir_finalize(&neighbor);
    if (global_reservoir_is_empty(&neighbor)) {
      continue;
    }
    const float jacobian = restir_gi_jacobian(kg,
                                              receiver->sd.P,
                                              neighbor_x1,
                                              neighbor.x2_P,
                                              restir_unpack_normal(neighbor.x2_N));
    if (!(jacobian > 0.0f)) {
      continue;
    }
    const float neighbor_target = restir_gi_target(kg,
                                                   state,
                                                   &receiver->sd,
                                                   &neighbor,
                                                   neighbor.x2_P,
                                                   neighbor.radiance,
                                                   check_visibility);
    if (!(neighbor_target > 0.0f)) {
      continue;
    }
    const float neighbor_at_neighbor = restir_gi_target(kg,
                                                        state,
                                                        &neighbor_receiver.sd,
                                                        &neighbor,
                                                        neighbor.x2_P,
                                                        neighbor.radiance,
                                                        false) / jacobian;
    const float own = neighbor_at_neighbor * neighbor_count;
    const float neighbor_mis = own / (own + neighbor_target * canonical_count / neighbor_domains);

    global_reservoir_add_reservoir(
        reservoir, neighbor, rand.w, neighbor_target, spatial_max_samples, jacobian, neighbor_mis);
  }

  /* The canonical sample goes last, with what the neighbors left of its weight. It takes its
   * own random number: index 0 of the iteration's block is unused by the neighbor loop. */
  const float canonical_rand = path_branched_rng_1D(
      kg,
      rng_state,
      iteration * samples,
      kernel_data.integrator.restir_spatial_iterations * samples,
      PRNG_SPATIAL_RESAMPLING);
  global_reservoir_add_reservoir(
      reservoir, canonical, canonical_rand, canonical_target, 1.0f, canonical_mis);

  /* The MIS weights are not divided by the sample counts, 
   * so cancel finalize's M division and apply 1 / (k + 1). */
  reservoir->total_weight *= (float)max(reservoir->M, 1) / (float)(valid_neighbors + 1);
}

// MARK: - 

/* GI/PT spatial neighbor-combine step.
 * Neighbors must be the same object and the same kind of visible point (sss_exit || surface).
 * NOTE:
 * A reused sample keeps the radiance it had towards its original pixel; it is not re-evaluated
 * for the receiver's direction. That is exact for a diffuse gather point & BIASED for a glossy
 * one. Accepted for now; Fixed in Enhanced-ReSTIR? */
ccl_device_noinline void streaming_pt_samples(KernelGlobals kg,
                                              IntegratorState state,
                                              const ccl_private SpatialResampling *resampling,
                                              ccl_private GlobalReservoir *reservoir,
                                              const ccl_private RNGState *rng_state,
                                              const int samples,
                                              ccl_global float *ccl_restrict render_buffer)
{
  PROFILING_INIT(kg, PROFILING_RESTIR_SPATIAL_RESAMPLING);

  const bool read_prev = INTEGRATOR_STATE(state, path, spatial_iteration) % 2;

  const uint32_t render_pixel_index = INTEGRATOR_STATE(state, path, render_pixel_index);

  /* The receiver's surface with its closures, for evaluating the target at each candidate.
   * The receiver holds a full ShaderData, which is why we're running as noinline. */
  SpatialReservoir receiver;
  spatial_reservoir_init(kg, &receiver);
  if (!integrator_restir_unpack_shader(kg, &receiver, render_pixel_index, render_buffer)) {
    return;
  }
  shader_data_setup_from_restir(kg, state, &receiver, render_buffer);

  /* The merged count starts at zero. Each merged reservoir adds its own. */
  reservoir->M = 0;

  GlobalReservoir canonical;
  global_reservoir_init(kg, &canonical);
  integrator_restir_unpack_reservoir(kg, &canonical, render_pixel_index, render_buffer, read_prev);
  global_reservoir_finalize(&canonical);

  // TODO(Tri): pass rgb_to_y directly instead of the neighbor res
  /* The canonical sample is merged first and always wins the first slot. Its own target is
   * evaluated like any other candidate's. */
  const float canonical_target = restir_gi_target(
      kg, state, &receiver.sd, &canonical, canonical.x2_P, canonical.radiance, false);

if (canonical.pdf > 0.0f) {
  ccl_debug_printf(
      "streaming_pt_samples(): pixel=%u: canonical_M=%d: canonical_W=%f: canonical_target=%f: "
      "stored_target=%f: pdf=%f\n",
      render_pixel_index,
      canonical.M,
      (double)canonical.total_weight,
      (double)canonical_target,
      (double)canonical.target,
      (double)canonical.pdf);
}

  /* Pairwise canonical merge. */
  if (kernel_data.integrator.restir_pairwise) {
    streaming_pt_pairwise(kg, state, resampling, &receiver, canonical, canonical_target,
                          reservoir, rng_state, samples, render_buffer);
  }
  /* Unbiased canonical merge. */
  else {
    const int spatial_max_samples = kernel_data.integrator.restir_gi_spatial_max_samples;

    /* Sample-count weighting. The canonical is merged first and always wins the first slot. */
    global_reservoir_add_reservoir(
        reservoir, canonical, 0.0f, canonical_target, spatial_max_samples);

    for (int i = 1; i < samples; i++) {
      const float4 rand = path_branched_rng_4D(
        kg,
        rng_state,
        INTEGRATOR_STATE(state, path, spatial_iteration) * samples + i,
        kernel_data.integrator.restir_spatial_iterations * samples,
        PRNG_SPATIAL_RESAMPLING);

      const float3 rand_neighbor = float4_to_float3(rand);
      /* Use `rand.w` because `rand.z` was used for DI. */
      const float rand_pick = rand.w;

      /* Unpack neighbor reservoir and shader data. */
      GlobalReservoir neighbor;
      global_reservoir_init(kg, &neighbor);

      float3 neighbor_x1 = zero_float3();
      uint32_t neighbor_pixel = 0;

      const bool is_unpacked = restir_unpack_neighbor(kg, resampling, &receiver.sd, render_pixel_index,
                                                      &neighbor, &neighbor_x1, &neighbor_pixel, i,
                                                      rand_neighbor, render_buffer, read_prev);
      if (!is_unpacked)
      {
        ccl_debug_printf("streaming_pt_samples() is_unpacked=%d\n", is_unpacked);
        continue;
      }

ccl_debug_printf(
    "\n=== streaming_pt_samples: PT CANONICAL ===\n"
    "pixel=%u read_prev=%d\n"
    "canonical BEFORE finalize: W=%f flag=%u rad=(%f,%f,%f)\n\n",
    render_pixel_index,
    (int)read_prev,
    (double)canonical.total_weight, // !!!: Always W=0
    canonical.path_flag,
    // canonical.rcv_index,
    (double)canonical.radiance.x, // !!!: Always rad=0
    (double)canonical.radiance.y,
    (double)canonical.radiance.z);

      /* A neighbor without light still counts in M, so it is merged in any case. */
      global_reservoir_finalize(&neighbor);
      const float jacobian = restir_gi_jacobian(
          kg, receiver.sd.P, neighbor_x1, neighbor.x2_P, restir_unpack_normal(neighbor.x2_N));
      /* A neighbor that found light but whose sample canNOT be mapped to this pixel is not a usable
       * candidate. Skip it so its count does not dilute M. A neighbor without light still counts. */
      if (!global_reservoir_is_empty(&neighbor) && !(jacobian > 0.0f)) {
        continue;
      }

      const bool visibility = kernel_data.integrator.restir_unbiased;
      // TODO(Tri): pass rgb_to_y directly instead of the neighbor res
      const float target = restir_gi_target(
          kg, state, &receiver.sd, &neighbor, neighbor.x2_P, neighbor.radiance, visibility);

ccl_debug_printf(
    "streaming_pt_samples() GI: pixel=%u: neighbor=%d: jacobian=%f: neighbor_M=%d: "
    "neighbor_W=%f: x2_N=(%f, %f, %f)\n",
    render_pixel_index, i, (double)jacobian, neighbor.M, (double)neighbor.total_weight,
    (double)restir_unpack_normal(neighbor.x2_N).x,
    (double)restir_unpack_normal(neighbor.x2_N).y,
    (double)restir_unpack_normal(neighbor.x2_N).z);

      global_reservoir_add_reservoir(
        reservoir, neighbor, rand_pick, target, spatial_max_samples, jacobian); // RIS

    }

    /* Normalize by pixels that could've produced the selected sample, 
     * instead of by every merged pixel. */
    if (!global_reservoir_is_empty(reservoir)) {
      const int support = streaming_pt_support_count(kg,
                                                    state,
                                                    resampling,
                                                    reservoir,
                                                    canonical.M,
                                                    &receiver.sd,
                                                    rng_state,
                                                    samples,
                                                    render_buffer);
      /* Finalize divides by M, so rescale the stored weight by `M / support`. */
      reservoir->total_weight *= (float)max(reservoir->M, 1) / (float)max(support, 1);
    }
  } /* Unbiased. */

  /* Cap the contribution weight W of the output. A reused sample whose Jacobian explodes (the
   * donor sees the gather point edge-on) would otherwise become a firefly. 0 disables. */
  const float weight_clamp = kernel_data.integrator.restir_gi_spatial_weight_clamp;
  if (weight_clamp > 0.0f) {
    reservoir->total_weight = min(
        reservoir->total_weight, weight_clamp * reservoir->target * (float)max(reservoir->M, 1));
  }

if (reservoir->pdf > 0.0f) {
  ccl_debug_printf(
      "streaming_pt_samples(): pixel=%u: out_weight=%f: out_target=%f: out_M=%d\n\n",
      render_pixel_index,
      (double)reservoir->total_weight,
      (double)reservoir->target,
      reservoir->M);
}
}

// TODO(weizhen): TODO(Tri): merge with restir DI?
/* Evaluate ReSTIR PT final samples. */
ccl_device void integrator_evaluate_restir_pt(KernelGlobals kg,
                                              IntegratorState state,
                                              ccl_global float *ccl_restrict render_buffer)
{
  PROFILING_INIT(kg, PROFILING_RESTIR_SPATIAL_RESAMPLING);

  const bool read_prev = INTEGRATOR_STATE(state, path, spatial_iteration) % 2;
  const uint32_t render_pixel_index = INTEGRATOR_STATE(state, path, render_pixel_index);

  GlobalReservoir reservoir;
  global_reservoir_init(kg, &reservoir);

  const bool reservoir_ok = integrator_restir_unpack_reservoir(
      kg, &reservoir, render_pixel_index, render_buffer, read_prev);

  /* Next frame's temporal reuse starts from this sample's final reservoir. It is persisted
   * unfinalized (total_weight == sum of weights), so the temporal merge finalizes it like
   * any other candidate. */
  if (kernel_data.film.pass_restir_pt_history_reservoir != PASS_UNUSED) {
    ccl_global float *history = film_pass_reservoir_pt_history(kg, state, render_buffer);

    if (reservoir_ok) {
      film_write_pass_reservoir_pt_at(&reservoir, history);
    }
    else {
      film_clear_pass_reservoir_pt(history);
    }
  }

  if (reservoir_ok) {
    const int sample = INTEGRATOR_STATE(state, path, sample);
    ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);
    /* Direct light shadow. */
    // !!!: PathRayVisibility path_visibility
    const PathRayVisibility path_visibility = INTEGRATOR_STATE(state, path, visibility);

    // global_reservoir_finalize(&reservoir);
    const bool finalize_ok = global_reservoir_finalize(&reservoir);
// ccl_debug_printf(
//     "integrator_evaluate_restir_pt(): pixel=%u: finalize_ok=%d: W=%f: target=%f: M=%d: pdf=%f\n",
//     render_pixel_index,
//     (int)finalize_ok,
//     (double)reservoir.total_weight,
//     (double)reservoir.target,
//     reservoir.M,
//     (double)reservoir.pdf);

    Spectrum radiance = zero_spectrum();
    Spectrum diffuse_weight = zero_spectrum();
    Spectrum glossy_weight  = zero_spectrum();
    bool has_pass_weights   = false;

    /* The sample carries a gather direction: shade the receiver at `x1` toward `x2` with its
      * own BSDF instead of reusing the radiance that was baked on the donor pixel. */
    SpatialReservoir receiver;
    spatial_reservoir_init(kg, &receiver);

    if (integrator_restir_unpack_shader(kg, &receiver, render_pixel_index, render_buffer)) { // !!!
      shader_data_setup_from_restir(kg, state, &receiver, render_buffer);

      /* Same restores as the DI final evaluation: volume attenuation of the primary hit and
       * the throughput of an SSS exit. Without a record the throughput stays at its initial
       * value, which is correct for a camera hit. */
      if (const ccl_global float *state_record = restir_surface_state_record(
              kg, render_pixel_index, render_buffer))
      {
        restir_restore_surface_state(state, state_record);
      }
      if (const ccl_global float *exit_record = restir_sss_exit_record(
              kg, render_pixel_index, render_buffer))
      {
        INTEGRATOR_STATE_WRITE(state, path, throughput) = rgb_to_spectrum(
            make_float3(exit_record[2], exit_record[3], exit_record[4]));
      }

      const float3 to_gather = reservoir.x2_P - receiver.sd.P;
      const float distance_to_gather = len(to_gather);

      if (distance_to_gather > 0.0f) {
        BsdfEval receiver_eval;
        bsdf_eval_init(&receiver_eval, zero_spectrum());
        /* No light-shader exclusion flags apply to an indirect gather. */
        surface_shader_bsdf_eval(
            kg, state, &receiver.sd, to_gather / distance_to_gather, &receiver_eval, 0);

        /* `f * cos` of the receiver times the unbiased contribution weight `1 / pdf`. The
         * reservoir holds radiance leaving `x2` per unit throughput after the primary scatter. */
        const Spectrum throughput = INTEGRATOR_STATE(state, path, throughput);
        /* `reservoir.total_weight` is the contribution weight W after finalize, and
         * `reservoir.radiance` the radiance leaving x2. */
        radiance = throughput * bsdf_eval_sum(&receiver_eval) * reservoir.radiance *
                   reservoir.total_weight;

        diffuse_weight = bsdf_eval_pass_diffuse_weight(&receiver_eval);
        glossy_weight  = bsdf_eval_pass_glossy_weight(&receiver_eval);
        has_pass_weights = true;
      }
      else {
        radiance = zero_spectrum();
      }
    }

    film_clamp_light(kg, &radiance, 1);

    film_write_combined_pass(kg, path_visibility, reservoir.path_flag, sample, radiance, buffer);

    /* Paths without a gather sample have no lobe weights to split by. */
    if (has_pass_weights) {
      /* Adds the pass split on top of film_write_combined_pass(). */
      film_write_gi_final_passes(
          kg, reservoir.path_flag, diffuse_weight, glossy_weight, radiance, buffer);
    }
  }

// const float3 rad_ = reservoir.radiance;
// if (rad_.x > 0 || rad_.y > 0 || rad_.z > 0) {
// ccl_debug_printf("integrator_evaluate_restir_pt(): pixel=%u path_flag & PATH_RAY_VOLUME_PASS=%d\n\n",
//     render_pixel_index, reservoir.path_flag & PATH_RAY_VOLUME_PASS);
// } else {
//   ccl_debug_printf("integrator_evaluate_restir_pt(): pixel=%u rad=(%f, %f, %f)\n\n", 
//       render_pixel_index, (double)rad_.x, (double)rad_.y, (double)rad_.z);
// }

  integrator_path_terminate(kg, state, render_buffer, DEVICE_KERNEL_INTEGRATOR_RESTIR_PT_EVALUATION);
}

CCL_NAMESPACE_END