/* SPDX-FileCopyrightText: 2026 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "kernel/integrator/restir_common.h"
#include "kernel/integrator/reservoir.h"
#include "kernel/integrator/state.h"

CCL_NAMESPACE_BEGIN

/* Unpack the canonical (this-pixel, non-neighbor) DI reservoir. Shared by
 * streaming_di_samples() and integrator_restir_temporal() — both need the
 * same "read whatever initial candidates or prior-stage result currently
 * sits in this pixel's slot" operation, just at different pipeline stages. */
ccl_device_inline Reservoir restir_unpack_canonical_reservoir(KernelGlobals kg,
                                                              IntegratorState state,
                                                              ccl_private const SpatialReservoir *current,
                                                              ccl_global float *ccl_restrict render_buffer,
                                                              const bool read_prev)
{
  Reservoir canonical;
  reservoir_init(kg, &canonical);

  const uint32_t render_pixel_index = INTEGRATOR_STATE(state, path, render_pixel_index);

  // !!!: canonical.M gets zero here:
  if (integrator_restir_unpack_reservoir(kg, &canonical, render_pixel_index, render_buffer, read_prev)) {
    light_sample_from_reference(kg,
                                &canonical.reference,
                                current->sd.P,
                                current->sd.N,
                                current->sd.time,
                                current->sd.shader,
                                current->path_flag,
                                &canonical.light);
// TODO(Tri): Maybe call radiance_eval() here, & maybe rename the func, all for simplification...? see its call sites
  }

  return canonical;
}

// MARK: - DI Spatial

/* Evaluates the selected sample at every valid neighbour. */
ccl_device_noinline void streaming_di_balance_denominator(
    KernelGlobals kg,
    IntegratorState state,
    const ccl_private SpatialResampling *resampling,
    ccl_private SpatialReservoir *current,
    const ccl_private RNGState *rng_state,
    const int samples,
    const uint32_t valid_mask,
    const int selected,
    const bool visibility,
    ccl_global float *ccl_restrict render_buffer,
    ccl_private float *pi,
    ccl_private float *pi_sum)
{
  const int iter = INTEGRATOR_STATE(state, path, spatial_iteration);
  const bool read_prev = iter % 2;

  for (int i = 1; i < samples; i++) {
    if (!(valid_mask & (1u << i))) {
      continue;
    }

    /* Same random numbers as the resampling loop, so this is the same neighbour. */
    const float3 rand = path_branched_rng_3D(kg, rng_state, iter * samples + i,
        kernel_data.integrator.restir_spatial_iterations * samples, PRNG_SPATIAL_RESAMPLING);

    SpatialReservoir neighbor;

    spatial_reservoir_init(kg, &neighbor);
    if (!restir_unpack_neighbor(
            kg, resampling, current, &neighbor, i, rand, render_buffer, read_prev)) {
      continue;
    }

    shader_data_setup_from_restir(kg, state, &neighbor, render_buffer);

    LightSample ls;
    light_sample_from_reference(kg, &current->reservoir.reference, neighbor.sd.P, neighbor.sd.N,
                                neighbor.sd.time, neighbor.sd.shader, neighbor.path_flag, &ls);

    BsdfEval radiance;
    radiance_eval(kg, state, &neighbor.sd, &ls, &radiance, nullptr, visibility);
    const float p = compute_luminance(kg, radiance);

    if (selected == i) {
      *pi = p;
    }
    *pi_sum += p * (float)neighbor.reservoir.M;
  }
}

// TODO(Tri): Empty neighbour reservoirs are left out of the domain, because their real M is not deserialised 
/* Balance (non-pairwise) spatial resampling. Every candidate is resampled with an
 * M-weighted target at the current pixel. */
ccl_device_noinline bool streaming_di_samples_balance(
    KernelGlobals kg,
    IntegratorState state,
    const ccl_private SpatialResampling *resampling,
    ccl_private SpatialReservoir *current,
    const ccl_private RNGState *rng_state,
    const int samples,
    const bool visibility,
    ccl_global float *ccl_restrict render_buffer)
{
  PROFILING_INIT(kg, PROFILING_RESTIR_SPATIAL_RESAMPLING);

  const int iter = INTEGRATOR_STATE(state, path, spatial_iteration);
  const bool read_prev   = iter % 2;
  const int num_branches = kernel_data.integrator.restir_spatial_iterations * samples;

  Reservoir canonical = restir_unpack_canonical_reservoir(
      kg, state, current, render_buffer, read_prev);

  float canonical_M = 0.0f;
  float total_M = 0.0f;

  if (!reservoir_is_empty(&canonical)) {
    canonical_M = (float)canonical.M;
    total_M += canonical_M;

    radiance_eval(kg, state, &current->sd, &canonical.light, &canonical.radiance, nullptr, visibility);
    canonical.total_weight *= canonical_M;

    /* Slot iter * samples is never used by a neighbour (i starts at 1). */
    const float rand = path_branched_rng_3D(
        kg, rng_state, iter * samples, num_branches, PRNG_SPATIAL_RESAMPLING).z;
    reservoir_add_reservoir(&current->reservoir, canonical, rand);
  }

  int selected = -1; /* -1: canonical, otherwise the neighbour's loop index. */
  uint32_t valid_mask = 0;

  for (int i = 1; i < samples; i++) {
    const float3 rand = path_branched_rng_3D(
        kg, rng_state, iter * samples + i, num_branches, PRNG_SPATIAL_RESAMPLING);

    SpatialReservoir neighbor;
    spatial_reservoir_init(kg, &neighbor);

    if (!restir_unpack_neighbor(
            kg, resampling, current, &neighbor, i, rand, render_buffer, read_prev))
    {
      continue;
    }
    if (spatial_reservoir_is_empty(&neighbor)) {
      continue;
    }

    valid_mask |= (1u << i);
    total_M += (float)neighbor.reservoir.M;

    /* Direction-copy lights need the Jacobian at the neighbour's shading point. */
    const bool copy_direction = sample_copy_direction(kg, neighbor.reservoir);
    if (copy_direction) {
      shader_data_setup_from_restir(kg, state, &neighbor, render_buffer);
      light_sample_from_reference(kg, &neighbor.reservoir.reference, neighbor.sd.P, neighbor.sd.N,
                                  neighbor.sd.time, neighbor.sd.shader, neighbor.path_flag,
                                  &neighbor.reservoir.light);
      neighbor.reservoir.total_weight *= neighbor.reservoir.light.jacobian_area_to_solid_angle();
    }

    light_sample_from_reference(kg, &neighbor.reservoir.reference, current->sd.P, current->sd.N,
                                current->sd.time, current->sd.shader, current->path_flag,
                                &neighbor.reservoir.light);
    radiance_eval(kg, state, &current->sd, &neighbor.reservoir.light, &neighbor.reservoir.radiance,
                  nullptr, visibility);

    if (copy_direction) {
      neighbor.reservoir.total_weight *= neighbor.reservoir.light.jacobian_solid_angle_to_area();
    }
    neighbor.reservoir.total_weight *= (float)neighbor.reservoir.M;

    if (reservoir_add_reservoir(&current->reservoir, neighbor.reservoir, rand.z)) {
      selected = i;
    }
  }

  if (reservoir_is_empty(&current->reservoir)) {
    return reservoir_finalize(&current->reservoir);
  }

  /* Target of the selected sample at the current pixel. */
  const float target_at_current = current->reservoir.luminance;
  float pi = (selected == -1) ? target_at_current : 0.0f;
  float pi_sum = target_at_current * canonical_M;

  streaming_di_balance_denominator(kg, state, resampling, current, rng_state, samples, valid_mask,
                                   selected, visibility, render_buffer, &pi, &pi_sum);

  current->reservoir.total_weight *= (pi_sum > 0.0f) ? pi / pi_sum : 0.0f;
  current->reservoir.M = max(1, (int)total_M);

  return reservoir_finalize(&current->reservoir);
}

// TODO(Tri): Implements only Falcor's kUsePairwiseMIS == true branch
/* Add neighboring reservoirs to the current reservoir using pairewise MIS weight. */
ccl_device_noinline bool streaming_di_samples(KernelGlobals kg,
                                              IntegratorState state,
                                              const ccl_private SpatialResampling *resampling,
                                              ccl_private SpatialReservoir *current,
                                              const ccl_private RNGState *rng_state,
                                              const int samples,
                                              const bool visibility,
                                              ccl_global float *ccl_restrict render_buffer)
{
  PROFILING_INIT(kg, PROFILING_RESTIR_SPATIAL_RESAMPLING);

  /* Ping-pong between two reservoirs. */
  const bool read_prev = INTEGRATOR_STATE(state, path, spatial_iteration) % 2;

  Reservoir canonical = restir_unpack_canonical_reservoir(
      kg, state, current, render_buffer, read_prev);

  /* Give the canonical sample a defensive constant in the weight. */
  float canonical_mis_weight = 1.0f;
  LightSample canonical_ls = canonical.light;
  int valid_neighbors = 1;
  const int neighbors = samples - 1;

const uint32_t px = INTEGRATOR_STATE(state, path, render_pixel_index); // DEBUG ONLY
const bool debug = (px % 61) == 0; // DEBUG ONLY

if (debug) { ccl_debug_printf("streaming_di_samples() reached execution!\n"); }

  for (int i = 1; i < samples; i++) {
    const float3 rand = path_branched_rng_3D(
        kg,
        rng_state,
        INTEGRATOR_STATE(state, path, spatial_iteration) * samples + i,
        kernel_data.integrator.restir_spatial_iterations * samples,
        PRNG_SPATIAL_RESAMPLING);

    SpatialReservoir neighbor;
    spatial_reservoir_init(kg, &neighbor);

    if (!restir_unpack_neighbor(
            kg, resampling, current, &neighbor, i, rand, render_buffer, read_prev))
    {
      continue;
    }

    valid_neighbors++;
    shader_data_setup_from_restir(kg, state, &neighbor, render_buffer); //

    /* Calculate canonical MIS weight. */
    if (!reservoir_is_empty(&canonical)) {
      /* TODO(weizhen): verify if branching has influence on performance on GPU. This branching and
       * the `neighbor.is_empty()` check is unnecessary, because if `total_weight` is zero then the
       * sample would not picked by the reservoir regardless of the `mis_weight`. */
      BsdfEval radiance;

      /* Evaluate current sample from the neighbor shading point. */
      // light_sample_from_uv(kg, &neighbor.sd, neighbor.path_flag, &canonical_ls); // !!!
      light_sample_from_reference(
          kg,
          &canonical.reference,
          neighbor.sd.P,
          neighbor.sd.N,
          neighbor.sd.time,
          neighbor.sd.shader,
          neighbor.path_flag,
          &canonical_ls);

      radiance_eval(kg, state, &neighbor.sd, &canonical_ls, &radiance, nullptr, visibility);

      const float canonical_at_neighbor = compute_luminance(kg, radiance);

      canonical_mis_weight += (1.0f - reservoir_pairwise_mis_weight(
          canonical_at_neighbor, canonical.luminance,
          /*N0=*/(float)neighbor.reservoir.M, /*N1=*/(float)canonical.M));
    }

    if (spatial_reservoir_is_empty(&neighbor)) {
      continue;
    }

    // light_sample_from_uv(kg, &neighbor.sd, neighbor.path_flag, &neighbor.reservoir.ls); // !!!
    light_sample_from_reference(kg,
                                &neighbor.reservoir.reference,
                                neighbor.sd.P,
                                neighbor.sd.N,
                                neighbor.sd.time,
                                neighbor.sd.shader,
                                neighbor.path_flag,
                                &neighbor.reservoir.light);

    /* Jacobian. */
    const bool copy_direction = sample_copy_direction(kg, neighbor.reservoir);
    if (copy_direction) { // !!!
      neighbor.reservoir.total_weight *= neighbor.reservoir.light.jacobian_area_to_solid_angle();
    }

    /* Evaluate neighbor sample from the current shading point. */
    // light_sample_from_uv(kg, &current->sd, current->path_flag, &neighbor.reservoir.light); // !!!
    light_sample_from_reference(
        kg,
        &neighbor.reservoir.reference,
        current->sd.P,
        current->sd.N,
        current->sd.time,
        current->sd.shader,
        current->path_flag,
        &neighbor.reservoir.light);

    radiance_eval(
        kg, state, &current->sd, &neighbor.reservoir.light, &neighbor.reservoir.radiance, nullptr, visibility);
    const float neighbor_at_canonical = compute_luminance(kg, neighbor.reservoir.radiance);

    if (copy_direction) { // !!!
      neighbor.reservoir.total_weight *= neighbor.reservoir.light.jacobian_solid_angle_to_area();
    }

    /* TODO(weizhen): either the MIS weight computation should be a member function of
     * SpatialReservoir, or the struct SpatialReservoir should be removed. */
    neighbor.reservoir.total_weight *= reservoir_pairwise_mis_weight(
        neighbor.reservoir.luminance, neighbor_at_canonical,
        /*N0=*/(float)neighbor.reservoir.M * neighbors, /*N1=*/(float)canonical.M);

    spatial_reservoir_add_reservoir(current, neighbor, rand.z);
  }

  if (!reservoir_is_empty(&canonical)) {
    /* Add canonical sample to the reservoir. */
    radiance_eval(kg, state, &current->sd, &canonical.light, &canonical.radiance, nullptr, visibility);
    canonical.total_weight *= canonical_mis_weight;
    const float rand = path_branched_rng_3D(
        kg,
        rng_state,
        INTEGRATOR_STATE(state, path, spatial_iteration) ,
        kernel_data.integrator.restir_spatial_iterations * samples,
        PRNG_SPATIAL_RESAMPLING).z;

    // current->reservoir.add_reservoir(canonical, rand);
    spatial_reservoir_add_reservoir(current, canonical, rand);
  }

  current->reservoir.total_weight /= valid_neighbors;

  const bool finalized = reservoir_finalize(&current->reservoir);

ccl_debug_printf( // !!!: Doesn't print
    "streaming_di_samples(): pixel=%u: valid_neighbors=%d: canonical_M=%d: "
    "canonical_mis_weight=%f: out_M=%d: out_weight=%f: finalized=%d\n\n",
    INTEGRATOR_STATE(state, path, render_pixel_index),
    valid_neighbors,
    canonical.M,
    (double)canonical_mis_weight,
    current->reservoir.M,
    (double)current->reservoir.total_weight,
    (int)finalized);

  return finalized;
}

#ifdef __SUBSURFACE__
/* Pairwise spatial reuse of (exit point, light) pairs for a pixel whose visible point is a disk
 * SSS exit. The receiver adopts a neighbor's exit & light unchanged, and only its own entry
 * decides how much that exit is worth.
 * Note: The shading point is shared, so the light needs no Jacobian & no re-evaluation. */
ccl_device_noinline bool streaming_di_samples_sss(KernelGlobals kg,
                                                  IntegratorState state,
                                                  const ccl_private SpatialResampling *resampling,
                                                  ccl_private SpatialReservoir *current,
                                                  const ccl_private RestirSssEntry &current_entry,
                                                  const ccl_private RNGState *rng_state,
                                                  const int samples,
                                                  const bool visibility,
                                                  ccl_global float *ccl_restrict render_buffer)
{
  PROFILING_INIT(kg, PROFILING_RESTIR_SPATIAL_RESAMPLING);

  const bool read_prev = INTEGRATOR_STATE(state, path, spatial_iteration) % 2;
  const uint32_t pixel = INTEGRATOR_STATE(state, path, render_pixel_index);
  const ccl_global float *current_record = restir_sss_exit_record(kg, pixel, render_buffer);

  Reservoir canonical = restir_unpack_canonical_reservoir(
      kg, state, current, render_buffer, read_prev);

  /* The canonical sample is the pixel's own exit and light. */
  const float canonical_exit_weight = restir_sss_exit_weight(
      kg, current_entry, current_record, current->sd.P, current->sd.Ng);
  float canonical_target = 0.0f;
  if (!reservoir_is_empty(&canonical)) {
    light_sample_from_reference(kg,
                                &canonical.reference,
                                current->sd.P,
                                current->sd.N,
                                current->sd.time,
                                current->sd.shader,
                                current->path_flag,
                                &canonical.light);
    radiance_eval(
        kg, state, &current->sd, &canonical.light, &canonical.radiance, nullptr, visibility);
    canonical_target = restir_sss_sample_target(
        kg, current_entry, current->sd.P, current->sd.Ng, canonical.radiance.sum);
  }

  float canonical_mis_weight = 1.0f;
  int valid_neighbors = 1;
  const int neighbors = samples - 1;

  /* Which pixel's exit ended up in the reservoir, and that exit's own weight. */
  uint32_t selected_exit_pixel = pixel;
  float selected_exit_weight = canonical_exit_weight;

  for (int i = 1; i < samples; i++) {
    const float3 rand = path_branched_rng_3D(
        kg,
        rng_state,
        INTEGRATOR_STATE(state, path, spatial_iteration) * samples + i,
        kernel_data.integrator.restir_spatial_iterations * samples,
        PRNG_SPATIAL_RESAMPLING);

    SpatialReservoir neighbor;
    spatial_reservoir_init(kg, &neighbor);

    if (!restir_unpack_neighbor(
            kg, resampling, current, &neighbor, i, rand, render_buffer, read_prev))
    {
      continue;
    }

    /* Only disk SSS exits can be re-weighted by another entry. */
    const ccl_global float *neighbor_record = restir_sss_exit_record(
        kg, neighbor.pixel_index.z, render_buffer);
    RestirSssEntry neighbor_entry;
    if (!restir_sss_entry_unpack(neighbor_record, &neighbor_entry)) {
      continue;
    }

    valid_neighbors++;

    /* Canonical sample as the neighbor's entry would see it. */
    if (!reservoir_is_empty(&canonical)) {
      const float canonical_at_neighbor = restir_sss_sample_target(
          kg, neighbor_entry, current->sd.P, current->sd.Ng, canonical.radiance.sum);

      canonical_mis_weight += (1.0f - reservoir_pairwise_mis_weight(canonical_at_neighbor,
                                                                   canonical_target,
                                                                   (float)neighbor.reservoir.M,
                                                                   (float)canonical.M));
    }

    if (spatial_reservoir_is_empty(&neighbor)) {
      continue;
    }

    /* The neighbor's sample, at the neighbor's own exit. */
    shader_data_setup_from_restir(kg, state, &neighbor, render_buffer); // !!!: should take correct records since restir_unpack_neighbor() sets the pixel_index 

    light_sample_from_reference(kg,
                                &neighbor.reservoir.reference,
                                neighbor.sd.P,
                                neighbor.sd.N,
                                neighbor.sd.time,
                                neighbor.sd.shader,
                                neighbor.path_flag,
                                &neighbor.reservoir.light);
    radiance_eval(kg,
                  state,
                  &neighbor.sd,
                  &neighbor.reservoir.light,
                  &neighbor.reservoir.radiance,
                  nullptr,
                  visibility);

    const float neighbor_exit_weight = restir_sss_exit_weight(
        kg, neighbor_entry, neighbor_record, neighbor.sd.P, neighbor.sd.Ng);
    const float neighbor_at_neighbor = restir_sss_sample_target(
        kg, neighbor_entry, neighbor.sd.P, neighbor.sd.Ng, neighbor.reservoir.radiance.sum);

    /* The same sample through the receiver's entry. */
    bsdf_eval_mul(&neighbor.reservoir.radiance,
                  restir_sss_exit_contribution(current_entry, neighbor.sd.P, neighbor.sd.Ng));
    const float neighbor_at_canonical = restir_sss_luminance(
        kg, neighbor.reservoir.radiance.sum);

    neighbor.reservoir.total_weight *= neighbor_exit_weight *
                                       reservoir_pairwise_mis_weight(
                                           neighbor_at_neighbor,
                                           neighbor_at_canonical,
                                           (float)neighbor.reservoir.M * neighbors,
                                           (float)canonical.M);

    if (reservoir_add_reservoir(&current->reservoir, neighbor.reservoir, rand.z)) {
      selected_exit_pixel = neighbor.pixel_index.z;
      selected_exit_weight = neighbor_exit_weight;
    }
  }

  if (!reservoir_is_empty(&canonical)) {
    bsdf_eval_mul(&canonical.radiance,
                  restir_sss_exit_contribution(current_entry, current->sd.P, current->sd.Ng));
    canonical.total_weight *= canonical_exit_weight * canonical_mis_weight;

    const float rand = path_branched_rng_3D(
                           kg,
                           rng_state,
                           INTEGRATOR_STATE(state, path, spatial_iteration),
                           kernel_data.integrator.restir_spatial_iterations * samples,
                           PRNG_SPATIAL_RESAMPLING)
                           .z;

    if (reservoir_add_reservoir(&current->reservoir, canonical, rand)) {
      selected_exit_pixel = pixel;
      selected_exit_weight = canonical_exit_weight;
    }
  }

  current->reservoir.total_weight /= valid_neighbors;

  const bool finalized = reservoir_finalize(&current->reservoir);

  /* The final evaluation restores the exit weight together with the throughput. */
  if (finalized && selected_exit_weight > 0.0f) {
    current->reservoir.total_weight /= selected_exit_weight;
  }

  /* Tell the final evaluation which exit to shade at (0 = the pixel's own). */
  film_overwrite_pass_float(pixel_render_buffer(kg, pixel, render_buffer) +
                                kernel_data.film.pass_restir_sss_exit + RESTIR_SSS_EXIT_SOURCE,
                            (selected_exit_pixel == pixel) ? 0.0f :
                                                             (float)(selected_exit_pixel + 1));

// if (pixel != selected_exit_pixel) { // Only print neighbor adopted pixels; add  && current->reservoir.total_weight > 0.0f as well?
  ccl_debug_printf(
      "streaming_di_samples_sss(): pixel=%u: valid_neighbors=%d: canonical_mis_weight=%f: "
      "selected_exit_pixel=%u: selected_exit_weight=%f: out_weight=%f: finalized=%d\n",
      pixel,
      valid_neighbors,
      (double)canonical_mis_weight,
      selected_exit_pixel,
      (double)selected_exit_weight,
      (double)current->reservoir.total_weight,
      (int)finalized);
// }

  return finalized;
}
#endif /* __SUBSURFACE__ */

// !!!(Tri): Fails for background lights; see integrator_restir_unpack_shader()
/* Combines the progressive & cross-frame history into current's reservoir. */
ccl_device_inline bool streaming_temporal_resample(KernelGlobals kg,
                                                   IntegratorState state,
                                                   const ccl_private TemporalReprojection *reprojection,
                                                   ccl_private SpatialReservoir *current,
                                                   const ccl_private RNGState *rng_state,
                                                   const bool visibility,
                                                   ccl_global float *ccl_restrict render_buffer,
                                                   const bool use_frames,
                                                   const int x,
                                                   const int y,
                                                   const int scheduled_sample)
{
  (void)scheduled_sample;

  const uint32_t render_pixel_index = INTEGRATOR_STATE(state, path, render_pixel_index);

  /* Canonical: current's own reservoir, frozen as a separate local. */
  Reservoir canonical = current->reservoir;

ccl_debug_printf("PRE-CLEAR canonical: W=%f L=%f M=%d ref_valid=%d\n",
    (double)canonical.total_weight, (double)canonical.luminance, canonical.M,
    (int)reservoir_has_valid_reference(&canonical));

  reservoir_clear(&current->reservoir);
  /* override reservoir_clear()'s default of 1: we want the final M to be exactly canonical.M+sum(neighbors' M). */
  current->reservoir.M = 0;

  float canonical_mis_weight = 1.0f;
  int added_neighbors = 0;

  const bool balance = !kernel_data.integrator.restir_pairwise;
  /* Balance: the selected sample's target at each domain, collected while merging. */
  bool  history_selected = false;
  float history_M = 0.0f;
  float history_at_current_sel   = 0.0f; /* History sample at the current pixel. */
  float history_at_history_sel   = 0.0f; /* History sample at its own pixel. */
  float canonical_at_history_sel = 0.0f; /* Canonical sample at the history pixel. */

/* MARK: - Cross-frame neighbor: reprojected pixel from the previous frame */

  if (use_frames) {
    ccl_global const float *reproj_buffer = pixel_render_buffer(kg, render_pixel_index, render_buffer) +
                                            kernel_data.film.pass_restir_reprojection_surface;
    const ReprojectionSurface curr_surf = reprojection_surface_unpack(reproj_buffer);

    if (!curr_surf.is_valid) {
      /* First frame temporal-frame reuse ran, or a background ray (background pixels
       * never go through film_write_restir_reprojection_surface_pass(), only
       * film_write_data_passes_background()). */
      // TODO(Tri): Basically background rays... Handle temporal GI here...
    }
    else {
      const uint3 prev_pixel = reprojection->get_previous_pixel(x, y, curr_surf.motion);

      if (prev_pixel.z == (uint)-1) {
        /* Off-screen last frame. */
      }
      else if (kg->restir_prev_reprojection_surface == nullptr) {
        /* No persistent history yet (first frame, or feature just enabled). */
      }
      else {
ccl_debug_printf("TEMPORAL REPROJECTION: curr=(%d,%d) prev=(%d,%d) prev_index=%u\n",
    // "restir_temporal_normal_threshold=%f restir_temporal_depth_threshold=%f\n\n",
    x, y, prev_pixel.x, prev_pixel.y, prev_pixel.z);

        const ReprojectionSurface prev_surf = reprojection_surface_unpack(
            kg->restir_prev_reprojection_surface + prev_pixel.z * RESTIR_REPROJECTION_SURFACE_STRIDE);

        if (!TemporalReprojection::is_valid_reprojection(
                &curr_surf, &prev_surf,
                kernel_data.integrator.restir_temporal_normal_threshold,
                kernel_data.integrator.restir_temporal_depth_threshold))
        {
ccl_debug_printf("streaming_temporal_resample() returned false early on is_valid_reprojection()\n\n");
        }
        else {
          Reservoir history;
          reservoir_init(kg, &history);

          const bool history_ok = restir_unpack_reservoir(
              kg, &history, kg->restir_prev_temporal_reservoir + prev_pixel.z * RESTIR_RESERVOIR_STRIDE);

          if (!history_ok) {
            ccl_debug_printf("TEMPORAL_FRAME REJECT pixel=(%d,%d) reason=NO_HISTORY\n", x, y);
          }
          else {
            history.M = min(history.M,
                            (int)((float)canonical.M * kernel_data.integrator.restir_temporal_frame_count));

            light_sample_from_reference(kg, &history.reference, current->sd.P, current->sd.N,
                                        current->sd.time, current->sd.shader, current->path_flag,
                                        &history.light);

            /* A history sample that was valid from last frame's shading point can
             * legitimately become invalid here; radiance_eval() returns pdf<=0, zero
             * luminance whenever light_sample_from_reference() reconstructs a
             * direction/PDF outside this frame's shading point's valid domain.
             * Sub-pixel jitter alone shifts the shading point frame-to-frame even on
             * a fully static scene, and lights with hard sampling-domain boundaries
             * are sensitive to that shift. Observed in practice for samples whose
             * stored luminance was already small/near-boundary; large, well-inside
             * samples reproject cleanly. */
            radiance_eval(kg, state, &current->sd, &history.light, &history.radiance, nullptr, visibility);
            const float history_at_current = compute_luminance(kg, history.radiance);

            uint32_t history_path_flag;
            ShaderData history_sd;
            const bool sd_setup = shader_data_setup_from_restir_history(
                kg, state, &history_sd,
                kg->restir_prev_surface_data + prev_pixel.z * RESTIR_PREV_SURFACE_DATA_STRIDE,
                render_buffer, &history_path_flag);

            if (!sd_setup) {
              // TODO(Tri): see shader_setup_geometry_from_restir()
              /* Curve/point-cloud history, or a pixel whose SURFACE_DATA was never
               * finalized last frame. Skip this neighbor to avoid crash. */
            }
            else {
              float current_at_history = 0.0f;

              if (!reservoir_is_empty(&canonical)) {
                LightSample current_at_history_ls = canonical.light;
                light_sample_from_reference(kg, &canonical.reference, history_sd.P, history_sd.N,
                                            history_sd.time, history_sd.shader, history_path_flag,
                                            &current_at_history_ls);
                BsdfEval current_at_history_radiance;
                radiance_eval(kg, state, &history_sd, &current_at_history_ls,
                             &current_at_history_radiance, nullptr, visibility);

// const bool has_sss_exit = restir_sss_exit_record(kg, render_pixel_index, render_buffer) != nullptr;
// if (has_sss_exit) {
//   ccl_debug_printf("streaming_temporal_resample() FOLDFINAL px=%u sss=%d inW=%f inL=%f newL=%f mis=%f pdf=%f\n",
//       render_pixel_index,
//       (int)(has_sss_exit),
//       (double)canonical.total_weight, (double)canonical.luminance,
//       (double)compute_luminance(kg, canonical.radiance), (double)canonical_mis_weight,
//       (double)canonical.light.pdf);
// }

                current_at_history = compute_luminance(kg, current_at_history_radiance);

                if (!balance) {
                  canonical_mis_weight += (1.0f - reservoir_pairwise_mis_weight(
                      current_at_history, canonical.luminance,
                      (float)history.M, (float)canonical.M));
                }

                canonical_at_history_sel = current_at_history;
              }

              /* Pairwise weight, or the plain M-weighted target for Balance. */
              const float history_mis_weight = balance ?
                  (float)history.M :
                  reservoir_pairwise_mis_weight(history.luminance, history_at_current,
                                                (float)history.M, (float)canonical.M);
              history_M = (float)history.M;
              history_at_current_sel = history_at_current;
              history_at_history_sel = history.luminance;

ccl_debug_printf(
  "TEMPORAL_FRAME DEBUG pixel=(%d,%d): "
  "stored_W=%f stored_L=%f reconstructed_L=%f current_at_history=%f M=%d MIS=%f\n",
  x, y,
  (double)history.total_weight,
  (double)history.luminance,
  (double)history_at_current,
  (double)current_at_history,
  history.M,
  (double)history_mis_weight);

              history.total_weight *= history_mis_weight;
              // history.total_weight *= 1000.0f; // DEBUG ONLY

              const float rand = balance ?
                  path_branched_rng_1D(kg, rng_state, 0, 2, PRNG_TEMPORAL_DI) :
                  path_state_rng_1D(kg, rng_state, PRNG_TEMPORAL_DI);
              history_selected = spatial_reservoir_add_reservoir(current, history, rand);
              current->reservoir.M += history.M;
              added_neighbors++;

ccl_debug_printf(
    "TEMPORAL_FRAME MERGE pixel=(%d,%d) history_M=%f history_W=%f history_L=%f\n\n",
    x, y, (double)history.M, (double)history.total_weight, (double)history_at_current);

            }
          }
        }
      }
    }
  }

  /* Fold canonical back in *Once*, with its fully-accumulated MIS weight. */
  const bool canonical_valid = !reservoir_is_empty(&canonical);
  float canonical_at_current = 0.0f;

  if (canonical_valid) {
    /* To populate the canonical.radiance.sum. */
    radiance_eval(
        kg, state, &current->sd, &canonical.light, &canonical.radiance, nullptr, visibility);

    canonical_at_current = compute_luminance(kg, canonical.radiance);

    /* Balance weights each candidate by M when there is history, and by 1 otherwise. */
    canonical.total_weight *= (balance && added_neighbors > 0) ? (float)canonical.M :
                                                                  canonical_mis_weight;

    const float rand = balance ?
        path_branched_rng_1D(kg, rng_state, 1, 2, PRNG_TEMPORAL_DI) :
        path_state_rng_1D(kg, rng_state, PRNG_TEMPORAL_DI);

    if (reservoir_add_reservoir(&current->reservoir, canonical, rand)) {
      history_selected = false;
    }
    current->reservoir.M += canonical.M;
  }

  /* Balance normalisation, once, for the selected sample. */
  if (balance && added_neighbors > 0) {
    /* canonical_M will be 0 for an empty canonical reservoir. */
    const float canonical_M = canonical_valid ? (float)canonical.M : 0.0f;
    const float p_cur = history_selected ? history_at_current_sel : canonical_at_current;
    const float p_prev = history_selected ? history_at_history_sel : canonical_at_history_sel;
    const float denominator = canonical_M * p_cur + history_M * p_prev;

    current->reservoir.total_weight *= (denominator > 0.0f) ?
                                          (history_selected ? p_prev : p_cur) / denominator : 0.0f;
  }

  /* Pairwise MIS with two domains (history + canonical). */
  if (!balance && added_neighbors > 0) {
    /* For identical domains, the weights sum to 2; thus the accumulated reservoir w is halved. */
    current->reservoir.total_weight *= 0.5f;
  }

ccl_debug_printf("POST-FOLD current->reservoir: W=%f L=%f M=%d\n",
    (double)current->reservoir.total_weight, (double)current->reservoir.luminance, current->reservoir.M);

  return added_neighbors > 0;
}

CCL_NAMESPACE_END