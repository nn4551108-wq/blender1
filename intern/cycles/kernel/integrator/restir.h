/* SPDX-FileCopyrightText: 2011-2026 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "kernel/integrator/restir_di.h"
#include "kernel/integrator/restir_gi.h"
#include "kernel/integrator/restir_volume.h"
#include "kernel/integrator/shade_volume.h"

CCL_NAMESPACE_BEGIN

/* Temporal reuse of the GI reservoir. Merges the previous frame's final reservoir at the
 * reprojected pixel into this sample's own reservoir, before the spatial stage. The history
 * sample is assumed visible from this pixel.
 *
 * The history's gather point x2 is a world-space position reused without re-tracing, so on
 * fast-moving geometry, it appears as a lag or smear of the indirect light,
 * bounded by the sample's age. (a faint motion-blur look in the Indirect passes). 
 * The result is ghosting of the indirect light behind objects for up to Max Age frames. */
// TODO(Tri): trace x2 & discard history if the hit is no longer at that p? (would discard most of temporal gains)
ccl_device_noinline void integrator_restir_temporal_gi(
    KernelGlobals kg,
    IntegratorState state,
    ccl_global const KernelWorkTile *ccl_restrict tile,
    ccl_global float *ccl_restrict render_buffer,
    const int x,
    const int y)
{
  if (!restir_gi_enabled(kg) || !kernel_data.integrator.use_temporal ||
      kg->restir_prev_pt_reservoir == nullptr || kg->restir_prev_reprojection_surface == nullptr ||
      kg->restir_prev_surface_data == nullptr || !kernel_data.integrator.restir_gi_temporal)
  {
    return;
  }

  const uint32_t pixel_index = INTEGRATOR_STATE(state, path, render_pixel_index);

  /* Where was this pixel's surface in the previous frame? */
  ccl_global const float *reprojection_buffer =
      pixel_render_buffer(kg, pixel_index, render_buffer) +
      kernel_data.film.pass_restir_reprojection_surface;

  const ReprojectionSurface current_surface = reprojection_surface_unpack(reprojection_buffer);
  if (!current_surface.is_valid) {
    return;
  }

  TemporalReprojection reprojection(tile);
  const uint3 previous_pixel = reprojection.get_previous_pixel(x, y, current_surface.motion);
  if (previous_pixel.z == (uint)-1) {
    return;
  }

  const ReprojectionSurface previous_surface = reprojection_surface_unpack(
      kg->restir_prev_reprojection_surface +
      previous_pixel.z * RESTIR_REPROJECTION_SURFACE_STRIDE);

  /* Checks reprojection's validity via normal & depth. */
  if (!TemporalReprojection::is_valid_reprojection(
          &current_surface,
          &previous_surface,
          kernel_data.integrator.restir_temporal_normal_threshold,
          kernel_data.integrator.restir_temporal_depth_threshold))
  {
    return;
  }

  /* History: the previous frame's final reservoir, unfinalized. */
  GlobalReservoir history;
  global_reservoir_init(kg, &history);
  if (!restir_unpack_reservoir_pt(
          kg, &history, kg->restir_prev_pt_reservoir + previous_pixel.z * RESTIR_PT_STRIDE))
  {
    return;
  }

  history.age += 1;
  if (history.age > kernel_data.integrator.restir_gi_temporal_max_age) {
    return;
  }

  /* The history's visible point is needed for the Jacobian. */
  ShaderData history_sd;
  uint32_t history_path_flag;
  if (!shader_data_setup_from_restir_history(
          kg,
          state,
          &history_sd,
          kg->restir_prev_surface_data + previous_pixel.z * RESTIR_PREV_SURFACE_DATA_STRIDE,
          render_buffer,
          &history_path_flag))
  {
    return;
  }

  SpatialReservoir receiver;
  spatial_reservoir_init(kg, &receiver);
  if (!integrator_restir_unpack_shader(kg, &receiver, pixel_index, render_buffer)) {
    return;
  }
  shader_data_setup_from_restir(kg, state, &receiver, render_buffer);

  /* Canonical: this sample's own candidates. It may hold no light but still counts its M. */
  GlobalReservoir canonical;
  global_reservoir_init(kg, &canonical);
  const bool canonical_ok = integrator_restir_unpack_reservoir(
      kg, &canonical, pixel_index, render_buffer, false);

  /* Contribution weight W of the history, from the target it was selected with. Its M is capped
   * after that, so the cap only changes how much the history counts. */
  if (!global_reservoir_finalize(&history)) {
    return;
  }

  const int temporal_max_samples = kernel_data.integrator.restir_gi_temporal_max_samples;
  history.M = min(history.M, temporal_max_samples);

  /* gi_temporal_jacobian off reuses the sample as it is, without the Jacobian and
   * the facing test. */
  const float jacobian = kernel_data.integrator.restir_gi_temporal_jacobian ?
                             restir_gi_jacobian(kg,
                                                receiver.sd.P,
                                                history_sd.P,
                                                history.x2_P,
                                                restir_unpack_normal(history.x2_N)) :
                             1.0f;

  const float history_target = (jacobian > 0.0f) ?
                                   restir_gi_target(kg,
                                                    state,
                                                    &receiver.sd,
                                                    &history,
                                                    history.x2_P,
                                                    history.radiance,
                                                    false) :
                                   0.0f;
  if (!(history_target > 0.0f)) {
    return;
  }

  float canonical_target = 0.0f;
  if (canonical_ok && global_reservoir_finalize(&canonical)) {
    canonical_target = restir_gi_target(
        kg, state, &receiver.sd, &canonical, canonical.x2_P, canonical.radiance, false);
  }

  float history_mis = -1.0f;
  float canonical_mis = -1.0f;

  /* Pairwise branch. */
  if (kernel_data.integrator.restir_pairwise) {
    restir_gi_pairwise_mis(kg, state, &receiver.sd, &history_sd, canonical, history,
                           canonical_target, history_target, jacobian, &history_mis,
                           &canonical_mis);
  }

  GlobalReservoir merged;
  global_reservoir_init(kg, &merged);

  /* M=1 defautl is meant for a fresh path-sample. For a merge-accumulator, 
   * the count must start at 0; each merged reservoir adds its own M to the count. */
  merged.M = 0;

  /* The canonical goes first, so it needs no random number.
   * canonical_mis as weight is only safe because the history_target > 0 early return
   * already guarantees a valid history. */
  global_reservoir_add_reservoir(
      &merged, canonical, 0.0f, canonical_target, temporal_max_samples, 1.0f, canonical_mis);

  RNGState rng_state;
  path_state_rng_load(state, &rng_state);
  // const float rand = path_state_rng_1D(kg, &rng_state, PRNG_TEMPORAL_GI); // ???: Use value 15 for PRNG_TEMPORAL_GI instead of branched below?
  const float rand = path_branched_rng_1D(kg, &rng_state, 2, 3, PRNG_TEMPORAL_DI); /* Identical for both DI & GI. */

  global_reservoir_add_reservoir(
      &merged, history, rand, history_target, temporal_max_samples, jacobian, history_mis);

if (history_sd.type & PRIMITIVE_CURVE) {
  ccl_debug_printf(
      "integrator_restir_temporal_gi() CURVES: pixel=%u: history_type=%u: history_normal_dot=%f: "
      "jacobian=%f: history_target=%f: canonical_target=%f\n",
      pixel_index,
      history_sd.type,
      (double)dot(history_sd.N, previous_surface.N),
      (double)jacobian,
      (double)history_target,
      (double)canonical_target);
}

  /* Normalization. */
  if (kernel_data.integrator.restir_pairwise) {
    /* The MIS weights already normalize the sum, so cancel finalize's division by M. */
    merged.total_weight *= (float)max(merged.M, 1);
  }

if (merged.total_weight > 0) {
ccl_debug_printf(
    "integrator_restir_temporal_gi() MERGED: pixel=%u: history_M=%d: history_age=%d: jacobian=%f: \n"
    "history_target=%f: canonical_target=%f: merged_weight=%f: merged_M=%d: merged_age=%d\n"
    "history_mis=%f: canonical_mis=%f \n\n",
    pixel_index,
    history.M,
    history.age,
    (double)jacobian,
    (double)history_target,
    (double)canonical_target,
    (double)merged.total_weight,
    merged.M, merged.age,
    (double)history_mis, (double)canonical_mis);
}

  film_write_pass_reservoir_pt(kg, state, &merged, render_buffer, /*write_prev=*/false);
}

ccl_device_noinline void integrator_restir_temporal_volume(
    KernelGlobals kg,
    IntegratorState state,
    ccl_global const KernelWorkTile *ccl_restrict tile,
    ccl_global float *ccl_restrict render_buffer)
{
  if (!kernel_data.integrator.use_temporal || !kernel_data.integrator.restir_di_temporal) {
    return;
  }

  TemporalReprojection volume_reprojection(tile);
  RNGState volume_rng;
  path_state_rng_load(state, &volume_rng);
  streaming_volume_temporal(kg, state, &volume_reprojection, &volume_rng, render_buffer);
}

ccl_device_noinline
bool integrator_restir_temporal_surface(KernelGlobals kg,
                                        IntegratorState state,
                                        ccl_global const KernelWorkTile *ccl_restrict tile,
                                        ccl_global float *ccl_restrict render_buffer,
                                        const int x,
                                        const int y,
                                        const int scheduled_sample)
{
  PROFILING_INIT(kg, PROFILING_RESTIR_SPATIAL_RESAMPLING);

  if (!restir_di_enabled(kg)) {
    integrator_path_terminate(kg, state, render_buffer, DEVICE_KERNEL_INTEGRATOR_RESTIR_TEMPORAL);
    return false;
  }

  SpatialReservoir current;
  spatial_reservoir_init(kg, &current);

  const uint32_t pixel_index = INTEGRATOR_STATE(state, path, render_pixel_index);

// !!!: DEBUG ONLY
//   if (pixel_index == 0 && kg->restir_prev_volume_record != nullptr) {
//     const int w = tile->max_x - tile->min_x + 1;
//     const int h = tile->max_y - tile->min_y + 1;
//     int valid = 0;

//     for (int i = 0; i < w * h; i++) {
//       valid += (kg->restir_prev_volume_record[i * RESTIR_VOLUME_RECORD_STRIDE] > 0.0f);
//     }
// ccl_debug_printf("integrator_restir_temporal() TV history at frame start: %d of %d pixels valid\n",
//     valid, w * h); // Matches the save_restir_temporal_history()'s TV save count
//   }

  if (!integrator_restir_unpack_shader(kg, &current, pixel_index, render_buffer)) {
    integrator_path_terminate(kg, state, render_buffer, DEVICE_KERNEL_INTEGRATOR_RESTIR_TEMPORAL);
    return false;
  }

// // if (SURFACE_DATA.type != 0) {
// ccl_debug_printf("integrator_restir_temporal() px=%u sss=%d vol=%d off_sss=%d stride=%d\n", render_pixel_index,
//   (int)(restir_sss_exit_record(kg, pixel_index, render_buffer) != nullptr),
//   (int)(restir_volume_record(kg, pixel_index, render_buffer) != nullptr),
//   kernel_data.film.pass_restir_sss_exit, kernel_data.film.pass_stride);
// // }

  shader_data_setup_from_restir(kg, state, &current, render_buffer); // sss_record

  RNGState rng_state;
  path_state_rng_load(state, &rng_state);

  const bool visibility = kernel_data.integrator.restir_unbiased; //

  // !!!: Sets current->reservoir.M
  current.reservoir = restir_unpack_canonical_reservoir(kg, state, &current, render_buffer, false);

// !!!: DEBUG ONLY
const bool dbg_sss = restir_sss_exit_record(kg, pixel_index, render_buffer) != nullptr;
if (dbg_sss) {
  ccl_debug_printf("integrator_restir_temporal() pre px=%u W=%f L=%f M=%d\n", pixel_index,
      (double)current.reservoir.total_weight, (double)current.reservoir.luminance,
      current.reservoir.M);
} else {
  ccl_debug_printf("integrator_restir_temporal() NULLPTR restir_sss_exit_record() px=%u\n", pixel_index);
}

  const bool use_temporal = kernel_data.integrator.use_temporal &&
                            kernel_data.integrator.restir_di_temporal;

  if (use_temporal) {
    TemporalReprojection reprojection(tile);
    streaming_temporal_resample(kg, state, &reprojection, &current, &rng_state, visibility,
                                render_buffer, use_temporal, x, y, scheduled_sample);
  }

  // !!!(Tri): Necessary here?
  const bool finalize_ok = reservoir_finalize(&current.reservoir);

if (dbg_sss) {
  ccl_debug_printf("integrator_restir_temporal() post px=%u ok=%d W=%f L=%f M=%d\n", pixel_index,
      (int)finalize_ok, (double)current.reservoir.total_weight,
      (double)current.reservoir.luminance, current.reservoir.M);
}

ccl_debug_printf("POST-FINALIZE: ok=%d W=%f L=%f\n",
    (int)finalize_ok, (double)current.reservoir.total_weight, (double)current.reservoir.luminance);

  if (finalize_ok) {
    film_write_pass_reservoir(kg, state, &current.reservoir, render_buffer, /*write_prev=*/false);
  }

  const bool use_spatial = kernel_data.integrator.use_spatial_resampling &&
                           (kernel_data.integrator.restir_di_spatial ||
                            kernel_data.integrator.restir_gi_spatial) &&
                           restir_spatial_radius(kg, pixel_index, render_buffer) > 0 &&
                           kernel_data.integrator.restir_spatial_neighbors > 0 &&
                           kernel_data.integrator.restir_spatial_iterations > 0;
  if (!use_spatial && finalize_ok) {
    /* Only persist here when integrator_restir() won't run this sample. */
    film_write_pass_reservoir_temporal(kg, state, &current.reservoir, render_buffer);
  }

  integrator_path_terminate(kg, state, render_buffer, DEVICE_KERNEL_INTEGRATOR_RESTIR_TEMPORAL);

ccl_debug_printf("integrator_restir_temporal(): use_spatial=(%d) radiance=(%f, %f, %f)\n",
       use_spatial, (double)current.reservoir.radiance.sum.x, (double)current.reservoir.radiance.sum.y, (double)current.reservoir.radiance.sum.z);
  return true;
}

/* Standalone temporal-resampling pass, dispatched once per sample before
 * spatial resampling begins. */
ccl_device bool integrator_restir_temporal(KernelGlobals kg,
                                           IntegratorState state,
                                           ccl_global const KernelWorkTile *ccl_restrict tile,
                                           ccl_global float *ccl_restrict render_buffer,
                                           const int x,
                                           const int y,
                                           const int scheduled_sample)
{
  integrator_restir_temporal_volume(kg, state, tile, render_buffer);
  integrator_restir_temporal_gi(kg, state, tile, render_buffer, x, y);
  return integrator_restir_temporal_surface(
      kg, state, tile, render_buffer, x, y, scheduled_sample);
}



/* Evaluate ReSTIR DI final samples. */
ccl_device void integrator_evaluate_final_samples(KernelGlobals kg, // DEVICE_KERNEL_INTEGRATOR_FINAL_EVALUATION
                                                  IntegratorState state,
                                                  ccl_global float *ccl_restrict render_buffer)
{
  SpatialReservoir current;
  spatial_reservoir_init(kg, &current);

  Reservoir reservoir;
  reservoir_init(kg, &reservoir);

  const uint32_t pixel_index = INTEGRATOR_STATE(state, path, render_pixel_index);

  if (INTEGRATOR_STATE(state, path, restir_final_stage) == 1) { // TODO(Tri): Move below `if (!reservoir_ok || !shader_ok) {`?
ccl_debug_printf("integrator_evaluate_final_samples() FINAL stage=1 px=%u\n", pixel_index);

    if (const ccl_global float *vrec = restir_volume_record(kg, pixel_index, render_buffer)) {
      integrator_final_volume(kg, state, render_buffer, vrec); // bool
    }

    /* Send the path to RESTIR_PT_EVALUATION only when the switch is on. */
    if (restir_gi_enabled(kg)) {
      integrator_path_next(state, DEVICE_KERNEL_INTEGRATOR_FINAL_EVALUATION,
                           DEVICE_KERNEL_INTEGRATOR_RESTIR_PT_EVALUATION);
    }
    else {
      integrator_path_terminate(kg, state, render_buffer, DEVICE_KERNEL_INTEGRATOR_FINAL_EVALUATION);
    }
    return;
  }

  const bool has_volume = restir_volume_record(kg, pixel_index, render_buffer) != nullptr;

// if (has_volume) {
//   ccl_debug_printf("FINAL stage=0 px=%u has_volume=1 reservoir_ok=%d\n", pixel_index, (int)0);
// }

// if (pixel_index >= 2792 && pixel_index <= 2795) { // !!!: DEBUG ONLY; 24% 360
//   const ccl_global float *p = pixel_render_buffer(kg, pixel_index, render_buffer) +
//                               kernel_data.film.pass_restir_sss_exit;

//   ccl_debug_printf("FINALEVAL px=%u offset=%d stride=%d is_exit=%f sd_type=%f\n",
//       pixel_index, kernel_data.film.pass_restir_sss_exit, kernel_data.film.pass_stride,
//       (double)p[0],
//       (double)(pixel_render_buffer(kg, pixel_index, render_buffer) +
//                 kernel_data.film.pass_surface_data)[3]);
// }

  const bool read_prev = INTEGRATOR_STATE(state, path, spatial_iteration) % 2;

  const bool reservoir_ok = integrator_restir_unpack_reservoir(
      kg, &reservoir, pixel_index, render_buffer, read_prev);
  const bool shader_ok = integrator_restir_unpack_shader(
      kg, &current, pixel_index, render_buffer);

if (has_volume) {
  ccl_debug_printf("integrator_evaluate_final_samples() FINAL stage=0 px=%u reservoir_ok=%d shader_ok=%d\n",
                   pixel_index, (int)reservoir_ok, (int)shader_ok);
}


// if (pixel_index >= 2792 && pixel_index <= 2795) { // !!!: DEBUG ONLY
//   ccl_debug_printf("FINALEVAL px=%u reservoir_ok=%d shader_ok=%d\n",
//                     pixel_index, (int)reservoir_ok, (int)shader_ok);
// }

  if (!reservoir_ok || !shader_ok) {
    restir_final_next(state, has_volume);
    return;
  }

  shader_data_setup_from_restir(kg, state, &current, render_buffer); // !!!: 

#ifdef __SUBSURFACE__
  /* A disk SSS pixel may have adopted a neighbor's exit point in spatial reuse: shade there. */
  const ccl_global float *own_record = restir_sss_exit_record(kg, pixel_index, render_buffer);
  RestirSssEntry own_entry;
  uint32_t exit_pixel = pixel_index;

  if (RESTIR_SSS_EXIT_REUSE && restir_sss_entry_unpack(own_record, &own_entry) &&
      own_record[RESTIR_SSS_EXIT_SOURCE] != 0.0f)
  {
    exit_pixel = (uint32_t)((int)pixel_index + (int)own_record[RESTIR_SSS_EXIT_SOURCE]);
  }

  /* Record of the exit shaded at: the adopted one, or this pixel's own. */
  const ccl_global float *exit_record = restir_sss_exit_record(kg, exit_pixel, render_buffer);

  if (exit_pixel != pixel_index) {
    if (exit_record == nullptr ||
        !integrator_restir_unpack_shader(kg, &current, exit_pixel, render_buffer))
    {
      restir_final_next(state, has_volume);
      return;
    }
    /* The adopted exit carries its own normal. shader_data_setup_from_restir() would read this
     * pixel's record. */
    shader_setup_sss_exit_from_restir(kg, &current.sd, exit_record);
  }
#endif

  // light_sample_from_uv(kg, &current.sd, current.path_flag, &reservoir.ls); // !!!
  light_sample_from_reference( // !!!: Re-Constructs DI analytic lights only
      kg,
      &reservoir.reference,
      current.sd.P,
      current.sd.N,
      current.sd.time,
      current.sd.shader,
      current.path_flag,
      &reservoir.light);

  radiance_eval(kg, state, &current.sd, &reservoir.light, &reservoir.radiance, nullptr); // TODO: Remove &reservoir.reference?

  reservoir_add_reservoir(&current.reservoir, reservoir, 0.0f);

  reservoir_finalize(&current.reservoir);

  bsdf_eval_mul(&current.reservoir.radiance, current.reservoir.total_weight); // !!!: DI Blackout?

  /* Restore attenuation and volume stack of the primary hit before creating the shadow-ray. */
  if (const ccl_global float *sst = restir_surface_state_record(kg, pixel_index, render_buffer)) {
    restir_restore_surface_state(state, sst);
  }

  /* Restore the exit's throughput and visibility. Restore only runs when a record exists. */
  if (const ccl_global float *rec = restir_sss_exit_record(kg, pixel_index, render_buffer)) {
    Spectrum exit_throughput = rgb_to_spectrum(make_float3(rec[2], rec[3], rec[4]));

#ifdef __SUBSURFACE__
    if (exit_pixel != pixel_index) {
      RestirSssEntry source_entry;
      if (restir_sss_entry_unpack(exit_record, &source_entry)) {
        /* Weight is multiplied back since spatial divided it out of the stored reservoir w. */
        exit_throughput = restir_sss_exit_contribution(own_entry, current.sd.P, current.sd.Ng) *
                          restir_sss_exit_weight(
                              kg, source_entry, exit_record, current.sd.P, current.sd.Ng);
      }
    }
#endif
    INTEGRATOR_STATE_WRITE(state, path, throughput) = exit_throughput;

    const PathRayVisibility vis = INTEGRATOR_STATE(state, path, visibility) &
                                  ~PATH_RAY_VISIBILITY_CAMERA;

    INTEGRATOR_STATE_WRITE(state, path, visibility) = vis;
  }

ccl_debug_printf("FINAL px=%u thr=(%f,%f,%f) rad=(%f,%f,%f)\n", pixel_index,
  (double)INTEGRATOR_STATE(state, path, throughput).x, (double)INTEGRATOR_STATE(state, path, throughput).y, (double)INTEGRATOR_STATE(state, path, throughput).z,
  (double)current.reservoir.radiance.sum.x, (double)current.reservoir.radiance.sum.y, (double)current.reservoir.radiance.sum.z);

  /* Load random number state. */
  RNGState rng_state;
  path_state_rng_load(state, &rng_state);

  integrate_direct_light_create_shadow_path<true>( // !!!
      kg, state, &rng_state, &current.sd, &current.reservoir.light, &current.reservoir.radiance, 0);

  restir_final_next(state, has_volume);
}

// MARK: - 

/* Volume section of the spatial pass. Called from the thin integrator_restir() wrapper below, so
 * the very large frame of the surface/GI code is not live while the volume code runs,
 * To avoid stack overflow. */
ccl_device_noinline void integrator_restir_volume(KernelGlobals kg,
                                                  IntegratorState state,
                                                  ccl_global const KernelWorkTile *ccl_restrict tile,
                                                  ccl_global float *ccl_restrict render_buffer)
{
  const uint32_t pixel_index = INTEGRATOR_STATE(state, path, render_pixel_index);
  if (!restir_volume_record(kg, pixel_index, render_buffer)) {
    return;
  }

  RNGState rng_v;
  path_state_rng_load(state, &rng_v);
  const SpatialResampling sr_v(tile, restir_spatial_radius(kg, pixel_index, render_buffer));

  const int volume_samples = kernel_data.integrator.restir_di_spatial ?
                                 kernel_data.integrator.restir_spatial_neighbors + 1 : 1;

  if (kernel_data.integrator.restir_volume_talbot) {
    streaming_volume_samples_talbot(kg, state, &sr_v, &rng_v, volume_samples, render_buffer);
  }
  else {
    streaming_volume_samples(kg, state, &sr_v, &rng_v, volume_samples, render_buffer);
  }
}

ccl_device_noinline bool integrator_restir_surface(KernelGlobals kg,
                                                   IntegratorState state,
                                                   ccl_global const KernelWorkTile *ccl_restrict tile,
                                                   ccl_global float *ccl_restrict render_buffer,
                                                   const int x,
                                                   const int y,
                                                   const int scheduled_sample)
{
  (void)x;
  (void)y;
  (void)scheduled_sample;

  PROFILING_INIT(kg, PROFILING_RESTIR_SPATIAL_RESAMPLING);

  SpatialReservoir current;
  spatial_reservoir_init(kg, &current);

  const uint32_t pixel_index = INTEGRATOR_STATE(state, path, render_pixel_index);

  if (!integrator_restir_unpack_shader(kg, &current, pixel_index, render_buffer)) { // !!!: Returns type... So, LIGHT_SUN==false?
    integrator_path_terminate(kg, state, render_buffer, DEVICE_KERNEL_INTEGRATOR_RESTIR);
    ccl_debug_printf("--- integrator_restir(), early Returned!!! can't unpack! ---\n\n\n");
    return false;
  }

  shader_data_setup_from_restir(kg, state, &current, render_buffer);

  /* Load random number state. */
  RNGState rng_state;
  path_state_rng_load(state, &rng_state);

  /* Plus one to account for the current pixel. */
  const int samples = kernel_data.integrator.restir_spatial_neighbors + 1;

  const int radius = restir_spatial_radius(kg, pixel_index, render_buffer);
  SpatialResampling spatial_resampling(tile, radius);

  const bool visibility = kernel_data.integrator.restir_unbiased; // !!!: power heuristics 

  /* A disabled algorithm still runs the step with only the canonical sample, so its reservoir
   * keeps following the ping-pong passes. */
  const int di_samples = kernel_data.integrator.restir_di_spatial ? samples : 1;
  const int gi_samples = kernel_data.integrator.restir_gi_spatial ? samples : 1;

const bool debug = (pixel_index % 61) == 0; // DEBUG ONLY

  // TODO(Tri): M is only incremented with spatial_iteration?


#ifdef __SUBSURFACE__
// !!!: first iteration only: later ones read reservoirs whose exit is not the pixel's own.
  /* Disk SSS pixels reuse (exit point, light) pairs; everything else reuses lights only. */
  RestirSssEntry current_entry;
  const bool reuse_sss_exit = RESTIR_SSS_EXIT_REUSE && current.is_sss_exit &&
                              kernel_data.integrator.restir_pairwise &&
                              kernel_data.integrator.restir_spatial_iterations == 1 &&
                              restir_sss_entry_unpack(
                                  restir_sss_exit_record(kg, pixel_index, render_buffer),
                                  &current_entry);
#else
  const bool reuse_sss_exit = false;
#endif

  if (restir_di_enabled(kg)) {
    /* Uniformly sample neighboring reservoirs within a radius. There is probability to pick the same
     * reservoir twice, but the chance should be low if the radius is big enough and low descrepancy
     * samples are used. */
    if (kernel_data.integrator.restir_pairwise) {
#ifdef __SUBSURFACE__
      if (reuse_sss_exit) {
        streaming_di_samples_sss(kg, state, &spatial_resampling, &current, current_entry,
                                 &rng_state, di_samples, visibility, render_buffer);
      }
      else
#endif
      {
        streaming_di_samples(kg, state, &spatial_resampling, &current, &rng_state,
                             di_samples, visibility, render_buffer);
      }
    }
    else {
      streaming_di_samples_balance(
          kg, state, &spatial_resampling, &current, &rng_state,
          di_samples, visibility, render_buffer);
    }
  }

  GlobalReservoir current_pt;
  global_reservoir_init(kg, &current_pt);

  /* GI spatial dispatch. */
  if (restir_gi_enabled(kg)) {
    streaming_pt_samples(
        kg, state, &spatial_resampling, &current_pt, &rng_state, gi_samples, render_buffer);
  }

  const bool write_prev = (INTEGRATOR_STATE(state, path, spatial_iteration) + 1) % 2; // !!!: Read uses const bool read_prev = spatial_iteration % 2;
// !!!: Does film_add_reservoir_pt() execute against the same buffer that the subsequent spatial iteration expects to read? Yes

  film_write_pass_reservoir(kg, state, &current.reservoir, render_buffer, write_prev);
  // !!!: film_finalize_reservoir_pt not needed
  film_write_pass_reservoir_pt(kg, state, &current_pt, render_buffer, write_prev); // light_pass

  /* Persists this sample's finalized reservoir as history for next sample's
  * streaming_temporal_sample(). */
  film_write_pass_reservoir_temporal(kg, state, &current.reservoir, render_buffer); // New, separate from film_write_pass_reservoir's ping-pong write

  /* Spatial RESTIR is a terminal GPU pass.
   * The next spatial iteration creates fresh states. */
  integrator_path_terminate(kg, state, render_buffer, DEVICE_KERNEL_INTEGRATOR_RESTIR);

  return true;
}

ccl_device bool integrator_restir(KernelGlobals kg,
                                  IntegratorState state,
                                  ccl_global const KernelWorkTile *ccl_restrict tile,
                                  ccl_global float *ccl_restrict render_buffer,
                                  const int x,
                                  const int y,
                                  const int scheduled_sample)
{
  integrator_restir_volume(kg, state, tile, render_buffer);
  return integrator_restir_surface(kg, state, tile, render_buffer, x, y, scheduled_sample);
}

CCL_NAMESPACE_END