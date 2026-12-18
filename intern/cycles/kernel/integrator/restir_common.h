/* SPDX-FileCopyrightText: 2026 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "kernel/integrator/reservoir.h"
#include "kernel/integrator/state.h"

CCL_NAMESPACE_BEGIN

// TODO(Tri): Move elsewhere?
/* Per-pixel SSS exit record (is_exit [0]). */
ccl_device_inline const ccl_global float *restir_sss_exit_record(
    KernelGlobals kg, const uint32_t px, ccl_global float *ccl_restrict render_buffer)
{
  if (kernel_data.film.pass_restir_sss_exit == PASS_UNUSED) {
    return nullptr;
  }

  const ccl_global float *rec = pixel_render_buffer(kg, px, render_buffer) +
                                kernel_data.film.pass_restir_sss_exit;

  return (rec[0] > 0.0f) ? rec : nullptr;
}

/* Radius of the neighbor window for this pixel. sss_exit points follow the scatter distance,
 * and every other pixel uses the global option. */
ccl_device_inline int restir_spatial_radius(KernelGlobals kg,
                                            const uint32_t pixel,
                                            ccl_global float *ccl_restrict render_buffer)
{
  /* A global radius of 0 turns spatial reuse off, whatever the pixel is. */
  if (kernel_data.integrator.restir_spatial_radius <= 0) {
    return 0;
  }

  const ccl_global float *record = restir_sss_exit_record(kg, pixel, render_buffer);
  if (record == nullptr || record[RESTIR_SSS_EXIT_SEARCH_RADIUS] <= 0.0f) {
    return kernel_data.integrator.restir_spatial_radius;
  }

  // const int radius = (int)(clamp(record[RESTIR_SSS_EXIT_SEARCH_RADIUS],
  //                                RESTIR_SSS_SPATIAL_RADIUS_MIN, // !!!(Tri): Def values merely tuned for Burely
  //                                RESTIR_SSS_SPATIAL_RADIUS_MAX) + 0.5f);

  /* The scatter window only enlarges the global one, so a material with a small scatter
   * distance reuses like any other surface. */
  const float scatter_radius = min(record[RESTIR_SSS_EXIT_SEARCH_RADIUS],
                                   RESTIR_SSS_SPATIAL_RADIUS_MAX);

  const int radius = max(kernel_data.integrator.restir_spatial_radius, (int)(scatter_radius + 0.5f));

ccl_debug_printf("restir_spatial_radius(): pixel=%u: stored_radius=%f: radius=%f: scatter_radius=%d\n",
                 pixel, (double)record[RESTIR_SSS_EXIT_SEARCH_RADIUS], radius, (double)scatter_radius); // !!!: DEBUG ONLY

  return radius;
}

/* Throughput and volume stack at the primary surface hit (valid flag [31]). */
ccl_device_inline const ccl_global float *restir_surface_state_record(
    KernelGlobals kg, const uint32_t px, ccl_global float *ccl_restrict rb)
{
  if (kernel_data.film.pass_restir_sss_exit == PASS_UNUSED) {
    return nullptr;
  }
  const ccl_global float *base = pixel_render_buffer(kg, px, rb) +
                                 kernel_data.film.pass_restir_sss_exit;

  return (base[31] > 0.0f) ? base : nullptr;
}

/* Restore the primary path throughput and volume stack in the final-evaluation state,
 * so the shadow-ray sees the same volumetrics as the camera-ray. */
ccl_device_inline void restir_restore_surface_state(IntegratorState state,
                                                    const ccl_global float *base)
{
  INTEGRATOR_STATE_WRITE(state, path, throughput) = rgb_to_spectrum(
      make_float3(base[32], base[33], base[34]));

#ifdef __VOLUME__
  const ccl_global float *e = base + 19;
  for (int n = 0; n < 4; n++, e += 3) {
    VolumeStack entry;
    entry.object = (int)e[0];
    entry.shader = (int)((uint)e[1] | ((uint)e[2] << 16));

    integrator_state_write_volume_stack(state, n, entry);
    if (entry.shader == SHADER_NONE) {
      break;
    }
  }
#endif
}

// MARK: -

ccl_device_inline void restir_final_next(IntegratorState state, const bool has_volume)
{
  if (has_volume) {
    INTEGRATOR_STATE_WRITE(state, path, restir_final_stage) = 1;
    integrator_path_next(state, DEVICE_KERNEL_INTEGRATOR_FINAL_EVALUATION,
                         DEVICE_KERNEL_INTEGRATOR_FINAL_EVALUATION);
  }
  else {
/* TODO(Tri): On GPU this decrements & increments the same queue counter;
   fine but the wavefront scheduler must requeue the same kernel.*/
    integrator_path_next(state, DEVICE_KERNEL_INTEGRATOR_FINAL_EVALUATION,
                         DEVICE_KERNEL_INTEGRATOR_RESTIR_PT_EVALUATION);
  }
}

/* Reconstruct the minimal ShaderData state required to rebuild the
 * complete surface using shader_setup_from_restir().
 *
 * Fields such as P, N, Ng, shader IDs, object flags and differential
 * geometry are intentionally regenerated from (object, prim, u, v)
 * rather than stored in the render buffer in `shader_setup_from_restir()`.
 */
// TODO(weizhen): TODO(Tri): better to pack in another pass.
ccl_device_inline bool integrator_restir_unpack_shader(ccl_private ShaderData *sd, 
                                                       ccl_private uint32_t *path_flag,
                                                       const ccl_global float *buffer)
{
  int i = 0;

  *path_flag = (uint32_t)buffer[i++];

  /* TODO(weizhen): compress the data. */
  sd->u = buffer[i++];
  sd->v = buffer[i++];
  sd->type = (uint)buffer[i++]; // !!!
  sd->object = (int)buffer[i++];
  sd->prim = (int)buffer[i++];
  /* TODO(weizhen): only Huang Hair BSDF needs LCG now. Can we find a way to remove the usage? */
  /* TODO(weizhen): check if we can compute `lcg_state` after we support curve. */
  sd->lcg_state = (uint)buffer[i++];
  sd->time = buffer[i++];
  /* Not necessary to read prevoius frame's time at index 7. */

  /* Hit position. Curve setup needs it, triangles recompute their own. */
  sd->P = make_float3(buffer[i], buffer[i + 1], buffer[i + 2]);

  /* TODO(weizhen): do I need to write to this? */
  // sd->closure_transparent_extinction;

  // ccl_debug_printf("\nintegrator_restir_unpack_shader():\n"
  //        "u=%f v=%f type=%d object=%d prim=%d lcg_state=%d\n\n",
  //        (double)sd->u, (double)sd->v, sd->type, sd->object, sd->prim, sd->lcg_state);

  /* Whether there is valid interesction at the current shading point. */
  // TODO(Tri):
  /* TODO(weizhen): revisit this condition when we support background and distant lights. */ // !!!
  return sd->type; // !!!: a 0 type can mean that there was no valid surface intersection stored for this pixel.
}

ccl_device_inline bool integrator_restir_unpack_shader(KernelGlobals kg,
                                                       ccl_private SpatialReservoir *reservoir,
                                                       uint32_t render_pixel_index,
                                                       ccl_global float *ccl_restrict
                                                           render_buffer)
{
  PROFILING_INIT(kg, PROFILING_RESTIR_RESERVOIR_PASSES);
  ccl_global const float *buffer = pixel_render_buffer(kg, render_pixel_index, render_buffer) +
                                   kernel_data.film.pass_surface_data;

  const bool ok = integrator_restir_unpack_shader(&reservoir->sd, &reservoir->path_flag, buffer);

  reservoir->is_sss_exit = (restir_sss_exit_record(kg, render_pixel_index, render_buffer) != nullptr);
  return ok;
}

ccl_device_inline bool integrator_restir_unpack_shader(KernelGlobals kg,
                                                       ccl_private ShaderData *sd,
                                                       uint32_t render_pixel_index,
                                                       ccl_global float *ccl_restrict
                                                           render_buffer)
{
  PROFILING_INIT(kg, PROFILING_RESTIR_RESERVOIR_PASSES);
  ccl_global const float *buffer = pixel_render_buffer(kg, render_pixel_index, render_buffer) +
                                   kernel_data.film.pass_surface_data;

  /* TODO(weizhen): maybe `path_flag` does not belong in this pass. */
  uint32_t discard;
  return integrator_restir_unpack_shader(sd, &discard, buffer);
}

ccl_device_inline bool integrator_restir_unpack_reservoir( // !!!: DI
    KernelGlobals kg,
    ccl_private Reservoir *reservoir,
    uint32_t render_pixel_index,
    ccl_global float *ccl_restrict render_buffer,
    const bool read_prev)
{
  PROFILING_INIT(kg, PROFILING_RESTIR_RESERVOIR_PASSES);

  ccl_global const float *buffer =
      pixel_render_buffer(kg, render_pixel_index, render_buffer) +
      (read_prev ? kernel_data.film.pass_restir_previous_reservoir :
                   kernel_data.film.pass_restir_reservoir);

  return restir_unpack_reservoir(kg, reservoir, buffer);
}

// TODO(Tri): Complete
ccl_device_inline bool
integrator_restir_unpack_reservoir(KernelGlobals kg, // !!!: GI 
                                   ccl_private GlobalReservoir *reservoir,
                                   uint32_t render_pixel_index,
                                   ccl_global float *ccl_restrict render_buffer,
                                   const bool read_prev)
{
  PROFILING_INIT(kg, PROFILING_RESTIR_RESERVOIR_PASSES);
  ccl_global float *buffer = pixel_render_buffer(kg, render_pixel_index, render_buffer) +
                             (read_prev ? kernel_data.film.pass_restir_pt_previous_reservoir :
                                          kernel_data.film.pass_restir_pt_reservoir);

// // Write is correct in film_add_reservoir_pt(); This is to ensure the read!
// ccl_debug_printf("PT READ pixel=%u read_prev=%d ptr=%p weight=%f\n",
//        render_pixel_index,
//        (int)read_prev,
//        buffer,
//        (double)buffer[0]);

  return restir_unpack_reservoir_pt(kg, reservoir, buffer);
}

ccl_device_inline void ray_setup(KernelGlobals kg,
                                 IntegratorState state,
                                 ccl_private Ray *ccl_restrict ray,
                                 const uint3 render_pixel_index)
{
  if (render_pixel_index.z == UINT_MAX) {
    integrator_state_read_ray(state, ray);
  }
  else {
    /* Setup neighboring ray from the camera. */
    const int x = render_pixel_index.x;
    const int y = render_pixel_index.y;

    /* TODO(weizhen): for adaptive sampling maybe the sample is not the same? */
    const int sample = INTEGRATOR_STATE(state, path, sample);
    const uint rng_pixel = path_rng_pixel_init(kg, sample, x, y);

    // !!!: cache_miss
    int cache_miss = 0;
    Spectrum T = integrate_camera_sample(kg, sample, x, y, rng_pixel, ray, cache_miss); // !!!(Tri):
    if (cache_miss) {
      // !!!
    }
  }
}

/* Rebuild an SSS exit point: geometry from (object, prim, u, v), a synthetic ray along the
 * geometric normal, and the diffuse closure that subsurface_shader_data_setup() creates. */
ccl_device_inline void shader_setup_sss_exit_from_restir(KernelGlobals kg,
                                                         ccl_private ShaderData *ccl_restrict sd,
                                                         const ccl_global float *rec)
{
  shader_setup_geometry_from_restir(kg, sd);

  const bool backfacing = rec[1] > 0.5f;
  Ray ray = {};
  ray.D = backfacing ? sd->Ng : -sd->Ng; /* Ng is still unflipped here. */
  ray.P = sd->P - ray.D;
  ray.tmin = 0.0f;
  ray.tmax = FLT_MAX;
  ray.time = sd->time;
#ifdef __RAY_DIFFERENTIALS__
  ray.dP = 0.0f;
  ray.dD = 0.0f;
#endif
  shader_setup_finish_from_restir(kg, &ray, sd);

  const float3 N = make_float3(rec[5], rec[6], rec[7]);
  sd->N = N;
  sd->flag &= ~SD_CLOSURE_FLAGS;
  sd->num_closure = 0;
  sd->num_closure_left = kernel_data.max_closures;
  bsdf_diffuse_setup(sd, N, one_spectrum());
}

ccl_device_forceinline void shader_data_setup_from_restir(KernelGlobals kg,
                                                          IntegratorState state,
                                                          ccl_private SpatialReservoir *reservoir,
                                                          ccl_global float *ccl_restrict
                                                              render_buffer)
{
  Ray ray;
  ray_setup(kg, state, &ray, reservoir->pixel_index);

  const uint32_t px = (reservoir->pixel_index.z == UINT_MAX) ?
                          INTEGRATOR_STATE(state, path, render_pixel_index) :
                          reservoir->pixel_index.z;

  if (const ccl_global float *rec = restir_sss_exit_record(kg, px, render_buffer)) {
    shader_setup_sss_exit_from_restir(kg, &reservoir->sd, rec);
    return;
  }

  PROFILING_INIT(kg, PROFILING_RESTIR_SURFACE_DATA_SETUP);
  shader_setup_from_restir(kg, &ray, &reservoir->sd);

  PROFILING_EVENT(PROFILING_RESTIR_SHADER_SETUP);

  // !!!: PathRayVisibility path_visibility
  const PathRayVisibility path_visibility = INTEGRATOR_STATE(state, path, visibility);

  /* Cast a ray, intersect, then surface_shader_eval() to populate closures */
  /* TODO(weizhen): what features are needed here? Is this the right state? */
  surface_shader_eval<KERNEL_FEATURE_NODE_MASK_SURFACE_SHADOW>( // !!!: The code path that pulls in OSL evaluation.
      kg, state, &reservoir->sd, render_buffer, path_visibility, reservoir->path_flag);
  /* TODO(weizhen): do we call `surface_shader_prepare_closures()` here? */
}

/* TODO(Tri): For genuinely deforming geometry (vertex-animated) between frames, prim's vertex 
   positions this frame differ from last's, & reconstruction would use the wrong shape... */
/* Reconstruct a fully-shaded ShaderData (with evaluated closures) at a point from
 * the PREVIOUS animation frame, from persisted SURFACE_DATA identifiers rather than
 * a live ray/intersection.
 *
 * Geometry (P, N, Ng) is re-derived by intersecting the same barycentric uv against
 * THIS frame's mesh, exact under rigid/animated-transform motion (the same
 * principle motion_triangle_vertices() relies on for motion blur), but only
 * APPROXIMATE for genuinely vertex-deforming geometry, since prim's vertex
 * positions this frame differ from last frame's and no previous-frame mesh is
 * persisted to intersect instead.
 *
 * The ray is synthesized from the historical camera position, 
 * derived from kernel_data.cam.motion_pass_pre toward the reconstructed P,
 * rather than ray_setup()'s current-camera path used for same-frame neighbors. */
ccl_device_inline bool shader_data_setup_from_restir_history(
    KernelGlobals kg,
    IntegratorState state,
    ccl_private ShaderData *ccl_restrict sd,
    ccl_global const float *ccl_restrict prev_surface_data,
    ccl_global float *ccl_restrict render_buffer,
    ccl_private uint32_t *ccl_restrict path_flag_out)
{
  int i = 0;
  *path_flag_out = (uint32_t)prev_surface_data[i++];
  sd->u = prev_surface_data[i++];
  sd->v = prev_surface_data[i++];
  sd->type = (uint)prev_surface_data[i++];
  sd->object = (int)prev_surface_data[i++];
  sd->prim = (int)prev_surface_data[i++];
  sd->lcg_state = (uint)prev_surface_data[i++];
  /* Previous frame's actual shading time */
  sd->time = prev_surface_data[i];

  // TODO(Tri):
  /* Curve/point-cloud history reconstruction not yet supported (shader_setup_geometry_from_restir())
   * also covers a pixel whose SURFACE_DATA was never finalized 
   * (PATH_RAY_SINGLE_PASS_DONE not set last frame) & is left at stale PRIMITIVE_NONE state. */
  if (!(sd->type & PRIMITIVE_TRIANGLE)) {
    return false;
  }

ccl_debug_printf("\n--- shader_data_setup_from_restir_history() prior to shader_setup_geometry_from_restir() ---\n\n\n");

  shader_setup_geometry_from_restir(kg, sd);

  /* Zero-initialize everything, including RaySelfPrimitives self. */
  Ray ray = {};
  // Ray ray ccl_optional_struct_init;

  const Transform prev_cam_to_world = transform_inverse(kernel_data.cam.motion_pass_pre);
  ray.P = transform_get_column(&prev_cam_to_world, 3);
  ray.D = normalize(sd->P - ray.P);
  ray.tmin = 0.0f;
  ray.tmax = FLT_MAX;
  ray.time = sd->time;
#ifdef __RAY_DIFFERENTIALS__
  ray.dP = 0.0f;
  ray.dD = 0.0f;
#endif

ccl_debug_printf("shader_data_setup_from_restir_history() prior to shader_setup_finish_from_restir()\n");

  shader_setup_finish_from_restir(kg, &ray, sd);

  const PathRayVisibility path_visibility = INTEGRATOR_STATE(state, path, visibility);

ccl_debug_printf("shader_data_setup_from_restir_history() prior to surface_shader_eval()\n");
  surface_shader_eval<KERNEL_FEATURE_NODE_MASK_SURFACE_SHADOW>(
      kg, state, sd, render_buffer, path_visibility, *path_flag_out);

  return true;
}

// TODO(Tri): Mark restir_unpack_neighbor() as ccl_device_noinline to avoid stackoverflow?
ccl_device_inline bool restir_unpack_neighbor(KernelGlobals kg,
                                              const ccl_private SpatialResampling *resampling,
                                              ccl_private SpatialReservoir *current,
                                              ccl_private SpatialReservoir *neighbor,
                                              const int id,
                                              const float3 rand,
                                              ccl_global float *ccl_restrict render_buffer,
                                              const bool read_prev)
{
  /* TODO(weizhen): probably no need to put the current sample anymore for pairwise. */
  /* Always put the current sample in the reservoir. */
  // const float2 rand_index = (id == 0) ? zero_float2() : float3_to_float2(rand) * 2.0f - 1.0f; // !!!: undeclared id float3_to_float2
  const float2 rand_index = (id == 0) ? zero_float2() : float2(rand.x, rand.y) * 2.0f - 1.0f;
  const uint3 pixel_index = resampling->get_neighbor(rand_index);

  if (pixel_index.z == -1) {
    return false;
  }

  neighbor->pixel_index = pixel_index;
  if (integrator_restir_unpack_shader(kg, neighbor, pixel_index.z, render_buffer)) {
    integrator_restir_unpack_reservoir(
        kg, &neighbor->reservoir, pixel_index.z, render_buffer, read_prev);

    return resampling->is_valid_neighbor(&current->sd, &neighbor->sd) &&
           current->is_sss_exit == neighbor->is_sss_exit;
  }

  return false;
}

/* GI overload: also returns the donor's visible point and checks sss_exit point. */
ccl_device_inline bool restir_unpack_neighbor(KernelGlobals kg,
                                              const ccl_private SpatialResampling *resampling,
                                              const ccl_private ShaderData *current_sd,
                                              const uint32_t current_pixel,
                                              ccl_private GlobalReservoir *neighbor,
                                              ccl_private float3 *neighbor_x1,
                                              ccl_private uint32_t *neighbor_pixel,
                                              const int id,
                                              const float3 rand,
                                              ccl_global float *ccl_restrict render_buffer,
                                              const bool read_prev)
{
  /* TODO(weizhen): probably not needed anymore for pairwise. */
  /* Always put the current sample in the reservoir. */
  // const float2 rand_index = (id == 0) ? zero_float2() : float3_to_float2(rand) * 2.0f - 1.0f; // !!!: float3_to_float2
  const float2 rand_index = (id == 0) ? zero_float2() : float2(rand.x, rand.y) * 2.0f - 1.0f;
  /* !!!(weizhen): this is the same neighboring pixel as GI. */
  const uint3 pixel_index = resampling->get_neighbor(rand_index);

  if (pixel_index.z == -1) {
    return false;
  }

  /* An SSS exit point and an ordinary surface point must not exchange samples. */
  const bool current_is_exit = restir_sss_exit_record(kg, current_pixel, render_buffer) != nullptr;
  if ((restir_sss_exit_record(kg, pixel_index.z, render_buffer) != nullptr) != current_is_exit) {
ccl_debug_printf("restir_unpack_neighbor(): rejected exit mismatch: pixel=%u: neighbor=%u\n",
                 current_pixel, pixel_index.z);
    return false;
  }

  ShaderData neighbor_sd;
  if (integrator_restir_unpack_shader(kg, &neighbor_sd, pixel_index.z, render_buffer)) {
    /* The donor's visible point, needed for the Jacobian of reusing its gather_sample. */
    *neighbor_x1 = neighbor_sd.P;
    *neighbor_pixel = pixel_index.z;

    integrator_restir_unpack_reservoir(kg, neighbor, pixel_index.z, render_buffer, read_prev);

    return resampling->is_valid_neighbor(current_sd, &neighbor_sd);
  }

  return false;
}

CCL_NAMESPACE_END