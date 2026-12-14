/* SPDX-FileCopyrightText: 2011-2026 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "kernel/integrator/reservoir.h"
#include "kernel/integrator/state.h"
#include "kernel/integrator/restir_volume.h"
#include "kernel/integrator/shade_volume.h"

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

// TODO(Tri): Move to restir_volume
/* TODO(Tri): Talbot MIS (Fast Volume Rendering, Lin et al. 2021) is not ported; only the
   pairwise variant is used. */ 
/* TODO(Tri): Reuse is limited to homogeneous, distance-sampled volumes. Equiangular/MIS &
   heterogeneous volumes use the legacy path... */
ccl_device bool integrator_final_volume(KernelGlobals kg, IntegratorState state,
                                        ccl_global float *ccl_restrict render_buffer,
                                        const ccl_global float *r)
{
  const uint32_t px = INTEGRATOR_STATE(state, path, render_pixel_index);
  const bool read_prev = INTEGRATOR_STATE(state, path, spatial_iteration) % 2;

// ccl_debug_printf("VOLFINAL px=%u start\n", px);

  Reservoir stored;
  reservoir_init(kg, &stored);
  float t_sel = 0.0f;
  if (!restir_volume_unpack(kg, &stored, &t_sel, px, render_buffer, read_prev)) {
    // ccl_debug_printf("VOLFINAL px=%u fail=unpack\n", px);
    return false;
  }

// VolumeFinal
// if ((px % 61) == 0) {
//   ccl_debug_printf("integrator_final_volume() VF px=%u read_prev=%d t_sel=%f t_rec=%f seg=[%f,%f]\n",
//       px, (int)read_prev, (double)t_sel, (double)r[28], (double)r[35], (double)r[36]);
// }

  /* Persist the final selected reservoir. */
  if (kernel_data.film.pass_restir_volume_history != PASS_UNUSED) {
    const ccl_global float *src = pixel_render_buffer(kg, px, render_buffer) +
                                  (read_prev ? kernel_data.film.pass_restir_volume_previous_reservoir :
                                               kernel_data.film.pass_restir_volume_reservoir);
    ccl_global float *dst = pixel_render_buffer(kg, px, render_buffer) +
                            kernel_data.film.pass_restir_volume_history;

    for (int k = 0; k < RESTIR_VOLUME_RESERVOIR_STRIDE; k++) {
      // !!!: Not clearing the pass in film_clear_pass_reservoir() for it to survive across samples
      film_overwrite_pass_float(dst + k, src[k]);
    }
  }

// !!!(Tri):
  /* The selected sample may come from a neighbour. it must lie in this pixel's segment. */
  if (t_sel < r[35] || t_sel > r[36]) {
    return false;
  }

  const float3 wi = make_float3(r[1], r[2], r[3]);
  /* Record P is at t_abs along the camera ray. move it to the selected distance. */
  const float3 P = make_float3(r[5], r[6], r[7]) + wi * r[28] - wi * t_sel;
  const Spectrum direct_T = rgb_to_spectrum(make_float3(r[8], r[9], r[10]));

  const int object = (int)r[23];
  const float time = r[24];
  const uint32_t path_flag = (uint32_t)r[25];
  const Spectrum sigma_t = rgb_to_spectrum(make_float3(r[29], r[30], r[31]));
  const Spectrum sigma_s = rgb_to_spectrum(make_float3(r[32], r[33], r[34]));

  /* Restore the volume stack for the shadow ray to see the same volumes. */
  for (int i = 0; i < 4 && i < (int)kernel_data.volume_stack_size; i++) {
    VolumeStack e;
    e.object = (int)r[11 + 3 * i];
    e.shader = (int)((uint)r[12 + 3 * i] | ((uint)r[13 + 3 * i] << 16));
    integrator_state_write_volume_stack(state, i, e);

    if (e.shader == SHADER_NONE) {
      break;
    }
  }
  INTEGRATOR_STATE_WRITE(state, path, visibility) = PATH_RAY_VISIBILITY_CAMERA;

  ShaderData sd = {};
  Ray ray = {};
  ray.P = P;
  ray.D = -wi;
  ray.tmin = 0.0f;
  ray.tmax = FLT_MAX;
  ray.time = time;
  shader_setup_from_volume(&sd, &ray, object);

  ShaderVolumePhases phases;
  phases.num_closure = 1;
  phases.closure[0].weight = one_spectrum();
  phases.closure[0].type = CLOSURE_VOLUME_HENYEY_GREENSTEIN_ID;
  phases.closure[0].sample_weight = 1.0f;
  phases.closure[0].param[0] = r[4];
  phases.closure[0].param[1] = phases.closure[0].param[2] = 0.0f;

  if (!light_sample_from_reference(kg, &stored.reference, P, zero_float3(), time,
                                   SD_BSDF_HAS_TRANSMISSION, path_flag, &stored.light))
  {
    // ccl_debug_printf("VOLFINAL px=%u fail=lightref\n", px);
    return false;
  }

  /* use_visibility=false since legacy shadow path applies occlusion and transmittance. */
  volume_radiance_eval(
      kg, state, &sd, &phases, &stored.light, &stored.radiance, &stored.reference, P, sigma_t, false);
  /* Target = sigma_s * T(t_sel - tmin) * phase * L * G. The distance pdf is in the stored W. */
  bsdf_eval_mul(&stored.radiance, sigma_s * volume_color_transmittance(sigma_t, t_sel - r[35]));

  Reservoir out;
  reservoir_init(kg, &out);
  reservoir_add_reservoir(&out, stored, 0.0f); /* weight = stored W */
  if (!reservoir_finalize(&out)) {
    // ccl_debug_printf("VOLFINAL px=%u fail=finalize\n", px);
    return false;
  }

  bsdf_eval_mul(&out.radiance, out.total_weight);

  integrate_volume_create_shadow_path(kg, state, &sd, P, out.light, out.radiance, direct_T, true
#  if defined(__PATH_GUIDING__)
                                      , zero_spectrum()
#  endif
  );

// ccl_debug_printf("VOLFINAL px=%u succeeded!\n\n", px);
  return true;
}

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

// MARK: - 

/* Reconstruct the minimal ShaderData state required to rebuild the
 * complete surface using shader_setup_from_restir().
 *
 * Fields such as P, N, Ng, shader IDs, object flags and differential
 * geometry are intentionally regenerated from (object, prim, u, v)
 * rather than stored in the render buffer in `shader_setup_from_restir()`.
 */
/* TODO(weizhen): better to pack in another pass. */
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
  sd->time = buffer[i];
  /* Not necessary to read prevoius frame's time at index 7. */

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

/* GI overload: also returns the donor's visible point. */
ccl_device_inline bool restir_unpack_neighbor(KernelGlobals kg,
                                              const ccl_private SpatialResampling *resampling,
                                              const ccl_private ShaderData *current_sd,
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

  ShaderData neighbor_sd;
  if (integrator_restir_unpack_shader(kg, &neighbor_sd, pixel_index.z, render_buffer)) {
    /* The donor's visible point, needed for the Jacobian of reusing its gather_sample. */
    *neighbor_x1 = neighbor_sd.P;
    *neighbor_pixel = pixel_index.z;

    integrator_restir_unpack_reservoir(kg, neighbor, pixel_index.z, render_buffer, read_prev);

    // TODO(Tri): is_sss_exit in GI as well?
    return resampling->is_valid_neighbor(current_sd, &neighbor_sd);
  }

  return false;
}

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

// MARK: - GI Helpers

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

ccl_debug_printf(
    "streaming_di_samples(): pixel=%u: valid_neighbors=%d: canonical_M=%d: "
    "canonical_mis_weight=%f: out_M=%d: out_weight=%f: finalized=%d\n",
    INTEGRATOR_STATE(state, path, render_pixel_index),
    valid_neighbors,
    canonical.M,
    (double)canonical_mis_weight,
    current->reservoir.M,
    (double)current->reservoir.total_weight,
    (int)finalized);

  return finalized;
}

// !!!(Tri): Fails in GI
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
  bool history_selected = false;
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
      kg->restir_prev_surface_data == nullptr)
  {
    return;
  }

  const uint32_t render_pixel_index = INTEGRATOR_STATE(state, path, render_pixel_index);

  /* Where was this pixel's surface in the previous frame? */
  ccl_global const float *reprojection_buffer =
      pixel_render_buffer(kg, render_pixel_index, render_buffer) +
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
  if (!integrator_restir_unpack_shader(kg, &receiver, render_pixel_index, render_buffer)) {
    return;
  }
  shader_data_setup_from_restir(kg, state, &receiver, render_buffer);

  /* Canonical: this sample's own candidates. It may hold no light but still counts its M. */
  GlobalReservoir canonical;
  global_reservoir_init(kg, &canonical);
  const bool canonical_ok = integrator_restir_unpack_reservoir(
      kg, &canonical, render_pixel_index, render_buffer, false);

  /* Contribution weight W of the history, from the target it was selected with. Its M is capped
   * after that, so the cap only changes how much the history counts. */
  if (!global_reservoir_finalize(&history)) {
    return;
  }

// TODO(Tri): GI borrows DI's Frames Limit here. Port the reSTIRGITemporalMaxSamples
  history.M = min(history.M,
                  (int)((float)max(canonical.M, 1) *
                        kernel_data.integrator.restir_temporal_frame_count));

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
      &merged, canonical, 0.0f, canonical_target, 1.0f, canonical_mis);

  RNGState rng_state;
  path_state_rng_load(state, &rng_state);
  // const float rand = path_state_rng_1D(kg, &rng_state, PRNG_TEMPORAL_GI); // ???: Use value 15 for PRNG_TEMPORAL_GI instead of branched below?
  const float rand = path_branched_rng_1D(kg, &rng_state, 2, 3, PRNG_TEMPORAL_DI); /* Identical for both DI & GI. */

  global_reservoir_add_reservoir(&merged, history, rand, history_target, jacobian, history_mis);

  /* Normalization. */
  if (kernel_data.integrator.restir_pairwise) {
    /* The MIS weights already normalize the sum, so cancel finalize's division by M. */
    merged.total_weight *= (float)max(merged.M, 1);
  }

if (merged.total_weight > 0) {
ccl_debug_printf(
    "integrator_restir_temporal_gi(): pixel=%u: history_M=%d: history_age=%d: jacobian=%f: \n"
    "history_target=%f: canonical_target=%f: merged_weight=%f: merged_M=%d: merged_age=%d\n"
    "history_mis=%f: canonical_mis=%f \n\n",
    render_pixel_index,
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
  if (!kernel_data.integrator.use_temporal) {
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

  const uint32_t render_pixel_index = INTEGRATOR_STATE(state, path, render_pixel_index);

// !!!: DEBUG ONLY
//   if (render_pixel_index == 0 && kg->restir_prev_volume_record != nullptr) {
//     const int w = tile->max_x - tile->min_x + 1;
//     const int h = tile->max_y - tile->min_y + 1;
//     int valid = 0;

//     for (int i = 0; i < w * h; i++) {
//       valid += (kg->restir_prev_volume_record[i * RESTIR_VOLUME_RECORD_STRIDE] > 0.0f);
//     }
// ccl_debug_printf("integrator_restir_temporal() TV history at frame start: %d of %d pixels valid\n",
//     valid, w * h); // Matches the save_restir_temporal_history()'s TV save count
//   }

  if (!integrator_restir_unpack_shader(kg, &current, render_pixel_index, render_buffer)) {
    integrator_path_terminate(kg, state, render_buffer, DEVICE_KERNEL_INTEGRATOR_RESTIR_TEMPORAL);
    return false;
  }

// // if (SURFACE_DATA.type != 0) {
// ccl_debug_printf("integrator_restir_temporal() px=%u sss=%d vol=%d off_sss=%d stride=%d\n", render_pixel_index,
//   (int)(restir_sss_exit_record(kg, render_pixel_index, render_buffer) != nullptr),
//   (int)(restir_volume_record(kg, render_pixel_index, render_buffer) != nullptr),
//   kernel_data.film.pass_restir_sss_exit, kernel_data.film.pass_stride);
// // }

  shader_data_setup_from_restir(kg, state, &current, render_buffer); // sss_record

  RNGState rng_state;
  path_state_rng_load(state, &rng_state);

  const bool visibility = kernel_data.integrator.restir_unbiased; //

  // !!!: Sets current->reservoir.M
  current.reservoir = restir_unpack_canonical_reservoir(kg, state, &current, render_buffer, false);

// !!!: DEBUG ONLY
const bool dbg_sss = restir_sss_exit_record(kg, render_pixel_index, render_buffer) != nullptr;
if (dbg_sss) {
  ccl_debug_printf("integrator_restir_temporal() pre px=%u W=%f L=%f M=%d\n", render_pixel_index,
      (double)current.reservoir.total_weight, (double)current.reservoir.luminance,
      current.reservoir.M);
} else {
  ccl_debug_printf("integrator_restir_temporal() NULLPTR restir_sss_exit_record() px=%u\n",
      render_pixel_index);
}

  const bool use_temporal = kernel_data.integrator.use_temporal;

  if (use_temporal) {
    TemporalReprojection reprojection(tile);
    streaming_temporal_resample(kg, state, &reprojection, &current, &rng_state, visibility,
                                render_buffer, use_temporal, x, y, scheduled_sample);
  }

  // !!!(Tri): Necessary here?
  const bool finalize_ok = reservoir_finalize(&current.reservoir);

if (dbg_sss) {
  ccl_debug_printf("integrator_restir_temporal() post px=%u ok=%d W=%f L=%f M=%d\n", render_pixel_index,
      (int)finalize_ok, (double)current.reservoir.total_weight,
      (double)current.reservoir.luminance, current.reservoir.M);
}

ccl_debug_printf("POST-FINALIZE: ok=%d W=%f L=%f\n",
    (int)finalize_ok, (double)current.reservoir.total_weight, (double)current.reservoir.luminance);

  if (finalize_ok) {
    film_write_pass_reservoir(kg, state, &current.reservoir, render_buffer, /*write_prev=*/false);
  }

  const bool use_spatial = kernel_data.integrator.use_spatial_resampling &&
                           kernel_data.integrator.restir_spatial_radius > 0 &&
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
    INTEGRATOR_STATE_WRITE(state, path, throughput) = rgb_to_spectrum(
        make_float3(rec[2], rec[3], rec[4]));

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

  int support = min(canonical_M, RESTIR_GI_SPATIAL_M_CAP);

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

    if (!restir_unpack_neighbor(kg,
                                resampling,
                                receiver_sd,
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
      support += min(neighbor.M, RESTIR_GI_SPATIAL_M_CAP);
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
  const float canonical_count = (float)max(min(canonical.M, RESTIR_GI_SPATIAL_M_CAP), 1);
  const float neighbor_domains = (float)max(samples - 1, 1);

  int valid_neighbors = 0;
  float canonical_mis = 1.0f;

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
    if (!restir_unpack_neighbor(kg, resampling, &receiver->sd, &neighbor, &neighbor_x1,
                                &neighbor_pixel, i, float4_to_float3(rand), render_buffer,
                                read_prev))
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

    const float neighbor_count = (float)min(neighbor.M, RESTIR_GI_SPATIAL_M_CAP);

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
        reservoir, neighbor, rand.w, neighbor_target, jacobian, neighbor_mis);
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

// !!!: still compares only object/type, so exit and non-exit pixels can mix
/* GI/PT spatial neighbor-combine step.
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
    /* Sample-count weighting. The canonical is merged first and always wins the first slot. */
    global_reservoir_add_reservoir(reservoir, canonical, 0.0f, canonical_target);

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

      const bool is_unpacked = restir_unpack_neighbor(kg, resampling, &receiver.sd, &neighbor,
                                                      &neighbor_x1, &neighbor_pixel, i,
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
      const float target = restir_gi_target(
          kg, state, &receiver.sd, &neighbor, neighbor.x2_P, neighbor.radiance, visibility);

ccl_debug_printf(
    "streaming_pt_samples() GI: pixel=%u: neighbor=%d: jacobian=%f: neighbor_M=%d: "
    "neighbor_W=%f: x2_N=(%f, %f, %f)\n",
    render_pixel_index, i, (double)jacobian, neighbor.M, (double)neighbor.total_weight,
    (double)restir_unpack_normal(neighbor.x2_N).x,
    (double)restir_unpack_normal(neighbor.x2_N).y,
    (double)restir_unpack_normal(neighbor.x2_N).z);

      global_reservoir_add_reservoir(reservoir, neighbor, rand_pick, target, jacobian); // RIS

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
  const SpatialResampling sr_v(tile, kernel_data.integrator.restir_spatial_radius);

  if (kernel_data.integrator.restir_volume_talbot) {
    streaming_volume_samples_talbot(kg, state, &sr_v, &rng_v,
                                    kernel_data.integrator.restir_spatial_neighbors + 1, render_buffer);
  }
  else {
    streaming_volume_samples(kg, state, &sr_v, &rng_v,
                             kernel_data.integrator.restir_spatial_neighbors + 1, render_buffer);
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

  const int radius = kernel_data.integrator.restir_spatial_radius;
  SpatialResampling spatial_resampling(tile, radius);

  const bool visibility = kernel_data.integrator.restir_unbiased; // !!!: power heuristics 

  // TODO(Tri): M is only incremented with spatial_iteration?

  if (restir_di_enabled(kg)) {
    /* Uniformly sample neighboring reservoirs within a radius. There is probability to pick the same
     * reservoir twice, but the chance should be low if the radius is big enough and low descrepancy
     * samples are used. */
    if (kernel_data.integrator.restir_pairwise) {
      streaming_di_samples(
          kg, state, &spatial_resampling, &current, &rng_state, samples, visibility, render_buffer);
    }
    else {
      streaming_di_samples_balance(
          kg, state, &spatial_resampling, &current, &rng_state, samples, visibility, render_buffer);
    }
  }

  GlobalReservoir current_pt;
  global_reservoir_init(kg, &current_pt);

  /* GI spatial dispatch. */
  if (restir_gi_enabled(kg)) {
    streaming_pt_samples(
        kg, state, &spatial_resampling, &current_pt, &rng_state, samples, render_buffer);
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