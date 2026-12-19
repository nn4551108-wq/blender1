/* SPDX-FileCopyrightText: 2011-2022 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "kernel/integrator/surface_shader.h"

#include "kernel/camera/camera.h"

#include "kernel/geom/primitive.h"

#include "kernel/film/cryptomatte_passes.h"
#include "kernel/film/write.h"

CCL_NAMESPACE_BEGIN

ccl_device_inline size_t film_write_cryptomatte_pass(ccl_global float *ccl_restrict buffer,
                                                     const size_t depth,
                                                     const float id,
                                                     const float matte_weight)
{
  film_write_cryptomatte_slots(buffer, depth * 2, id, matte_weight);
  return depth * 4;
}

/* primitive_motion_vector() dereferences object/geometry motion-transform
 * arrays that Cycles only uploads when KERNEL_FEATURE_OBJECT_MOTION is
 * requested. Calling it when the feature isn't present reads an unbound
 * array descriptor (width=0, data=nullptr) and aborts. Until temporal-frame
 * reuse requests this feature itself (see below), fail safe: no motion
 * data means no reprojection this pixel, not a crash. */
ccl_device_inline bool restir_has_motion_data(KernelGlobals kg) // !!!: Not sufficient
{
  return (kernel_data.kernel_features & KERNEL_FEATURE_OBJECT_MOTION) != 0;
}

/* Write ReSTIR temporal-reprojection ground truth for this pixel: the raster
 * motion vector toward the previous frame, plus enough surface data (N, depth)
 * to validate that reprojection next frame. */
ccl_device_inline void film_write_restir_reprojection_surface_pass( // !!!: Runs during ordinary shading
    KernelGlobals kg,
    const ccl_private ShaderData *sd,
    ccl_global float *ccl_restrict buffer)
{
  // const float4 motion = primitive_motion_vector(kg, sd); // !!!: Why does it crash in full pipeline path?
  float2 motion = zero_float2();
 if (restir_has_motion_data(kg)) {
    const float4 mv = primitive_motion_vector(kg, sd);
    motion = make_float2(mv.x, mv.y);
  }
  /* else: motion blur owns the device motion table this render (or nothing does).
   * Falls back to identity reprojection. */


  // float2 motion = zero_float2();
  // const float4 mv = primitive_motion_vector(kg, sd);
  // motion = make_float2(mv.x, mv.y);
  
  const float depth = camera_z_depth(kg, sd->P);

  ccl_global float *ptr = buffer + kernel_data.film.pass_restir_reprojection_surface; // !!!

  // TODO(Tri): Don't run per pixel
// ccl_debug_printf(
//     "film_write_restir_reprojection_surface_pass()\n" 
//     "SSS offset=%d reprojection offset=%d surface offset=%d stride=%d\n",
//     kernel_data.film.pass_restir_sss_exit,
//     kernel_data.film.pass_restir_reprojection_surface,
//     kernel_data.film.pass_surface_data,
//     kernel_data.film.pass_stride);

  film_overwrite_pass_float(ptr++, sd->N.x);
  film_overwrite_pass_float(ptr++, sd->N.y);
  film_overwrite_pass_float(ptr++, sd->N.z);
  film_overwrite_pass_float(ptr++, depth);
  film_overwrite_pass_float(ptr++, motion.x);
  film_overwrite_pass_float(ptr++, motion.y);
  film_overwrite_pass_float(ptr,   1.0f); /* is_valid */
}

// MARK: - Subsurface Scattering

// !!!(Tri): See visibility bug, explained in integrator_evaluate_final_samples()
ccl_device_inline void film_write_restir_surface_data(KernelGlobals kg,
                                                      const ccl_private ShaderData *sd,
                                                      const uint32_t path_flag,
                                                      ccl_global float *ccl_restrict buffer)
{
  ccl_global float *ptr = buffer + kernel_data.film.pass_surface_data;
  film_overwrite_pass_float(ptr++, (float)path_flag);
  film_overwrite_pass_float(ptr++, sd->u);
  film_overwrite_pass_float(ptr++, sd->v);
  film_overwrite_pass_float(ptr++, (float)sd->type);
  film_overwrite_pass_float(ptr++, (float)sd->object);
  film_overwrite_pass_float(ptr++, (float)sd->prim);
  film_overwrite_pass_float(ptr++, (float)sd->lcg_state);
  /* Needed to reconstruct shader_setup_object_transforms()'s time 
   * when this pixel is later *re-shaded* as temporal-frame history. */
  film_overwrite_pass_float(ptr++,   sd->time);
  // /* Hit distance is required for curves. */
  // film_overwrite_pass_float(ptr, sd->ray_length);
  /* Curve geometry is rebuilt from a ray, so keep the hit position. */
  film_overwrite_pass_float(ptr++, sd->P.x);
  film_overwrite_pass_float(ptr++, sd->P.y);
  film_overwrite_pass_float(ptr, sd->P.z);

  // !!!(Tri): Ensure Correctness; ReprojectionSurface must describe the SAME hit as SURFACE_DATA.
  if (kernel_data.integrator.use_temporal) {
    film_write_restir_reprojection_surface_pass(kg, sd, buffer);

ccl_debug_printf("film_write_restir_surface_data() AFTER REPROJECTION WRITE sss_marker=%f\n",
    (double)buffer[kernel_data.film.pass_restir_sss_exit]);
  }
}

/* Throughput and volume stack at the primary surface hit, for final evaluation. */
// TODO(Tri): stacks with 4+ entries are not stored (flag stays 0).
ccl_device_inline void film_write_restir_surface_state(KernelGlobals kg,
                                                       ConstIntegratorState state,
                                                       ccl_global float *ccl_restrict buffer)
{
  if (kernel_data.film.pass_restir_sss_exit == PASS_UNUSED) {
    return;
  }

  VolumeStack stack[4];
  int n = 0;
  bool fits = false;

#ifdef __VOLUME__
  if (kernel_data.kernel_features & KERNEL_FEATURE_VOLUME) {
    for (; n < 4; n++) {
      stack[n] = integrator_state_read_volume_stack(state, n);

      if (stack[n].shader == SHADER_NONE) {
        fits = true;
        n++;
        break;
      }
    }
  }
  else
#endif
  {
    stack[0].object = OBJECT_NONE;
    stack[0].shader = SHADER_NONE;
    n = 1;
    fits = true;
  }
  if (!fits) {
    return;
  }

  ccl_global float *base = buffer + kernel_data.film.pass_restir_sss_exit;
  ccl_global float *r = base + 19;

  for (int i = 0; i < 4; i++) {
    const VolumeStack e = (i < n) ? stack[i] : stack[n - 1];
    const uint sh = (uint)e.shader;
    film_overwrite_pass_float(r++, (float)e.object);
    film_overwrite_pass_float(r++, (float)(sh & 0xFFFFu));
    film_overwrite_pass_float(r++, (float)(sh >> 16));
  }

  const float3 T = spectrum_to_rgb(INTEGRATOR_STATE(state, path, throughput));
  film_overwrite_pass_float(base + 32, T.x);
  film_overwrite_pass_float(base + 33, T.y);
  film_overwrite_pass_float(base + 34, T.z);
  film_overwrite_pass_float(base + 31, 1.0f);
}

// TODO(Tri): Remove the exessive printts
/* Persist the SSS exit vertex of a primary-hit path for ReSTIR DI.
 * Layout: (is_exit, backfacing, throughput.rgb, N.xyz).
 * Must be called BEFORE subsurface_shader_data_setup() since it clears the closure flags. */
ccl_device_inline bool film_write_restir_sss_exit(KernelGlobals kg,
                                                  ConstIntegratorState state,
                                                  const ccl_private ShaderData *sd,
                                                  ccl_global float *ccl_restrict render_buffer)
{
  if (!kernel_data.integrator.use_restir ||
      kernel_data.film.pass_restir_sss_exit == PASS_UNUSED)
  {
    return false;
  }

  /* Primary vertex only, and same gating as film_write_data_passes(). */
  const uint32_t path_flag = INTEGRATOR_STATE(state, path, flag);
  if (INTEGRATOR_STATE(state, path, bounce) != 0 ||
      !(path_flag & PATH_RAY_TRANSPARENT_BACKGROUND) ||
      (path_flag & PATH_RAY_SHADOW_CATCHER_PASS))
  {
    return false;
  }

  /* Same normal that subsurface_shader_data_setup() will use for the diffuse closure. */
  float3 N = sd->N;
  if (sd->flag & SD_HAS_BSSRDF_BUMP) {
    N = surface_shader_bssrdf_normal(sd);
  }

  // TODO(Tri): Compress? 
  const float3 T = spectrum_to_rgb(INTEGRATOR_STATE(state, path, throughput));

  ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);
  ccl_global float *ptr = buffer + kernel_data.film.pass_restir_sss_exit;

ccl_debug_printf("film_write_restir_sss_exit() SSS px=%u base=%p sss_off=%d surface_off=%d stride=%d\n",
    INTEGRATOR_STATE(state, path, render_pixel_index),
    (void *)buffer,
    kernel_data.film.pass_restir_sss_exit,
    kernel_data.film.pass_surface_data,
    kernel_data.film.pass_stride);

  film_overwrite_pass_float(ptr++, 1.0f); /* is_exit */

ccl_debug_printf("film_write_restir_sss_exit() SSS WRITE px=%u is_exit wrote=%f readback=%f\n",
    INTEGRATOR_STATE(state, path, render_pixel_index),
    1.0, (double)buffer[kernel_data.film.pass_restir_sss_exit]);

  film_overwrite_pass_float(ptr++, (sd->flag & SD_BACKFACING) ? 1.0f : 0.0f);
  film_overwrite_pass_float(ptr++, T.x);
  film_overwrite_pass_float(ptr++, T.y);
  film_overwrite_pass_float(ptr++, T.z);
  film_overwrite_pass_float(ptr++, N.x);
  film_overwrite_pass_float(ptr++, N.y);
  film_overwrite_pass_float(ptr,   N.z);

// ccl_debug_printf("SSS_EXIT WRITTEN px=%u\n", INTEGRATOR_STATE(state, path, render_pixel_index));

  /* The exit now owns this pixel's DI slot: drop anything the entry may have left. */
  film_overwrite_pass_float(buffer + kernel_data.film.pass_restir_reservoir + 6, 0.0f);

  /* SURFACE_DATA must describe the exit, without the subsurface-internal flags. */
  const uint32_t surface_flag = path_flag & ~(PATH_RAY_SUBSURFACE |
                                              PATH_RAY_SUBSURFACE_DISK |
                                              PATH_RAY_SUBSURFACE_RANDOM_WALK |
                                              PATH_RAY_SUBSURFACE_BACKFACING);
// !!!: this turns is_valid to 1 when use_temporal
  film_write_restir_surface_data(kg, sd, surface_flag, buffer);

// ccl_debug_printf("film_write_restir_sss_exit() AFTER SURFACE DATA px=%u sss_marker=%f\n",
//     INTEGRATOR_STATE(state, path, render_pixel_index),
//     (double)buffer[kernel_data.film.pass_restir_sss_exit]);

  // !!!(Tri): No cross-frame reuse for exit points (they are random per sample).
/* TODO(Tri): Exit-point (sss) resampling needs the exit pdf, which only the disk (Burley)
   method has. Random Walk variants have no tractable pdf, so reuse stops at the visible point. */
  if (kernel_data.integrator.use_temporal) {
    film_overwrite_pass_float(buffer + kernel_data.film.pass_restir_reprojection_surface + 6,
                              0.0f);
  }

// ccl_debug_printf("film_write_restir_sss_exit() px=%u is_exit=%f\n\n",
//     INTEGRATOR_STATE(state, path, render_pixel_index), (double)buffer[kernel_data.film.pass_restir_sss_exit]);

// !!!(Tri): Ortho & persp cams only; other cams keep the global radius (0 as not set).
  /* Twice the largest scatter distance, converted to pixels at the exit point. */
  float search_radius = 0.0f;
  const float max_distance = reduce_max(INTEGRATOR_STATE(state, subsurface, radius));
  if (max_distance > 0.0f && kernel_data.cam.type != CAMERA_PANORAMA) {
    /* Normalize to avoid a scaled camera object making the window too big or too small. */
    const float3 right = normalize(make_float3(kernel_data.cam.cameratoworld.x.x,
                                               kernel_data.cam.cameratoworld.y.x,
                                               kernel_data.cam.cameratoworld.z.x));
    const float3 center = transform_perspective(&kernel_data.cam.worldtoraster, sd->P);
    const float3 offset = transform_perspective(
        &kernel_data.cam.worldtoraster, sd->P + 2.0f * max_distance * right);
    search_radius = len(make_float2(offset.x - center.x, offset.y - center.y));
  }

  film_overwrite_pass_float(buffer + kernel_data.film.pass_restir_sss_exit +
                                RESTIR_SSS_EXIT_SEARCH_RADIUS,
                            search_radius);

  return true;
}

/* Persist the entry point of a primary-hit disk subsurface path (after subsurface_bounce()). */
ccl_device_inline void film_write_restir_sss_entry(KernelGlobals kg,
                                                   ConstIntegratorState state,
                                                   const ccl_private ShaderData *sd,
                                                   ccl_global float *ccl_restrict render_buffer)
{
  if (!kernel_data.integrator.use_restir ||
      kernel_data.film.pass_restir_sss_exit == PASS_UNUSED)
  {
    return;
  }

  /* Primary vertex only, same gating as film_write_restir_sss_exit(). */
  const uint32_t path_flag = INTEGRATOR_STATE(state, path, flag);
  if (INTEGRATOR_STATE(state, path, bounce) != 0 ||
      !(path_flag & PATH_RAY_TRANSPARENT_BACKGROUND) ||
      (path_flag & PATH_RAY_SHADOW_CATCHER_PASS))
  {
    return;
  }

  ccl_global float *record = film_pass_pixel_render_buffer(kg, state, render_buffer) +
                             kernel_data.film.pass_restir_sss_exit;

// TODO(Tri): Research random-walk
  /* Only the disk (Burley) method has an exit density. */
  const bool is_disk = (path_flag & PATH_RAY_SUBSURFACE_DISK) != 0;
  /* Every other primary entry invalidates the record, so a stale one is never read. */
  film_overwrite_pass_float(record + RESTIR_SSS_ENTRY_VALID, is_disk ? 1.0f : 0.0f);
  if (!is_disk) {
    return;
  }

  const float3 normal = INTEGRATOR_STATE(state, subsurface, N);
  const float3 radius = spectrum_to_rgb(INTEGRATOR_STATE(state, subsurface, radius));
  const float3 throughput = spectrum_to_rgb(INTEGRATOR_STATE(state, path, throughput));

  ccl_global float *ptr = record + RESTIR_SSS_ENTRY_POSITION;
  film_overwrite_pass_float(ptr++, sd->P.x);
  film_overwrite_pass_float(ptr++, sd->P.y);
  film_overwrite_pass_float(ptr++, sd->P.z);

  film_overwrite_pass_float(ptr++, normal.x);
  film_overwrite_pass_float(ptr++, normal.y);
  film_overwrite_pass_float(ptr++, normal.z);

  film_overwrite_pass_float(ptr++, radius.x);
  film_overwrite_pass_float(ptr++, radius.y);
  film_overwrite_pass_float(ptr, radius.z);

  ptr = record + RESTIR_SSS_ENTRY_THROUGHPUT;
  film_overwrite_pass_float(ptr++, throughput.x);
  film_overwrite_pass_float(ptr++, throughput.y);
  film_overwrite_pass_float(ptr, throughput.z);
}

ccl_device_inline void film_write_restir_volume_record(KernelGlobals kg,
                                                       ConstIntegratorState state,
                                                       const ccl_private ShaderData *sd,
                                                       const float3 P,
                                                       const float g,
                                                       const Spectrum prefix_throughput,
                                                       const float dt,
                                                       const float t_abs,
                                                       const Spectrum sigma_t,
                                                       const Spectrum sigma_s,
                                                       const float seg_tmin,
                                                       const float seg_tmax,
                                                       ccl_global float *ccl_restrict render_buffer)
{
  ccl_global float *r = film_pass_pixel_render_buffer(kg, state, render_buffer) +
                        kernel_data.film.pass_restir_volume_record;
  const float3 T = spectrum_to_rgb(prefix_throughput);

  film_overwrite_pass_float(r++, 1.0f);
  film_overwrite_pass_float(r++, sd->wi.x);
  film_overwrite_pass_float(r++, sd->wi.y);
  film_overwrite_pass_float(r++, sd->wi.z);
  film_overwrite_pass_float(r++, g);

  film_overwrite_pass_float(r++, P.x);
  film_overwrite_pass_float(r++, P.y);
  film_overwrite_pass_float(r++, P.z);

  film_overwrite_pass_float(r++, T.x);
  film_overwrite_pass_float(r++, T.y);
  film_overwrite_pass_float(r++, T.z);

  for (int i = 0; i < 4; i++) {
    /* Caller guaranteed restir_volume_stack_fits(). Entries after the terminator are padded. */
    VolumeStack e = {OBJECT_NONE, SHADER_NONE};
    if (i == 0 || integrator_state_read_volume_stack(state, i - 1).shader != SHADER_NONE) {
      e = integrator_state_read_volume_stack(state, i);
    }

    const uint sh = (uint)e.shader;

    film_overwrite_pass_float(r++, (float)e.object);
    film_overwrite_pass_float(r++, (float)(sh & 0xFFFFu));
    film_overwrite_pass_float(r++, (float)(sh >> 16));
  }

  film_overwrite_pass_float(r++, (float)sd->object);
  film_overwrite_pass_float(r++, sd->time);
  film_overwrite_pass_float(r++, (float)(INTEGRATOR_STATE(state, path, flag) & ((1u << 24) - 1u)));

  film_overwrite_pass_float(r++, 1.0f);   /* 26: reusable */
  film_overwrite_pass_float(r++, dt);     /* 27 */
  film_overwrite_pass_float(r++, t_abs);  /* 28: distance from camera-ray origin */
  const float3 st = spectrum_to_rgb(sigma_t), ss = spectrum_to_rgb(sigma_s);
  film_overwrite_pass_float(r++, st.x);
  film_overwrite_pass_float(r++, st.y);
  film_overwrite_pass_float(r++, st.z);

  film_overwrite_pass_float(r++, ss.x);
  film_overwrite_pass_float(r++, ss.y);
  film_overwrite_pass_float(r++, ss.z);

  film_overwrite_pass_float(r++, seg_tmin);
  film_overwrite_pass_float(r++, seg_tmax); /* 36 */
}

ccl_device_inline void film_write_data_passes(KernelGlobals kg,
                                              IntegratorState state,
                                              const ccl_private ShaderData *sd,
                                              ccl_global float *ccl_restrict render_buffer)
{
#ifdef __PASSES__
  const uint32_t path_flag = INTEGRATOR_STATE(state, path, flag);

  if (!(path_flag & PATH_RAY_TRANSPARENT_BACKGROUND)) {
    return;
  }

  /* Don't write data passes for paths that were split off for shadow catchers
   * to avoid double-counting. */
  if (path_flag & PATH_RAY_SHADOW_CATCHER_PASS) {
    return;
  }

  const int flag = kernel_data.film.pass_flag;

  if (!(flag & PASS_ANY)) {
    return;
  }

  ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);

  if (!(path_flag & PATH_RAY_SINGLE_PASS_DONE)) { 
    if (INTEGRATOR_STATE(state, path, sample) == 0) {
      if (flag & PASSMASK(DEPTH)) {
        const float depth = camera_z_depth(kg, sd->P);
        film_overwrite_pass_float(buffer + kernel_data.film.pass_depth, depth);
      }
      if (flag & PASSMASK(OBJECT_ID)) {
        const float id = object_pass_id(kg, sd->object);
        film_overwrite_pass_float(buffer + kernel_data.film.pass_object_id, id);
      }
      if (flag & PASSMASK(MATERIAL_ID)) {
        const float id = shader_pass_id(kg, sd);
        film_overwrite_pass_float(buffer + kernel_data.film.pass_material_id, id);
      }
      if (flag & PASSMASK(POSITION)) {
        const float3 position = sd->P;
        film_overwrite_pass_float3(buffer + kernel_data.film.pass_position, position);
      }
    }

    // !!!: SURFACE_DATA gets overwritten on every sample for a pixel until PATH_RAY_SINGLE_PASS_DONE gets set
    /* Store first-hit receiver data for later ReSTIR surface reconstruction. */
    if (flag & PASSMASK(SURFACE_DATA)) {
      /* restir_path_diverted is set after an indirect volume scatter or a non-primary SSS exit,
       * or a singular or transmissive scatter.
       * so this hit is not the pixel's primary surface and must not overwrite its data. */
      if (!INTEGRATOR_STATE(state, path, restir_path_diverted)) {
        /* Persist what the surface needs to be shaded later: its geometry... */
        film_write_restir_surface_data(kg, sd, path_flag, buffer);
        /* ...and the throughput and volume stack that final evaluation can't recompute. */
        film_write_restir_surface_state(kg, state, buffer);
      }
    }

    if (!(sd->flag & (SD_TRANSPARENT | SD_RAY_PORTAL)) ||
        kernel_data.film.pass_alpha_threshold == 0.0f ||
        average(surface_shader_alpha(sd)) >= kernel_data.film.pass_alpha_threshold)
    {
      if (flag & PASSMASK(NORMAL)) {
        const float3 normal = surface_shader_average_normal(sd);
        film_write_pass_float3(buffer + kernel_data.film.pass_normal, normal);
      }
      if (flag & PASSMASK(ROUGHNESS)) {
        const float roughness = surface_shader_average_roughness(sd);
        film_write_pass_float(buffer + kernel_data.film.pass_roughness, roughness);
      }
      if (flag & PASSMASK(UV)) {
        const float3 uv = primitive_uv(kg, sd);
        film_write_pass_float3(buffer + kernel_data.film.pass_uv, uv);
      }
      if (flag & PASSMASK(MOTION)) {
// !!!: For temporal, we need the motion vector corresponding to the current frame's pixel and then use the prev-frame render-buffer/history slot.
        const float4 speed = primitive_motion_vector(kg, sd); // !!!: written as part of current render sample
        film_write_pass_float4(buffer + kernel_data.film.pass_motion, speed);
        film_write_pass_float(buffer + kernel_data.film.pass_motion_weight, 1.0f);
      }

      INTEGRATOR_STATE_WRITE(state, path, flag) |= PATH_RAY_SINGLE_PASS_DONE;
    }
  }

  if (kernel_data.film.cryptomatte_passes) {
    const Spectrum throughput = INTEGRATOR_STATE(state, path, throughput);
    const float matte_weight = average(throughput) *
                               (1.0f - average(surface_shader_transparency(sd)));
    if (matte_weight > 0.0f) {
      ccl_global float *cryptomatte_buffer = buffer + kernel_data.film.pass_cryptomatte;
      if (kernel_data.film.cryptomatte_passes & CRYPT_OBJECT) {
        const float id = object_cryptomatte_id(kg, sd->object);
        cryptomatte_buffer += film_write_cryptomatte_pass(
            cryptomatte_buffer, kernel_data.film.cryptomatte_depth, id, matte_weight);
      }
      if (kernel_data.film.cryptomatte_passes & CRYPT_MATERIAL) {
        const float id = kernel_data_fetch(shaders, (sd->shader & SHADER_MASK)).cryptomatte_id;
        cryptomatte_buffer += film_write_cryptomatte_pass(
            cryptomatte_buffer, kernel_data.film.cryptomatte_depth, id, matte_weight);
      }
      if (kernel_data.film.cryptomatte_passes & CRYPT_ASSET) {
        const float id = object_cryptomatte_asset_id(kg, sd->object);
        cryptomatte_buffer += film_write_cryptomatte_pass(
            cryptomatte_buffer, kernel_data.film.cryptomatte_depth, id, matte_weight);
      }
    }
  }

  if (flag & PASSMASK(DIFFUSE_COLOR)) {
    const Spectrum throughput = INTEGRATOR_STATE(state, path, throughput);
    film_write_pass_spectrum(buffer + kernel_data.film.pass_diffuse_color,
                             surface_shader_diffuse(kg, sd) * throughput);
  }
  if (flag & PASSMASK(GLOSSY_COLOR)) {
    const Spectrum throughput = INTEGRATOR_STATE(state, path, throughput);
    film_write_pass_spectrum(buffer + kernel_data.film.pass_glossy_color,
                             surface_shader_glossy(kg, sd) * throughput);
  }
  if (flag & PASSMASK(TRANSMISSION_COLOR)) {
    const Spectrum throughput = INTEGRATOR_STATE(state, path, throughput);
    film_write_pass_spectrum(buffer + kernel_data.film.pass_transmission_color,
                             surface_shader_transmission(kg, sd) * throughput);
  }
  if (flag & PASSMASK(MIST)) {
    /* Bring depth into 0..1 range. */
    const float mist_start = kernel_data.film.mist_start;
    const float mist_inv_depth = kernel_data.film.mist_inv_depth;

    const float depth = camera_distance(kg, sd->P);
    float mist = saturatef((depth - mist_start) * mist_inv_depth);

    /* Falloff */
    const float mist_falloff = kernel_data.film.mist_falloff;

    if (mist_falloff == 1.0f) {
      ;
    }
    else if (mist_falloff == 2.0f) {
      mist = mist * mist;
    }
    else if (mist_falloff == 0.5f) {
      mist = sqrtf(mist);
    }
    else {
      mist = powf(mist, mist_falloff);
    }

    /* Modulate by transparency */
    const Spectrum throughput = INTEGRATOR_STATE(state, path, throughput);
    const Spectrum alpha = surface_shader_alpha(sd);
    const float mist_output = (1.0f - mist) * average(throughput * alpha);

    /* Note that the final value in the render buffer we want is 1 - mist_output,
     * to avoid having to tracking this in the Integrator state we do the negation
     * after rendering. */
    film_write_pass_float(buffer + kernel_data.film.pass_mist, mist_output);
  }
#endif
}

ccl_device_inline void film_write_data_passes_background(
    KernelGlobals kg, IntegratorState state, ccl_global float *ccl_restrict render_buffer)
{
#ifdef __PASSES__
  const uint32_t path_flag = INTEGRATOR_STATE(state, path, flag);

  if (!(path_flag & PATH_RAY_TRANSPARENT_BACKGROUND)) {
    return;
  }

  /* Don't write data passes for paths that were split off for shadow catchers
   * to avoid double-counting. */
  if (path_flag & PATH_RAY_SHADOW_CATCHER_PASS) {
    return;
  }

  const int flag = kernel_data.film.pass_flag;

  if (!(flag & PASS_ANY)) {
    return;
  }

  if (!(path_flag & PATH_RAY_SINGLE_PASS_DONE)) {
    ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);

    if (INTEGRATOR_STATE(state, path, sample) == 0) {
      if (flag & PASSMASK(DEPTH)) {
        film_overwrite_pass_float(buffer + kernel_data.film.pass_depth, 0.0f);
      }
      if (flag & PASSMASK(OBJECT_ID)) {
        film_overwrite_pass_float(buffer + kernel_data.film.pass_object_id, 0.0f);
      }
      if (flag & PASSMASK(MATERIAL_ID)) {
        film_overwrite_pass_float(buffer + kernel_data.film.pass_material_id, 0.0f);
      }
      if (flag & PASSMASK(POSITION)) {
        film_overwrite_pass_float3(buffer + kernel_data.film.pass_position, zero_float3());
      }
    }

    if (flag & PASSMASK(MOTION)) {
      const float4 speed = camera_motion_vector_direction(kg, INTEGRATOR_STATE(state, ray, D));
      film_write_pass_float4(buffer + kernel_data.film.pass_motion, speed);
      film_write_pass_float(buffer + kernel_data.film.pass_motion_weight, 1.0f);
    }
  }
#endif
}

CCL_NAMESPACE_END
