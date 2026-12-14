/* SPDX-FileCopyrightText: 2026 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "kernel/integrator/reservoir.h"
#include "kernel/integrator/state.h"
#include "kernel/integrator/shade_volume.h"

CCL_NAMESPACE_BEGIN

/* Per-pixel volume scatter record (is_volume [8]). */
ccl_device_inline const ccl_global float *restir_volume_record(
    KernelGlobals kg, const uint32_t px, ccl_global float *ccl_restrict rb)
{
  if (kernel_data.film.pass_restir_volume_record == PASS_UNUSED) {
    return nullptr;
  }

  const ccl_global float *rec = pixel_render_buffer(kg, px, rb) +
                                kernel_data.film.pass_restir_volume_record;

  return (rec[0] > 0.0f) ? rec : nullptr;
}

/* Project a world point with the previous frame's camera. Raster coordinates are in the
 * same space as the motion vectors used by surface temporal reuse. */
ccl_device_inline bool restir_volume_project_prev(
    KernelGlobals kg, const float3 P, ccl_private float2 *raster)
{
  if (kernel_data.cam.type == CAMERA_PANORAMA || kernel_data.cam.type == CAMERA_CUSTOM) {
    return false;
  }

  /* Behind the previous camera: no valid projection. */
  const Transform to_prev_camera = kernel_data.cam.motion_pass_pre;
  if (transform_point(&to_prev_camera, P).z <= 0.0f) {
    return false;
  }

  const ProjectionTransform projection = kernel_data.cam.motion_pass_perspective_pre;
  const float3 r = transform_perspective(&projection, P);
  *raster = make_float2(r.x, r.y);

ccl_debug_printf("restir_volume_project_prev() returned %d\n", isfinite(r.x) && isfinite(r.y));
  return isfinite(r.x) && isfinite(r.y);
}

// MARK: - 

ccl_device_inline bool restir_volume_compatible(const ccl_global float *a, const ccl_global float *b)
{
  if (b[26] < 0.5f || fabsf(a[4] - b[4]) > 1e-4f) {
    return false;
  }

  for (int k = 11; k < 23; k++) {
    if (a[k] != b[k]) {
      return false;
    }
  }
  for (int k = 29; k < 35; k++) {
    if (fabsf(a[k] - b[k]) > 1e-4f * fmaxf(fabsf(a[k]), 1.0f)) {
      return false;
    }
  }

  return true;
}

ccl_device_inline ShaderVolumePhases restir_volume_phases(const float g)
{
  ShaderVolumePhases ph;
  ph.num_closure = 1;
  ph.closure[0].weight = one_spectrum();
  ph.closure[0].type = CLOSURE_VOLUME_HENYEY_GREENSTEIN_ID;
  ph.closure[0].sample_weight = 1.0f;
  ph.closure[0].param[0] = g;
  ph.closure[0].param[1] = ph.closure[0].param[2] = 0.0f;
  return ph;
}

/* Target (luminance) of the sample (ref, t_sample) as seen from the pixel owning record rc.
 * Rebuilds the light and radiance for that pixel. Returns 0 outside its volume segment. */
ccl_device_noinline /* noinline to avoid stack overflow. */
float restir_volume_eval_at(KernelGlobals kg,
                            IntegratorState state,
                            const ccl_global float *rc,
                            const ccl_private LightSampleReference *ref,
                            const float t_sample,
                            ccl_private LightSample *ls,
                            ccl_private BsdfEval *radiance,
                            const bool use_visibility)
{
  bsdf_eval_init(radiance, zero_spectrum());
  if (rc[26] < 0.5f || t_sample < rc[35] || t_sample > rc[36]) { return 0.0f; }

  const float3 wi = make_float3(rc[1], rc[2], rc[3]);
  const float3 D = -wi;
  const float3 P = make_float3(rc[5], rc[6], rc[7]) + wi * rc[28] + D * t_sample;
  const float time = rc[24];

  ShaderData sd = {};
  Ray ray = {};
  ray.P = P; ray.D = D; ray.tmin = 0.0f; ray.tmax = FLT_MAX; ray.time = time;
  shader_setup_from_volume(&sd, &ray, (int)rc[23]);

  ShaderVolumePhases ph = restir_volume_phases(rc[4]);
  if (!light_sample_from_reference(kg, ref, P, zero_float3(), time, SD_BSDF_HAS_TRANSMISSION,
                                   (uint32_t)rc[25], ls))
  {
    return 0.0f;
  }

  const Spectrum sigma_t = rgb_to_spectrum(make_float3(rc[29], rc[30], rc[31]));
  const Spectrum sigma_s = rgb_to_spectrum(make_float3(rc[32], rc[33], rc[34]));

  const bool vis = use_visibility && kernel_data.integrator.restir_volume_visibility;
  volume_radiance_eval(kg, state, &sd, &ph, ls, radiance, ref, P, sigma_t, vis);
  bsdf_eval_mul(radiance, sigma_s * volume_color_transmittance(sigma_t, t_sample - rc[35]));

  return compute_luminance(kg, *radiance);
}

/* The canonical sample's stored luminance was evaluated with visibility at creation. The final
 * fold skips the rays, so rescale the radiance to agree with the stored luminance. The shadow
 * path in the final stage applies visibility again. */
ccl_device_inline void restir_volume_match_stored_luminance(KernelGlobals kg,
                                                            ccl_private BsdfEval *radiance,
                                                            const float stored_luminance)
{
  /* Use the same luminance expression as the return value of restir_volume_eval_at(). */
  const float current = compute_luminance(kg, *radiance);
  if (current > 0.0f && stored_luminance > 0.0f) {
    bsdf_eval_mul(radiance, stored_luminance / current);
  }
}

ccl_device_inline bool restir_volume_unpack(KernelGlobals kg, ccl_private Reservoir *res,
                                            ccl_private float *t_sample, const uint32_t px,
                                            ccl_global float *rb, const bool read_prev)
{
  const ccl_global float *p = pixel_render_buffer(kg, px, rb) +
      (read_prev ? kernel_data.film.pass_restir_volume_previous_reservoir :
                   kernel_data.film.pass_restir_volume_reservoir);

  *t_sample = p[9];
  return restir_unpack_reservoir(kg, res, p);
}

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

// MARK: - Resample

ccl_device void streaming_volume_samples(KernelGlobals kg,
                                         IntegratorState state,
                                         const ccl_private SpatialResampling *resampling,
                                         const ccl_private RNGState *rng_state,
                                         const int samples,
                                         ccl_global float *ccl_restrict render_buffer)
{
  const uint32_t px = INTEGRATOR_STATE(state, path, render_pixel_index);
  const int iter = INTEGRATOR_STATE(state, path, spatial_iteration);
  const bool read_prev = iter % 2;
  const ccl_global float *rc = restir_volume_record(kg, px, render_buffer);

  // const bool debug = (px % 61) == 0; // DEBUG ONLY

  Reservoir canonical;
  reservoir_init(kg, &canonical);
  float t_c = 0.0f;
  const bool canonical_ok = restir_volume_unpack(kg, &canonical, &t_c, px, render_buffer, read_prev);

// VolumeSpatial
// if (debug) {
//   ccl_debug_printf("streaming_volume_samples() VS px=%u iter=%d read_prev=%d samples=%d canon_ok=%d t_c=%f W=%f L=%f seg=[%f,%f]\n",
//       px, iter, (int)read_prev, samples, (int)canonical_ok, (double)t_c,
//       (double)canonical.total_weight, (double)canonical.luminance,
//       (double)rc[35], (double)rc[36]);
// }
  
  Reservoir out;
  reservoir_init(kg, &out);
  float t_sel = t_c;
  float canonical_mis_weight = 1.0f;
  int valid_neighbors = 1;
  const int neighbors = samples - 1;

  for (int i = 1; i < samples; i++) {
    const float3 rand = path_branched_rng_3D(kg, rng_state, iter * samples + i,
        kernel_data.integrator.restir_spatial_iterations * samples, PRNG_SPATIAL_RESAMPLING);
    const uint3 npx = resampling->get_neighbor(float2(rand.x, rand.y) * 2.0f - 1.0f);
    if (npx.z == (uint)-1) {
      // if (debug) ccl_debug_printf("streaming_volume_samples() VS px=%u n=%d REJECT oob\n", px, i);
      continue;
    }

    const ccl_global float *rn = restir_volume_record(kg, npx.z, render_buffer);
    if (!rn || !restir_volume_compatible(rc, rn)) {
      // if (debug) ccl_debug_printf("streaming_volume_samples() VS px=%u n=%d REJECT norecord npx=%u\n", px, i, npx.z);
      continue;
    }

    Reservoir nb;
    reservoir_init(kg, &nb);
    float t_n = 0.0f;
    const bool nb_ok = restir_volume_unpack(kg, &nb, &t_n, npx.z, render_buffer, read_prev);
    valid_neighbors++;

    if (canonical_ok) {
      LightSample ls; BsdfEval rad;
      const float c_at_n = restir_volume_eval_at(
          kg, state, rn, &canonical.reference, t_c, &ls, &rad, true); // true
      canonical_mis_weight += 1.0f - reservoir_pairwise_mis_weight(
          c_at_n, canonical.luminance, (float)nb.M, (float)canonical.M);
    }
    if (!nb_ok) {
      continue;
    }

    /* Only the light is needed here (Jacobian). */
    restir_volume_eval_at(kg, state, rn, &nb.reference, t_n, &nb.light, &nb.radiance, false);
    const bool copy_direction = sample_copy_direction(kg, nb);
    if (copy_direction) {
      nb.total_weight *= nb.light.jacobian_area_to_solid_angle();
    }

    const float n_at_c = restir_volume_eval_at(
        kg, state, rc, &nb.reference, t_n, &nb.light, &nb.radiance, true); // true

    if (copy_direction) {
      nb.total_weight *= nb.light.jacobian_solid_angle_to_area();
    }
    nb.total_weight *= reservoir_pairwise_mis_weight(
        nb.luminance, n_at_c, (float)nb.M * neighbors, (float)canonical.M);

    // if (debug) {
    //   ccl_debug_printf("streaming_volume_samples() VS px=%u n=%d t_n=%f nb_ok=%d nbW=%f nbL=%f n_at_c=%f\n",
    //       px, i, (double)t_n, (int)nb_ok, (double)nb.total_weight, (double)nb.luminance, (double)n_at_c);
    // }

    const bool picked = reservoir_add_reservoir(&out, nb, rand.z);
    if (picked) {
      t_sel = t_n;
    }
    // if (debug) ccl_debug_printf("streaming_volume_samples() VS px=%u n=%d picked=%d\n", px, i, (int)picked);
  }

  /* Canonical fold. */
  if (canonical_ok) {
    restir_volume_eval_at(
        kg, state, rc, &canonical.reference, t_c, &canonical.light, &canonical.radiance, false);

    restir_volume_match_stored_luminance(kg, &canonical.radiance, canonical.luminance);
    canonical.total_weight *= canonical_mis_weight;
    /* Slot iter * samples is never used by a neighbour (i starts at 1). */
    const float rand = path_branched_rng_3D(kg, rng_state, iter * samples,
        kernel_data.integrator.restir_spatial_iterations * samples, PRNG_SPATIAL_RESAMPLING).z;

    if (reservoir_add_reservoir(&out, canonical, rand)) {
      t_sel = t_c;
    }
  }

  out.total_weight /= valid_neighbors;
  reservoir_finalize(&out);

  const bool write_prev = (iter + 1) % 2;
  ccl_global float *w = pixel_render_buffer(kg, px, render_buffer) +
      (write_prev ? kernel_data.film.pass_restir_volume_previous_reservoir :
                    kernel_data.film.pass_restir_volume_reservoir);

// if (debug) {
//   ccl_debug_printf("streaming_volume_samples() VS px=%u END valid_nb=%d t_sel=%f t_c=%f outW=%f outL=%f write_prev=%d\n",
//       px, valid_neighbors, (double)t_sel, (double)t_c, (double)out.total_weight,
//       (double)out.luminance, (int)((iter + 1) % 2));
// }

  /* TODO(Tri): The selected distance lives at +9, out of reservoir layout, so every
   * reader & writer has to remember it (unpack, temporal save, final stage). Fold it into the
   * reservoir write so the two cannot get out of sync. */
  film_write_pass_reservoir_at(&out, w);
  film_overwrite_pass_float(w + 9, t_sel);
}

/* Upper bound of pixels combined by Talbot MIS (the domains live in a fixed-size array).
 * The spatial neighbour count stays at or below RESTIR_TALBOT_MAX_DOMAINS.
 * Matches the maximum of the `restir_spatial_neighbors`, 16 plus the canonical pixel. */
#define RESTIR_MAX_SPATIAL_NEIGHBORS 16 // TODO(Tri): Falcor's regenerative approach for GPU; indexed local arrays would spill there...
#define RESTIR_TALBOT_MAX_DOMAINS    (RESTIR_MAX_SPATIAL_NEIGHBORS + 1)

/* What Talbot MIS needs to know about each pixel taking part in the combination. */
struct RestirVolumeDomain {
  const ccl_global float *record; /* Volume record of the pixel. */
  uint32_t px;
  float t;         /* Distance of the pixel's selected sample along its own ray. */
  float M;         /* Confidence of the pixel's reservoir. */
  float luminance; /* Target of the pixel's own sample at its own pixel (visibility included). */
  float rand;      /* Random number for the selection step. */
};

/* Talbot MIS (balance heuristic over all domains): m_i = M_i p_i(y_i) / sum_j M_j p_j(y_i).
 * Port of the kMISTalbot branch of Falcor's VolumetricReSTIR SpatialReuse.cs.slang.
 * Costs O(k^2) target evaluations per pixel, so it is the opt-in alternative to pairwise. */
ccl_device_noinline void streaming_volume_samples_talbot(
    KernelGlobals kg,
    IntegratorState state,
    const ccl_private SpatialResampling *resampling,
    const ccl_private RNGState *rng_state,
    const int samples,
    ccl_global float *ccl_restrict render_buffer)
{
  const uint32_t px = INTEGRATOR_STATE(state, path, render_pixel_index);
  const int iter = INTEGRATOR_STATE(state, path, spatial_iteration);
  const bool read_prev = iter % 2;
  const ccl_global float *rc = restir_volume_record(kg, px, render_buffer);

  const int max_samples = min(samples, RESTIR_TALBOT_MAX_DOMAINS);

  /* Domain 0 is the canonical pixel, followed by every valid neighbour. */
  RestirVolumeDomain domains[RESTIR_TALBOT_MAX_DOMAINS];
  int count = 0;

  Reservoir canonical;
  reservoir_init(kg, &canonical);
  float t_c = 0.0f;
  const bool canonical_ok = restir_volume_unpack(
      kg, &canonical, &t_c, px, render_buffer, read_prev);

  /* An empty canonical keeps its slot with M = 0, so it adds nothing to the denominators. */
  domains[count].record = rc;
  domains[count].px = px;
  domains[count].t = t_c;
  domains[count].M = canonical_ok ? (float)canonical.M : 0.0f;
  domains[count].luminance = canonical_ok ? canonical.luminance : 0.0f;
  domains[count].rand = path_branched_rng_3D(kg, rng_state, iter * samples,
      kernel_data.integrator.restir_spatial_iterations * samples, PRNG_SPATIAL_RESAMPLING).z;
  count++;

  for (int i = 1; i < max_samples; i++) {
    const float3 rand = path_branched_rng_3D(kg, rng_state, iter * samples + i,
        kernel_data.integrator.restir_spatial_iterations * samples, PRNG_SPATIAL_RESAMPLING);
    const uint3 npx = resampling->get_neighbor(float2(rand.x, rand.y) * 2.0f - 1.0f);
    if (npx.z == (uint)-1) {
      continue;
    }

    const ccl_global float *rn = restir_volume_record(kg, npx.z, render_buffer);
    if (!rn || !restir_volume_compatible(rc, rn)) {
      continue;
    }

    Reservoir nb;
    reservoir_init(kg, &nb);
    float t_n = 0.0f;
    if (!restir_volume_unpack(kg, &nb, &t_n, npx.z, render_buffer, read_prev)) {
      continue;
    }

    domains[count].record = rn;
    domains[count].px = npx.z;
    domains[count].t = t_n;
    domains[count].M = (float)nb.M;
    domains[count].luminance = nb.luminance;
    domains[count].rand = rand.z;
    count++;
  }

  Reservoir out;
  reservoir_init(kg, &out);
  float t_sel = t_c;

  for (int i = 0; i < count; i++) {
    Reservoir r;
    float t_i = domains[i].t;

    if (i == 0) {
      if (!canonical_ok) {
        continue;
      }
      r = canonical;
    }
    else {
      reservoir_init(kg, &r);
      restir_volume_unpack(kg, &r, &t_i, domains[i].px, render_buffer, read_prev);
    }

    /* Target of y_i at the canonical pixel. It is also the j == 0 term of the denominator. */
    float p_center;
    if (i == 0) {
      p_center = r.luminance;
      /* Own pixel: no ray, the stored luminance stays authoritative. */
      restir_volume_eval_at(kg, state, rc, &r.reference, t_i, &r.light, &r.radiance, false);
      restir_volume_match_stored_luminance(kg, &r.radiance, r.luminance);
    }
    else {
      /* The light at its own pixel, only needed for the Jacobian. */
      restir_volume_eval_at(
          kg, state, domains[i].record, &r.reference, t_i, &r.light, &r.radiance, false);
      const bool copy_direction = sample_copy_direction(kg, r);
      if (copy_direction) {
        r.total_weight *= r.light.jacobian_area_to_solid_angle();
      }
      p_center = restir_volume_eval_at(
          kg, state, rc, &r.reference, t_i, &r.light, &r.radiance, true);
      if (copy_direction) {
        r.total_weight *= r.light.jacobian_solid_angle_to_area();
      }
    }

    /* Denominator: the sample evaluated at every domain. */
    float denominator = 0.0f;
    for (int j = 0; j < count; j++) {
      float p;
      if (j == i) {
        p = domains[i].luminance;
      }
      else if (j == 0) {
        p = p_center;
      }
      else {
        LightSample ls;
        BsdfEval rad;
        p = restir_volume_eval_at(
            kg, state, domains[j].record, &r.reference, t_i, &ls, &rad, true);
      }
      denominator += domains[j].M * p;
    }

    const float mis_weight = (denominator > 0.0f) ?
                                 (domains[i].M * domains[i].luminance) / denominator :
                                 0.0f;
    r.total_weight *= mis_weight;

    if (reservoir_add_reservoir(&out, r, domains[i].rand)) {
      t_sel = t_i;
    }
  }

  /* No division by the neighbour count: the Talbot weights already sum to one. */
  reservoir_finalize(&out);

  const bool write_prev = (iter + 1) % 2;
  ccl_global float *w = pixel_render_buffer(kg, px, render_buffer) +
      (write_prev ? kernel_data.film.pass_restir_volume_previous_reservoir :
                    kernel_data.film.pass_restir_volume_reservoir);

  film_write_pass_reservoir_at(&out, w);
  film_overwrite_pass_float(w + 9, t_sel);
}

/* TODO(Tri): static volumes only. velocity grids need the paper's `p - v` step... */
/* Temporal reuse of the volume scatter reservoir. The history is the previous frame's last
 * sample, found by reprojecting the canonical scatter point with the previous camera. */
ccl_device void streaming_volume_temporal(KernelGlobals kg,
                                          IntegratorState state,
                                          const ccl_private TemporalReprojection *reprojection,
                                          const ccl_private RNGState *rng_state,
                                          ccl_global float *ccl_restrict render_buffer)
{
const uint32_t px = INTEGRATOR_STATE(state, path, render_pixel_index);
const bool debug = (px % 61) == 0; // DEBUG ONLY

  if (kg->restir_prev_volume_record == nullptr || kg->restir_prev_volume_reservoir == nullptr ||
      kernel_data.integrator.restir_temporal_frame_count <= 0)
  {
    if (debug) { ccl_debug_printf("streaming_volume_temporal() early returned\n"); }
    return;
  }

  // const uint32_t px = INTEGRATOR_STATE(state, path, render_pixel_index);
  const ccl_global float *rc = restir_volume_record(kg, px, render_buffer);
  if (rc == nullptr) {
    return;
  }

  Reservoir canonical;
  reservoir_init(kg, &canonical);
  float t_c = 0.0f;
  const bool canonical_ok = restir_volume_unpack(kg, &canonical, &t_c, px, render_buffer, false);

  const float3 wi = make_float3(rc[1], rc[2], rc[3]);
  const float3 origin = make_float3(rc[5], rc[6], rc[7]) + wi * rc[28];
  const float3 P_c = origin - wi * t_c;

  /* Find the history pixel. */
  float2 raster;
  if (!restir_volume_project_prev(kg, P_c, &raster)) {
    return;
  }

  const int hx = (int)floorf(raster.x);
  const int hy = (int)floorf(raster.y);
  if (!reprojection->is_valid_pixel(hx, hy)) {
    if (debug) { ccl_debug_printf("streaming_volume_temporal() Reprojection is NOT valid\n"); }
    return;
  }

  const uint32_t hist_px = reprojection->get_render_pixel_index(hx, hy);
  const ccl_global float *pr = kg->restir_prev_volume_record +
                               hist_px * RESTIR_VOLUME_RECORD_STRIDE;
  if (!(pr[0] > 0.0f) || !restir_volume_compatible(rc, pr)) {
    if (debug) { 
    ccl_debug_printf("streaming_volume_temporal() pr[0]=%f !restir_volume_compatible(rc, pr)=%d\n",
        (double)pr[0], !restir_volume_compatible(rc, pr));
    }

    return;
  }

  Reservoir history;
  reservoir_init(kg, &history);
  const ccl_global float *pv = kg->restir_prev_volume_reservoir +
                               hist_px * RESTIR_VOLUME_RESERVOIR_STRIDE;
  const float t_h = pv[9];
  if (!restir_unpack_reservoir(kg, &history, pv)) {
    if (debug) { ccl_debug_printf("streaming_volume_temporal() restir_unpack_reservoir() failed\n"); }
    return;
  }

  const bool talbot = kernel_data.integrator.restir_volume_talbot;

  /* Distances of each sample along the OTHER pixel's ray. */
  const float3 prev_wi = make_float3(pr[1], pr[2], pr[3]);
  const float3 prev_origin = make_float3(pr[5], pr[6], pr[7]) + prev_wi * pr[28];
  const float3 P_h = prev_origin - prev_wi * t_h;
  /* The history sample’s distance measured along the current pixel’s ray. */
  const float t_hist_on_cur_ray = len(P_h - origin); // t_conv
  const float t_canonical_on_hist_ray = len(P_c - prev_origin);

  history.M = min(history.M,
                  (int)((float)canonical.M * (float)kernel_data.integrator.restir_temporal_frame_count));

  /* History sample as seen from its own pixel, then from the current one. */
  LightSample scratch_ls;
  BsdfEval scratch_rad;

  /* History at its own pixel. Only the light is needed (Jacobian), so no visibility ray.
   * Its stored luminance is kept and the radiance is replaced below. */
  restir_volume_eval_at(
      kg, state, pr, &history.reference, t_h, &history.light, &history.radiance, false);

  const bool copy_direction = sample_copy_direction(kg, history);
  if (copy_direction) {
    history.total_weight *= history.light.jacobian_area_to_solid_angle();
  }
  /* History at the current pixel. New point, so it needs visibility. */
  const float history_at_current = restir_volume_eval_at(
      kg, state, rc, &history.reference, t_hist_on_cur_ray, &history.light, &history.radiance, true);
  if (copy_direction) {
    history.total_weight *= history.light.jacobian_solid_angle_to_area();
  }

  Reservoir out;
  reservoir_init(kg, &out);
  out.M = 0;
  float t_sel = t_c;
  /* Pairwise MIS starts the canonical weight at 1 (defensive term). Talbot is the plain balance
   * heuristic over the two domains (history, canonical): m_h & m_c sum to one, so it starts at 0. */
  float canonical_mis_weight = talbot ? 0.0f : 1.0f;

  if (canonical_ok) {
    /* Canonical at the history pixel. New point, so it needs visibility. */
    const float canonical_at_history = restir_volume_eval_at(
        kg, state, pr, &canonical.reference, t_canonical_on_hist_ray, &scratch_ls, &scratch_rad, true);
    canonical_mis_weight += 1.0f - reservoir_pairwise_mis_weight(canonical_at_history,
                                                                 canonical.luminance,
                                                                 (float)history.M,
                                                                 (float)canonical.M);
  }

  history.total_weight *= reservoir_pairwise_mis_weight(
      history.luminance, history_at_current, (float)history.M, (float)canonical.M);

  /* Use two branch indices, so the history & canonical selections don’t share one random number. */
  const float rng_0 = path_branched_rng_1D(kg, rng_state, 0, 2, PRNG_TEMPORAL_DI);
  const float rng_1 = path_branched_rng_1D(kg, rng_state, 1, 2, PRNG_TEMPORAL_DI);
  /* TODO(Tri): The surface temporal reuses one value for both. */

  if (reservoir_add_reservoir(&out, history, rng_0))
  {
    t_sel = t_hist_on_cur_ray;
  }
  out.M += history.M;

  if (canonical_ok) {
    /* Final fold at its own pixel. No ray. The stored luminance stays authoritative. */
    restir_volume_eval_at(
        kg, state, rc, &canonical.reference, t_c, &canonical.light, &canonical.radiance, false);
    restir_volume_match_stored_luminance(kg, &canonical.radiance, canonical.luminance);
    canonical.total_weight *= canonical_mis_weight;

    if (reservoir_add_reservoir(&out, canonical, rng_1))
    {
      t_sel = t_c;
    }
    out.M += canonical.M;
  }

  /* Pairwise MIS with two domains (history + canonical). */
  if (!talbot) {
    /* For identical domains, the weights sum to 2; thus the accumulated reservoir w is halved. */
    out.total_weight *= 0.5f;
  }

  const bool ok = reservoir_finalize(&out);

  if (debug) {
    // For a moving camera, hist=(hx,hy) pixels shift consistently & t_h_cur differs from t_c
    ccl_debug_printf(
        "streaming_volume_temporal() TV merge px=%u hist=(%d,%d) t_c=%f t_h_cur=%f histM=%d canM=%d "
        "h_at_c=%f canon_mis=%f ok=%d outW=%f outL=%f outM=%d t_sel=%f from=%s\n",
        px, hx, hy, (double)t_c, (double)t_hist_on_cur_ray, history.M, canonical.M,
        (double)history_at_current, (double)canonical_mis_weight, (int)ok, (double)out.total_weight,
        (double)out.luminance, out.M, (double)t_sel, t_sel == t_c ? "canonical" : "history");
  }

  if (!ok) {
    return; /* Leave the initial reservoir untouched. */
  }

  ccl_global float *w = pixel_render_buffer(kg, px, render_buffer) +
                        kernel_data.film.pass_restir_volume_reservoir;
  film_write_pass_reservoir_at(&out, w);
  film_overwrite_pass_float(w + 9, t_sel);
}

CCL_NAMESPACE_END