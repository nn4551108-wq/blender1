/* SPDX-FileCopyrightText: 2026 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "kernel/integrator/reservoir_global.h"

#include "kernel/types.h"
#include "kernel/light/common.h" // light_reference helpers

CCL_NAMESPACE_BEGIN

// TODO(Tri): Clean up mess of commit ReSTIR: Fix zero-radius spot lights in ReSTIR DI

struct SpatialResampling {
  ccl_global const KernelWorkTile *tile;
  int radius;

  SpatialResampling(ccl_global const KernelWorkTile *ccl_restrict tile, const int radius)
  {
    this->tile = tile;
    this->radius = radius;
  }

  uint get_render_pixel_index(const int x, const int y) const
  {
    return (uint)tile->offset + x + y * tile->stride;
  }

  /* Get neighbors in a square. */
  uint3 get_neighbor(const float2 rand) const
  {
    const float2 offset = floor(rand * radius + 0.5f);

    const int x = tile->x + (int)offset.x;
    const int y = tile->y + (int)offset.y;

    if (x < tile->min_x || x > tile->max_x || y < tile->min_y || y > tile->max_y) {
      /* TODO(weizhen): this is wasting samples, but can we do better? For example overscan? */
      /* Out of bound. */
      return make_uint3(x, y, -1);
    }

    return make_uint3(x, y, get_render_pixel_index(x, y)); // !!!
  }

  static bool is_valid_neighbor(const ccl_private ShaderData *sd,
                                const ccl_private ShaderData *neighbor_sd)
  {
    /* TODO(weizhen): find a good criterion, for example the distance to the normal plane of sd.
     * Also check condition in `SpatialReuse.cs.slang`. */
    /* Types must match, but ignore the segment index. */
    return (sd->object == neighbor_sd->object) &&
           ((sd->type & PRIMITIVE_ALL) == (neighbor_sd->type & PRIMITIVE_ALL));
  }
};

// MARK: - Common helpers

/* Start of a pixel's floats in the render buffer (all passes). */
ccl_device_forceinline ccl_global float *pixel_render_buffer(
    KernelGlobals kg, uint32_t render_pixel_index, ccl_global float *ccl_restrict render_buffer)
{
  const uint64_t render_buffer_offset = (uint64_t)render_pixel_index *
                                        kernel_data.film.pass_stride;

  return render_buffer + render_buffer_offset;
}

/* TODO(Tri): move this function to a more appropriate place. */
ccl_device_inline float compute_luminance(KernelGlobals kg, const ccl_private BsdfEval &radiance)
{
  return dot(spectrum_to_rgb(radiance.sum), float4_to_float3(kernel_data.film.rgb_to_y));
}

// MARK: - Reservoir

struct Reservoir {
  LightSample light;
  LightSampleReference reference;

  BsdfEval radiance;
  float luminance;
  float total_weight = 0.0f;

  /* sample_count: Number of samples this reservoir represents. Temporal combination
   * grows it (capped by frame_count) as history accumulates across frames. */
  int M = 1;

  int num_light_samples;
  int num_bsdf_samples = 1;
  int max_samples;
  float3 rgb_to_y;

  int direct_sampling_method;
};

ccl_device_inline void reservoir_clear(ccl_private Reservoir *reservoir)
{
  reservoir->light = {};
  reservoir->reference = light_reference_empty();
  reservoir->radiance = {};
  reservoir->luminance = 0.0f;
  reservoir->total_weight = 0.0f;
  reservoir->M = 1;
}

ccl_device_inline void reservoir_init(KernelGlobals kg,
                                      ccl_private Reservoir *reservoir)
{
  reservoir_clear(reservoir);

  reservoir->num_light_samples = 0;
  reservoir->num_bsdf_samples = 1;
  reservoir->max_samples = 0;
  reservoir->rgb_to_y = float4_to_float3(kernel_data.film.rgb_to_y); // make_float3() // TODO: reservoir_pairwise_mis_type
  reservoir->direct_sampling_method = kernel_data.integrator.direct_light_sampling_type; // !!!
}

ccl_device_inline void reservoir_init(KernelGlobals kg,
                                      ccl_private Reservoir *reservoir,
                                      const bool use_ris)
{
  reservoir_clear(reservoir);

  reservoir->num_light_samples = use_ris ? kernel_data.integrator.restir_light_samples : 1;
  reservoir->num_bsdf_samples = 1;
  reservoir->max_samples = reservoir->num_light_samples + reservoir->num_bsdf_samples;
  reservoir->rgb_to_y = float4_to_float3(kernel_data.film.rgb_to_y); // make_float3()
  reservoir->direct_sampling_method = kernel_data.integrator.direct_light_sampling_type;
}

ccl_device_inline bool reservoir_is_empty(ccl_private const Reservoir *reservoir)
{
  // if (reservoir->total_weight <= 0.0f) { // !!!: Debug only!
  //   ccl_debug_printf("reservoir_is_empty() returned false!!!; reservoir->total_weight=%f\n", (double)reservoir->total_weight);
  // }

  return !(reservoir->total_weight > 0.0f);
  // return reservoir->total_weight == 0.0f;
}

ccl_device_inline bool reservoir_has_valid_reference(ccl_private const Reservoir *reservoir)
{
  return light_reference_is_valid(&reservoir->reference);
}

ccl_device_inline float reservoir_compute_luminance(
    ccl_private const Reservoir *reservoir,
    const ccl_private BsdfEval &sample_radiance)
{
  return dot(spectrum_to_rgb(sample_radiance.sum), reservoir->rgb_to_y);
}

ccl_device_inline bool reservoir_finalize(ccl_private Reservoir *reservoir)
{
  // if (reservoir_is_empty(reservoir) || // !!!: Suspicious
  //     !reservoir_has_valid_reference(reservoir) ||
  //     !(isfinite(reservoir->luminance) && reservoir->luminance > 0.0f))
  // {
  //   reservoir_clear(reservoir);
  //   return false;
  // }
  if (reservoir_is_empty(reservoir)) {
    // ccl_debug_printf("reservoir_finalize() returned false! reservoir_is_empty=true\n");
    // reservoir_clear(reservoir);
    return false;
  }

if (reservoir->total_weight > 0) {
  ccl_debug_printf("reservoir_finalize(); total_weight=%f, luminance=%f\n", (double)reservoir->total_weight, (double)reservoir->luminance);
}


  /* Apply unbiased contribution weight. */ // TODO(Tri): use unbiased flag?
  reservoir->total_weight /= reservoir->luminance; // !!!

  // if (!(isfinite(reservoir->total_weight) && reservoir->total_weight > 0.0f)) { // !!!: Suspicious
  //   reservoir_clear(reservoir);
  //   return false;
  // }

  return true;
}

ccl_device_inline float reservoir_power_heuristic(const int num_a,
                                                  const float pdf_a,
                                                  const int num_b,
                                                  const float pdf_b)
{
  const float weighted_a = float(num_a) * sqr(pdf_a);
  const float weighted_b = float(num_b) * sqr(pdf_b);
  const float denominator = weighted_a + weighted_b;

  return (denominator > 0.0f) ? sqr(pdf_a) / denominator : 0.0f;
}

// TODO(Tri): Add MISHeuristic enum; current imp: MISHeuristic::Balance
/* Confidence-weighted balance heuristic for reservoir-to-reservoir combination
 * (Bitterli et al. 2020, "Spatiotemporal Reservoir Resampling", Algorithm 6).
 * q0/q1: target-function values of the same candidate evaluated at the two
* shading points being combined. N0/N1: confidence (M) of each side. */
ccl_device_inline float reservoir_pairwise_mis_weight(float q0, float q1, float N0, float N1)
{
  return (q1 == 0.0f) ? 0.0f : (N0 * q0) / (q0 * N0 + q1 * N1);
}

/* An adapted copy of legacy `light_sample_mis_weight_nee()`. */
ccl_device_inline float reservoir_mis_weight_nee(ccl_private const Reservoir *reservoir,
                                                 float light_pdf,
                                                 float bsdf_pdf)
{
#ifdef WITH_CYCLES_DEBUG
  if (reservoir->direct_sampling_method == DIRECT_LIGHT_SAMPLING_FORWARD) {
    light_pdf *= (bsdf_pdf == 0.0f);
  }
  else if (reservoir->direct_sampling_method == DIRECT_LIGHT_SAMPLING_NEE) {
    bsdf_pdf = 0.0f;
  }
#endif

  return reservoir_power_heuristic(
      reservoir->num_light_samples, light_pdf, reservoir->num_bsdf_samples, bsdf_pdf);
}

ccl_device_inline float reservoir_mis_weight_forward(ccl_private const Reservoir *reservoir,
                                                     float bsdf_pdf,
                                                     float light_pdf)
{
#ifdef WITH_CYCLES_DEBUG
  if (reservoir->direct_sampling_method == DIRECT_LIGHT_SAMPLING_FORWARD) {
    light_pdf = 0.0f;
  }
  else if (reservoir->direct_sampling_method == DIRECT_LIGHT_SAMPLING_NEE) {
    bsdf_pdf *= (light_pdf == 0.0f);
  }
#endif

  return reservoir_power_heuristic(
      reservoir->num_bsdf_samples, bsdf_pdf, reservoir->num_light_samples, light_pdf);
}

ccl_device_inline bool reservoir_add_sample(
    ccl_private Reservoir *reservoir,
    const ccl_private LightSample &ls,
    const ccl_private LightSampleReference &candidate_reference,
    const ccl_private BsdfEval &candidate_radiance,
    const float mis_weight,
    const float rand)
{
  const float candidate_luminance = reservoir_compute_luminance(reservoir, candidate_radiance);
  const float weight = candidate_luminance * mis_weight;

// ccl_debug_printf(
//     "\n=== RESERVOIR ADD SAMPLE ===\n"
//     "candidate: type=%d prim=%d object=%d flags=%u param=(%f,%f)\n"
//     "candidate_luminance=%f mis_weight=%f weight=%f rand=%f\n"
//     "BEFORE: total_weight=%f selected_prim=%d selected_object=%d\n"
//     "============================\n\n",
//     candidate_reference.type,
//     candidate_reference.prim,
//     candidate_reference.object,
//     candidate_reference.flags,
//     (double)candidate_reference.param.x,
//     (double)candidate_reference.param.y,
//     (double)candidate_luminance,
//     (double)mis_weight,
//     (double)weight,
//     (double)rand,
//     (double)reservoir->total_weight,
//     reservoir->reference.prim,
//     reservoir->reference.object);

  // if (!light_reference_is_valid(&candidate_reference) || // !!!: zero-radius; suspicious
  //     !(isfinite(candidate_luminance) && candidate_luminance > 0.0f) ||
  //     !(isfinite(weight) && weight > 0.0f))
  // {
  //   return;
  // }
  if (!(weight > 0.0f)) {
    // ccl_debug_printf(
    //     "=== RESERVOIR ADD REJECTED === "
    //     "valid_ref=%d luminance=%f weight=%f\n",
    //     (int)light_reference_is_valid(&candidate_reference),
    //     (double)candidate_luminance,
    //     (double)weight);
    /* Should be theoretically captured by the following condition, but we can not trust floating
     * point precision. */
    return false;
  }

  reservoir->total_weight += weight;

  // if (!(isfinite(reservoir->total_weight) && reservoir->total_weight > 0.0f)) { // !!!: zero-radius; suspicious
  //   reservoir_clear(reservoir);
  //   return;
  // }

  /* Reservoir replacement. */
  if (rand * reservoir->total_weight <= weight) {
    reservoir->light = ls;
    reservoir->reference = candidate_reference;
    reservoir->radiance = candidate_radiance;
    reservoir->luminance = candidate_luminance;

    // ccl_debug_printf("\nreservoir_add_sample() res replacement! total_weight=%f\n", (double)reservoir->total_weight);
    return true;
  }

  return false;
}

ccl_device_inline void reservoir_add_light_sample(
    ccl_private Reservoir *reservoir,
    const ccl_private LightSample &ls,
    const ccl_private LightSampleReference &candidate_reference,
    const ccl_private BsdfEval &candidate_radiance,
    const float bsdf_pdf,
    const float rand,
    const float inv_source_pdf = 1.0f)
{
  // if (!(isfinite(ls.pdf) && ls.pdf > 0.0f)) { // !!!: zero-radius; suspicious
  //   return;
  // }

  const float mis_weight = reservoir_mis_weight_nee(reservoir, ls.pdf, bsdf_pdf);

  float light_pdf_in_area = ls.pdf;

  // TODO(weizhen): Convert pdf to area measure when returning the pdf instead of here.
  float jacobian = 1.0f;
  /* Sun is already sampled in solid angle. */
  if (ls.type != LIGHT_SUN) {
    jacobian = ls.jacobian_solid_angle_to_area(); // !!!
  }

// ccl_debug_printf(
//     "\n=== ADD LIGHT SAMPLE ===\n"
//     "type=%d prim=%d object=%d\n"
//     "ls.pdf=%f\n"
//     "bsdf_pdf=%f\n"
//     "jacobian=%f\n"
//     "========================\n",
//     ls.type, ls.prim, ls.object,
//     (double)ls.pdf, (double)bsdf_pdf, (double)jacobian);

  if (jacobian > 0.0f) {
    light_pdf_in_area *= jacobian;
    // ccl_debug_printf("reservoir_add_light_sample() updated light_pdf_in_area=%f\n", (double)light_pdf_in_area);
  }

  // if (!(isfinite(light_pdf_in_area) && light_pdf_in_area > 0.0f)) { // !!!: zero-radius; suspicious
  //   return;
  // }
  
// ccl_debug_printf(
//     "CANDIDATE RADIANCE: "
//     "type=%d pdf=%f eval_fac=%f "
//     "sum radiance=(%f,%f,%f) "
//     "jacobian=%f\n",
//     ls.type,
//     (double)ls.pdf,
//     (double)ls.eval_fac,
//     (double)candidate_radiance.sum.x,
//     (double)candidate_radiance.sum.y,
//     (double)candidate_radiance.sum.z,
//     (double)jacobian);
  // ccl_debug_printf("reservoir_add_light_sample() updated (mis_weight / light_pdf_in_area)=%f\n", (double)(mis_weight / light_pdf_in_area));

  reservoir_add_sample(reservoir,
                       ls,
                       candidate_reference,
                       candidate_radiance,
                       /* Paper accurate per-candidate weight: lum_i * mis / pdf_area * 1/(N*d) */
                       mis_weight / light_pdf_in_area * inv_source_pdf,
                       rand);
}

ccl_device_inline void reservoir_add_bsdf_sample(
    ccl_private Reservoir *reservoir,
    const ccl_private LightSample &ls,
    const ccl_private LightSampleReference &candidate_reference,
    const ccl_private BsdfEval &candidate_radiance,
    const float bsdf_pdf,
    const float rand)
{
  if (!(isfinite(bsdf_pdf) && bsdf_pdf > 0.0f)) {
    return;
  }

  const float mis_weight = reservoir_mis_weight_forward(reservoir, bsdf_pdf, ls.pdf);

  float bsdf_pdf_in_area = bsdf_pdf;

  // TODO(weizhen): Convert pdf to area measure when returning the pdf instead of here.
  const float jacobian = ls.jacobian_solid_angle_to_area();

  if (jacobian > 0.0f) {
    bsdf_pdf_in_area *= jacobian;
  }

  if (!(isfinite(bsdf_pdf_in_area) && bsdf_pdf_in_area > 0.0f)) {
    return;
  }

  reservoir_add_sample(reservoir,
                       ls,
                       candidate_reference,
                       candidate_radiance,
                       mis_weight / bsdf_pdf_in_area,
                       rand);
}

/* The selected light sample and radiance must be reconstructed and
 * re-evaluated for the current target before combining reservoirs. */
ccl_device_inline bool reservoir_add_reservoir(ccl_private Reservoir *reservoir,
                                               const ccl_private Reservoir &other,
                                               const float rand)
{
  // !!!: DI only
  if (reservoir_is_empty(&other) || !reservoir_has_valid_reference(&other)) { // !!!: Suspicious
    return false;
  }
  // if (reservoir_is_empty(&other)) {
  //   return;
  // }

  /* Uses other.total_weight as the per-sample weight. */
  return reservoir_add_sample(
      reservoir, other.light, other.reference, other.radiance, other.total_weight, rand);
}

// TODO: Cleaner to inspect reservoir.reference?
// TODO(weizhen): Maybe it should be determined when the sample is drawn, not afterwards
// !!!: Better against res.reference anyway, cause tis the persistent identity & survives film unpacking before light's been rebuilt.
ccl_device_inline bool sample_copy_direction(KernelGlobals kg, // !!!: lamp
                                             ccl_private const Reservoir &reservoir)
{
  if (reservoir_is_empty(&reservoir) || !reservoir_has_valid_reference(&reservoir)) { // !!!: Suspicious
    return false;
  }
  // if (reservoir_is_empty(&reservoir)) {
  //   return false;
  // }

  // if (reservoir.reference.object != OBJECT_NONE) { // !!!: Wrong?
  //   return false;
  // }

  if (reservoir.reference.type == LIGHT_AREA) {
    const ccl_global KernelLight *klight = &kernel_data_fetch(lights, reservoir.reference.prim);
    if (klight->area.tan_half_spread == 0.0f) {
      return true;
    }
  }

  if (reservoir.reference.type == LIGHT_POINT) {
    const ccl_global KernelLight *klight = &kernel_data_fetch(
        lights, reservoir.reference.prim);
    /* Radius > 0 disks are reused through their unit-disk (u, v); that shift map is
     * area-preserving, so no direction-copy Jacobian applies. */
    if (!klight->spot.is_sphere && !(klight->spot.radius > 0.0f)) {
      return true;
    }
  }

  // TODO: Spot and sun as well?

  return false;
}



// MARK: - SpatialReservoir

struct SpatialReservoir {
  Reservoir reservoir;
  // TODO(weizhen): maybe the neighbors should share the same flag.
  uint32_t path_flag;
  ShaderData sd;
  uint3 pixel_index;

  bool is_sss_exit; // !!!(Tri): See if can be ommited?
};

ccl_device_inline void spatial_reservoir_init(KernelGlobals kg,
                                              ccl_private SpatialReservoir *spatial_reservoir)
{
  reservoir_init(kg, &spatial_reservoir->reservoir);
  spatial_reservoir->path_flag = 0;
  spatial_reservoir->sd = {};
  spatial_reservoir->pixel_index = make_uint3(-1, -1, -1);

  spatial_reservoir->is_sss_exit = false;
}

ccl_device_inline bool spatial_reservoir_is_empty(
    ccl_private const SpatialReservoir *spatial_reservoir)
{
  return reservoir_is_empty(&spatial_reservoir->reservoir);
}

/* Reservoir overload. */
ccl_device_inline bool spatial_reservoir_add_reservoir(
    ccl_private SpatialReservoir *spatial_reservoir,
    const ccl_private Reservoir &other,
    const float rand)
{
  return reservoir_add_reservoir(&spatial_reservoir->reservoir, other, rand);
}

ccl_device_inline void spatial_reservoir_add_reservoir(
    ccl_private SpatialReservoir *spatial_reservoir,
    const ccl_private SpatialReservoir &other,
    const float rand)
{
  spatial_reservoir_add_reservoir(spatial_reservoir, other.reservoir, rand);
}

// !!!: Deserialize the persistent reference, not write identity and parameters into LightSample
// !!!: Unpacking must produce a fully valid LightSampleReference
ccl_device_inline bool restir_unpack_reservoir(KernelGlobals kg, // !!!: lamp
                                               ccl_private Reservoir *reservoir,
                                               const ccl_global float *buffer)
{
  PROFILING_INIT(kg, PROFILING_RESTIR_RESERVOIR_PASSES);

  // prevents stale light, radiance, or reference metadata from surviving when reusing a stack variable
  // simply guarantees that anything you don't deserialize cannot remain stale.
  reservoir_clear(reservoir);


// ccl_debug_printf(
//     "ZERO RESERVOIR BEFORE WRITE: "
//     "total_weight=%f luminance=%f "
//     "flags=%u type=%d prim=%d object=%d\n",
//     (double)reservoir->total_weight,
//     (double)reservoir->luminance,
//     reservoir->reference.flags,
//     reservoir->reference.type,
//     reservoir->reference.prim, // If -1 here, the bug is reservoir selection/finalization/addition before film writing.
//     reservoir->reference.object);

  int i = 0;

  // TODO: this works for diffuse surfaces. For specular, probably `sd->wi` is needed instead.
  // TODO: compress the data. 

  reservoir->reference.type = (LightType)(int)buffer[i++];
  reservoir->reference.flags = (uint32_t)buffer[i++];

  reservoir->reference.object = (int)buffer[i++];
  reservoir->reference.prim = (int)buffer[i++]; // For analytic lights: object = OBJECT_NONE; prim = KernelLight index
  reservoir->reference.param.x = buffer[i++];
  reservoir->reference.param.y = buffer[i++];

  reservoir->total_weight = buffer[i++];

  reservoir->luminance = buffer[i++];

  // ccl_debug_printf("restir_unpack_reservoir() entered; object=%f, prim=%f, total_weight=%f\n\n\n",
  //   (double)reservoir->reference.object, (double)reservoir->reference.prim, (double)reservoir->total_weight);
// ccl_debug_printf( // Rejected candidates
//     "ZERO RESERVOIR AFTER READ: "
//     "total_weight=%f luminance=%f "
//     "flags=%u type=%d prim=%d object=%d\n"
//     "===================================\n",
//     (double)reservoir->total_weight,
//     (double)reservoir->luminance,
//     reservoir->reference.flags,
//     reservoir->reference.type,
//     reservoir->reference.prim,
//     reservoir->reference.object);


  /* No selected sample exists in an empty reservoir.
   * Do not attempt to restore/reconstruct its light reference.
   */
  if (reservoir_is_empty(reservoir)) {
    // ccl_debug_printf("restir_unpack_reservoir() returns false on empty reservoir!\n\n");
    return false;
  }

  /* Do not deserialize M until after it's established that the reservoir is non-empty. */
  reservoir->M = (int)buffer[i]; // !!!: unconditionally overwrites

if (reservoir->M > 0) {
ccl_debug_printf( // Accepted candidates
    "\n=== UNPACKED REFERENCE; Accepted candidates ===\n"
    "total_weight=%f\n"
    "luminance=%f\n"
    "type=%d\n"
    "flags=%u\n"
    "object=%d\n"
    "prim=%d\n"
    "param=(%f,%f)\n" // !!!: Always zero?
    "M=%f\n"
    "=== === === === === ===\n",
    (double)reservoir->total_weight,
    (double)reservoir->luminance,
    reservoir->reference.type,
    reservoir->reference.flags,
    reservoir->reference.object,
    reservoir->reference.prim,
    (double)reservoir->reference.param.x,
    (double)reservoir->reference.param.y,
    (double)reservoir->M);
}

  return true;
}


// MARK: - TemporalReprojection

// TODO(Tri): Move elsewhere...
/* Minimal per-pixel record kept purely for the reprojection test!
 * NOT the full reservoir, and NOT reconstructed via re-intersection like
 * SpatialReservoir::sd is. Written every sample, ping-ponged like the
 * reservoir buffer. */
struct ReprojectionSurface {
  float3 N;       /* Shading normal. */
  float depth;    /* Position or linear depth. */
  float2 motion;  /* raster-space displacement toward the previous frame. */
// TODO(Tri): Compress: steal a sign bit or a spare bit from depth's mantissa, or pack it into motion
  bool is_valid;
};

ccl_device_inline ReprojectionSurface reprojection_surface_unpack(
    const ccl_global float *buffer)
{
  ReprojectionSurface s;
  int i = 0;
  s.N.x = buffer[i++];
  s.N.y = buffer[i++];
  s.N.z = buffer[i++];
  s.depth = buffer[i++];
  s.motion.x = buffer[i++];
  s.motion.y = buffer[i++];
  s.is_valid = buffer[i] > 0.0f;
  return s;
}

/* Motion-vector back-projection + reprojection-validity test, the temporal
 * analog of SpatialResampling. 
 * Falcor's TemporalResampling plays the same role via:
 * motionVectors + prevSurfaceData + normalThreshold/depthThreshold. */
struct TemporalReprojection {
  ccl_global const KernelWorkTile *tile;

  TemporalReprojection(ccl_global const KernelWorkTile *ccl_restrict tile)
  {
    this->tile = tile;
  }

  uint get_render_pixel_index(const int x, const int y) const
  {
    return (uint)tile->offset + x + y * tile->stride;
  }

  /* Falcor's isValidPixel(), against this tile's bounds rather than the
   * whole frame; matches how SpatialResampling::get_neighbor() already
   * clamps against tile->min_x/max_x/min_y/max_y. */
  bool is_valid_pixel(const int x, const int y) const
  {
    return x >= tile->min_x && x <= tile->max_x && y >= tile->min_y && y <= tile->max_y;
  }

  /* !!!(Tri):
   * Back-project (x, y) using a screen-space motion vector that points
   * current -> previous frame, in pixels. Sub-pixel jitter (Falcor adds
   * sampleNext2D(sg)) is deliberately omitted here since without it we'd
   * be biasing which of 4 neighboring previous pixels we land on. */
  uint3 get_previous_pixel(const int x, const int y, const float2 motion) const
  {
    const int px = (int)floorf((float)x + motion.x + 0.5f);
    const int py = (int)floorf((float)y + motion.y + 0.5f);

    if (!is_valid_pixel(px, py)) {
      return make_uint3(px, py, (uint)-1);
    }

    return make_uint3(px, py, get_render_pixel_index(px, py));
  }

  /* Reprojection-miss test. Unlike SpatialResampling::is_valid_neighbor()
   * (same object + same light type), the reprojected pixel is legitimately
   * a *different* primitive on a continuously-moving surface, so this
   * compares geometry directly rather than identity. */
  static bool is_valid_reprojection(const ccl_private ReprojectionSurface *curr,
                                    const ccl_private ReprojectionSurface *prev,
                                    const float normal_threshold,
                                    const float depth_threshold)
  {
ccl_debug_printf("is_valid_reprojection(): prev.is_valid=%d curr.N=(%f,%f,%f)\n" 
    "prev.N=(%f,%f,%f) curr.depth=%f prev.depth=%f\n\n",
    prev->is_valid, (double)curr->N.x, (double)curr->N.y, (double)curr->N.z, 
    (double)prev->N.x, (double)prev->N.y, (double)prev->N.z, 
    (double)curr->depth, (double)prev->depth);

    if (!prev->is_valid) {
      /* Disocclusion, off-screen last frame, or history never written
       * (first sample of the render). */
      return false;
    }

// ccl_debug_printf(
//     "is_valid_reprojection() CHECK: curr=(N=%f,%f,%f D=%f) prev=(N=%f,%f,%f D=%f) "
//     "dot=%f depth_diff=%f thresholds=(N=%f D=%f)\n",
//     (double)curr->N.x, (double)curr->N.y, (double)curr->N.z,
//     (double)curr->depth,
//     (double)prev->N.x, (double)prev->N.y, (double)prev->N.z,
//     (double)prev->depth,
//     (double)dot(curr->N, prev->N),
//     (double)fabsf(curr->depth - prev->depth),
//     (double)normal_threshold,
//     (double)depth_threshold);

    if (dot(curr->N, prev->N) < normal_threshold) {
      return false;
    }

    if (fabsf(curr->depth - prev->depth) > depth_threshold * fmaxf(curr->depth, 1e-4f)) {
      return false;
    }

    return true;
  }
};

CCL_NAMESPACE_END