/* SPDX-FileCopyrightText: 2011-2026 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "kernel/globals.h"

#include "kernel/integrator/path_state.h"

#include "kernel/bvh/bvh.h"

#include "kernel/sample/mapping.h"

#include "kernel/svm/node_types.h"
#include "kernel/svm/util.h"

#include "kernel/geom/shader_data.h"

CCL_NAMESPACE_BEGIN

#ifdef __SHADER_RAYTRACE__

struct CurvaturePass {
  const float3 N;
  const int dimension;
  float sum_angles = 0.0f;
  float sum_weights = 0.0f;
};

/* Raycast to sample angle between the input normal and hit normal.
As well as approximate arc length between the shading point and the hit point. */
ccl_device_inline bool svm_curvature_raycast(KernelGlobals kg,
                                             ccl_private ShaderData *sd,
                                             const ccl_private CurvaturePass *pass,
                                             const bool only_local,
                                             const float max_dist,
                                             const float3 D,
                                             ccl_private float *angle,
                                             ccl_private float *arc_length)
{
  /* Create ray. */
  Ray ray;
  ray.P = sd->P;
  ray.D = D;
  ray.tmin = 0.0f;
  ray.tmax = max_dist;
  ray.time = sd->time;
  ray.self.object = sd->object;
  ray.self.prim = sd->prim;
  ray.self.light_object = OBJECT_NONE;
  ray.self.light_prim = PRIM_NONE;
  ray.dP = differential_zero_compact();
  ray.dD = differential_zero_compact();

  Intersection isect;
  if (only_local) {
    LocalIntersection local_isect;
    scene_intersect_local(kg, &ray, &local_isect, sd->object, nullptr, 1);
    if (local_isect.num_hits == 0) {
      return false;
    }
    isect = local_isect.hits[0];
  }
  else {
    if (!scene_intersect(kg, &ray, PATH_RAY_VISIBILITY_RAYCAST, &isect)) {
      return false;
    }
  }

  ShaderDataTinyStorage hit_sd_storage;
  ccl_private ShaderData &hit_sd = *AS_SHADER_DATA(&hit_sd_storage);
  shader_setup_from_ray(kg, &hit_sd, &ray, &isect);

  /* Skip back faces for the outward hemisphere,
  skip front faces for the inward hemisphere. */
  const bool is_mesh = hit_sd.type & PRIMITIVE_TRIANGLE;
  const bool is_backfacing = hit_sd.runtime_flag & SR_BACKFACING;
  if (is_mesh && is_backfacing == (pass->dimension == PRNG_SURFACE_CONCAVITY)) {
    return false;
  }

  /* Length of the chord between surface positions is a good enough approximation of arc length. */
  *arc_length = len(hit_sd.P - sd->P);

  /* Angle between smooth normals. */
  *angle = vector_angle(pass->N, hit_sd.N);

  return true;
}

/* Curvature shader approximating curvature by measuring angular rate of change in nearby surface
 * normals. Samples are collected by using two opposite hemispheres for convexity and concavity. */
#  ifdef __KERNEL_OPTIX__
extern "C" __device__ float3 __direct_callable__svm_node_curvature(
#  else
ccl_device float3 svm_curvature(
#  endif
    KernelGlobals kg,
    ConstIntegratorState state,
    ccl_private ShaderData *sd,
    const bool only_local,
    const bool independent,
    const bool use_clamp,
    const int num_samples,
    const float max_dist,
    const float bias,
    const float spread,
    const float multiply,
    const bool use_convexity,
    const bool use_concavity)
{
  /* Early out if no sampling needed. */
  if (max_dist <= 0.0f || num_samples < 1 || sd->object == OBJECT_NONE) {
    return make_float3(0.5f, 0.0f, 0.0f);
  }

  /* Can't ray-trace from shaders like displacement, before BVH exists. */
  if (kernel_data.bvh.bvh_layout == BVH_LAYOUT_NONE) {
    return make_float3(0.5f, 0.0f, 0.0f);
  }

  RNGState rng_state;
  path_state_rng_load(state, &rng_state);

  /* Exponent for the bias calculation. */
  const float bias_clamped = clamp(bias, 1e-6f, 1.0f);
  const float bias_exponent = bias_clamped / (1.0f - bias_clamped);

  /* Map spread factor to the angle used for the hemisphere cone complement. */
  const float cos_angle = cosf((1.0f - spread) * M_PI_2_F);
  const float weight = 1.0f / pdf_uniform_hemisphere_cone_complement(cos_angle);

  CurvaturePass convexity_pass = CurvaturePass{-sd->N, PRNG_SURFACE_CONVEXITY};
  CurvaturePass concavity_pass = CurvaturePass{sd->N, PRNG_SURFACE_CONCAVITY};

  int num_passes = 0;
  ccl_private CurvaturePass *passes[2];

  if (use_convexity) {
    passes[num_passes++] = &convexity_pass;
  }
  if (use_concavity) {
    passes[num_passes++] = &concavity_pass;
  }

  /* Sample opposite hemispheres for convexity and concavity. */
  for (int i = 0; i < num_passes; i++) {
    ccl_private CurvaturePass *pass = passes[i];

    /* Create a local frame. */
    float3 T;
    float3 B;
    make_orthonormals(pass->N, &T, &B);

    for (int sample = 0; sample < num_samples; sample++) {
      const float2 rand = path_branched_rng_2D(
          kg, &rng_state, sample, num_samples, pass->dimension);

      float3 D = sample_uniform_hemisphere_cone_complement(cos_angle, rand);
      D = to_global(D, T, B, pass->N);

      float angle;
      float arc_length;

      if (svm_curvature_raycast(kg, sd, pass, only_local, max_dist, D, &angle, &arc_length)) {

        const float dist_factor = arc_length / max_dist;

        if (dist_factor <= 1.0f) {
          /* Rate of change of the angle across the arc length. */
          angle = safe_divide(angle, arc_length);

          const float falloff = 1.0f - powf(dist_factor, bias_exponent);
          pass->sum_angles += angle * max_dist * falloff * weight;
          pass->sum_weights += weight;
        }
      }
    }
  }

  float curvature;
  float convexity;
  float concavity;

  if (independent) {
    convexity = safe_divide(convexity_pass.sum_angles, convexity_pass.sum_weights);
    concavity = safe_divide(concavity_pass.sum_angles, concavity_pass.sum_weights);
    curvature = convexity - concavity;
  }
  else {
    const float sum_angles = convexity_pass.sum_angles - concavity_pass.sum_angles;
    const float sum_weights = convexity_pass.sum_weights + concavity_pass.sum_weights;
    curvature = safe_divide(sum_angles, sum_weights);
    convexity = max(0.0f, curvature);
    concavity = max(0.0f, -curvature);
  }

  /* Multiply. */
  curvature *= multiply;
  convexity *= multiply;
  concavity *= multiply;

  /* Offset into monochrome output range. */
  curvature = (curvature + 1.0f) * 0.5f;

  /* Clamp. */
  if (use_clamp) {
    curvature = saturatef(curvature);
    convexity = saturatef(convexity);
    concavity = saturatef(concavity);
  }

  return make_float3(curvature, convexity, concavity);
}

template<uint64_t node_feature_mask, typename ConstIntegratorGenericState>
#  if defined(__KERNEL_OPTIX__)
ccl_device_inline
#  else
ccl_device_noinline
#  endif
    void svm_node_curvature(KernelGlobals kg,
                            ConstIntegratorGenericState state,
                            ccl_private ShaderData *sd,
                            ccl_private float *ccl_restrict stack,
                            const ccl_global SVMNodeCurvature &ccl_restrict node)
{
  float3 result = make_float3(0.5f, 0.0f, 0.0f);

  IF_KERNEL_NODES_FEATURE (RAYTRACE) {
    const bool only_local = bool(stack_load(stack, node.only_local));
    const bool independent = bool(stack_load(stack, node.independent));
    const bool use_clamp = bool(stack_load(stack, node.use_clamp));
    const int num_samples = stack_load(stack, node.num_samples);
    const float distance = stack_load(stack, node.distance);
    const float bias = stack_load(stack, node.bias);
    const float spread = stack_load(stack, node.spread);
    const float multiply = stack_load(stack, node.multiply);

    bool use_convexity = false;
    bool use_concavity = false;

    if (independent) {
      /* If we're using `Independent` then we only need to perform the passes
      that correspond to the connected output sockets. */
      if (stack_valid(node.out_curvature_offset) || stack_valid(node.out_both_offset)) {
        use_convexity = true;
        use_concavity = true;
      }
      if (stack_valid(node.out_convexity_offset)) {
        use_convexity = true;
      }
      if (stack_valid(node.out_concavity_offset)) {
        use_concavity = true;
      }
    }
    else {
      /* If we're not using `Independent` then both passes are always required. */
      use_convexity = true;
      use_concavity = true;
    }

#  ifdef __KERNEL_OPTIX__
    result = optixDirectCall<float3>(2,
                                     kg,
                                     state,
                                     sd,
                                     only_local,
                                     independent,
                                     use_clamp,
                                     num_samples,
                                     distance,
                                     bias,
                                     spread,
                                     multiply,
                                     use_convexity,
                                     use_concavity);
#  else
    result = svm_curvature(kg,
                           state,
                           sd,
                           only_local,
                           independent,
                           use_clamp,
                           num_samples,
                           distance,
                           bias,
                           spread,
                           multiply,
                           use_convexity,
                           use_concavity);
#  endif
  }

  if (stack_valid(node.out_curvature_offset)) {
    stack_store_float(stack, node.out_curvature_offset, result.x);
  }
  if (stack_valid(node.out_convexity_offset)) {
    stack_store_float(stack, node.out_convexity_offset, result.y);
  }
  if (stack_valid(node.out_concavity_offset)) {
    stack_store_float(stack, node.out_concavity_offset, result.z);
  }
  if (stack_valid(node.out_both_offset)) {
    stack_store_float3(stack, node.out_both_offset, make_float3(result.y, result.z, 0.0f));
  }
}

#endif /* __SHADER_RAYTRACE__ */

CCL_NAMESPACE_END
