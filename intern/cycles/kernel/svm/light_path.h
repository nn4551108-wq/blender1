/* SPDX-FileCopyrightText: 2011-2022 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "kernel/svm/node_types.h"
#include "kernel/svm/util.h"

CCL_NAMESPACE_BEGIN

/* Light Path Node */

template<uint64_t node_feature_mask, typename ConstIntegratorGenericState>
ccl_device_noinline void svm_node_light_path(KernelGlobals kg,
                                             ConstIntegratorGenericState state,
                                             const ccl_private ShaderData *sd,
                                             ccl_private float *ccl_restrict stack,
                                             const ccl_global SVMNodeLightPath &ccl_restrict node,
                                             const PathRayVisibility path_visibility,
                                             const uint32_t path_flag)
{
  float info = 0.0f;

  switch (node.path_type) {
    case NODE_LP_camera:
      info = (path_visibility & PATH_RAY_VISIBILITY_CAMERA) ? 1.0f : 0.0f;
      break;
    case NODE_LP_shadow:
      info = (path_visibility & PATH_RAY_VISIBILITY_SHADOW) ? 1.0f : 0.0f;
      break;
    case NODE_LP_diffuse:
      info = (path_visibility & PATH_RAY_VISIBILITY_DIFFUSE) ? 1.0f : 0.0f;
      break;
    case NODE_LP_glossy:
      info = (path_visibility & PATH_RAY_VISIBILITY_GLOSSY) ? 1.0f : 0.0f;
      break;
    case NODE_LP_singular:
      info = (path_flag & PATH_RAY_SINGULAR) ? 1.0f : 0.0f;
      break;
    case NODE_LP_reflection:
      info = (path_flag & PATH_RAY_REFLECT) ? 1.0f : 0.0f;
      break;
    case NODE_LP_transmission:
      info = (path_visibility & PATH_RAY_VISIBILITY_TRANSMIT) ? 1.0f : 0.0f;
      break;
    case NODE_LP_volume_scatter:
      info = (path_visibility & PATH_RAY_VISIBILITY_VOLUME_SCATTER) ? 1.0f : 0.0f;
      break;
    case NODE_LP_backfacing:
      info = (sd->runtime_flag & SR_BACKFACING) ? 1.0f : 0.0f;
      break;
    case NODE_LP_ray_length:
      info = sd->ray_length;
      break;
    case NODE_LP_ray_depth: {
      /* Read bounce from different locations depending on if this is a shadow
       * path. It's a bit dubious to have integrate state details leak into
       * this function but hard to avoid currently. */
      IF_KERNEL_NODES_FEATURE (LIGHT_PATH) {
        info = (float)integrator_state_bounce(state, path_flag);
      }

      /* For background, light emission and shadow evaluation from a
       * surface or volume we are effectively one bounce further. */
      if ((path_visibility & PATH_RAY_VISIBILITY_SHADOW) || (path_flag & PATH_RAY_EMISSION)) {
        info += 1.0f;
      }
      break;
    }
    case NODE_LP_ray_transparent: {
      IF_KERNEL_NODES_FEATURE (LIGHT_PATH) {
        info = (float)integrator_state_transparent_bounce(state, path_flag);
      }
      break;
    }
    case NODE_LP_ray_diffuse:
      IF_KERNEL_NODES_FEATURE (LIGHT_PATH) {
        info = (float)integrator_state_diffuse_bounce(state, path_flag);
      }
      break;
    case NODE_LP_ray_glossy:
      IF_KERNEL_NODES_FEATURE (LIGHT_PATH) {
        info = (float)integrator_state_glossy_bounce(state, path_flag);
      }
      break;
    case NODE_LP_ray_transmission:
      IF_KERNEL_NODES_FEATURE (LIGHT_PATH) {
        info = (float)integrator_state_transmission_bounce(state, path_flag);
      }
      break;
    case NODE_LP_ray_portal:
      IF_KERNEL_NODES_FEATURE (LIGHT_PATH) {
        info = (float)integrator_state_portal_bounce(kg, state, path_flag);
      }
      break;
  }

  stack_store_float(stack, node.out_offset, info);
}

/* Sample Info Node */

template<uint64_t node_feature_mask, typename ConstIntegratorGenericState>
ccl_device_noinline void svm_node_sample_info(KernelGlobals kg,
                                              ConstIntegratorGenericState state,
                                              ccl_private float *ccl_restrict stack,
                                              const ccl_global SVMNodeSampleInfo &ccl_restrict
                                                  node)
{
  switch (node.info_type) {
    case NODE_SAMPLE_INFO_SAMPLE: {
      int sample = 0;
      IF_KERNEL_NODES_FEATURE (LIGHT_PATH) {
        sample = integrator_state_sample(state);
      }
      stack_store_int(stack, node.out_offset, sample);
      break;
    }
    case NODE_SAMPLE_INFO_MAX_SAMPLES:
      stack_store_int(stack, node.out_offset, kernel_data.integrator.max_samples);
      break;
    case NODE_SAMPLE_INFO_PIXEL: {
      float3 pixel = zero_float3();
      IF_KERNEL_NODES_FEATURE (LIGHT_PATH) {
        pixel = integrator_state_pixel(kg, state);
      }
      stack_store_float3(stack, node.out_offset, pixel);
      break;
    }
    case NODE_SAMPLE_INFO_RESOLUTION:
      stack_store_float3(
          stack,
          node.out_offset,
          make_float3((float)kernel_data.cam.width, (float)kernel_data.cam.height, 0.0f));
      break;
  }
}

/* Light Falloff Node */

ccl_device_noinline void svm_node_light_falloff(ccl_private ShaderData *sd,
                                                ccl_private float *ccl_restrict stack,
                                                const ccl_global SVMNodeLightFalloff &ccl_restrict
                                                    node)
{
  float strength = stack_load(stack, node.strength);
  if (sd->ray_length == FLT_MAX) {
    /* Distant lights (which have a ray_length of FLT_MAX) overflow when using most outputs of
     * the light falloff node. So just ignore the node in that case. */
    stack_store_float(stack, node.out_offset, strength);
    return;
  }

  switch (node.falloff_type) {
    case NODE_LIGHT_FALLOFF_QUADRATIC:
      break;
    case NODE_LIGHT_FALLOFF_LINEAR:
      strength *= sd->ray_length;
      break;
    case NODE_LIGHT_FALLOFF_CONSTANT:
      strength *= sd->ray_length * sd->ray_length;
      break;
  }

  const float smooth = stack_load(stack, node.smooth);

  if (smooth > 0.0f) {
    const float squared = sd->ray_length * sd->ray_length;
    strength *= squared / (smooth + squared);
  }

  stack_store_float(stack, node.out_offset, strength);
}

CCL_NAMESPACE_END
