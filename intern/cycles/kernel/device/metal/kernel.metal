/* SPDX-FileCopyrightText: 2021-2022 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

/* Metal kernel entry points. */

/* NOTE: Must come prior to other includes. */
#include "kernel/device/metal/compat.h"
#include "kernel/device/metal/globals.h"

/* NOTE: Must come prior to the kernel.h. */
#include "kernel/device/metal/function_constants.h"

/* NOTE: Must come prior to the rest of the includes. */
#include "kernel/device/gpu/kernel.h"

/* The rest of the includes. */
#include "kernel/bvh/intersect_filter.h"
#include "kernel/bvh/util.h"
#include "kernel/geom/geom_intersect.h"

/* MetalRT intersection handlers. */

#ifdef __KERNEL_METALRT__

/* Intersection return types. */

/* For a bounding box intersection function. */
struct BoundingBoxIntersectionResult {
  bool accept [[accept_intersection]];
  bool continue_search [[continue_search]];
  float distance [[distance]];
};

/* For a primitive intersection function. */
struct PrimitiveIntersectionResult {
  bool accept [[accept_intersection]];
  bool continue_search [[continue_search]];
};

enum { METALRT_HIT_TRIANGLE, METALRT_HIT_CURVE, METALRT_HIT_BOUNDING_BOX };

/* Hit functions. */

inline bool metalrt_curve_skip_end_cap(const int type, const float u)
{
  return ((u == 0.0f || u == 1.0f) && (type & PRIMITIVE_CURVE) != PRIMITIVE_CURVE_THICK_LINEAR);
}

PrimitiveIntersectionResult metalrt_local_tri_hit(
    constant KernelParamsMetal &launch_params_metal,
    ray_data MetalKernelContext::MetalRTIntersectionLocalPayload &payload,
    const uint primitive_id,
    const float2 barycentrics,
    const float ray_tmax,
    const int type)
{
  PrimitiveIntersectionResult result;

#  ifdef __BVH_LOCAL__
  if (payload.self_primitive_id == primitive_id) {
    result.accept = false;
    result.continue_search = true;
    return result;
  }

  const int max_hits = payload.max_hits;
  if (max_hits == 0) {
    result.accept = true;
    result.continue_search = false;
    return result;
  }

  MetalKernelContext context(launch_params_metal);
  const int hit_index = context.local_intersect_get_record_index(
      &payload.local_isects,
      ray_tmax,
      payload.has_lcg_state ? &payload.lcg_state : nullptr,
      max_hits);
  if (hit_index == -1) {
    result.accept = false;
    result.continue_search = true;
    return result;
  }

  const int object = payload.self_object;
  const int primitive_id_offset = kernel_data_fetch(object_prim_offset, object);
  const int prim = primitive_id + primitive_id_offset;
  payload.local_isects.hits[hit_index].t = ray_tmax;
  payload.local_isects.hits[hit_index].u = barycentrics.x;
  payload.local_isects.hits[hit_index].v = barycentrics.y;
  payload.local_isects.hits[hit_index].prim = prim;
  payload.local_isects.hits[hit_index].type = type;

  const int position_offset = kernel_data_fetch(objects, object).position_offset;
  const packed_uint3 tri_vindex = kernel_data_fetch(tri_vindex, prim);
  const float3 tri_a = float3(kernel_data_fetch(tri_verts, position_offset + tri_vindex.x));
  const float3 tri_b = float3(kernel_data_fetch(tri_verts, position_offset + tri_vindex.y));
  const float3 tri_c = float3(kernel_data_fetch(tri_verts, position_offset + tri_vindex.z));
  payload.local_isects.Ng[hit_index] = normalize(cross(tri_b - tri_a, tri_c - tri_a));

  result.accept = false;
  result.continue_search = true;
#  else
  result.accept = false;
  result.continue_search = false;
#  endif

  return result;
}

PrimitiveIntersectionResult metalrt_local_curve_hit(
    constant KernelParamsMetal &launch_params_metal,
    ray_data MetalKernelContext::MetalRTIntersectionLocalPayload &payload,
    const uint primitive_id,
    const float3 ray_P,
    const float3 ray_D,
    const float t,
    const float u)
{
  PrimitiveIntersectionResult result;

#  ifdef __BVH_LOCAL__
  if (payload.self_primitive_id == primitive_id) {
    result.accept = false;
    result.continue_search = true;
    return result;
  }

  MetalKernelContext context(launch_params_metal);

  const int object = payload.self_object;
  const int primitive_id_offset = kernel_data_fetch(object_prim_offset, object);
  const KernelCurveSegment segment = kernel_data_fetch(curve_segments,
                                                       primitive_id + primitive_id_offset);

  /* Filter out curve end-caps. */
  if (metalrt_curve_skip_end_cap(segment.type, u)) {
    result.accept = false;
    result.continue_search = true;
    return result;
  }
  if ((segment.type & PRIMITIVE_CURVE) == PRIMITIVE_CURVE_RIBBON) {
    Ray ray;
    ray.P = ray_P;
    ray.D = ray_D;
    if (!context.curve_ribbon_accept(nullptr, u, t, &ray, object, segment.prim, segment.type)) {
      result.accept = false;
      result.continue_search = true;
      return result;
    }
  }

  const int max_hits = payload.max_hits;
  if (max_hits == 0) {
    result.accept = true;
    result.continue_search = false;
    return result;
  }

  const int hit_index = context.local_intersect_get_record_index(
      &payload.local_isects, t, payload.has_lcg_state ? &payload.lcg_state : nullptr, max_hits);
  if (hit_index == -1) {
    result.accept = false;
    result.continue_search = true;
    return result;
  }

  payload.local_isects.hits[hit_index].t = t;
  payload.local_isects.hits[hit_index].u = u;
  payload.local_isects.hits[hit_index].v = 0.0f;
  payload.local_isects.hits[hit_index].prim = segment.prim;
  payload.local_isects.hits[hit_index].type = segment.type;

  if ((segment.type & PRIMITIVE_CURVE) == PRIMITIVE_CURVE_RIBBON) {
    payload.local_isects.Ng[hit_index] = -normalize(ray_D);
  }
  else {
    const float time = 0.0f; // XXX
    float4 P_curve[4];
    context.curve_get_keys(nullptr, object, segment.prim, segment.type, time, P_curve);

    const float3 P_object = ray_P + ray_D * t;
    // XXX: Are we always in the object space?
    payload.local_isects.Ng[hit_index] = context.curve_thick_normal(
        P_object, -ray_D, u, segment.type, P_curve);
  }

  result.accept = false;
  result.continue_search = true;
#  else
  result.accept = false;
  result.continue_search = false;
#  endif

  return result;
}

BoundingBoxIntersectionResult metalrt_local_point_single_hit(
    constant KernelParamsMetal &launch_params_metal,
    ray_data MetalKernelContext::MetalRTIntersectionLocalPayloadSingleHit &payload,
    const uint primitive_id,
    const float3 ray_origin,
    const float3 ray_direction,
    const float ray_tmin,
    const float ray_tmax,
    const float time)
{
  BoundingBoxIntersectionResult result;

#  ifdef __BVH_LOCAL__
  if (payload.self_primitive_id == primitive_id) {
    result.accept = false;
    result.continue_search = true;
    result.distance = ray_tmax;
    return result;
  }

  MetalKernelContext context(launch_params_metal);

  const int type = kernel_data_fetch(objects, payload.self_object).primitive_type;
  const int prim = primitive_id + kernel_data_fetch(object_prim_offset, payload.self_object);

  Intersection isect;
  isect.t = ray_tmax;
  if (!context.point_or_gsplat_intersect(nullptr,
                                         &isect,
                                         ray_origin,
                                         ray_direction,
                                         ray_tmin,
                                         ray_tmax,
                                         payload.self_object,
                                         prim,
                                         time,
                                         type))
  {
    result.accept = false;
    result.continue_search = true;
    result.distance = ray_tmax;
    return result;
  }

  result.distance = isect.t;

  result.accept = true;
  result.continue_search = true;
#  else
  result.accept = false;
  result.continue_search = false;
#  endif

  return result;
}

BoundingBoxIntersectionResult metalrt_local_point_hit(
    constant KernelParamsMetal &launch_params_metal,
    ray_data MetalKernelContext::MetalRTIntersectionLocalPayload &payload,
    const uint primitive_id,
    const float3 ray_origin,
    const float3 ray_direction,
    const float ray_tmin,
    const float ray_tmax,
    const float time)
{
  BoundingBoxIntersectionResult result;

#  ifdef __BVH_LOCAL__
  if (payload.self_primitive_id == primitive_id) {
    result.accept = false;
    result.continue_search = true;
    result.distance = ray_tmax;
    return result;
  }

  MetalKernelContext context(launch_params_metal);

  const int type = kernel_data_fetch(objects, payload.self_object).primitive_type;
  const int prim = primitive_id + kernel_data_fetch(object_prim_offset, payload.self_object);

  // XXX: Support gsplats.
  if (!context.point_intersect_local(nullptr,
                                     &payload.local_isects,
                                     ray_origin,
                                     ray_direction,
                                     ray_tmin,
                                     ray_tmax,
                                     payload.self_object,
                                     prim,
                                     time,
                                     type,
                                     payload.has_lcg_state ? &payload.lcg_state : nullptr,
                                     payload.max_hits))
  {
    result.accept = false;
    result.continue_search = true;
    result.distance = ray_tmax;
    return result;
  }

  result.distance = ray_tmax;

  result.accept = false;
  result.continue_search = true;
#  else
  result.accept = false;
  result.continue_search = false;
#  endif

  return result;
}

[[intersection(triangle,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data)]] PrimitiveIntersectionResult
__intersection__local_tri_single_hit(
    ray_data MetalKernelContext::MetalRTIntersectionLocalPayloadSingleHit &payload [[payload]],
    uint primitive_id [[primitive_id]])
{
  PrimitiveIntersectionResult result;
  result.continue_search = true;
  result.accept = (payload.self_primitive_id != primitive_id);
  return result;
}

[[intersection(curve,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data METALRT_LIMITS)]] PrimitiveIntersectionResult
__intersection__local_curve_single_hit(
    constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
    ray_data MetalKernelContext::MetalRTIntersectionLocalPayloadSingleHit &payload [[payload]],
    const uint primitive_id [[primitive_id]],
    float distance [[distance]],
    const float3 ray_P [[origin]],
    const float3 ray_D [[direction]],
    float u [[curve_parameter]],
    const float ray_tmin [[min_distance]],
    const float ray_tmax [[max_distance]])
{
  metal::os_log_default.log_debug("__intersection__local_curve_single_hit");

  // XXX: Needs aimplementation.

  PrimitiveIntersectionResult result;
  result.accept = true;
  result.continue_search = true;
  return result;
}

[[intersection(bounding_box,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data)]] BoundingBoxIntersectionResult
__intersection__local_point_single_hit(
    constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
    ray_data MetalKernelContext::MetalRTIntersectionLocalPayloadSingleHit &payload [[payload]],
    const uint primitive_id [[primitive_id]],
    const float3 ray_origin [[origin]],
    const float3 ray_direction [[direction]],
    const float ray_tmin [[min_distance]],
    const float ray_tmax [[max_distance]])
{
  return metalrt_local_point_single_hit(launch_params_metal,
                                        payload,
                                        primitive_id,
                                        ray_origin,
                                        ray_direction,
                                        ray_tmin,
                                        ray_tmax,
                                        0.0f);
}

[[intersection(triangle,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] PrimitiveIntersectionResult
__intersection__local_tri_single_hit_mblur(
    ray_data MetalKernelContext::MetalRTIntersectionLocalPayloadSingleHit &payload [[payload]],
#  if defined(__METALRT_MOTION__)
    uint object [[instance_id]],
#  endif
    uint primitive_id [[primitive_id]])
{
  PrimitiveIntersectionResult result;
  result.continue_search = true;
#  if defined(__METALRT_MOTION__)
  result.accept = (payload.self_primitive_id != primitive_id) && (payload.self_object == object);
#  else
  result.accept = (payload.self_primitive_id != primitive_id);
#  endif
  return result;
}

[[intersection(curve,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] PrimitiveIntersectionResult
__intersection__local_curve_single_hit_mblur(
    constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
    ray_data MetalKernelContext::MetalRTIntersectionLocalPayloadSingleHit &payload [[payload]],
#  if defined(__METALRT_MOTION__)
    const uint object [[instance_id]],
    const float time [[time]],
#  endif
    const uint primitive_id [[primitive_id]],
    float distance [[distance]],
    const float3 ray_P [[origin]],
    const float3 ray_D [[direction]],
    float u [[curve_parameter]],
    const float ray_tmin [[min_distance]],
    const float ray_tmax [[max_distance]])
{
  metal::os_log_default.log_debug("__intersection__local_curve_single_hit_mblur");

#  if defined(__METALRT_MOTION__)
  if (payload.self_object != object) {
    PrimitiveIntersectionResult result;
    result.continue_search = true;
    result.accept = false;
    return result;
  }
#  else
  const float time = 0.0f;
#  endif

  // XXX: Needs aimplementation.
  // XXX: No need in time?

  PrimitiveIntersectionResult result;
  result.accept = true;
  result.continue_search = true;
  return result;
}

[[intersection(bounding_box,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] BoundingBoxIntersectionResult
__intersection__local_point_single_hit_mblur(
    constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
    ray_data MetalKernelContext::MetalRTIntersectionLocalPayloadSingleHit &payload [[payload]],
#  if defined(__METALRT_MOTION__)
    const uint object [[instance_id]],
    const float time [[time]],
#  endif
    const uint primitive_id [[primitive_id]],
    const float3 ray_origin [[origin]],
    const float3 ray_direction [[direction]],
    const float ray_tmin [[min_distance]],
    const float ray_tmax [[max_distance]])
{
#  if defined(__METALRT_MOTION__)
  if (payload.self_object != object) {
    BoundingBoxIntersectionResult result;
    result.continue_search = true;
    result.accept = false;
    result.distance = ray_tmax;
    return result;
  }
#  else
  const float time = 0.0f;
#  endif

  return metalrt_local_point_single_hit(launch_params_metal,
                                        payload,
                                        primitive_id,
                                        ray_origin,
                                        ray_direction,
                                        ray_tmin,
                                        ray_tmax,
                                        time);
}

[[intersection(triangle,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data)]] PrimitiveIntersectionResult
__intersection__local_tri(constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
                          ray_data MetalKernelContext::MetalRTIntersectionLocalPayload &payload
                          [[payload]],
                          uint primitive_id [[primitive_id]],
                          float2 barycentrics [[barycentric_coord]],
                          float ray_tmax [[distance]])
{
  return metalrt_local_tri_hit(
      launch_params_metal, payload, primitive_id, barycentrics, ray_tmax, PRIMITIVE_TRIANGLE);
}

[[intersection(curve,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data METALRT_LIMITS)]] PrimitiveIntersectionResult
__intersection__local_curve(constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
                            ray_data MetalKernelContext::MetalRTIntersectionLocalPayload &payload
                            [[payload]],
                            const uint primitive_id [[primitive_id]],
                            const float3 ray_P [[origin]],
                            const float3 ray_D [[direction]],
                            float distance [[distance]],
                            float u [[curve_parameter]])
{
  metal::os_log_default.log_debug("__intersection__local_curve");

  return metalrt_local_curve_hit(
      launch_params_metal, payload, primitive_id, ray_P, ray_D, distance, u);
}

[[intersection(bounding_box,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data)]] BoundingBoxIntersectionResult
__intersection__local_point(constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
                            ray_data MetalKernelContext::MetalRTIntersectionLocalPayload &payload
                            [[payload]],
                            const uint primitive_id [[primitive_id]],
                            const float3 ray_origin [[origin]],
                            const float3 ray_direction [[direction]],
                            const float ray_tmin [[min_distance]],
                            const float ray_tmax [[max_distance]])
{
  return metalrt_local_point_hit(launch_params_metal,
                                 payload,
                                 primitive_id,
                                 ray_origin,
                                 ray_direction,
                                 ray_tmin,
                                 ray_tmax,
                                 0.0f);
}

[[intersection(triangle,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] PrimitiveIntersectionResult
__intersection__local_tri_mblur(
    constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
    ray_data MetalKernelContext::MetalRTIntersectionLocalPayload &payload [[payload]],
    uint primitive_id [[primitive_id]],
#  if defined(__METALRT_MOTION__)
    uint object [[instance_id]],
#  endif
    float2 barycentrics [[barycentric_coord]],
    float ray_tmax [[distance]])
{
#  if defined(__METALRT_MOTION__)
  if (payload.self_object != object) {
    PrimitiveIntersectionResult result;
    result.continue_search = true;
    result.accept = false;
    return result;
  }
#  endif

  return metalrt_local_tri_hit(launch_params_metal,
                               payload,
                               primitive_id,
                               barycentrics,
                               ray_tmax,
                               PRIMITIVE_MOTION_TRIANGLE);
}

[[intersection(curve,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] PrimitiveIntersectionResult
__intersection__local_curve_mblur(
    constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
    ray_data MetalKernelContext::MetalRTIntersectionLocalPayload &payload [[payload]],
#  if defined(__METALRT_MOTION__)
    const uint object [[instance_id]],
    const float time [[time]],
#  endif
    const uint primitive_id [[primitive_id]],
    float distance [[distance]],
    const float3 ray_P [[origin]],
    const float3 ray_D [[direction]],
    float u [[curve_parameter]],
    const float ray_tmin [[min_distance]],
    const float ray_tmax [[max_distance]])
{
  metal::os_log_default.log_debug("__intersection__local_curve_mblur");

#  if defined(__METALRT_MOTION__)
  if (payload.self_object != object) {
    PrimitiveIntersectionResult result;
    result.continue_search = true;
    result.accept = false;
    return result;
  }
#  else
  const float time = 0.0f;
#  endif

  // XXX: Needs aimplementation.
  // XXX: No need in time?

  PrimitiveIntersectionResult result;
  result.accept = true;
  result.continue_search = true;
  return result;
}

[[intersection(bounding_box,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] BoundingBoxIntersectionResult
__intersection__local_point_mblur(
    constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
    ray_data MetalKernelContext::MetalRTIntersectionLocalPayload &payload [[payload]],
#  if defined(__METALRT_MOTION__)
    const uint object [[instance_id]],
    const float time [[time]],
#  endif
    const uint primitive_id [[primitive_id]],
    const float3 ray_origin [[origin]],
    const float3 ray_direction [[direction]],
    const float ray_tmin [[min_distance]],
    const float ray_tmax [[max_distance]])
{
#  if defined(__METALRT_MOTION__)
  if (payload.self_object != object) {
    BoundingBoxIntersectionResult result;
    result.continue_search = true;
    result.accept = false;
    result.distance = ray_tmax;
    return result;
  }
#  else
  const float time = 0.0f;
#  endif

  return metalrt_local_point_hit(launch_params_metal,
                                 payload,
                                 primitive_id,
                                 ray_origin,
                                 ray_direction,
                                 ray_tmin,
                                 ray_tmax,
                                 time);
}

inline Intersection get_intersection(constant KernelParamsMetal &launch_params_metal,
                                     const float t,
                                     const float2 uv,
                                     uint object,
                                     uint prim)
{
  Intersection isect;
  isect.t = t;
  isect.u = uv.x;
  isect.v = uv.y;
  isect.prim = prim;
  isect.object = object;
  isect.type = kernel_data_fetch(objects, object).primitive_type;

#  ifdef __HAIR__
  if (isect.type & PRIMITIVE_CURVE) {
    const KernelCurveSegment segment = kernel_data_fetch(curve_segments, prim);
    isect.type = segment.type;
    isect.prim = segment.prim;
  }
#  endif

  if (isect.type & PRIMITIVE_ANY_POINT) {
    isect.u = 0.0f;
    isect.v = 0.0f;
  }

  return isect;
}

template<uint intersection_type>
bool metalrt_shadow_all_hit(constant KernelParamsMetal &launch_params_metal,
                            ray_data MetalKernelContext::BVHShadowAllPayload &payload,
                            uint object,
                            uint prim,
                            const float2 uv,
                            const float t,
                            const ccl_private Ray *ray = nullptr)
{
#  if defined(__TRANSPARENT_SHADOWS__)
  MetalKernelContext context(launch_params_metal);

  KernelGlobals kg = nullptr;

  const Intersection isect = get_intersection(launch_params_metal, t, uv, object, prim);

#    ifdef __HAIR__
  if constexpr (intersection_type == METALRT_HIT_CURVE) {
    /* Filter out curve end-caps. */
    if (metalrt_curve_skip_end_cap(isect.type, isect.u)) {
      return true;
    }

    if ((isect.type & PRIMITIVE_CURVE) == PRIMITIVE_CURVE_RIBBON) {
      if (!context.curve_ribbon_accept(
              nullptr, isect.u, isect.t, ray, object, isect.prim, isect.type))
      {
        return true;
      }
    }
  }
#    endif /* __HAIR__ */

  constexpr uint enabled_primitive_types = (intersection_type == METALRT_HIT_CURVE) ?
                                               PRIMITIVE_CURVE :
                                               (PRIMITIVE_ALL & ~PRIMITIVE_CURVE);
  return context
      .bvh_shadow_all_anyhit_filter<MetalKernelContext::ISECT_TEST_ALL, enabled_primitive_types>(
          kg, payload.state, payload, payload.base.ray_self, payload.base.ray_visibility, isect);

#  else  /* __TRANSPARENT_SHADOWS__ */
  payload.throughput = zero_float3();
  return false;
#  endif /* __TRANSPARENT_SHADOWS__ */
}

[[intersection(triangle,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] PrimitiveIntersectionResult
__intersection__tri_shadow_all(constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
                               ray_data MetalKernelContext::BVHShadowAllPayload &payload
                               [[payload]],
                               const unsigned int object [[instance_id]],
                               const unsigned int primitive_id [[primitive_id]],
                               const uint primitive_id_offset [[user_instance_id]],
                               const float2 uv [[barycentric_coord]],
                               const float t [[distance]])
{
  uint prim = primitive_id + primitive_id_offset;

  PrimitiveIntersectionResult result;
  result.continue_search = metalrt_shadow_all_hit<METALRT_HIT_TRIANGLE>(
      launch_params_metal, payload, object, prim, uv, t);
  result.accept = !result.continue_search;
  return result;
}

[[intersection(triangle,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] PrimitiveIntersectionResult
__intersection__volume_tri(constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
                           ray_data MetalKernelContext::MetalRTIntersectionShadowPayload &payload
                           [[payload]],
                           const unsigned int object [[instance_id]],
                           const unsigned int primitive_id [[primitive_id]],
                           const uint primitive_id_offset [[user_instance_id]])
{
  PrimitiveIntersectionResult result;
  result.continue_search = true;

  KernelGlobals kg = nullptr;
  MetalKernelContext context(launch_params_metal);

  uint prim = primitive_id + primitive_id_offset;

  if (context.bvh_volume_anyhit_triangle_filter(
          kg, object, prim, payload.self, payload.visibility))
  {
    result.accept = false;
    return result;
  }

  result.accept = true;
  return result;
}

template<typename TReturnType, uint intersection_type>
inline TReturnType metalrt_visibility_test(
    constant KernelParamsMetal &launch_params_metal,
    ray_data MetalKernelContext::MetalRTIntersectionPayload &payload,
    const uint object,
    uint prim,
    const float u,
    const float t = 0.0f,
    const ccl_private Ray *ray = nullptr)
{
  TReturnType result;

  if ((kernel_data_fetch(objects, object).visibility & payload.visibility) == 0) {
    result.accept = false;
    result.continue_search = true;
    return result;
  }

#  ifdef __HAIR__
  if constexpr (intersection_type == METALRT_HIT_CURVE) {
    const KernelCurveSegment segment = kernel_data_fetch(curve_segments, prim);
    int type = segment.type;
    prim = segment.prim;

    /* Filter out curve end-caps. */
    if (metalrt_curve_skip_end_cap(type, u)) {
      result.accept = false;
      result.continue_search = true;
      return result;
    }

    if ((type & PRIMITIVE_CURVE) == PRIMITIVE_CURVE_RIBBON) {
      MetalKernelContext context(launch_params_metal);
      if (!context.curve_ribbon_accept(nullptr, u, t, ray, object, prim, type)) {
        result.accept = false;
        result.continue_search = true;
        return result;
      }
    }
  }
#  endif

  if (payload.self_object == object && payload.self_prim == prim) {
    result.accept = false;
    result.continue_search = true;
    return result;
  }
  result.accept = true;
  result.continue_search = true;
  return result;
}

template<typename TReturnType, uint intersection_type>
inline TReturnType metalrt_visibility_test_shadow(
    constant KernelParamsMetal &launch_params_metal,
    ray_data MetalKernelContext::MetalRTIntersectionShadowPayload &payload,
    const uint object,
    uint prim,
    const float u,
    const float t = 0.0f,
    const ccl_private Ray *ray = nullptr)
{
  TReturnType result;

  if ((kernel_data_fetch(objects, object).visibility & payload.visibility) == 0) {
    result.accept = false;
    return result;
  }

#  ifdef __HAIR__
  if constexpr (intersection_type == METALRT_HIT_CURVE) {
    const KernelCurveSegment segment = kernel_data_fetch(curve_segments, prim);
    int type = segment.type;
    prim = segment.prim;

    /* Filter out curve end-caps. */
    if (metalrt_curve_skip_end_cap(type, u)) {
      result.accept = false;
      result.continue_search = true;
      return result;
    }

    if ((type & PRIMITIVE_CURVE) == PRIMITIVE_CURVE_RIBBON) {
      MetalKernelContext context(launch_params_metal);
      if (!context.curve_ribbon_accept(nullptr, u, t, ray, object, prim, type)) {
        result.accept = false;
        result.continue_search = true;
        return result;
      }
    }
  }
#  endif

  MetalKernelContext context(launch_params_metal);

  /* Shadow ray early termination. */
#  ifdef __SHADOW_LINKING__
  if (context.intersection_skip_shadow_link(nullptr, payload.self, object)) {
    result.accept = false;
    result.continue_search = true;
    return result;
  }
#  endif

  if (context.intersection_skip_self_shadow(payload.self, object, prim)) {
    result.accept = false;
    result.continue_search = true;
    return result;
  }
  else {
    result.accept = true;
    result.continue_search = false;
    return result;
  }

  result.accept = true;
  result.continue_search = true;
  return result;
}

[[intersection(triangle,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] PrimitiveIntersectionResult
__intersection__tri(constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
                    ray_data MetalKernelContext::MetalRTIntersectionPayload &payload [[payload]],
                    const unsigned int object [[instance_id]],
                    const uint primitive_id_offset [[user_instance_id]],
                    const unsigned int primitive_id [[primitive_id]])
{
  PrimitiveIntersectionResult result;
  result.continue_search = true;

  if ((kernel_data_fetch(objects, object).visibility & payload.visibility) == 0) {
    result.accept = false;
    return result;
  }

  result.accept = (payload.self_object != object ||
                   payload.self_prim != (primitive_id + primitive_id_offset));
  return result;
}

[[intersection(triangle,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] PrimitiveIntersectionResult
__intersection__tri_shadow(constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
                           ray_data MetalKernelContext::MetalRTIntersectionShadowPayload &payload
                           [[payload]],
                           const unsigned int object [[instance_id]],
                           const uint primitive_id_offset [[user_instance_id]],
                           const unsigned int primitive_id [[primitive_id]])
{
  uint prim = primitive_id + primitive_id_offset;
  PrimitiveIntersectionResult result =
      metalrt_visibility_test_shadow<PrimitiveIntersectionResult, METALRT_HIT_TRIANGLE>(
          launch_params_metal, payload, object, prim, 0.0f);
  return result;
}

/* Primitive intersection functions. */

[[intersection(curve,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] PrimitiveIntersectionResult
__intersection__curve(constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
                      ray_data MetalKernelContext::MetalRTIntersectionPayload &payload [[payload]],
                      const uint object [[instance_id]],
                      const uint primitive_id [[primitive_id]],
                      const uint primitive_id_offset [[user_instance_id]],
                      float distance [[distance]],
                      const float3 ray_P [[origin]],
                      const float3 ray_D [[direction]],
                      float u [[curve_parameter]],
                      const float ray_tmin [[min_distance]],
                      const float ray_tmax [[max_distance]]
#  if defined(__METALRT_MOTION__)
                      ,
                      const float time [[time]]
#  endif
)
{
  uint prim = primitive_id + primitive_id_offset;

  Ray ray;
  ray.P = ray_P;
  ray.D = ray_D;
#  if defined(__METALRT_MOTION__)
  ray.time = time;
#  endif

  PrimitiveIntersectionResult result =
      metalrt_visibility_test<PrimitiveIntersectionResult, METALRT_HIT_CURVE>(
          launch_params_metal, payload, object, prim, u, distance, &ray);

  return result;
}

[[intersection(curve,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] PrimitiveIntersectionResult
__intersection__curve_shadow(constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
                             ray_data MetalKernelContext::MetalRTIntersectionShadowPayload &payload
                             [[payload]],
                             const uint object [[instance_id]],
                             const uint primitive_id [[primitive_id]],
                             const uint primitive_id_offset [[user_instance_id]],
                             float distance [[distance]],
                             const float3 ray_P [[origin]],
                             const float3 ray_D [[direction]],
                             float u [[curve_parameter]],
                             const float ray_tmin [[min_distance]],
                             const float ray_tmax [[max_distance]]
#  if defined(__METALRT_MOTION__)
                             ,
                             const float time [[time]]
#  endif
)
{
  uint prim = primitive_id + primitive_id_offset;

  Ray ray;
  ray.P = ray_P;
  ray.D = ray_D;
#  if defined(__METALRT_MOTION__)
  ray.time = time;
#  endif

  PrimitiveIntersectionResult result =
      metalrt_visibility_test_shadow<PrimitiveIntersectionResult, METALRT_HIT_CURVE>(
          launch_params_metal, payload, object, prim, u, distance, &ray);

  return result;
}

[[intersection(curve,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] PrimitiveIntersectionResult
__intersection__curve_shadow_all(constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
                                 ray_data MetalKernelContext::BVHShadowAllPayload &payload
                                 [[payload]],
                                 const uint object [[instance_id]],
                                 const uint primitive_id [[primitive_id]],
                                 const uint primitive_id_offset [[user_instance_id]],
                                 const float3 ray_P [[origin]],
                                 const float3 ray_D [[direction]],
#  if defined(__METALRT_MOTION__)
                                 const float time [[time]],
#  endif
                                 float u [[curve_parameter]],
                                 float t [[distance]])
{
  uint prim = primitive_id + primitive_id_offset;

  PrimitiveIntersectionResult result;

  Ray ray;
  ray.P = ray_P;
  ray.D = ray_D;
#  if defined(__METALRT_MOTION__)
  /* TODO(sergey): The time is not really needed.
   * Only ray direction and origin are needed in curve_ribbon_accept(), so there might be a room
   * for cleanup here. */
  ray.time = time;
#  endif

  result.continue_search = metalrt_shadow_all_hit<METALRT_HIT_CURVE>(
      launch_params_metal, payload, object, prim, float2(u, 0), t, &ray);
  result.accept = !result.continue_search;

  return result;
}

#  ifdef __POINTCLOUD__
ccl_device_inline void metalrt_intersection_point_shadow_all(
    constant KernelParamsMetal &launch_params_metal,
    ray_data MetalKernelContext::BVHShadowAllPayload &payload,
    const uint object,
    const uint prim,
    const uint type,
    const float3 ray_P,
    const float3 ray_D,
    float time,
    const float ray_tmin,
    const float ray_tmax,
    thread BoundingBoxIntersectionResult &result)
{
  Intersection isect;
  isect.t = ray_tmax;

  MetalKernelContext context(launch_params_metal);
  if (context.point_or_gsplat_intersect(
          nullptr, &isect, ray_P, ray_D, ray_tmin, isect.t, object, prim, time, type))
  {
    result.continue_search = metalrt_shadow_all_hit<METALRT_HIT_BOUNDING_BOX>(
        launch_params_metal, payload, object, prim, float2(isect.u, isect.v), isect.t);
    result.accept = !result.continue_search;

    if (result.accept) {
      result.distance = isect.t;
    }
  }
}

[[intersection(bounding_box,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] BoundingBoxIntersectionResult
__intersection__point(constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
                      ray_data MetalKernelContext::MetalRTIntersectionPayload &payload [[payload]],
                      const uint object [[instance_id]],
                      const uint primitive_id [[primitive_id]],
                      const uint primitive_id_offset [[user_instance_id]],
                      const float3 ray_origin [[origin]],
                      const float3 ray_direction [[direction]],
#    if defined(__METALRT_MOTION__)
                      const float time [[time]],
#    endif
                      const float ray_tmin [[min_distance]],
                      const float ray_tmax [[max_distance]])
{
  const uint prim = primitive_id + primitive_id_offset;
  const int type = kernel_data_fetch(objects, object).primitive_type;

  BoundingBoxIntersectionResult result;
  result.accept = false;
  result.continue_search = true;
  result.distance = ray_tmax;

  Intersection isect;
  isect.t = ray_tmax;

#    ifndef __METALRT_MOTION__
  const float time = 0.0f;
#    endif

  MetalKernelContext context(launch_params_metal);
  if (context.point_or_gsplat_intersect(
          nullptr, &isect, ray_origin, ray_direction, ray_tmin, isect.t, object, prim, time, type))
  {
    result = metalrt_visibility_test<BoundingBoxIntersectionResult, METALRT_HIT_BOUNDING_BOX>(
        launch_params_metal, payload, object, prim, isect.u);
    if (result.accept) {
      result.distance = isect.t;
    }
  }
  return result;
}

#  endif /* __POINTCLOUD__ */

[[intersection(bounding_box,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] BoundingBoxIntersectionResult
__intersection__point_shadow(constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
                             ray_data MetalKernelContext::MetalRTIntersectionShadowPayload &payload
                             [[payload]],
                             const uint object [[instance_id]],
                             const uint primitive_id [[primitive_id]],
                             const uint primitive_id_offset [[user_instance_id]],
                             const float3 ray_origin [[origin]],
                             const float3 ray_direction [[direction]],
#  if defined(__METALRT_MOTION__)
                             const float time [[time]],
#  endif
                             const float ray_tmin [[min_distance]],
                             const float ray_tmax [[max_distance]])
{
  const uint prim = primitive_id + primitive_id_offset;
  const int type = kernel_data_fetch(objects, object).primitive_type;

  BoundingBoxIntersectionResult result;
  result.accept = false;
  result.continue_search = true;
  result.distance = ray_tmax;

#  ifdef __POINTCLOUD__

  Intersection isect;
  isect.t = ray_tmax;

#    ifndef __METALRT_MOTION__
  const float time = 0.0f;
#    endif

  MetalKernelContext context(launch_params_metal);
  if (context.point_or_gsplat_intersect(
          nullptr, &isect, ray_origin, ray_direction, ray_tmin, isect.t, object, prim, time, type))
  {
    result =
        metalrt_visibility_test_shadow<BoundingBoxIntersectionResult, METALRT_HIT_BOUNDING_BOX>(
            launch_params_metal, payload, object, prim, isect.u);
    if (result.accept) {
      result.distance = isect.t;
    }
  }

#  endif /* __POINTCLOUD__ */

  return result;
}

[[intersection(bounding_box,
               metal::raytracing::triangle_data,
               metal::raytracing::curve_data,
               METALRT_TAGS METALRT_LIMITS)]] BoundingBoxIntersectionResult
__intersection__point_shadow_all(constant KernelParamsMetal &launch_params_metal [[buffer(1)]],
                                 ray_data MetalKernelContext::BVHShadowAllPayload &payload
                                 [[payload]],
                                 const uint object [[instance_id]],
                                 const uint primitive_id [[primitive_id]],
                                 const uint primitive_id_offset [[user_instance_id]],
                                 const float3 ray_origin [[origin]],
                                 const float3 ray_direction [[direction]],
#  if defined(__METALRT_MOTION__)
                                 const float time [[time]],
#  endif
                                 const float ray_tmin [[min_distance]],
                                 const float ray_tmax [[max_distance]])
{
  const uint prim = primitive_id + primitive_id_offset;
  const int type = kernel_data_fetch(objects, object).primitive_type;

  BoundingBoxIntersectionResult result;
  result.accept = false;
  result.continue_search = true;
  result.distance = ray_tmax;

#  ifdef __POINTCLOUD__

  metalrt_intersection_point_shadow_all(launch_params_metal,
                                        payload,
                                        object,
                                        prim,
                                        type,
                                        ray_origin,
                                        ray_direction,
#    if defined(__METALRT_MOTION__)
                                        time,
#    else
                                        0.0f,
#    endif
                                        ray_tmin,
                                        ray_tmax,
                                        result);

#  endif /* __POINTCLOUD__ */

  return result;
}

#endif /* __KERNEL_METALRT__ */
