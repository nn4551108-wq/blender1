/* SPDX-FileCopyrightText: 2011-2022 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "kernel/types.h"

CCL_NAMESPACE_BEGIN

ccl_device ccl_private ShaderClosure *closure_alloc(ccl_private ShaderData *sd,
                                                    const uint size,
                                                    ClosureType type,
                                                    Spectrum weight)
{
  kernel_assert(size <= sizeof(ShaderClosure));
  (void)size;

  if (sd->num_closure_left == 0) {
    return nullptr;
  }

  ccl_private ShaderClosure *sc = &sd->closure[ccl_array_index(sd->num_closure)];

  sc->type = type;
  sc->weight = weight;

  sd->num_closure++;
  sd->num_closure_left--;

  return sc;
}

/* Closures refer to their extra data by their offset from the closure.
 * That way ShaderData does not hold pointers into itself, which prevent GPU
 * compiler optimizations on oneAPI / Intel GPUs.
 * Extra data is allocated from the end of the closure array, so it always follows its closure and
 * the offset is positive. A closure with extra data must therefore be allocated in sd->closure,
 * not be copied, and stay in place once its extra data is allocated, or no longer be used. */
template<typename T>
ccl_device ccl_private T *closure_alloc_extra(ccl_private ShaderData *sd,
                                              ccl_private uint *r_offset,
                                              const int count = 1)
{
  /* Allocate extra space for closure that need more parameters. We allocate
   * in chunks of sizeof(ShaderClosure) starting from the end of the closure
   * array.
   *
   * This lets us keep the same fast array iteration over closures, as we
   * found linked list iteration and iteration with skipping to be slower. */
  kernel_assert(sd->num_closure > 0);
  const int num_extra = ((count * sizeof(T) + sizeof(ShaderClosure) - 1) / sizeof(ShaderClosure));

  if (num_extra > sd->num_closure_left) {
    /* Remove previous closure if it was allocated. */
    sd->num_closure--;
    sd->num_closure_left++;
    return nullptr;
  }

  sd->num_closure_left -= num_extra;

  *r_offset = uint(sd->num_closure_left) + 1;
  return reinterpret_cast<ccl_private T *>(
      sd->closure + ccl_array_index(sd->num_closure + sd->num_closure_left));
}

template<typename T>
ccl_device_inline ccl_private T *closure_extra(ccl_private void *sc, const uint offset)
{
  return reinterpret_cast<ccl_private T *>(static_cast<ccl_private ShaderClosure *>(sc) + offset);
}

template<typename T>
ccl_device_inline const ccl_private T *closure_extra(const ccl_private void *sc, const uint offset)
{
  return reinterpret_cast<const ccl_private T *>(
      static_cast<const ccl_private ShaderClosure *>(sc) + offset);
}

ccl_device_inline float closure_sample_weight(const int runtime_flag, ccl_private Spectrum &weight)
{
  kernel_assert(isfinite_safe(weight));

  /* No negative weights allowed. */
  weight = max(weight, zero_float3());

  const float sample_weight = fabsf(average(weight));

  /* Do not perform weight cutoff for volume shaders, because large volume with low density could
   * still contribute significantly to the scene. It should be up to the volume shader to decide
   * the cutoff. */
  /* Use comparison this way to help dealing with non-finite weight: if the average is not finite
   * we will not allocate new closure. */
  if ((sample_weight >= CLOSURE_WEIGHT_CUTOFF) || (runtime_flag & SR_IS_VOLUME_SHADER_EVAL)) {
    return sample_weight;
  }

  return 0.0f;
}

ccl_device_inline ccl_private ShaderClosure *bsdf_alloc(ccl_private ShaderData *sd,
                                                        const int size,
                                                        Spectrum weight)
{
  const float sample_weight = closure_sample_weight(sd->runtime_flag, weight);
  if (!(sample_weight > 0.0f)) {
    return nullptr;
  }

  ccl_private ShaderClosure *sc = closure_alloc(sd, size, CLOSURE_NONE_ID, weight);
  if (!sc) {
    return nullptr;
  }

  sc->sample_weight = sample_weight;

  return sc;
}

/* Allocate BSDF closures that are possibly used for emission. */
template<class Bsdf>
ccl_device_inline ccl_private Bsdf *bsdf_alloc_maybe_emission(ccl_private ShaderData *sd,
                                                              ccl_private Bsdf *bsdf,
                                                              Spectrum weight)
{
  if (!(closure_sample_weight(sd->runtime_flag, weight) > 0.0f)) {
    return nullptr;
  }

  if ((sd->num_closure_left == 0) && (sd->shader_flag & SD_HAS_EMISSION)) {
    /* When evaluating emission we don't allocate closures, but we still need a valid closure to
     * compute the weight. */
    bsdf->weight = weight;
    return bsdf;
  }

  return (ccl_private Bsdf *)bsdf_alloc(sd, sizeof(Bsdf), weight);
}

CCL_NAMESPACE_END
