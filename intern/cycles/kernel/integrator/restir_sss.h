/* SPDX-FileCopyrightText: 2026 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "kernel/closure/bssrdf.h"
#include "kernel/types.h"

CCL_NAMESPACE_BEGIN

#ifdef __SUBSURFACE__

/* Entry point of a disk SSS pixel. */
struct RestirSssEntry { // Written by film_write_restir_sss_entry()
  float3 P;
  float3 N;
  Spectrum radius;
  Spectrum throughput;
};

/* Reads the entry from an exit record. Returns false if the pixel has no disk SSS entry. */
ccl_device_inline bool restir_sss_entry_unpack(const ccl_global float *record,
                                               ccl_private RestirSssEntry *entry)
{
  if (record == nullptr || record[RESTIR_SSS_ENTRY_VALID] != 1.0f) {
    return false;
  }

  const ccl_global float *p = record + RESTIR_SSS_ENTRY_POSITION;
  const ccl_global float *n = record + RESTIR_SSS_ENTRY_NORMAL;
  const ccl_global float *r = record + RESTIR_SSS_ENTRY_RADIUS;
  const ccl_global float *t = record + RESTIR_SSS_ENTRY_THROUGHPUT;

  entry->P = make_float3(p[0], p[1], p[2]);
  entry->N = make_float3(n[0], n[1], n[2]);
  entry->radius = rgb_to_spectrum(make_float3(r[0], r[1], r[2]));
  entry->throughput = rgb_to_spectrum(make_float3(t[0], t[1], t[2]));
  return true;
}

ccl_device_inline float restir_sss_luminance(KernelGlobals kg, const Spectrum value)
{
  return dot(spectrum_to_rgb(value), float4_to_float3(kernel_data.film.rgb_to_y));
}

/* What the entry contributes to an exit point: the entry throughput times the profile the disk
 * method effectively applies. The light at the exit comes on top of this. */
ccl_device_inline Spectrum restir_sss_exit_contribution(const RestirSssEntry &entry,
                                                        const float3 exit_P,
                                                        const float3 exit_Ng)
{
  return entry.throughput *
         bssrdf_disk_exit_profile(entry.radius, entry.P, entry.N, exit_P, exit_Ng);
}

/* Target of an exit point for the pixel that owns the entry. */
ccl_device_inline float restir_sss_exit_target(KernelGlobals kg,
                                               const RestirSssEntry &entry,
                                               const float3 exit_P,
                                               const float3 exit_Ng)
{
  return restir_sss_luminance(kg, restir_sss_exit_contribution(entry, exit_P, exit_Ng));
}

/* Target of an (exit point, light) sample for the pixel that owns the entry. */
ccl_device_inline float restir_sss_sample_target(KernelGlobals kg,
                                                 const RestirSssEntry &entry,
                                                 const float3 exit_P,
                                                 const float3 exit_Ng,
                                                 const Spectrum radiance)
{
  return restir_sss_luminance(
        kg, restir_sss_exit_contribution(entry, exit_P, exit_Ng) * radiance);
}

/* Weight of the exit point the disk sampler generated for this pixel, relative to the target. */
ccl_device_inline float restir_sss_exit_weight(KernelGlobals kg,
                                               const RestirSssEntry &entry,
                                               const ccl_global float *record,
                                               const float3 exit_P,
                                               const float3 exit_Ng)
{
  const float target = restir_sss_exit_target(kg, entry, exit_P, exit_Ng);
  const float3 exit_throughput = make_float3(record[RESTIR_SSS_EXIT_THROUGHPUT],
                                             record[RESTIR_SSS_EXIT_THROUGHPUT + 1],
                                             record[RESTIR_SSS_EXIT_THROUGHPUT + 2]);
  const float generated = restir_sss_luminance(kg, rgb_to_spectrum(exit_throughput));

  return (target > 0.0f) ? generated / target : 0.0f;
}

#endif /* __SUBSURFACE__ */

CCL_NAMESPACE_END
