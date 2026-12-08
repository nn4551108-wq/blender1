/* SPDX-FileCopyrightText: 2011-2026 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#define WITH_OSL

/* Volume shading raygens for OSL, loaded as a separate optix module so they
 * can be compiled in parallel with the base OSL module and skipped for
 * scenes without volumes. */

#include "kernel/device/optix/compat.h"
#include "kernel/device/optix/globals.h"

#include "kernel/film/data_passes.h"

#include "kernel/integrator/shade_volume.h"

extern "C" __global__ void __raygen__kernel_optix_integrator_shade_volume()
{
  /* Persistent threads fetch work until done, see the GPU kernel. */
  for (;;) {
    const int work_index = int(atomic_fetch_and_add_uint32(kernel_params.work_counter, 1));
    if (work_index >= kernel_params.work_size) {
      break;
    }

    const int path_index = (kernel_params.path_index_array) ?
                               kernel_params.path_index_array[work_index] :
                               work_index;
    integrator_shade_volume(nullptr, path_index, kernel_params.render_buffer);
  }
}

extern "C" __global__ void __raygen__kernel_optix_integrator_shade_volume_ray_marching()
{
  /* Persistent threads fetch work until done, see the GPU kernel. */
  for (;;) {
    const int work_index = int(atomic_fetch_and_add_uint32(kernel_params.work_counter, 1));
    if (work_index >= kernel_params.work_size) {
      break;
    }

    const int path_index = (kernel_params.path_index_array) ?
                               kernel_params.path_index_array[work_index] :
                               work_index;
    integrator_shade_volume_ray_marching(nullptr, path_index, kernel_params.render_buffer);
  }
}
