/* SPDX-FileCopyrightText: 2019, NVIDIA Corporation
 * SPDX-FileCopyrightText: 2019-2022 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

// clang-format off
#include "kernel/device/optix/compat.h"
#include "kernel/device/optix/globals.h"

#include "kernel/device/gpu/image.h"  /* Texture lookup uses normal CUDA intrinsics. */

#include "kernel/tables.h"

#include "kernel/integrator/state.h"
#include "kernel/integrator/state_flow.h"
#include "kernel/integrator/state_util.h"

#include "kernel/integrator/intersect_closest.h"
#include "kernel/integrator/intersect_shadow.h"
#include "kernel/integrator/intersect_subsurface.h"
#include "kernel/integrator/intersect_volume_stack.h"
#include "kernel/integrator/intersect_dedicated_light.h"
// clang-format on

extern "C" __global__ void __raygen__kernel_optix_integrator_intersect_closest()
{
  const int global_index = optixGetLaunchIndex().x;
  const int path_index = (kernel_params.path_index_array) ?
                             kernel_params.path_index_array[global_index] :
                             global_index;
  integrator_intersect_closest(nullptr, path_index, kernel_params.render_buffer);
}

extern "C" __global__ void __raygen__kernel_optix_integrator_intersect_shadow()
{
  const int global_index = optixGetLaunchIndex().x;
  const int path_index = (kernel_params.path_index_array) ?
                             kernel_params.path_index_array[global_index] :
                             global_index;
  integrator_intersect_shadow(nullptr, path_index);
}

extern "C" __global__ void __raygen__kernel_optix_integrator_intersect_subsurface()
{
  const int global_index = optixGetLaunchIndex().x;
#if 0
  const int path_index = (kernel_params.path_index_array) ?
                             kernel_params.path_index_array[global_index] :
                             global_index;
  integrator_intersect_subsurface(nullptr, path_index);
#else
  /* Approximate the number of concurrent threads that can be used as persistent threads. */
  unsigned int num_multiprocessors;
  asm("mov.u32 %0, %%nsmid;" : "=r"(num_multiprocessors));
  unsigned int num_warps;
  asm("mov.u32 %0, %%nwarpid;" : "=r"(num_warps));

  const int work_size = optixGetLaunchDimensions().x;
  const int num_persistent_threads = min(work_size,
                                         /* Number of threads is limited by available registers. */
                                         min(32 * num_warps, 65536 / 128) * num_multiprocessors);

  if (global_index >= num_persistent_threads) {
    return;
  }

  /* Persistent threads fetch work indices until the work size is reached.
   * This is done to avoid idle threads due to varying random walk path lengths. */
  int work_index;
  static int work_counter = 0;

  for (;;) {
    work_index = atomic_fetch_and_add_uint32(&work_counter, 1);
    if (work_index >= work_size) {
      if (work_index == work_size + num_persistent_threads - 1) {
        /* This is the last thread to exit, reset the counter for next launch. */
        work_counter = 0;
      }
      break;
    }

    const int path_index = (kernel_params.path_index_array) ?
                               kernel_params.path_index_array[work_index] :
                               work_index;
    integrator_intersect_subsurface(nullptr, path_index);
  }
#endif
}

extern "C" __global__ void __raygen__kernel_optix_integrator_intersect_volume_stack()
{
  const int global_index = optixGetLaunchIndex().x;
  const int path_index = (kernel_params.path_index_array) ?
                             kernel_params.path_index_array[global_index] :
                             global_index;
  integrator_intersect_volume_stack(nullptr, path_index);
}

extern "C" __global__ void __raygen__kernel_optix_integrator_intersect_dedicated_light()
{
  const int global_index = optixGetLaunchIndex().x;
  const int path_index = (kernel_params.path_index_array) ?
                             kernel_params.path_index_array[global_index] :
                             global_index;
  integrator_intersect_dedicated_light(nullptr, path_index);
}
