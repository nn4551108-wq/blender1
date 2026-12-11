/* SPDX-FileCopyrightText: 2011-2022 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#include "integrator/path_trace_work_cpu.h"

#include "device/cpu/kernel.h"
#include "device/device.h"

#ifdef WITH_CYCLES_DEBUG
#  include "kernel/film/write.h"
#endif

#include "kernel/integrator/path_state.h"

#include "integrator/pass_accessor_cpu.h"
#include "integrator/path_trace_display.h"

#include "scene/scene.h"
#include "session/buffers.h"

#include "util/tbb.h"
#include "util/time.h"

CCL_NAMESPACE_BEGIN

/* Create TBB arena for execution of path tracing and rendering tasks. */
static inline tbb::task_arena local_tbb_arena_create(const Device *device)
{
  /* TODO: limit this to number of threads of CPU device, it may be smaller than
   * the system number of threads when we reduce the number of CPU threads in
   * CPU + GPU rendering to dedicate some cores to handling the GPU device. */
  return tbb::task_arena(device->info.cpu_threads);
}

/* Get ThreadKernelGlobalsCPU for the current thread. */
static inline ThreadKernelGlobalsCPU *kernel_thread_globals_get( // !!!(Tri): warning: unused function 'kernel_thread_globals_get'
    vector<ThreadKernelGlobalsCPU> &kernel_thread_globals)
{
  const int thread_index = tbb::this_task_arena::current_thread_index();
  DCHECK_GE(thread_index, 0);
  DCHECK_LE(thread_index, kernel_thread_globals.size());

  return &kernel_thread_globals[thread_index];
}

PathTraceWorkCPU::PathTraceWorkCPU(Device *device,
                                   Film *film,
                                   DeviceScene *device_scene,
                                   const bool *cancel_requested_flag)
    : PathTraceWork(device, film, device_scene, cancel_requested_flag),
      kernels_(Device::get_cpu_kernels())
{
  DCHECK_EQ(device->info.type, DEVICE_CPU);
}

void PathTraceWorkCPU::init_execution()
{
  /* Acquire thread globals, updating all data pointers. */
  kernel_thread_globals_ = device_->acquire_cpu_kernel_thread_globals();
}

void PathTraceWorkCPU::deinit_execution()
{
  device_->release_cpu_kernel_thread_globals();
  kernel_thread_globals_ = nullptr;
}

void PathTraceWorkCPU::setup_work_tile(KernelWorkTile &work_tile,
                                       const int64_t work_index,
                                       const int64_t image_width,
                                       const int64_t image_height,
                                       const int start_sample,
                                       const int sample_offset)
{
  const int y = work_index / image_width;
  const int x = work_index - y * image_width;

  work_tile.min_x = effective_buffer_params_.full_x;
  work_tile.min_y = effective_buffer_params_.full_y;
  work_tile.max_x = effective_buffer_params_.full_x + image_width - 1;
  work_tile.max_y = effective_buffer_params_.full_y + image_height - 1;
  work_tile.x = effective_buffer_params_.full_x + x;
  work_tile.y = effective_buffer_params_.full_y + y;
  work_tile.w = 1;
  work_tile.h = 1;
  work_tile.start_sample = start_sample;
  work_tile.sample_offset = sample_offset;
  work_tile.num_samples = 1;
  work_tile.offset = effective_buffer_params_.offset;
  work_tile.stride = effective_buffer_params_.stride;

  work_tile.restir_iteration = 0;
  work_tile.setup_restir = false;
  work_tile.setup_temporal = false;
  work_tile.final_evaluation = false;
}

void PathTraceWorkCPU::initial_resampling(const int64_t image_width,
                                          const int64_t image_height,
                                          const int start_sample,
                                          const int sample_offset)
{
  const int64_t total_pixels_num = image_width * image_height;

  parallel_for(int64_t(0), total_pixels_num, [&](int64_t work_index) {
    if (is_cancel_requested()) {
      return;
    }

    KernelWorkTile work_tile;
    setup_work_tile(work_tile, work_index, image_width, image_height, start_sample, sample_offset);

    ThreadKernelGlobalsCPU *kernel_globals = kernel_thread_globals_->data();

    render_samples_full_pipeline(kernel_globals, work_tile); // Total darkness if commented out
  });
}

void PathTraceWorkCPU::temporal_resampling(const int64_t image_width,
                                           const int64_t image_height,
                                           const int start_sample,
                                           const int sample_offset)
{
  const int64_t total_pixels_num = image_width * image_height;

  parallel_for(int64_t(0), total_pixels_num, [&](int64_t work_index) {
    if (is_cancel_requested()) {
      return;
    }

    KernelWorkTile work_tile;
    setup_work_tile(work_tile, work_index, image_width, image_height, start_sample, sample_offset);

    ThreadKernelGlobalsCPU *kernel_globals = kernel_thread_globals_->data(); // !!!: Unused

    render_samples_temporal_resampling(kernel_globals, work_tile); // Not the dimming issue!
  });
}

// !!!(Tri): Only Spatial Resampling calls render_samples_direct_illumination() which calls -> integrator_restir()
void PathTraceWorkCPU::spatial_resampling(const int64_t image_width,
                                          const int64_t image_height,
                                          const int start_sample,
                                          const int sample_offset,
                                          const int iteration)
{
  const int64_t total_pixels_num = image_width * image_height;

  parallel_for(int64_t(0), total_pixels_num, [&](int64_t work_index) {
    if (is_cancel_requested()) {
      return;
    }

    KernelWorkTile work_tile;
    setup_work_tile(work_tile, work_index, image_width, image_height, start_sample, sample_offset);

    ThreadKernelGlobalsCPU *kernel_globals = kernel_thread_globals_->data();

    render_samples_direct_illumination(kernel_globals, work_tile, iteration);
  });
}

void PathTraceWorkCPU::evaluate_final_samples(const int64_t image_width,
                                              const int64_t image_height,
                                              const int start_sample,
                                              const int sample_offset,
                                              const int iteration)
{
  const int64_t total_pixels_num = image_width * image_height;

  parallel_for(int64_t(0), total_pixels_num, [&](int64_t work_index) {
    if (is_cancel_requested()) {
      return;
    }

    KernelWorkTile work_tile;
    setup_work_tile(work_tile, work_index, image_width, image_height, start_sample, sample_offset);

    ThreadKernelGlobalsCPU *kernel_globals = kernel_thread_globals_->data();

    render_samples_evaluate_final(kernel_globals, work_tile, iteration);
    ++work_tile.start_sample;
  });
}

void PathTraceWorkCPU::render_samples(RenderStatistics &statistics,
                                      const int start_sample,
                                      const int samples_num, // !!!(Tri): Unused!
                                      const int sample_offset)
{
  const int64_t image_width = effective_buffer_params_.width;
  const int64_t image_height = effective_buffer_params_.height;

  if (device_->profiler.active()) {
    for (ThreadKernelGlobalsCPU &kernel_globals : *kernel_thread_globals_) {
      kernel_globals.start_profiling();
    }
  }

  tbb::task_arena local_arena = local_tbb_arena_create(device_);

  /* Initial Resampling. */
  local_arena.execute(
      [&] { initial_resampling(image_width, image_height, start_sample, sample_offset); });

  /* Temporal Resampling: runs before spatial regardless of its 
   * iteration count, since temporal and spatial reuse are orthogonal settings. */
  if (device_scene_->data.integrator.use_restir &&
      device_scene_->data.integrator.restir_temporal_frame_count > 0)
  {
    /* Invoked once per render_pipeline()->path_trace()->work-dispatch. */
    restir_init_kernel_globals();

// for (ThreadKernelGlobalsCPU &kg : *kernel_thread_globals_) { // !!!: DEBUG ONLY
//   ccl_debug_printf(
//       "TEMPORAL KG PTR: surface=%p expected=%p\n",
//       kg.restir_prev_reprojection_surface,
//       restir_prev_reprojection_surface_.data());
// }

    local_arena.execute(
        [&] { temporal_resampling(image_width, image_height, start_sample, sample_offset); });
  }

  /* TODO(Tri): spatial resampling makes adaptive sampling (noise threshold) fail.
     Possibly the whole ReSTIR? */

  /* Spatial Resampling. */
  int i = 0;
  if (device_scene_->data.integrator.use_restir) {
    for (; i < device_scene_->data.integrator.restir_spatial_iterations; i++) {
      local_arena.execute(
          [&] { spatial_resampling(image_width, image_height, start_sample, sample_offset, i); });
    }

    local_arena.execute([&] { 
      evaluate_final_samples(image_width, image_height, start_sample, sample_offset, i);
    });
  }

  if (device_->profiler.active()) {
    for (ThreadKernelGlobalsCPU &kernel_globals : *kernel_thread_globals_) {
      kernel_globals.stop_profiling();
    }
  }

// { // !!!: DEBUG ONLY
//   const KernelFilm &f = device_scene_->data.film;
//   if (f.pass_volume_direct != PASS_UNUSED) {
//     const float *rb = buffers_->buffer.data();
//     const size_t n = size_t(image_width) * image_height;
//     double sum = 0.0;
//     for (size_t i = 0; i < n; i++) {
//       const float *p = rb + i * f.pass_stride + f.pass_volume_direct;
//       sum += double(p[0]) + double(p[1]) + double(p[2]);
//     }
//     printf("render_samples(): VOLDIRECT mean_per_pixel=%f sample_start=%d\n", 
//         sum / double(n), start_sample);
//   }

//   // const size_t px = 250; // Check a proper pixel on a flat colored diffuse surface
//   // const float *p = buffers_->buffer.data() + px * f.pass_stride;
//   // printf("CHK start_sample=%d samples_num=%d count_pass=%f diffcolor_r=%f\n",
//   //        start_sample, samples_num,
//   //        (f.pass_sample_count != PASS_UNUSED) ? p[f.pass_sample_count] : -1.0f,
//   //        (f.pass_diffuse_color != PASS_UNUSED) ? p[f.pass_diffuse_color] : -1.0f);
// }
// {
//   const KernelFilm &f = device_scene_->data.film;
//   const float *rb = buffers_->buffer.data();
//   const size_t n = size_t(image_width) * image_height;
//   double color = 0.0, count = 0.0;
//   size_t hit = 0;
//   for (size_t i = 0; i < n; i++) {
//     const float *p = rb + i * f.pass_stride;
//     if (f.pass_diffuse_color != PASS_UNUSED && p[f.pass_diffuse_color] > 0.0f) {
//       color += p[f.pass_diffuse_color];
//       hit++;
//     }
//     if (f.pass_sample_count != PASS_UNUSED) {
//       count += double(reinterpret_cast<const uint32_t *>(p)[f.pass_sample_count]);
//     }
//   }
//   printf("CHK start=%d hit=%zu mean_diffR=%f mean_count=%f stride=%d off_diffcol=%d off_count=%d\n",
//          start_sample, hit, hit ? color / hit : 0.0, count / double(n), f.pass_stride,
//          f.pass_diffuse_color, f.pass_sample_count);
// }

  statistics.occupancy = 1.0f;
}

void PathTraceWorkCPU::render_samples_full_pipeline(ThreadKernelGlobalsCPU *kernel_globals,
                                                    const KernelWorkTile &work_tile)
{
  const bool has_bake = device_scene_->data.bake.use;

  IntegratorStateCPU integrator_states[2];

  IntegratorStateCPU *state = &integrator_states[0];
  IntegratorStateCPU *shadow_catcher_state = nullptr;

  INTEGRATOR_STATE_WRITE(state, path, setup_restir) = false;
  INTEGRATOR_STATE_WRITE(state, path, setup_temporal) = false;
  INTEGRATOR_STATE_WRITE(state, path, final_evaluation) = false;

  if (device_scene_->data.integrator.has_shadow_catcher) {
    shadow_catcher_state = &integrator_states[1];
    path_state_init_queues(shadow_catcher_state);
  }

  KernelWorkTile sample_work_tile = work_tile;

  sample_work_tile.restir_iteration = 0;
  sample_work_tile.setup_restir = false;
  sample_work_tile.final_evaluation = false;

  float *render_buffer = buffers_->buffer.data();

  fast_timer render_timer;

  if (is_cancel_requested()) {
    return;
  }

  if (has_bake) {
    if (!kernels_.integrator_init_from_bake(
            kernel_globals, state, &sample_work_tile, render_buffer))
    {
      return;
    }
  }
  else {
    if (!kernels_.integrator_init_from_camera(
            kernel_globals, state, &sample_work_tile, render_buffer))
    {
      return;
    }
  }

#if defined(WITH_PATH_GUIDING)
  if (kernel_globals->data.integrator.train_guiding) {
    assert(kernel_globals->opgl_path_segment_storage);
    assert(kernel_globals->opgl_path_segment_storage->GetNumSegments() == 0);

    kernels_.integrator_megakernel(kernel_globals, state, render_buffer);

    /* Push the generated sample data to the global sample data storage. */
    guiding_push_sample_data_to_global_storage(kernel_globals, state, render_buffer);

    /* No training for shadow catcher paths. */
    if (shadow_catcher_state) {
      kernel_globals->data.integrator.train_guiding = false;
      kernels_.integrator_megakernel(kernel_globals, shadow_catcher_state, render_buffer);
      kernel_globals->data.integrator.train_guiding = true;
    }
  }
  else
#endif
  {
    kernels_.integrator_megakernel(kernel_globals, state, render_buffer);
    if (shadow_catcher_state) {
      kernels_.integrator_megakernel(kernel_globals, shadow_catcher_state, render_buffer);
    }
  }

  if (kernel_globals->data.film.pass_render_time != PASS_UNUSED) {
    uint64_t time;
    if (render_timer.lap(time)) {
      ccl_global float *buffer = render_buffer + (uint64_t)state->path.render_pixel_index *
                                                      kernel_globals->data.film.pass_stride;
      *(buffer + kernel_globals->data.film.pass_render_time) += float(time);
    }
  }
}

void PathTraceWorkCPU::render_samples_temporal_resampling(ThreadKernelGlobalsCPU *kernel_globals,
                                                          const KernelWorkTile &work_tile)
{
  IntegratorStateCPU integrator_states[2];
  IntegratorStateCPU *state = &integrator_states[0];

  INTEGRATOR_STATE_WRITE(state, path, setup_temporal) = true;
  INTEGRATOR_STATE_WRITE(state, path, setup_restir) = false;
  INTEGRATOR_STATE_WRITE(state, path, setup_temporal) = true;
  INTEGRATOR_STATE_WRITE(state, path, final_evaluation) = false;

  KernelWorkTile sample_work_tile = work_tile;
  sample_work_tile.setup_temporal = true;
  sample_work_tile.setup_restir = false;
  sample_work_tile.final_evaluation = false;

  float *render_buffer = buffers_->buffer.data();

  if (is_cancel_requested()) {
    return;
  }

  if (!kernels_.integrator_init_from_camera(
          kernel_globals, state, &sample_work_tile, render_buffer))
  {
    return;
  }

  kernels_.integrator_restir_temporal(kernel_globals, state, &sample_work_tile, render_buffer);
}

void PathTraceWorkCPU::render_samples_direct_illumination(ThreadKernelGlobalsCPU *kernel_globals,
                                                          const KernelWorkTile &work_tile,
                                                          const int iteration)
{
  IntegratorStateCPU integrator_states[2];

  IntegratorStateCPU *state = &integrator_states[0];

  INTEGRATOR_STATE_WRITE(state, path, spatial_iteration) = iteration;
  INTEGRATOR_STATE_WRITE(state, path, setup_restir) = true;
  INTEGRATOR_STATE_WRITE(state, path, setup_temporal) = false;
  INTEGRATOR_STATE_WRITE(state, path, final_evaluation) = false;

  KernelWorkTile sample_work_tile = work_tile;

  sample_work_tile.restir_iteration = iteration;
  sample_work_tile.setup_restir = true;
  sample_work_tile.final_evaluation = false;

  float *render_buffer = buffers_->buffer.data();

  if (is_cancel_requested()) {
    return;
  }

  if (!kernels_.integrator_init_from_camera(
          kernel_globals, state, &sample_work_tile, render_buffer))
  {
    return;
  }

  assert(INTEGRATOR_STATE(state, path, spatial_iteration) == iteration);
  assert(INTEGRATOR_STATE(state, path, setup_restir));
  assert(!INTEGRATOR_STATE(state, path, final_evaluation));

  kernels_.integrator_restir(kernel_globals, state, &sample_work_tile, render_buffer);
}

void PathTraceWorkCPU::render_samples_evaluate_final(ThreadKernelGlobalsCPU *kernel_globals,
                                                     const KernelWorkTile &work_tile,
                                                     const int iteration)
{
  IntegratorStateCPU integrator_states[2];

  IntegratorStateCPU *state = &integrator_states[0];

  INTEGRATOR_STATE_WRITE(state, path, spatial_iteration) = iteration;
  INTEGRATOR_STATE_WRITE(state, path, setup_restir) = false;
  INTEGRATOR_STATE_WRITE(state, path, setup_temporal) = false;
  INTEGRATOR_STATE_WRITE(state, path, final_evaluation) = true;

  KernelWorkTile sample_work_tile = work_tile;

  sample_work_tile.restir_iteration = iteration;
  sample_work_tile.setup_restir = false;
  sample_work_tile.final_evaluation = true;

  float *render_buffer = buffers_->buffer.data();

  if (is_cancel_requested()) {
    return;
  }

  if (!kernels_.integrator_init_from_camera(
          kernel_globals, state, &sample_work_tile, render_buffer))
  {
    return;
  }

  kernels_.integrator_megakernel(kernel_globals, state, render_buffer);
}

// TODO(Tri): Handle every reset (viewport nav, res divider drops)? Will it capture mid-refinement garbage in that case?
/* Called once per completed animation frame. Writes through the externally-owned
 * temporal pointers. 
 * For volumes this stores only the LAST SAMPLE's scatter record and final reservoir.
 * Every sample of the next frame resamples against that single history. */
void PathTraceWorkCPU::save_restir_temporal_history()
{
  if (restir_prev_reprojection_surface_ == nullptr) {
    return; /* Temporal-frame reuse disabled, or not yet bound. */
  }

printf("CPU::save_restir_temporal_history(): surf=%p vol_rec=%p vol_res=%p\n",
  (void *)restir_prev_reprojection_surface_, (void *)restir_prev_volume_record_, (void *)restir_prev_volume_reservoir_);

  const float *render_buffer = buffers_->buffer.data();
  const int pass_stride = device_scene_->data.film.pass_stride;
  const size_t num_pixels = (size_t)effective_buffer_params_.width *
                            effective_buffer_params_.height;

  for (size_t i = 0; i < num_pixels; i++) {
    memcpy(&restir_prev_reprojection_surface_[i * RESTIR_REPROJECTION_SURFACE_STRIDE],
           render_buffer + i * pass_stride + device_scene_->data.film.pass_restir_reprojection_surface,
           RESTIR_REPROJECTION_SURFACE_STRIDE * sizeof(float));

// if (i == 359) {
//   ccl_debug_printf("SAVE CHECK: index=%zu valid=%f\n",
//       i, restir_prev_reprojection_surface_[i * RESTIR_REPROJECTION_SURFACE_STRIDE + 6]);
// }

// if (restir_prev_reprojection_surface_[i * RESTIR_REPROJECTION_SURFACE_STRIDE + 6] > 0.0f) { // is_valid
// ccl_debug_printf( // !!!: the reservoir side of the pipeline can be trusted
//     "restir_prev_reprojection_surface_[%zu]: \nN=(%f,%f,%f) depth=%f motion=(%f,%f) valid=%f\n\n",
//     i,
//     (double)restir_prev_reprojection_surface_[i * RESTIR_REPROJECTION_SURFACE_STRIDE + 0],
//     (double)restir_prev_reprojection_surface_[i * RESTIR_REPROJECTION_SURFACE_STRIDE + 1],
//     (double)restir_prev_reprojection_surface_[i * RESTIR_REPROJECTION_SURFACE_STRIDE + 2],
//     (double)restir_prev_reprojection_surface_[i * RESTIR_REPROJECTION_SURFACE_STRIDE + 3],
//     (double)restir_prev_reprojection_surface_[i * RESTIR_REPROJECTION_SURFACE_STRIDE + 4],
//     (double)restir_prev_reprojection_surface_[i * RESTIR_REPROJECTION_SURFACE_STRIDE + 5],
//     (double)restir_prev_reprojection_surface_[i * RESTIR_REPROJECTION_SURFACE_STRIDE + 6]);
// }

    memcpy(&restir_prev_temporal_reservoir_[i * RESTIR_RESERVOIR_STRIDE],
           render_buffer + i * pass_stride + device_scene_->data.film.pass_restir_temporal_history_reservoir,
           RESTIR_RESERVOIR_STRIDE * sizeof(float));

// if (restir_prev_temporal_reservoir_[i * RESTIR_RESERVOIR_STRIDE + 5] > 0) { // W > 0
// ccl_debug_printf(
//     "restir_prev_temporal_reservoir_[%zu]: \n"
//     "type=%f flags=%f object=%f prim=%f param=(%f,%f) W=%f L=%f M=%f\n\n",
//     i,
//     (double)restir_prev_temporal_reservoir_[i * RESTIR_RESERVOIR_STRIDE + 0],
//     (double)restir_prev_temporal_reservoir_[i * RESTIR_RESERVOIR_STRIDE + 1],
//     (double)restir_prev_temporal_reservoir_[i * RESTIR_RESERVOIR_STRIDE + 2],
//     (double)restir_prev_temporal_reservoir_[i * RESTIR_RESERVOIR_STRIDE + 3],
//     (double)restir_prev_temporal_reservoir_[i * RESTIR_RESERVOIR_STRIDE + 4],
//     (double)restir_prev_temporal_reservoir_[i * RESTIR_RESERVOIR_STRIDE + 5],
//     (double)restir_prev_temporal_reservoir_[i * RESTIR_RESERVOIR_STRIDE + 6],
//     (double)restir_prev_temporal_reservoir_[i * RESTIR_RESERVOIR_STRIDE + 7],
//     (double)restir_prev_temporal_reservoir_[i * RESTIR_RESERVOIR_STRIDE + 8]);
// }

    memcpy(&restir_prev_surface_data_[i * RESTIR_PREV_SURFACE_DATA_STRIDE],
           render_buffer + i * pass_stride + device_scene_->data.film.pass_surface_data,
           RESTIR_PREV_SURFACE_DATA_STRIDE * sizeof(float));

// if (restir_prev_surface_data_[i * RESTIR_PREV_SURFACE_DATA_STRIDE + 3] > 0.0f) {
//   ccl_debug_printf(
//       "restir_prev_surface_data_[%zu]: \n"
//       "path_flag=%f u=%f v=%f type=%f object=%f prim=%f lcg_state=%f time=%f\n\n",
//       i,
//       (double)restir_prev_surface_data_[i * RESTIR_PREV_SURFACE_DATA_STRIDE + 0],
//       (double)restir_prev_surface_data_[i * RESTIR_PREV_SURFACE_DATA_STRIDE + 1],
//       (double)restir_prev_surface_data_[i * RESTIR_PREV_SURFACE_DATA_STRIDE + 2],
//       (double)restir_prev_surface_data_[i * RESTIR_PREV_SURFACE_DATA_STRIDE + 3],
//       (double)restir_prev_surface_data_[i * RESTIR_PREV_SURFACE_DATA_STRIDE + 4],
//       (double)restir_prev_surface_data_[i * RESTIR_PREV_SURFACE_DATA_STRIDE + 5],
//       (double)restir_prev_surface_data_[i * RESTIR_PREV_SURFACE_DATA_STRIDE + 6],
//       (double)restir_prev_surface_data_[i * RESTIR_PREV_SURFACE_DATA_STRIDE + 7]);
// }

  } // End of the per-pixel surface loop

 /* Temporal GI save block. */
  if (restir_prev_pt_reservoir_ != nullptr &&
      device_scene_->data.film.pass_restir_pt_history_reservoir != PASS_UNUSED)
  {
    const int history_offset = device_scene_->data.film.pass_restir_pt_history_reservoir;
    size_t valid = 0;

    for (size_t i = 0; i < num_pixels; i++) {
      memcpy(&restir_prev_pt_reservoir_[i * RESTIR_PT_STRIDE],
             render_buffer + i * pass_stride + history_offset,
             RESTIR_PT_STRIDE * sizeof(float));

      valid += (restir_prev_pt_reservoir_[i * RESTIR_PT_STRIDE + RESTIR_PT_PDF] > 0.0f);
    }
    ccl_debug_printf("save_restir_temporal_history(): gi_history_valid=%zu: num_pixels=%zu\n",
                     valid, num_pixels);
  }
// !!!: DEBUG ONLY
  else {
    ccl_debug_printf("save_restir_temporal_history(): failed! restir_prev_pt_reservoir_ == nullptr ? %d\n",
                     restir_prev_pt_reservoir_ == nullptr);
  }

  if (restir_prev_volume_record_ != nullptr && restir_prev_volume_reservoir_ != nullptr) {
    const KernelFilm &film = device_scene_->data.film;
    size_t valid = 0;

    if (film.pass_restir_volume_record != PASS_UNUSED &&
        film.pass_restir_volume_history != PASS_UNUSED)
    {
      for (size_t i = 0; i < num_pixels; i++) {
        const float *pixel = render_buffer + i * pass_stride;

        memcpy(&restir_prev_volume_record_[i * RESTIR_VOLUME_RECORD_STRIDE],
               pixel + film.pass_restir_volume_record,
               RESTIR_VOLUME_RECORD_STRIDE * sizeof(float));
        memcpy(&restir_prev_volume_reservoir_[i * RESTIR_VOLUME_RESERVOIR_STRIDE],
               pixel + film.pass_restir_volume_history,
               RESTIR_VOLUME_RESERVOIR_STRIDE * sizeof(float));

        valid += (restir_prev_volume_record_[i * RESTIR_VOLUME_RECORD_STRIDE] > 0.0f);
      }
    }

    printf("save_restir_temporal_history() TV save: %zu of %zu pixels have a volume record\n", valid, num_pixels);
  }
}

void PathTraceWorkCPU::set_restir_temporal_history_storage(float *reprojection_surface,
                                                           float *temporal_reservoir,
                                                           float *temporal_pt_reservoir,
                                                           float *surface_data,
                                                           float *volume_record,
                                                           float *volume_reservoir)
{
  restir_prev_reprojection_surface_ = reprojection_surface;
  restir_prev_temporal_reservoir_   = temporal_reservoir;
  restir_prev_pt_reservoir_         = temporal_pt_reservoir;
  restir_prev_surface_data_         = surface_data;
  restir_prev_volume_record_        = volume_record;
  restir_prev_volume_reservoir_     = volume_reservoir;
}

void PathTraceWorkCPU::copy_to_display(PathTraceDisplay *display,
                                       PassMode pass_mode,
                                       const int num_samples)
{
  half4 *rgba_half = display->map_texture_buffer();
  if (!rgba_half) {
    /* TODO(sergey): Look into using copy_to_display() if mapping failed. Might be needed for
     * some implementations of PathTraceDisplay which can not map memory? */
    return;
  }

  const KernelFilm &kfilm = device_scene_->data.film;

  const PassAccessor::PassAccessInfo pass_access_info = get_display_pass_access_info(pass_mode);
  if (pass_access_info.type == PASS_NONE) {
    return;
  }

  const BufferParams &effective_buffer_params = (pass_mode == PassMode::DENOISED) ?
                                                    effective_denoised_buffer_params_ :
                                                    effective_buffer_params_;

  const PassAccessorCPU pass_accessor(pass_access_info, kfilm.exposure, num_samples);

  PassAccessor::Destination destination = get_display_destination_template(display, pass_mode);
  destination.pixels_half_rgba = rgba_half;

  tbb::task_arena local_arena = local_tbb_arena_create(device_);
  local_arena.execute([&]() {
    pass_accessor.get_render_tile_pixels(buffers_.get(), effective_buffer_params, destination);
  });

  display->unmap_texture_buffer();
}

void PathTraceWorkCPU::destroy_gpu_resources(PathTraceDisplay * /*display*/) {}

bool PathTraceWorkCPU::copy_render_buffers_from_device()
{
  return buffers_->copy_from_device();
}

bool PathTraceWorkCPU::copy_render_buffers_to_device()
{
  buffers_->buffer.copy_to_device();
  return true;
}

bool PathTraceWorkCPU::zero_render_buffers()
{
  buffers_->zero();
  return true;
}

int PathTraceWorkCPU::adaptive_sampling_converge_filter_count_active(const float threshold,
                                                                     bool reset) // !!!
{
  const int full_x = effective_buffer_params_.full_x;
  const int full_y = effective_buffer_params_.full_y;
  const int width = effective_buffer_params_.width;
  const int height = effective_buffer_params_.height;
  const int offset = effective_buffer_params_.offset;
  const int stride = effective_buffer_params_.stride;

  float *render_buffer = buffers_->buffer.data();

  uint num_active_pixels = 0;

  tbb::task_arena local_arena = local_tbb_arena_create(device_);

  /* Check convergency and do x-filter in a single `parallel_for`, to reduce threading overhead. */
  local_arena.execute([&]() {
    parallel_for(full_y, full_y + height, [&](int y) {
      ThreadKernelGlobalsCPU *kernel_globals = kernel_thread_globals_->data();

      bool row_converged = true;
      uint num_row_pixels_active = 0;
      for (int x = 0; x < width; ++x) {
        if (!kernels_.adaptive_sampling_convergence_check( // !!!
                kernel_globals, render_buffer, full_x + x, y, threshold, reset, offset, stride))
        {
          ++num_row_pixels_active;
          row_converged = false;
        }
      }

      atomic_fetch_and_add_uint32(&num_active_pixels, num_row_pixels_active);

      if (!row_converged) {
        kernels_.adaptive_sampling_filter_x(
            kernel_globals, render_buffer, y, full_x, width, offset, stride);
      }
    });
  });

  if (num_active_pixels) {
    local_arena.execute([&]() {
      parallel_for(full_x, full_x + width, [&](int x) {
        ThreadKernelGlobalsCPU *kernel_globals = kernel_thread_globals_->data();
        kernels_.adaptive_sampling_filter_y(
            kernel_globals, render_buffer, x, full_y, height, offset, stride);
      });
    });
  }

  return num_active_pixels;
}

void PathTraceWorkCPU::cryptomatte_postproces()
{
  const int width = effective_buffer_params_.width;
  const int height = effective_buffer_params_.height;

  float *render_buffer = buffers_->buffer.data();

  tbb::task_arena local_arena = local_tbb_arena_create(device_);

  /* Check convergency and do x-filter in a single `parallel_for`, to reduce threading overhead. */
  local_arena.execute([&]() {
    parallel_for(0, height, [&](int y) {
      ThreadKernelGlobalsCPU *kernel_globals = kernel_thread_globals_->data();
      int pixel_index = y * width;

      for (int x = 0; x < width; ++x, ++pixel_index) {
        kernels_.cryptomatte_postprocess(kernel_globals, render_buffer, pixel_index);
      }
    });
  });
}

void PathTraceWorkCPU::denoise_volume_guiding_buffers()
{
  const int min_x = effective_buffer_params_.full_x;
  const int min_y = effective_buffer_params_.full_y;
  const int max_x = effective_buffer_params_.width + min_x;
  const int max_y = effective_buffer_params_.height + min_y;
  const int offset = effective_buffer_params_.offset;
  const int stride = effective_buffer_params_.stride;

  float *render_buffer = buffers_->buffer.data();

  tbb::task_arena local_arena = local_tbb_arena_create(device_);

  const blocked_range2d<int> range(min_x, max_x, min_y, max_y);

  /* Filter in x direction. */
  local_arena.execute([&]() {
    parallel_for(range, [&](const blocked_range2d<int> r) {
      ThreadKernelGlobalsCPU *kernel_globals = kernel_thread_globals_->data();
      for (int y = r.cols().begin(); y < r.cols().end(); ++y) {
        for (int x = r.rows().begin(); x < r.rows().end(); ++x) {
          kernels_.volume_guiding_filter_x(
              kernel_globals, render_buffer, y, x, min_x, max_x, offset, stride);
        }
      }
    });
  });

  /* Filter in y direction. Unlike `filter_x`, the inner loop of `filter_y` is serially run inside
   * the kernel, to avoid the need of intermediate buffers. */
  local_arena.execute([&]() {
    parallel_for(min_x, max_x, [&](int x) {
      ThreadKernelGlobalsCPU *kernel_globals = kernel_thread_globals_->data();
      kernels_.volume_guiding_filter_y(
          kernel_globals, render_buffer, x, min_y, max_y, offset, stride);
    });
  });
}

#if defined(WITH_PATH_GUIDING)
/* NOTE: It seems that this is called before every rendering iteration/progression and not once per
 * rendering. May be we find a way to call it only once per rendering. */
void PathTraceWorkCPU::guiding_init_kernel_globals(void *guiding_field,
                                                   void *sample_data_storage,
                                                   const bool train)
{
  /* Linking the global guiding structures (e.g., Field and SampleStorage) to the per-thread
   * kernel globals. */
  for (int thread_index = 0; thread_index < kernel_thread_globals_->size(); thread_index++) {
    ThreadKernelGlobalsCPU &kg = (*kernel_thread_globals_)[thread_index];
    openpgl::cpp::Field *field = (openpgl::cpp::Field *)guiding_field;

    /* Allocate sampling distributions. */
    kg.opgl_guiding_field = field;

#  if PATH_GUIDING_LEVEL >= 4
    if (kg.opgl_surface_sampling_distribution) {
      kg.opgl_surface_sampling_distribution.reset();
    }
    if (kg.opgl_volume_sampling_distribution) {
      kg.opgl_volume_sampling_distribution.reset();
    }

    if (field) {
      kg.opgl_surface_sampling_distribution =
          make_unique<openpgl::cpp::SurfaceSamplingDistribution>(field);
      kg.opgl_volume_sampling_distribution = make_unique<openpgl::cpp::VolumeSamplingDistribution>(
          field);
    }
#  endif

    /* Reserve storage for training. */
    kg.data.integrator.train_guiding = train;
    kg.opgl_sample_data_storage = (openpgl::cpp::SampleStorage *)sample_data_storage;

    if (train) {
      kg.opgl_path_segment_storage->Reserve(kg.data.integrator.transparent_max_bounce +
                                            kg.data.integrator.max_bounce + 3);
      kg.opgl_path_segment_storage->Clear();
    }
  }
}

/* Bind persistent temporal history to the per-thread kernel-globals. */
void PathTraceWorkCPU::restir_init_kernel_globals()
{
  if (restir_prev_reprojection_surface_ == nullptr) {
    return;
  }
  for (ThreadKernelGlobalsCPU &kg : *kernel_thread_globals_) {
    kg.restir_prev_reprojection_surface = restir_prev_reprojection_surface_;
    kg.restir_prev_temporal_reservoir = restir_prev_temporal_reservoir_;
    kg.restir_prev_pt_reservoir = restir_prev_pt_reservoir_;
    kg.restir_prev_surface_data = restir_prev_surface_data_;
    kg.restir_prev_volume_record = restir_prev_volume_record_;
    kg.restir_prev_volume_reservoir = restir_prev_volume_reservoir_;
  }
}

void PathTraceWorkCPU::guiding_push_sample_data_to_global_storage(ThreadKernelGlobalsCPU *kg,
                                                                  IntegratorStateCPU *state,
                                                                  ccl_global float *ccl_restrict
                                                                      render_buffer)
{
#  ifdef WITH_CYCLES_DEBUG
  if (LOG_IS_ON(LOG_LEVEL_DEBUG)) {
    /* Check if the generated path segments contain valid values. */
    const bool validSegments = kg->opgl_path_segment_storage->ValidateSegments();
    if (!validSegments) {
      LOG_DEBUG << "Guiding: invalid path segments!";
    }
  }

  /* Write debug render pass to validate it matches combined pass. */
  pgl_vec3f pgl_final_color = kg->opgl_path_segment_storage->CalculatePixelEstimate(false);
  ccl_global float *buffer = film_pass_pixel_render_buffer(kg, state, render_buffer);
  float3 final_color = make_float3(pgl_final_color.x, pgl_final_color.y, pgl_final_color.z);
  if (kernel_data.film.pass_guiding_color != PASS_UNUSED) {
    film_write_pass_float3(buffer + kernel_data.film.pass_guiding_color, final_color);
  }
#  else
  (void)state;
  (void)render_buffer;
#  endif

  /* Convert the path segment representation of the random walk into radiance samples. */
#  if PATH_GUIDING_LEVEL >= 2
  const bool use_direct_light = kernel_data.integrator.use_guiding_direct_light;
  const bool use_mis_weights = kernel_data.integrator.use_guiding_mis_weights;
  kg->opgl_path_segment_storage->PrepareSamples(use_mis_weights, use_direct_light, false);
#  endif

#  ifdef WITH_CYCLES_DEBUG
  /* Check if the training/radiance samples generated by the path segment storage are valid. */
  if (LOG_IS_ON(LOG_LEVEL_DEBUG)) {
    const bool validSamples = kg->opgl_path_segment_storage->ValidateSamples();
    if (!validSamples) {
      LOG_DEBUG
          << "Guiding: path segment storage generated/contains invalid radiance/training samples!";
    }
  }
#  endif

#  if PATH_GUIDING_LEVEL >= 3
  /* Push radiance samples from current random walk/path to the global sample storage. */
  size_t num_samples = 0;
  const openpgl::cpp::SampleData *samples = kg->opgl_path_segment_storage->GetSamples(num_samples);
  kg->opgl_sample_data_storage->AddSamples(samples, num_samples);
#  endif

  /* Clear storage for the current path, to be ready for the next path. */
  kg->opgl_path_segment_storage->Clear();
}
#endif

CCL_NAMESPACE_END
