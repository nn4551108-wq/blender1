/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>

#include "testing/testing.h"

#include "MEM_guardedalloc.h"

#include "BLI_math_vector_types.hh"
#include "BLI_task.hh"
#include "BLI_vector.hh"

#include "BKE_global.hh"

#include "GPU_compute.hh"
#include "GPU_context.hh"
#include "GPU_framebuffer.hh"
#include "GPU_init_exit.hh"
#include "GPU_matrix.hh"
#include "GPU_shader.hh"
#include "GPU_state.hh"
#include "GPU_storage_buffer.hh"
#include "GPU_texture.hh"
#include "GPU_thread_context.hh"
#include "GPU_uniform_buffer.hh"

#include "gpu_testing.hh"

namespace blender::gpu::tests {

namespace {

class SimpleBarrier {
 private:
  std::mutex mutex_;
  std::condition_variable cv_;
  int remaining_;

 public:
  explicit SimpleBarrier(const int count) : remaining_(count) {}

  void arrive_and_wait()
  {
    std::unique_lock lock(mutex_);
    remaining_--;
    if (remaining_ == 0) {
      cv_.notify_all();
    }
    else {
      cv_.wait(lock, [&]() { return remaining_ == 0; });
    }
  }
};

static bool run_ssbo_compute_and_verify()
{
  constexpr int SIZE = 64;
  constexpr size_t SIZE_IN_BYTES = SIZE * sizeof(int32_t);

  Shader *shader = GPU_shader_create_from_info_name("gpu_compute_ssbo_test");
  if (shader == nullptr) {
    return false;
  }
  StorageBuf *ssbo = GPU_storagebuf_create_ex(SIZE_IN_BYTES, nullptr, GPU_USAGE_STATIC, __func__);
  if (ssbo == nullptr) {
    GPU_shader_free(shader);
    return false;
  }

  GPU_storagebuf_clear_to_zero(ssbo);
  GPU_shader_bind(shader);
  GPU_storagebuf_bind(ssbo, GPU_shader_get_ssbo_binding(shader, "data_out"));
  GPU_compute_dispatch(shader, SIZE, 1, 1);
  GPU_memory_barrier(GPU_BARRIER_BUFFER_UPDATE);
  GPU_finish();

  Vector<int32_t> read_data(SIZE, -1);
  GPU_storagebuf_read(ssbo, read_data.data());

  bool ok = true;
  for (int i = 0; i < SIZE; i++) {
    if (read_data[i] != i * 4) {
      ok = false;
      break;
    }
  }

  GPU_storagebuf_unbind(ssbo);
  GPU_shader_unbind();
  GPU_storagebuf_free(ssbo);
  GPU_shader_free(shader);
  return ok;
}

}  // namespace

static void test_thread_context_availability_and_borrowing()
{
  GPUContext *main_ctx = GPU_context_active_get();
  EXPECT_NE(main_ctx, nullptr);

  /* Main thread already has an active context, so scopes borrow it on every back-end. */
  {
    ThreadContextScope outer_scope;
    EXPECT_TRUE(outer_scope.is_active());
    EXPECT_EQ(GPU_context_active_get(), main_ctx);
    {
      RequiredThreadContextScope nested_scope;
      EXPECT_TRUE(nested_scope.is_active());
      EXPECT_EQ(GPU_context_active_get(), main_ctx);
    }
    EXPECT_EQ(GPU_context_active_get(), main_ctx);
  }
  EXPECT_EQ(GPU_context_active_get(), main_ctx);

  GPU_thread_contexts_ensure(0);
  GPU_thread_contexts_ensure(2);

  const bool expect_available = ELEM(
      GPU_backend_get_type(), GPU_BACKEND_METAL, GPU_BACKEND_VULKAN);
  EXPECT_EQ(GPU_thread_contexts_available(), expect_available);

  bool worker_active = false;
  GPUContext *worker_ctx = nullptr;
  GPUContext *after_scope_ctx = main_ctx;

  std::thread worker([&]() {
    {
      ThreadContextScope scope;
      worker_active = scope.is_active();
      worker_ctx = GPU_context_active_get();
      if (worker_active) {
        ThreadContextScope nested;
        EXPECT_TRUE(nested.is_active());
        EXPECT_EQ(GPU_context_active_get(), worker_ctx);
      }
    }
    after_scope_ctx = GPU_context_active_get();
  });
  worker.join();

  EXPECT_EQ(worker_active, expect_available);
  if (expect_available) {
    EXPECT_NE(worker_ctx, nullptr);
    EXPECT_NE(worker_ctx, main_ctx);
  }
  else {
    EXPECT_EQ(worker_ctx, nullptr);
  }
  EXPECT_EQ(after_scope_ctx, nullptr);
  EXPECT_EQ(GPU_context_active_get(), main_ctx);
}
GPU_TEST(thread_context_availability_and_borrowing);

static void test_thread_context_concurrent_compute_and_fallback()
{
  GPU_thread_contexts_ensure(2);
  if (!GPU_thread_contexts_available()) {
    return;
  }

  GPUContext *main_ctx = GPU_context_active_get();
  GPUContext *ctx_a = nullptr;
  GPUContext *ctx_b = nullptr;
  std::atomic<bool> compute_ok_a = false;
  std::atomic<bool> compute_ok_b = false;
  std::atomic<bool> fallback_exhausted_ok = false;
  std::atomic<bool> fallback_compute_ok_1 = false;
  std::atomic<bool> fallback_compute_ok_2 = false;

  SimpleBarrier dedicated_acquired(3);
  SimpleBarrier fallback_done(3);

  auto dedicated_worker = [&](GPUContext *&out_ctx, std::atomic<bool> &out_ok) {
    ThreadContextScope scope;
    EXPECT_TRUE(scope.is_active());
    out_ctx = GPU_context_active_get();
    dedicated_acquired.arrive_and_wait();
    out_ok.store(run_ssbo_compute_and_verify());
    fallback_done.arrive_and_wait();
  };

  std::thread t1(dedicated_worker, std::ref(ctx_a), std::ref(compute_ok_a));
  std::thread t2(dedicated_worker, std::ref(ctx_b), std::ref(compute_ok_b));

  /* Wait until both dedicated contexts are held by t1 and t2, then spawn fallback threads. */
  std::thread coordinator([&]() {
    dedicated_acquired.arrive_and_wait();

    /* Spawn two additional threads that compete for the shared fallback context while both
     * dedicated contexts are occupied. */
    std::thread f1([&]() {
      {
        ThreadContextScope probe;
        fallback_exhausted_ok.store(!probe.is_active());
      }
      RequiredThreadContextScope required;
      EXPECT_TRUE(required.is_active());
      GPUContext *shared_ctx = GPU_context_active_get();
      EXPECT_NE(shared_ctx, nullptr);
      EXPECT_NE(shared_ctx, main_ctx);
      {
        /* Nested RequiredThreadContextScope must borrow without deadlocking. */
        RequiredThreadContextScope nested;
        EXPECT_TRUE(nested.is_active());
        EXPECT_EQ(GPU_context_active_get(), shared_ctx);
      }
      fallback_compute_ok_1.store(run_ssbo_compute_and_verify());
    });

    std::thread f2([&]() {
      RequiredThreadContextScope required;
      EXPECT_TRUE(required.is_active());
      fallback_compute_ok_2.store(run_ssbo_compute_and_verify());
    });

    f1.join();
    f2.join();
    fallback_done.arrive_and_wait();
  });

  t1.join();
  t2.join();
  coordinator.join();

  EXPECT_NE(ctx_a, nullptr);
  EXPECT_NE(ctx_b, nullptr);
  EXPECT_NE(ctx_a, ctx_b);
  EXPECT_NE(ctx_a, main_ctx);
  EXPECT_NE(ctx_b, main_ctx);
  EXPECT_TRUE(compute_ok_a.load());
  EXPECT_TRUE(compute_ok_b.load());
  EXPECT_TRUE(fallback_exhausted_ok.load());
  EXPECT_TRUE(fallback_compute_ok_1.load());
  EXPECT_TRUE(fallback_compute_ok_2.load());
  EXPECT_EQ(GPU_context_active_get(), main_ctx);
}
GPU_TEST(thread_context_concurrent_compute_and_fallback);

static void test_thread_context_reuse_and_resource_cleanup()
{
  GPU_thread_contexts_ensure(2);
  if (!GPU_thread_contexts_available()) {
    return;
  }

  Shader *shader = nullptr;
  Texture *color_tex = nullptr;
  Texture *image_tex = nullptr;
  FrameBuffer *fb = nullptr;
  StorageBuf *ssbo = nullptr;
  UniformBuf *ubo = nullptr;

  GPUContext *ctx_a = nullptr;
  GPUContext *ctx_b = nullptr;

  /* Worker A binds resources and a custom framebuffer and leaves them bound on scope exit. */
  std::thread worker_a([&]() {
    ThreadContextScope scope;
    ASSERT_TRUE(scope.is_active());
    ctx_a = GPU_context_active_get();

    shader = GPU_shader_create_from_info_name("gpu_compute_2d_test");
    color_tex = GPU_texture_create_2d(
        "tc_color", 4, 4, 1, TextureFormat::SFLOAT_32_32_32_32, GPU_TEXTURE_USAGE_GENERAL, nullptr);
    image_tex = GPU_texture_create_2d(
        "tc_image", 4, 4, 1, TextureFormat::SFLOAT_32_32_32_32, GPU_TEXTURE_USAGE_GENERAL, nullptr);
    fb = GPU_framebuffer_create("tc_fb");
    GPU_framebuffer_ensure_config(
        &fb, {GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_tex)});
    ssbo = GPU_storagebuf_create_ex(64, nullptr, GPU_USAGE_STATIC, "tc_ssbo");
    const float4 ubo_data(1.0f, 2.0f, 3.0f, 4.0f);
    ubo = GPU_uniformbuf_create_ex(sizeof(ubo_data), &ubo_data, "tc_ubo");

    GPU_framebuffer_bind(fb);
    GPU_shader_bind(shader);
    GPU_texture_bind(color_tex, 0);
    GPU_texture_image_bind(image_tex, GPU_shader_get_sampler_binding(shader, "img_output"));
    GPU_storagebuf_bind(ssbo, 0);
    GPU_uniformbuf_bind(ubo, 0);
    GPU_compute_dispatch(shader, 4, 4, 1);
    GPU_finish();
    /* Intentionally do not unbind or restore framebuffer before scope exit. */
  });
  worker_a.join();

  /* Free all resources on the main thread while the recycled worker context is inactive. */
  GPU_framebuffer_free(fb);
  GPU_texture_free(color_tex);
  GPU_texture_free(image_tex);
  GPU_storagebuf_free(ssbo);
  GPU_uniformbuf_free(ubo);
  GPU_shader_free(shader);

  /* Worker B acquires a recycled context and verifies clean default state and compute work. */
  bool reused_ok = false;
  bool default_fb_restored = false;
  bool shader_unbound = false;
  std::thread worker_b([&]() {
    ThreadContextScope scope;
    ASSERT_TRUE(scope.is_active());
    ctx_b = GPU_context_active_get();
    default_fb_restored = (GPU_framebuffer_active_get() == GPU_framebuffer_back_get());
    shader_unbound = (GPU_shader_get_bound() == nullptr);
    reused_ok = run_ssbo_compute_and_verify();
  });
  worker_b.join();

  EXPECT_EQ(ctx_b, ctx_a);
  EXPECT_TRUE(default_fb_restored);
  EXPECT_TRUE(shader_unbound);
  EXPECT_TRUE(reused_ok);
}
GPU_TEST(thread_context_reuse_and_resource_cleanup);

static void test_thread_context_cross_context_producer_consumer()
{
  GPU_thread_contexts_ensure(2);
  if (!GPU_thread_contexts_available()) {
    return;
  }

  /* 1. Producer writes SSBO and calls GPU_finish(); consumer reads back on another context. */
  constexpr int SIZE = 64;
  constexpr size_t SIZE_IN_BYTES = SIZE * sizeof(int32_t);
  StorageBuf *shared_ssbo = GPU_storagebuf_create_ex(
      SIZE_IN_BYTES, nullptr, GPU_USAGE_STATIC, "tc_shared_ssbo");
  GPU_storagebuf_clear_to_zero(shared_ssbo);
  GPU_finish();

  std::thread producer_ssbo([&]() {
    ThreadContextScope scope;
    ASSERT_TRUE(scope.is_active());
    Shader *shader = GPU_shader_create_from_info_name("gpu_compute_ssbo_test");
    ASSERT_NE(shader, nullptr);
    GPU_shader_bind(shader);
    GPU_storagebuf_bind(shared_ssbo, GPU_shader_get_ssbo_binding(shader, "data_out"));
    GPU_compute_dispatch(shader, SIZE, 1, 1);
    GPU_memory_barrier(GPU_BARRIER_BUFFER_UPDATE);
    GPU_finish();
    GPU_storagebuf_unbind(shared_ssbo);
    GPU_shader_unbind();
    GPU_shader_free(shader);
  });
  producer_ssbo.join();

  Vector<int32_t> read_data(SIZE, -1);
  std::thread consumer_ssbo([&]() {
    RequiredThreadContextScope scope;
    ASSERT_TRUE(scope.is_active());
    GPU_storagebuf_read(shared_ssbo, read_data.data());
  });
  consumer_ssbo.join();

  for (int i = 0; i < SIZE; i++) {
    EXPECT_EQ(read_data[i], i * 4);
  }
  GPU_storagebuf_free(shared_ssbo);

  /* 2. Producer writes texture and hands off via scope exit (no GPU_finish); consumer copies it
   * on the GPU in another context, finishes, and reads back. */
  constexpr int TEX_SIZE = 4;
  Texture *src_tex = GPU_texture_create_2d("tc_src",
                                           TEX_SIZE,
                                           TEX_SIZE,
                                           1,
                                           TextureFormat::SFLOAT_32_32_32_32,
                                           GPU_TEXTURE_USAGE_GENERAL,
                                           nullptr);
  Texture *dst_tex = GPU_texture_create_2d("tc_dst",
                                           TEX_SIZE,
                                           TEX_SIZE,
                                           1,
                                           TextureFormat::SFLOAT_32_32_32_32,
                                           GPU_TEXTURE_USAGE_GENERAL,
                                           nullptr);
  GPU_texture_clear(src_tex, GPU_DATA_FLOAT, float4(0.0f));
  GPU_texture_clear(dst_tex, GPU_DATA_FLOAT, float4(0.0f));
  GPU_finish();

  std::thread producer_tex([&]() {
    ThreadContextScope scope;
    ASSERT_TRUE(scope.is_active());
    Shader *shader = GPU_shader_create_from_info_name("gpu_compute_2d_test");
    ASSERT_NE(shader, nullptr);
    GPU_shader_bind(shader);
    GPU_texture_image_bind(src_tex, GPU_shader_get_sampler_binding(shader, "img_output"));
    GPU_compute_dispatch(shader, TEX_SIZE, TEX_SIZE, 1);
    GPU_memory_barrier(GPU_BARRIER_TEXTURE_UPDATE);
    GPU_shader_unbind();
    GPU_shader_free(shader);
  });
  producer_tex.join();

  float4 *tex_data = nullptr;
  std::thread consumer_tex([&]() {
    ThreadContextScope scope;
    ASSERT_TRUE(scope.is_active());
    GPU_texture_copy(dst_tex, src_tex);
    GPU_finish();
    tex_data = static_cast<float4 *>(GPU_texture_read(dst_tex, GPU_DATA_FLOAT, 0));
  });
  consumer_tex.join();

  ASSERT_NE(tex_data, nullptr);
  const float4 expected(1.0f, 0.5f, 0.2f, 1.0f);
  for (int i = 0; i < TEX_SIZE * TEX_SIZE; i++) {
    EXPECT_EQ(tex_data[i], expected);
  }
  MEM_delete(tex_data);
  GPU_texture_free(dst_tex);
  GPU_texture_free(src_tex);
}
GPU_TEST(thread_context_cross_context_producer_consumer);

static void test_thread_context_concurrent_matrix_and_framebuffer_stack()
{
  GPU_thread_contexts_ensure(2);
  if (!GPU_thread_contexts_available()) {
    return;
  }

  SimpleBarrier barrier(2);
  std::atomic<bool> ok_1 = false;
  std::atomic<bool> ok_2 = false;

  auto worker = [&](const float tx, std::atomic<bool> &out_ok) {
    ThreadContextScope scope;
    ASSERT_TRUE(scope.is_active());

    FrameBuffer *fb = GPU_framebuffer_create("tc_stack_fb");
    GPU_framebuffer_push(fb);
    barrier.arrive_and_wait();

    bool all_ok = true;
    Shader *shader = GPU_shader_create_from_info_name("gpu_shader_3D_uniform_color");
    if (shader == nullptr) {
      all_ok = false;
    }
    else {
      for (int iter = 0; iter < 64; iter++) {
        GPU_matrix_push();
        GPU_matrix_translate_3f(tx + float(iter), 1.0f, 2.0f);
        GPU_shader_bind(shader);
        GPU_shader_unbind();
        GPU_matrix_pop();
      }
      GPU_shader_free(shader);
    }

    FrameBuffer *popped = GPU_framebuffer_pop();
    if (popped != fb) {
      all_ok = false;
    }
    GPU_framebuffer_free(fb);
    out_ok.store(all_ok);
  };

  std::thread t1(worker, 10.0f, std::ref(ok_1));
  std::thread t2(worker, 20.0f, std::ref(ok_2));
  t1.join();
  t2.join();

  EXPECT_TRUE(ok_1.load());
  EXPECT_TRUE(ok_2.load());
}
GPU_TEST(thread_context_concurrent_matrix_and_framebuffer_stack);

static void test_thread_context_background_submission()
{
  GPU_thread_contexts_ensure(2);
  if (!GPU_thread_contexts_available()) {
    return;
  }

  const bool prev_background = G.background;
  G.background = true;

  bool bg_ok = false;
  std::thread worker([&]() {
    ThreadContextScope scope;
    ASSERT_TRUE(scope.is_active());
    bg_ok = run_ssbo_compute_and_verify();
  });
  worker.join();

  G.background = prev_background;
  EXPECT_TRUE(bg_ok);
}
GPU_TEST(thread_context_background_submission);

static void test_thread_context_parallel_for_persistence()
{
  GPU_thread_contexts_ensure(4);
  if (!GPU_thread_contexts_available()) {
    return;
  }

  /* Exercise persistent task-scheduler worker threads across multiple test suites (which run
   * GPU_exit() and GPU_init() in the same process, invalidating previous context generations). */
  std::atomic<int> passed_count = 0;
  constexpr int TASK_COUNT = 8;
  threading::parallel_for(IndexRange(TASK_COUNT), 1, [&](const IndexRange range) {
    for ([[maybe_unused]] const int i : range) {
      RequiredThreadContextScope scope;
      if (scope.is_active() && run_ssbo_compute_and_verify()) {
        passed_count.fetch_add(1, std::memory_order_relaxed);
      }
    }
  });
  EXPECT_EQ(passed_count.load(), TASK_COUNT);
}
GPU_TEST(thread_context_parallel_for_persistence);

}  // namespace blender::gpu::tests
