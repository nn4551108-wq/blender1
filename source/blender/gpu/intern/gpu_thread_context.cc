/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup gpu
 */

#include <atomic>

#include "BLI_mutex.hh"
#include "BLI_stack.hh"
#include "BLI_threads.hh"
#include "BLI_utildefines.hh"
#include "BLI_vector.hh"

#include "BKE_global.hh"

#include "GHOST_IContext.hh"

#include "GPU_context.hh"
#include "GPU_init_exit.hh"
#include "GPU_shader.hh"
#include "GPU_storage_buffer.hh"
#include "GPU_texture.hh"
#include "GPU_thread_context.hh"
#include "GPU_uniform_buffer.hh"

#include "gpu_backend.hh"
#include "gpu_context_private.hh"
#include "gpu_private.hh"
#include "gpu_shader_private.hh"

namespace blender::gpu {

struct ThreadContexts {
  Vector<GPUSecondaryContextData> contexts;
  /** Contexts that are not assigned to a thread. */
  Stack<GPUSecondaryContextData> unassigned;
  /** Used by #RequiredThreadContextScope on threads without a context, one at a time. */
  GPUSecondaryContextData shared;
};

/* Threads can exit after the contexts have been freed, so these variables must not depend on the
 * contexts or on static destruction order. */
static Mutex mutex;
/** Guarded by #mutex. */
static ThreadContexts *thread_contexts = nullptr;
/**
 * Incremented when the contexts are freed. Threads keep their #assigned_context after #GPU_exit,
 * and the GPU module can be initialized again in the same process (by the GPU tests for every test
 * suite, and by the animation player when files are dropped onto it). Old contexts must then
 * neither be used nor given back.
 */
static std::atomic<int> contexts_generation = 0;
/** Number of scopes that activated the context assigned to their thread or the shared context. */
static std::atomic<int> active_scopes = 0;
/** Locked while a thread uses #ThreadContexts::shared. */
static Mutex shared_context_mutex;

struct AssignedContext {
  /**
   * Non-owning handles to the secondary context assigned to this thread.
   * May hold dangling pointers after #gpu_thread_contexts_free (when #generation no longer matches
   * #contexts_generation), so it must only be accessed while `generation == contexts_generation`
   * (or by an active #ThreadContextScope before #GPU_exit).
   */
  GPUSecondaryContextData data;
  /** Value of #contexts_generation when #data was assigned. */
  int generation = 0;

  /** Give the context back when the thread exits. This doesn't use the GPU. */
  ~AssignedContext()
  {
    /* Check generation before touching #data or locking #mutex so threads exiting after #GPU_exit
     * (including during process teardown) do not touch stale handles or destroyed static state. */
    if (generation != contexts_generation.load(std::memory_order_acquire) ||
        data.gpu_context == nullptr)
    {
      return;
    }
    std::scoped_lock lock(mutex);
    if (thread_contexts && generation == contexts_generation.load(std::memory_order_acquire)) {
      thread_contexts->unassigned.push(data);
    }
  }
};

/**
 * Per-thread context assignment. May outlive #thread_contexts across #GPU_exit, in which case
 * `assigned_context.data` points to freed contexts until reassigned or thread exit.
 */
static thread_local AssignedContext assigned_context;

/** Only used on the main thread. */
static int count_requested_on_init = 0;

void GPU_thread_contexts_request_on_init(const int count)
{
  BLI_assert(BLI_thread_is_main());
  BLI_assert(!GPU_is_init());
  count_requested_on_init = count;
}

void GPU_thread_contexts_ensure(const int count)
{
  BLI_assert(BLI_thread_is_main());
  BLI_assert(GPU_is_init());
  BLI_assert(active_scopes == 0);
  /* OpenGL already has a context for every window, and allocating many more can fail. */
  if (!ELEM(GPU_backend_get_type(), GPU_BACKEND_METAL, GPU_BACKEND_VULKAN)) {
    return;
  }
  if (count <= 0) {
    return;
  }
  if (thread_contexts == nullptr) {
    ThreadContexts *contexts = MEM_new<ThreadContexts>(__func__);
    contexts->shared = GPU_create_secondary_context();
    std::scoped_lock lock(mutex);
    thread_contexts = contexts;
  }
  /* Only the main thread changes the context list, so it can be read without the lock. */
  while (thread_contexts->contexts.size() < count) {
    const GPUSecondaryContextData data = GPU_create_secondary_context();
    std::scoped_lock lock(mutex);
    thread_contexts->contexts.append(data);
    thread_contexts->unassigned.push(data);
  }
}

/** Get the context assigned to the current thread, assigning one when necessary. */
static const GPUSecondaryContextData *thread_context_ensure()
{
  AssignedContext &assigned = assigned_context;
  const int current_generation = contexts_generation.load(std::memory_order_acquire);
  if (assigned.generation == current_generation && assigned.data.gpu_context) {
    return &assigned.data;
  }
  std::scoped_lock lock(mutex);
  if (thread_contexts == nullptr || thread_contexts->unassigned.is_empty()) {
    return nullptr;
  }
  assigned.data = thread_contexts->unassigned.pop();
  assigned.generation = contexts_generation.load(std::memory_order_acquire);
  return &assigned.data;
}

bool GPU_thread_contexts_available()
{
  std::scoped_lock lock(mutex);
  return thread_contexts != nullptr;
}

/** Activate a context on a thread that has no active context. Returns the GHOST context to
 * restore afterwards. */
static GHOST_IContext *activate_context(const GPUSecondaryContextData &context)
{
  GHOST_IContext *previous_ghost_context = GHOST_IContext::getActiveDrawingContext();
  /* Same as #GPU_render_begin, but the render boundary has to include the activation (for the
   * Metal autorelease pool) while the printf buffer belongs to the activated context. */
  GPUBackend::get()->render_begin();
  GPU_activate_secondary_context(context);
  printf_begin(Context::get());
  active_scopes++;
  return previous_ghost_context;
}

static void deactivate_context(const GPUSecondaryContextData &context,
                               GHOST_IContext *previous_ghost_context)
{
  BLI_assert(GPU_context_active_get() == context.gpu_context);
  /* Clear transient bindings so recycled contexts do not retain pointers to resources that may be
   * freed on another thread after CPU synchronization. */
  GPU_shader_unbind();
  GPU_texture_unbind_all();
  GPU_texture_image_unbind_all();
  GPU_storagebuf_debug_unbind_all();
  GPU_uniformbuf_debug_unbind_all();
  printf_end(Context::get());
  /* On Vulkan, VKBackend::render_end() normally flushes the active context in background mode,
   * but here the secondary context must be deactivated before ending the backend render boundary
   * (for Metal's autorelease pool). Flush explicitly before deactivating so background worker
   * scopes still submit their render graph. */
  if (G.background && GPU_backend_get_type() == GPU_BACKEND_VULKAN) {
    GPU_flush();
  }
  GPU_deactivate_secondary_context(context);
  if (previous_ghost_context) {
    previous_ghost_context->activateDrawingContext();
  }
  GPUBackend::get()->render_end();
  active_scopes--;
}

ThreadContextScope::ThreadContextScope()
{
  if (GPU_context_active_get()) {
    GPU_render_begin();
    active_scopes++;
    is_active_ = true;
    return;
  }
  const GPUSecondaryContextData *context = thread_context_ensure();
  if (context == nullptr) {
    return;
  }
  previous_ghost_context_ = activate_context(*context);
  is_active_ = true;
  activated_context_ = true;
}

ThreadContextScope::~ThreadContextScope()
{
  if (!is_active_) {
    return;
  }
  if (!activated_context_) {
    GPU_render_end();
    active_scopes--;
    return;
  }
  deactivate_context(assigned_context.data, previous_ghost_context_);
}

RequiredThreadContextScope::RequiredThreadContextScope()
{
  if (thread_scope_.is_active()) {
    return;
  }
  shared_context_mutex.lock();
  const GPUSecondaryContextData *shared = nullptr;
  {
    std::scoped_lock lock(mutex);
    if (thread_contexts) {
      shared = &thread_contexts->shared;
    }
  }
  if (shared == nullptr) {
    shared_context_mutex.unlock();
    return;
  }
  shared_context_ = shared;
  previous_ghost_context_ = activate_context(*shared);
}

RequiredThreadContextScope::~RequiredThreadContextScope()
{
  if (shared_context_ == nullptr) {
    return;
  }
  deactivate_context(*shared_context_, previous_ghost_context_);
  shared_context_mutex.unlock();
}

}  // namespace blender::gpu

namespace blender {

void gpu_thread_contexts_init()
{
  using namespace gpu;
  if (count_requested_on_init == 0 || !BLI_thread_is_main()) {
    return;
  }
  GPU_thread_contexts_ensure(count_requested_on_init);
}

void gpu_thread_contexts_free()
{
  using namespace gpu;
  BLI_assert(BLI_thread_is_main());
  BLI_assert(active_scopes == 0);
  ThreadContexts *contexts;
  {
    std::scoped_lock lock(mutex);
    contexts = std::exchange(thread_contexts, nullptr);
    contexts_generation.fetch_add(1, std::memory_order_release);
  }
  if (contexts == nullptr) {
    return;
  }
  for (GPUSecondaryContextData &data : contexts->contexts) {
    GPU_destroy_secondary_context(data);
  }
  GPU_destroy_secondary_context(contexts->shared);
  MEM_delete(contexts);
}

}  // namespace blender
