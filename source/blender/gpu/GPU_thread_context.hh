/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup gpu
 *
 * GPU contexts for general worker threads, like the threads of the task scheduler. A thread is
 * assigned a context the first time it needs one and keeps it until it exits, so later GPU work on
 * that thread doesn't have to find a context again. The context is only active on the thread
 * while a #ThreadContextScope exists.
 *
 * The contexts are created in advance on the main thread, by #GPU_init when they were requested
 * with #GPU_thread_contexts_request_on_init or with #GPU_thread_contexts_ensure, and freed by
 * #GPU_exit. Both require that nothing else uses the GPU at the same time: the contexts have to be
 * created before the work that uses them starts, and that work has to be stopped before #GPU_exit
 * (no new scopes may be started and all existing scopes have to be finished).
 * Threads that still have a context assigned may exit afterwards, they don't use the freed context
 * anymore.
 *
 * Contexts are only created with the Metal and Vulkan back-ends.
 *
 * A context per thread only allows threads to record GPU commands at the same time. It doesn't
 * make GPU objects thread-safe: using an object on several threads at the same time (including
 * binding, updating or freeing it) needs external synchronization. Shaders also store their
 * uniform values, so threads that use the same shader at the same time need separate instances of
 * it.
 */

#pragma once

#include "BLI_utility_mixins.hh"

class GHOST_IContext;

namespace blender::gpu {

struct GPUSecondaryContextData;

/**
 * Make sure that at least \a count contexts exist for #ThreadContextScope. Each thread that
 * acquires an assigned context keeps it until the thread exits (threads that borrow an already
 * active context or use the shared fallback context do not acquire an assigned context), so a
 * dedicated context is only guaranteed when there are as many contexts as such threads. When
 * \a count is positive, one additional context is created for #RequiredThreadContextScope; when
 * `count <= 0`, nothing is created.
 *
 * On Metal, all contexts share a single command queue (currently 64 command buffers total), so
 * callers should avoid creating an unbounded number of concurrent recording contexts or waiting on
 * other threads while holding an active scope with an open command buffer.
 *
 * Must be called on the main thread after #GPU_init, before starting the work that uses the
 * contexts. Creating contexts changes global back-end state without synchronization (like the GPU
 * capabilities on Metal), so being on the main thread isn't enough: no scope may be active and no
 * other thread may use the GPU meanwhile. This also applies when adding contexts later.
 */
void GPU_thread_contexts_ensure(int count);

/**
 * Make #GPU_init create \a count contexts like #GPU_thread_contexts_ensure, every time the GPU
 * module is initialized. They are created before anything else can use the GPU: before the
 * shader compilation threads and their contexts exist, and before #GPU_init returns to code that
 * could start drawing, rendering or jobs. This is the only way to create the contexts while
 * Blender runs with a user interface, where other threads (like a render engine with its own
 * context) may use the GPU at any time later.
 *
 * Must be called on the main thread before #GPU_init. Nothing is created when #GPU_init isn't
 * called on the main thread.
 */
void GPU_thread_contexts_request_on_init(int count);

/**
 * True when the contexts were created (see #GPU_thread_contexts_ensure), so that
 * #RequiredThreadContextScope is active on every thread.
 */
bool GPU_thread_contexts_available();

/**
 * Make a GPU context active on the current thread while the scope exists:
 * - When a context is already active on the thread, it is borrowed and a nested #GPU_render_begin
 *   / #GPU_render_end boundary is opened on it. This happens in nested scopes and on threads that
 *   are drawing or rendering.
 * - Otherwise the context assigned to the thread is activated and the previously active GHOST
 *   context is restored afterwards. When the scope deactivates an assigned or shared context, it
 *   unbinds transient shader, texture, image, uniform buffer, and storage buffer bindings so
 *   recycled contexts do not retain pointers to resources freed on other threads; callers must
 *   bind all resources needed by each independent task.
 * - When the thread has no context yet and none is available (all are assigned, or the back-end
 *   doesn't support them), the scope is not active and the caller has to do the work without the
 *   GPU. It never waits for a context.
 *
 * Ending a scope that activated the context deactivates it, which hands the recorded commands to
 * the back-end: Metal commits its command buffer, Vulkan queues its render graph (and flushes it
 * in background mode so worker-only workloads still submit). A context that was already active
 * isn't deactivated by the scope; #GPU_flush can submit its commands. Neither guarantees that the
 * GPU has finished executing them, even though synchronous read-backs or Metal throttling/debug
 * paths may wait. #GPU_finish is the portable explicit completion guarantee for work recorded on
 * the active context. Call it on the producing context before publishing results that another
 * thread will read on the CPU: on Metal, #GPU_finish and CPU read-backs in a different context do
 * not wait for work recorded on another context.
 *
 * For tracked GPU resources (ordinary buffers and textures covered by Metal's automatic hazard
 * tracking on the shared command queue and Vulkan's shared resource state tracker and timeline
 * semaphore chaining), GPU accesses across different contexts are ordered by when their commands
 * are handed to the back-end, not by when they were recorded. This applies to read-after-write,
 * write-after-read, and write-after-write dependencies (for example when reusing buffers). A
 * consumer context may only record accesses after the producer context has handed its commands
 * over, ordered explicitly by CPU thread synchronization (such as waiting for the producing task).
 * Accessing resources on the CPU, freeing them, and binding shared shaders still require external
 * synchronization.
 *
 * Unrelated tasks must not run on the thread while the scope is active, because they would use
 * and change the state of the active context. When code in the scope spawns tasks and waits for
 * them, the whole region that spawns and waits has to be isolated with #threading::isolate_task.
 * Isolating only the wait isn't enough.
 */
class ThreadContextScope : NonCopyable, NonMovable {
 private:
  GHOST_IContext *previous_ghost_context_ = nullptr;
  bool is_active_ = false;
  /** True if this scope activated the context assigned to the thread. */
  bool activated_context_ = false;

 public:
  ThreadContextScope();
  ~ThreadContextScope();

  bool is_active() const
  {
    return is_active_;
  }
};

/**
 * Like #ThreadContextScope, for short work that can't be done without the GPU, like reading back
 * values that are only stored on the GPU. When the thread has no context and none is available,
 * the scope waits until it can use a shared context, which threads use one at a time. So the
 * scope is active on every thread when #GPU_thread_contexts_available.
 *
 * Acquiring the shared context does not implicitly wait for work recorded on an unrelated Metal
 * producer context; callers performing CPU read-backs must still ensure producer completion as
 * documented on #ThreadContextScope.
 *
 * Other threads may wait for the shared context, so the scope must not wait for other threads,
 * spawn tasks, or lock mutexes that may be locked by threads that create such a scope.
 */
class RequiredThreadContextScope : NonCopyable, NonMovable {
 private:
  ThreadContextScope thread_scope_;
  /** The shared context, if the thread uses it. */
  const GPUSecondaryContextData *shared_context_ = nullptr;
  GHOST_IContext *previous_ghost_context_ = nullptr;

 public:
  RequiredThreadContextScope();
  ~RequiredThreadContextScope();

  bool is_active() const
  {
    return thread_scope_.is_active() || shared_context_ != nullptr;
  }
};

}  // namespace blender::gpu
