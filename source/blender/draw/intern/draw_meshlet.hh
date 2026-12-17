/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup draw
 */

#pragma once

#include <memory>

#include "BLI_span.hh"
#include "GPU_batch.hh"
#include "MEM_guardedalloc.h"
#include "draw_meshlet_shared.hh"

namespace blender::draw {

/**
 * Wrapper around a #gpu::Batch, owning or borrowing it including drawing ranges.
 */
struct Batch {
 private:
  friend class Manager;

  /** GPU batch wrapped by this draw-batch. */
  gpu::Batch *gpu_batch_ = nullptr;
  /** Whether the batch is owned by this draw-batch and discarded on destruction. */
  bool owns_batch_ = false;
  /**
   * When not #GPU_PRIM_NONE, this draw-batch is procedural: no #gpu::Batch is stored and the batch
   * is resolved from the active GPU context on every access (see #gpu_batch()).
   */
  GPUPrimType batch_prim_ = GPU_PRIM_NONE;

  /** Bounds and draw range of the whole batch or of the whole procedural primitive, and stays
   * valid while #meshlets_ holds individual meshlets. */
  DrawMeshlet whole_mesh_;
  /** Meshlets covering #batch_, reserved for meshlet splitting, empty until a mesh carries more
   * than one meshlet, and borrowed from the object draw cache. */
  Span<DrawMeshlet> meshlets_;
  /** The manager #sync_counter_ of the sync in which #meshlets() was last registered. */
  uint meshlet_registered_sync_ = 0;
  /** First #MeshletID of the registered meshlets, valid while #meshlet_registered_sync_ matches
   * the manager's current sync counter. */
  MeshletID meshlet_id_ = 0;

 public:
  MEM_CXX_CLASS_ALLOC_FUNCS("Batch")

  /** Wraps #batch. Takes ownership by default, and pass owns_batch = false for batches owned by
   * other data that must outlive every command referencing them. */
  Batch(gpu::Batch *batch, bool owns_batch = true);
  /**
   * Creates a procedural draw-batch.
   *
   * The underlying batch is resolved from the active GPU context on access (see #gpu_batch()), so
   * the same draw-batch can be safely shared across threads and contexts.
   *
   * \a batch_prim must not be #GPU_PRIM_NONE, which is reserved for regular draw-batches.
   */
  explicit Batch(GPUPrimType batch_prim);

  ~Batch()
  {
    if (owns_batch_) {
      GPU_BATCH_DISCARD_SAFE(gpu_batch_);
    }
    gpu_batch_ = nullptr;
  }

  Batch(const Batch &) = delete;
  Batch &operator=(const Batch &) = delete;
  Batch(Batch &&) = delete;
  Batch &operator=(Batch &&) = delete;

  /**
   * Resolve the underlying #gpu::Batch.
   *
   * For procedural batches this fetches the #gpu::Batch from the active GPU context, so the result
   * follows context and thread switches. For regular draw-batches it returns the wrapped batch.
   */
  gpu::Batch *gpu_batch() const;
  /** Meshlets of this mesh. Never empty for a mesh with geometry. */
  Span<DrawMeshlet> meshlets() const
  {
    return meshlets_.is_empty() ? Span<DrawMeshlet>(&whole_mesh_, 1) : meshlets_;
  }

  /**
   * Fill #whole_mesh_ from #gpu_batch()'s draw parameters.
   */
  void meshlet_resync();

  static inline void clear(Batch *batch)
  {
    if (batch) {
      BLI_assert(batch->owns_batch_);
      GPU_BATCH_CLEAR_SAFE(batch->gpu_batch_);
      batch->whole_mesh_ = DrawMeshlet();
    }
  }
};

using BatchPtr = std::unique_ptr<Batch>;

/**
 * Create a #BatchPtr that takes ownership of \a batch.
 */
inline BatchPtr make_batch(gpu::Batch *batch)
{
  return std::make_unique<Batch>(batch);
}

/**
 * Create a #BatchPtr that borrows \a batch.
 *
 * Use this for batches that are not owned by the draw system but that need a #Batch to outlive
 * the command recording, e.g. motion path batches.
 */
inline BatchPtr make_batch_borrowed(gpu::Batch *batch)
{
  return std::make_unique<Batch>(batch, /*owns_batch=*/false);
}

}  // namespace blender::draw
