/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup gpu
 */

#pragma once

#include "BLI_map.hh"
#include "BLI_math_base_c.hh"
#include "BLI_mutex.hh"
#include "BLI_utildefines.hh"
#include "BLI_vector.hh"
#include "vk_common.hh"

namespace blender::gpu {

/**
 * Round a buffer size up to a cache bucket, so buffers of similar sizes can reuse the same
 * VkBuffer handle.
 *
 * Sizes up to 4KB use the next power of two, larger sizes use 4KB increments.
 */
inline size_t vk_buffer_cache_size_bucket(size_t size_in_bytes)
{
  if (size_in_bytes <= 4096) {
    return power_of_2_max(max_ulul(size_in_bytes, 1));
  }
  return ceil_to_multiple_ul(size_in_bytes, 4096);
}

/* Shared buffer creation function used by both VKBuffer::create and VKBufferCache::acquire. */
bool create_buffer_internal(size_t size_in_bytes,
                            VkBufferUsageFlags buffer_usage,
                            VmaMemoryUsage vma_memory_usage,
                            VmaAllocationCreateFlags allocation_flags,
                            float priority,
                            bool export_memory,
                            const char *debug_name,
                            size_t alignment,
                            bool aliased,
                            VKResourceWithHandle<VkBuffer> &resource,
                            VmaAllocation &allocation);

/** Structure holding a VkBuffer handle and its associated data. */
struct VKBufferHandle {
  VKResourceWithHandle<VkBuffer> resource;
  VmaAllocation allocation = VK_NULL_HANDLE;
  /* Number of cache cycles this buffer has been unused. */
  int unused_cycles_count = 0;
};

/** Hashable struct containing key information to identify a VkBuffer handle. */
struct VKBufferKey {
  size_t size_in_bytes;
  VkBufferUsageFlags usage;
  VmaMemoryUsage vma_memory_usage;
  VmaAllocationCreateFlags vma_allocation_create_flags;

  uint64_t hash() const;
  bool operator==(const VKBufferKey &) const = default;
};

/**
 * Structure holding VkBuffer handles organized by state.
 */
struct VKBufferInfo {
  /** Handles available for acquisition. */
  Vector<VKBufferHandle> reusable;
  /** Handles in use. */
  Vector<VKBufferHandle> in_use;
};

/** Pool of VkBuffer handles. */
class VKBufferCache {
  /**
   * Reusable buffers unused for this many cycles are freed. A cycle is one render graph
   * submission processed by the submission runner.
   */
  static constexpr int max_unused_cycles_ = 8;
  Mutex mutex_;
  Map<VKBufferKey, VKBufferInfo> cache_;

 public:
  /**
   * Acquire a reusable buffer for the given key, or create a new one.
   *
   * On success, returns true. */
  bool acquire(const VKBufferKey &key,
               VKResourceWithHandle<VkBuffer> &resource,
               VmaAllocation &allocation);

  /** Release a buffer back to the cache. */
  void release(const VKResourceWithHandle<VkBuffer> &resource, const VmaAllocation &allocation);

  /** Called by the discard pool when a buffer's GPU work has completed. */
  void recycle(const VKResourceWithHandle<VkBuffer> &resource, const VmaAllocation &allocation);

  /**
   * Age the reusable buffers by one cycle and free those unused for `max_unused_cycles_`
   * cycles.
   */
  void advance_cycle();

  /* Dereference all cached buffers. */
  void free();

  void log_usage_data();
  uint64_t size() const
  {
    std::scoped_lock lock(const_cast<Mutex &>(mutex_));
    return cache_.size();
  }
};

}  // namespace blender::gpu
