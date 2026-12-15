/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup gpu
 */

#include "CLG_log.h"

#include "vk_buffer_cache.hh"

#include "BLI_span.hh"
#include "vk_backend.hh"
#include "vk_buffer.hh"
#include "vk_common.hh"
#include "vk_device.hh"
#include "vk_resource_pool.hh"

namespace blender {

static CLG_LogRef LOG = {"gpu.vulkan"};

namespace gpu {

/* -------------------------------------------------------------------- */
/** \name VKBufferKey implementation
 * \{ */

uint64_t VKBufferKey::hash() const
{
  return get_default_hash(size_in_bytes, usage, vma_memory_usage, vma_allocation_create_flags);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name VKBufferCache implementation
 * \{ */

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
                            VmaAllocation &allocation)
{
  VKDevice &device = VKBackend::get().device;

  /* Precheck max buffer size. */
  if (device.extensions_get().maintenance4 &&
      size_in_bytes > device.physical_device_maintenance4_properties_get().maxBufferSize)
  {
    CLOG_WARN(
        &LOG,
        "Couldn't allocate buffer, requested allocation exceeds the maxBufferSize of the device.");
    return false;
  }

  VmaAllocator allocator = device.mem_allocator_get();
  VkBufferCreateInfo create_info = {};
  create_info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
  create_info.flags = 0;
  create_info.size = size_in_bytes;
  create_info.usage = buffer_usage;
  create_info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
  create_info.queueFamilyIndexCount = 1;
  const uint32_t queue_family_indices = device.queue_family_get();
  create_info.pQueueFamilyIndices = &queue_family_indices;

  VkExternalMemoryBufferCreateInfo external_memory_create_info = {
      VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO, nullptr, 0};

  VmaAllocationCreateInfo vma_create_info = {};
  vma_create_info.flags = allocation_flags;
  vma_create_info.priority = priority;
  vma_create_info.usage = vma_memory_usage;

  if (export_memory) {
    create_info.pNext = &external_memory_create_info;
    external_memory_create_info.handleTypes = vk_external_memory_handle_type();

    /* Dedicated allocation for zero offset. */
    vma_create_info.flags |= VMA_ALLOCATION_CREATE_DEDICATED_MEMORY_BIT;
    vma_create_info.pool = device.vma_pools.external_memory_pixel_buffer.pool;
  }

  if (debug_name && G.debug & G_DEBUG_GPU) {
    vma_create_info.flags |= VMA_ALLOCATION_CREATE_USER_DATA_COPY_STRING_BIT;
    vma_create_info.pUserData = (void *)debug_name;
  }

  VkResult result = vmaCreateBufferWithAlignment(allocator,
                                                 &create_info,
                                                 &vma_create_info,
                                                 alignment,
                                                 &resource.vk_handle,
                                                 &allocation,
                                                 nullptr);
  if (result != VK_SUCCESS) {
    CLOG_ERROR(&LOG, "Failed to create buffer: %d", result);
    return false;
  }

  /* Register the buffer with the resource tracker. */
  if (aliased) {
    resource.resource_handle = device.resources.add_aliased_buffer(resource.vk_handle, allocation);
  }
  else {
    resource.resource_handle = device.resources.add_buffer(resource.vk_handle, allocation);
  }

  return true;
}

bool VKBufferCache::acquire(const VKBufferKey &key,
                            VKResourceWithHandle<VkBuffer> &resource,
                            VmaAllocation &allocation)
{
  std::scoped_lock lock(mutex_);

  if (cache_.contains(key)) {
    VKBufferInfo &info = cache_.lookup(key);
    /* Try to acquire a reusable buffer. */
    if (!info.reusable.is_empty()) {
      VKBufferHandle handle = info.reusable.pop_last();
      resource = handle.resource;
      allocation = handle.allocation;
      handle.unused_cycles_count = 0;
      /* Move to in_use state. */
      info.in_use.append(std::move(handle));
      return true;
    }
  }

  /* Create a new buffer using the shared creation function. */
  if (!create_buffer_internal(
          key.size_in_bytes,
          key.usage,
          key.vma_memory_usage,
          key.vma_allocation_create_flags,
          1.0f,  /* Default priority. */
          false, /* Don't export memory for cached buffers. */
          "VKBufferCache",
          0,    /* Default alignment. */
          true, /* Aliased: handle may be re-issued while prior GPU work is in flight. */
          resource,
          allocation))
  {
    return false;
  }

  /* Add to cache in in_use state. */
  VKBufferHandle handle;
  handle.resource = resource;
  handle.allocation = allocation;
  cache_.lookup_or_add(key, VKBufferInfo{}).in_use.append(std::move(handle));

  return true;
}

void VKBufferCache::release(const VKResourceWithHandle<VkBuffer> &resource,
                            const VmaAllocation &allocation)
{
  VKDevice &device = VKBackend::get().device;
  VKDiscardPool &discard_pool = VKDiscardPool::discard_pool_get();
  TimelineValue timeline = device.submission_finished_timeline_get();
  discard_pool.discard_buffer_for_reuse(resource.resource_handle, allocation, timeline);
}

void VKBufferCache::recycle(const VKResourceWithHandle<VkBuffer> &resource,
                            const VmaAllocation &allocation)
{
  std::scoped_lock lock(mutex_);

  /* Find the buffer in the in_use state and move it to reusable. */
  for (const VKBufferKey &key : cache_.keys()) {
    VKBufferInfo &info = cache_.lookup(key);
    for (int i = 0; i < info.in_use.size(); i++) {
      if (info.in_use[i].resource.resource_handle == resource.resource_handle &&
          info.in_use[i].allocation == allocation)
      {
        /* Move from in_use to reusable. */
        info.reusable.append(std::move(info.in_use[i]));
        info.in_use.remove(i);
        break;
      }
    }
  }
}

void VKBufferCache::advance_cycle()
{
  std::scoped_lock lock(mutex_);

  for (const VKBufferKey &key : cache_.keys()) {
    VKBufferInfo &info = cache_.lookup(key);
    int keep = 0;
    for (int i = 0; i < info.reusable.size(); i++) {
      VKBufferHandle &handle = info.reusable[i];
      handle.unused_cycles_count++;
      if (handle.unused_cycles_count < max_unused_cycles_) {
        if (keep != i) {
          info.reusable[keep] = std::move(info.reusable[i]);
        }
        keep++;
        continue;
      }
      VKDevice &device = VKBackend::get().device;
      device.resources.deref_resource(handle.resource.resource_handle);
    }
    info.reusable.resize(keep);
  }
}

void VKBufferCache::free()
{
  std::scoped_lock lock(mutex_);

  for (const VKBufferKey &key : cache_.keys()) {
    VKBufferInfo &info = cache_.lookup(key);
    for (const VKBufferHandle &handle : info.reusable) {
      VKDevice &device = VKBackend::get().device;
      /* Drop the reference the cache holds. VKDevice::deinit then destroys the buffer through
       * the regular discard flow. */
      device.resources.deref_resource(handle.resource.resource_handle);
    }
    info.reusable.clear_and_shrink();

    for (const VKBufferHandle &handle : info.in_use) {
      VKDevice &device = VKBackend::get().device;
      /* Same as the reusable loop. */
      device.resources.deref_resource(handle.resource.resource_handle);
    }
    info.in_use.clear_and_shrink();
  }

  cache_.clear();
}

void VKBufferCache::log_usage_data()
{
  std::scoped_lock lock(mutex_);

  int64_t total_buffers = 0;
  size_t total_bytes = 0;
  for (const auto &item : cache_.items()) {
    const VKBufferKey &key = item.key;
    const VKBufferInfo &info = item.value;
    total_buffers += info.reusable.size() + info.in_use.size();
    total_bytes += (info.reusable.size() + info.in_use.size()) * key.size_in_bytes;
  }

  CLOG_TRACE(&LOG,
             "VKBufferCache holds %lld buffers (%zu bytes) in %lld keys",
             total_buffers,
             total_bytes,
             cache_.size());
}

/** \} */

}  // namespace gpu
}  // namespace blender
