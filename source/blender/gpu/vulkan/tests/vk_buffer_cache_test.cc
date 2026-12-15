/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "testing/testing.h"

#include "vk_buffer_cache.hh"

namespace blender::gpu::tests {

TEST(VKBufferKey, hash_differs_for_different_fields)
{
  const VKBufferKey base = {
      .size_in_bytes = 1024,
      .usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
      .vma_memory_usage = VMA_MEMORY_USAGE_AUTO,
      .vma_allocation_create_flags = VmaAllocationCreateFlags(0),
  };

  EXPECT_NE((base.hash()),
            (VKBufferKey{
                .size_in_bytes = 2048,
                .usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                .vma_memory_usage = VMA_MEMORY_USAGE_AUTO,
                .vma_allocation_create_flags = VmaAllocationCreateFlags(0),
            }
                 .hash()));
  EXPECT_NE((base.hash()),
            (VKBufferKey{
                .size_in_bytes = 1024,
                .usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                .vma_memory_usage = VMA_MEMORY_USAGE_AUTO,
                .vma_allocation_create_flags = VmaAllocationCreateFlags(0),
            }
                 .hash()));
  EXPECT_NE((base.hash()),
            (VKBufferKey{
                .size_in_bytes = 1024,
                .usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                .vma_memory_usage = VMA_MEMORY_USAGE_AUTO_PREFER_HOST,
                .vma_allocation_create_flags = VmaAllocationCreateFlags(0),
            }
                 .hash()));
  EXPECT_NE((base.hash()),
            (VKBufferKey{
                .size_in_bytes = 1024,
                .usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                .vma_memory_usage = VMA_MEMORY_USAGE_AUTO,
                .vma_allocation_create_flags = VMA_ALLOCATION_CREATE_MAPPED_BIT,
            }
                 .hash()));
}

TEST(VKBufferKey, equality_matches_fields)
{
  const VKBufferKey base = {
      .size_in_bytes = 1024,
      .usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
      .vma_memory_usage = VMA_MEMORY_USAGE_AUTO,
      .vma_allocation_create_flags = VmaAllocationCreateFlags(0),
  };
  const VKBufferKey same = base;

  EXPECT_TRUE(base == same);
  EXPECT_FALSE((base == VKBufferKey{
                            .size_in_bytes = 1025,
                            .usage = base.usage,
                            .vma_memory_usage = base.vma_memory_usage,
                            .vma_allocation_create_flags = base.vma_allocation_create_flags,
                        }));
  EXPECT_FALSE((base == VKBufferKey{
                            .size_in_bytes = base.size_in_bytes,
                            .usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                            .vma_memory_usage = base.vma_memory_usage,
                            .vma_allocation_create_flags = base.vma_allocation_create_flags,
                        }));
}

}  // namespace blender::gpu::tests
