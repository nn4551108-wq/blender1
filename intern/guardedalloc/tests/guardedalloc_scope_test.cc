/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: Apache-2.0 */

#include "guardedalloc_test_base.h"

static void check_scoped_census()
{
  void *preexisting = MEM_new_uninitialized(64, __func__);
  void *outer = MEM_memory_scope_begin();
  MEM_delete_void(preexisting);
  void *retained = MEM_new_uninitialized(128, __func__);
  void *inner = MEM_memory_scope_begin();
  void *temporary = MEM_new_uninitialized(256, __func__);
  retained = MEM_realloc_uninitialized_id(retained, 512, __func__);
  MEM_delete_void(temporary);
  const MEMMemoryScopeStats nested = MEM_memory_scope_end(inner);
  EXPECT_TRUE(nested.complete);
  EXPECT_EQ(nested.peak_bytes, 768);
  EXPECT_EQ(nested.temporary_peak_bytes, 256);
  EXPECT_EQ(nested.retained_bytes, 512);
  EXPECT_EQ(nested.allocated_bytes, 768);
  const MEMMemoryScopeStats result = MEM_memory_scope_end(outer);
  EXPECT_TRUE(result.complete);
  EXPECT_EQ(result.peak_bytes, 896);
  EXPECT_EQ(result.temporary_peak_bytes, 384);
  EXPECT_EQ(result.retained_bytes, 512);
  EXPECT_EQ(result.allocated_bytes, 896);
  MEM_delete_void(retained);
}

TEST_F(LockFreeAllocatorTest, ScopedTemporaryAndRetainedAllocations)
{
  check_scoped_census();
}

TEST_F(GuardedAllocatorTest, ScopedTemporaryAndRetainedAllocations)
{
  check_scoped_census();
}
