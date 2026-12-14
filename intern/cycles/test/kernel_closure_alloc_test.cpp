/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: Apache-2.0 */

#include <gtest/gtest.h>

#include <cstring>
#include <type_traits>

#include "kernel/closure/alloc.h"

CCL_NAMESPACE_BEGIN

/* Closures find their extra data from the offset returned when allocating it, whatever its size,
 * after further allocations, and without it overlapping other closures or extra data. */
TEST(KernelClosure, ExtraOffset)
{
  ShaderData sd;
  sd.num_closure = 0;
  sd.num_closure_left = MAX_CLOSURE;

  /* Extra data smaller than, as large as, and larger than a closure. */
  const int sizes[] = {
      int(sizeof(float)), int(sizeof(ShaderClosure)), 2 * int(sizeof(ShaderClosure)) + 1};
  const ClosureType types[] = {
      CLOSURE_BSDF_DIFFUSE_ID, CLOSURE_BSDF_TRANSLUCENT_ID, CLOSURE_BSDF_SHEEN_ID};
  ShaderClosure *closures[3];
  uint offsets[3];

  for (int i = 0; i < 3; i++) {
    closures[i] = closure_alloc(&sd, sizeof(ShaderClosure), types[i], one_spectrum());
    ASSERT_NE(closures[i], nullptr);
    char *extra = closure_alloc_extra<char>(&sd, &offsets[i], sizes[i]);
    ASSERT_NE(extra, nullptr);
    EXPECT_EQ(closure_extra<char>(closures[i], offsets[i]), extra);
    memset(extra, 'a' + i, sizes[i]);

    /* A closure without extra data in between. */
    ASSERT_NE(closure_alloc(&sd, sizeof(ShaderClosure), CLOSURE_HOLDOUT_ID, one_spectrum()),
              nullptr);
  }

  /* The offsets stay valid after allocating more closures and extra data. */
  for (int i = 0; i < 3; i++) {
    EXPECT_EQ(closures[i]->type, types[i]);
    const char *extra = closure_extra<char>(closures[i], offsets[i]);
    for (int j = 0; j < sizes[i]; j++) {
      ASSERT_EQ(extra[j], 'a' + i) << "extra data " << i << ", byte " << j;
    }
  }

  /* Read-only closures give read-only extra data. */
  const ShaderClosure *const_closure = closures[0];
  static_assert(std::is_same_v<decltype(closure_extra<char>(const_closure, 0u)), const char *>);
  static_assert(std::is_same_v<decltype(closure_extra<char>(closures[0], 0u)), char *>);
  EXPECT_EQ(closure_extra<char>(const_closure, offsets[0]),
            closure_extra<char>(closures[0], offsets[0]));
}

CCL_NAMESPACE_END
