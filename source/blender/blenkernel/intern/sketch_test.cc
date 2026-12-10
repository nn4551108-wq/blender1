/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_sketch.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

TEST(sketch_solver, ConstraintsAndCurve)
{
  char err[2048] = {0};
  EXPECT_TRUE(BKE_sketch_selftest(err, sizeof(err))) << err;
}

}  // namespace blender::bke::tests
