/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "BLI_vector.hh"
#include "DNA_curve_types.h"
#include "GEO_sheet_ssi.hh"

namespace blender::surface_fillet {

/** Owned transition in world space, and explicit normalized contact trim loops.
 * The caller owns surface; no input carrier, object or Main is modified. */
struct Result {
  Nurb *surface = nullptr;
  Vector<float> trim_a;
  Vector<float> trim_b;
  int type_a = CU_TRIM_EXTERIOR;
  int type_b = CU_TRIM_EXTERIOR;
  int traced = 0;
};

/** Legacy rolling-ball algorithm, factored without changing its numerical behavior.
 * On failure result is untouched. Object wrappers are borrowed only for transforms. */
bool compute(Object *a,
             Nurb *nu_a,
             Object *b,
             Nurb *nu_b,
             float radius,
             int profile,
             bool reverse,
             Result &result,
             const char **r_error);

/** Same algorithm with explicit local carriers and transforms, without object wrappers. */
bool compute(const Surf &a,
             const Surf &b,
             float radius,
             int profile,
             bool reverse,
             Result &result,
             const char **r_error);

}  // namespace blender::surface_fillet
