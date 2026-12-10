/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "GEO_sheet_surface.hh"

namespace blender {

/** All three selected-surface results are owned by the caller, in the destination space.
 * Inputs are read-only. A failed operation leaves result untouched and owns no output. */
struct SurfaceTransitionResult {
  Curve *surface = nullptr;
  Curve *wall_a = nullptr;
  Curve *wall_b = nullptr;
};

bool sheet_node_transition(const float4x4 &to_world,
                           Span<SurfaceSource> sources,
                           const CurveHistStep &parameters,
                           SurfaceTransitionResult &result,
                           std::string &r_error);

}  // namespace blender
