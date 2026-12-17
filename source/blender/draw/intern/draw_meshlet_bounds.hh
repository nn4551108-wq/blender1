/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup draw
 *
 * Host-only helper to pack #DrawMeshlet packed bounds.
 */

#pragma once

#include "BLI_math_vector.hh"

#include "draw_meshlet_shared.hh"

namespace blender::draw {

/**
 * Pack one meshlet's object-space AABB into #DrawMeshlet::packed_bounds, quantized against the
 * object's own AABB. Each axis stores its min (rounded down) and max (rounded up) endpoints
 * back to back. Both endpoints round outward so the decoded box always contains the meshlet.
 * A zero-range axis stores the full [0, mask] span.
 */
inline uint drw_meshlet_bounds_pack(float3 meshlet_min,
                                    float3 meshlet_max,
                                    float3 object_min,
                                    float3 object_max)
{
  const float mask = float(DRW_MESHLET_BOUNDS_MASK);
  const uint bits = DRW_MESHLET_BOUNDS_BITS;
  uint result = 0;
  uint min_q;
  uint max_q;
  float range;

  range = object_max.x - object_min.x;
  if (range <= 0.0f) {
    min_q = 0;
    max_q = DRW_MESHLET_BOUNDS_MASK;
  }
  else {
    min_q = uint(clamp(floor((meshlet_min.x - object_min.x) / range * mask), 0.0f, mask));
    max_q = uint(clamp(ceil((meshlet_max.x - object_min.x) / range * mask), 0.0f, mask));
  }
  result |= min_q | (max_q << bits);

  range = object_max.y - object_min.y;
  if (range <= 0.0f) {
    min_q = 0;
    max_q = DRW_MESHLET_BOUNDS_MASK;
  }
  else {
    min_q = uint(clamp(floor((meshlet_min.y - object_min.y) / range * mask), 0.0f, mask));
    max_q = uint(clamp(ceil((meshlet_max.y - object_min.y) / range * mask), 0.0f, mask));
  }
  result |= (min_q | (max_q << bits)) << (bits * 2u);

  range = object_max.z - object_min.z;
  if (range <= 0.0f) {
    min_q = 0;
    max_q = DRW_MESHLET_BOUNDS_MASK;
  }
  else {
    min_q = uint(clamp(floor((meshlet_min.z - object_min.z) / range * mask), 0.0f, mask));
    max_q = uint(clamp(ceil((meshlet_max.z - object_min.z) / range * mask), 0.0f, mask));
  }
  result |= (min_q | (max_q << bits)) << (bits * 4u);

  return result;
}

}  // namespace blender::draw
