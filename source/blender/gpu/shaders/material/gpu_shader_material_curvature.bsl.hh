/* SPDX-FileCopyrightText: 2019-2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "gpu_shader_material_interface.bsl.hh"
#include "gpu_shader_math_vector_safe.bsl.hh"

[[node]]
void node_curvature(const float num_samples,
                    const float distance,
                    const KernelGlobals &kg,
                    const ShadingData &sd,
                    float &result_curvature,
                    float &result_convexity,
                    float &result_concavity)
{
  // TODO implement "curvature_eval" for EEVEE.
  float3 result = float3(0.5f, 0.0f, 0.0f);

  result_curvature = result.x;
  result_convexity = result.y;
  result_concavity = result.z;
}
