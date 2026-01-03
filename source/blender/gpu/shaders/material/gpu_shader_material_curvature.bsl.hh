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
                    float &result_curvature)
{
  // TODO implement "curvature_eval" for EEVEE.
  result_curvature = 0.5f;
}
