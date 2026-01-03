/* SPDX-FileCopyrightText: 2019-2022 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "gpu_shader_material_interface.bsl.hh"
#include "gpu_shader_math_vector_safe.bsl.hh"

[[node]]
void node_curvature(float dist,
                    const float inverted,
                    const float sample_count,
                    const KernelGlobals &kg,
                    const ShadingData &sd,
                    float &result_curvature)
{
  // TODO implement "curvature_eval" for EEVEE.
  result_curvature = 1.0f;
}
