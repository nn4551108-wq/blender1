/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "gpu_shader_material_interface.bsl.hh"

[[node]]
void node_sample_info(int &sample_index, int &max_samples, float2 &pixel, float2 &resolution)
{
  sample_index = 0;
  max_samples = 0;
  pixel = float2(0.0f);
  resolution = float2(0.0f);
}
