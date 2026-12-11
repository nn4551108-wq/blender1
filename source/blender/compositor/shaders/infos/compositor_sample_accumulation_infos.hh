/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#ifdef GPU_SHADER
#  pragma once
#  include "gpu_shader_compat.hh"
#endif

#include "gpu_shader_create_info.hh"

GPU_SHADER_CREATE_INFO(compositor_sample_accumulation)
LOCAL_GROUP_SIZE(16, 16)
PUSH_CONSTANT(float, weight)
SAMPLER(0, sampler2D, input_tx)
IMAGE(0, SFLOAT_16_16_16_16, read_write, image2D, accumulated_img)
COMPUTE_SOURCE("compositor_sample_accumulation.glsl")
DO_STATIC_COMPILATION()
GPU_SHADER_CREATE_END()
