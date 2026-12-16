/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#ifdef GPU_SHADER
#  pragma once
#  include "gpu_shader_compat.hh"
#endif

#include "gpu_shader_create_info.hh"

GPU_SHADER_CREATE_INFO(compositor_write_output_shared)
LOCAL_GROUP_SIZE(16, 16)
PUSH_CONSTANT(int2, lower_bound)
PUSH_CONSTANT(int2, upper_bound)
SAMPLER(0, sampler2D, input_tx)
IMAGE(0, SFLOAT_16_16_16_16, write, image2D, output_img)
COMPUTE_SOURCE("compositor_write_output.glsl")
GPU_SHADER_CREATE_END()

GPU_SHADER_CREATE_INFO(compositor_write_output)
ADDITIONAL_INFO(compositor_write_output_shared)
DO_STATIC_COMPILATION()
GPU_SHADER_CREATE_END()

GPU_SHADER_CREATE_INFO(compositor_write_output_accumulate)
ADDITIONAL_INFO(compositor_write_output_shared)
DEFINE("ACCUMULATE")
PUSH_CONSTANT(float, weight)
PUSH_CONSTANT(bool, store_accumulation)
IMAGE(1, SFLOAT_16_16_16_16, read_write, image2D, accumulated_img)
DO_STATIC_COMPILATION()
GPU_SHADER_CREATE_END()
