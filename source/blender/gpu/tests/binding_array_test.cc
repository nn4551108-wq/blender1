/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: Apache-2.0 */

#include "testing/testing.h"

#include "GPU_binding_array.hh"
#include "GPU_capabilities.hh"
#include "GPU_compute.hh"
#include "GPU_shader.hh"
#include "GPU_state.hh"
#include "GPU_storage_buffer.hh"
#include "GPU_vertex_buffer.hh"
#include "GPU_vertex_format.hh"

#include "BLI_array.hh"
#include "BLI_math_vector_types.hh"

#include "gpu_shader_create_info.hh"
#include "gpu_testing.hh"

namespace blender::gpu::tests {

static void test_buffer_binding_array_vertex_buffers()
{
  /* TODO: Vulkan only requests BDAs when ray queries are enabled/supported. */
  if (!GPU_ray_query_support()) {
    GTEST_SKIP() << "BDAs are disabled.";
  }

  static constexpr int buffer_len = 3;
  static constexpr int vertex_len = 16;

  static const GPUVertFormat format = GPU_vertformat_from_attribute(
      "data", VertAttrType::SFLOAT_32_32_32_32);

  /* Unique value for each buffer/index. */
  auto vbo_value = [](int buffer, int index) {
    return float4(buffer, index, buffer * vertex_len + index, 1.0f);
  };

  Array<VertBufPtr> vbos(buffer_len);
  BufferBindingArrayPtr binding_array(GPU_buffer_binding_array_create(__func__, buffer_len));

  for (int buffer : IndexRange(buffer_len)) {
    vbos[buffer] = VertBufPtr(GPU_vertbuf_create_with_format(format));
    GPU_vertbuf_data_alloc(*vbos[buffer], vertex_len);
    MutableSpan<float4> data = vbos[buffer]->data<float4>();
    for (int i : IndexRange(vertex_len)) {
      data[i] = vbo_value(buffer, i);
    }

    binding_array->set(buffer, vbos[buffer].get());
  }

  using namespace gpu::shader;
  ShaderCreateInfo create_info("gpu_buffer_binding_array_test");
  create_info.compute_source("gpu_buffer_binding_array_test.glsl");
  create_info.local_group_size(1, 1);
  create_info.buffer_binding_array(0, Qualifier::read, "float4", "in_buffers");
  create_info.storage_buf(0, Qualifier::write, "float4", "out_data[]");
  create_info.push_constant(Type::int_t, "vertex_len");

  gpu::Shader *shader = GPU_shader_create_from_info(
      reinterpret_cast<GPUShaderCreateInfo *>(&create_info));
  ASSERT_NE(shader, nullptr);

  StorageBuf *out_buf = GPU_storagebuf_create(buffer_len * vertex_len * sizeof(float4));

  auto run_test = [&](Span<int> vbo_order) {
    GPU_storagebuf_clear_to_zero(out_buf);

    GPU_shader_bind(shader);
    GPU_shader_uniform_1i(shader, "vertex_len", vertex_len);
    binding_array->bind(GPU_shader_get_buffer_binding_array_binding(shader, "in_buffers"));
    GPU_storagebuf_bind(out_buf, GPU_shader_get_ssbo_binding(shader, "out_data"));
    GPU_compute_dispatch(shader, vertex_len, buffer_len, 1);
    GPU_shader_unbind();
    binding_array->unbind();

    GPU_memory_barrier(GPU_BARRIER_BUFFER_UPDATE);
    Array<float4> result(buffer_len * vertex_len);
    GPU_storagebuf_read(out_buf, result.data());

    Array<float4> expected(buffer_len * vertex_len);
    for (int slot : IndexRange(buffer_len)) {
      for (int i : IndexRange(vertex_len)) {
        expected[slot * vertex_len + i] = vbo_value(vbo_order[slot], i);
      }
    }
    EXPECT_EQ_SPAN(expected.as_span(), result.as_span());
  };

  run_test({0, 1, 2});
  binding_array->set(0, vbos[2].get());
  binding_array->set(2, vbos[0].get());
  run_test({2, 1, 0});

  GPU_storagebuf_free(out_buf);
  GPU_shader_free(shader);
}
GPU_VULKAN_TEST(buffer_binding_array_vertex_buffers)

}  // namespace blender::gpu::tests
