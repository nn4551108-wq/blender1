/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: Apache-2.0 */

#include "testing/testing.h"

#include "BLI_math_geom_c.hh"
#include "BLI_math_matrix.hh"
#include "GPU_context.hh"

#include "draw_cache.hh"
#include "draw_manager.hh"
#include "draw_meshlet_bounds.hh"
#include "draw_meshlet_shared.hh"
#include "draw_pass.hh"
#include "draw_shader.hh"
#include "draw_testing.hh"

#include <bitset>

namespace blender::draw {

static void test_draw_pass_all_commands()
{
  Texture tex;
  tex.ensure_2d(gpu::TextureFormat::UNORM_16_16_16_16, int2(1));

  UniformBuffer<uint4> ubo;
  ubo.push_update();

  StorageBuffer<uint4> ssbo;
  ssbo.push_update();

  /* Won't be dereferenced. */
  gpu::VertBuf *vbo = reinterpret_cast<gpu::VertBuf *>(1);
  gpu::IndexBuf *ibo = reinterpret_cast<gpu::IndexBuf *>(1);
  gpu::FrameBuffer *fb = nullptr;

  float4 color(1.0f, 1.0f, 1.0f, 0.0f);
  int3 dispatch_size(1);

  PassSimple pass = {"test.all_commands"};
  pass.init();
  pass.state_set(DRW_STATE_WRITE_COLOR | DRW_STATE_WRITE_STENCIL);
  pass.clear_color_depth_stencil(float4(0.25f, 0.5f, 100.0f, -2000.0f), 0.5f, 0xF0);
  pass.state_stencil(0x80, 0x0F, 0x8F);
  gpu::Shader *sh = GPU_shader_get_builtin_shader(GPU_SHADER_3D_IMAGE_COLOR);
  const int color_location = GPU_shader_get_uniform(sh, "color");
  const int mvp_location = GPU_shader_get_uniform(sh, "ModelViewProjectionMatrix");
  pass.shader_set(sh);
  pass.framebuffer_set(&fb);
  pass.subpass_transition(GPU_ATTACHMENT_IGNORE, {GPU_ATTACHMENT_WRITE, GPU_ATTACHMENT_READ});
  pass.bind_texture("image", tex);
  pass.bind_texture("image", &tex);
  pass.bind_image("missing_image", tex);       /* Should not crash. */
  pass.bind_image("missing_image", &tex);      /* Should not crash. */
  pass.bind_ubo("missing_ubo", ubo);           /* Should not crash. */
  pass.bind_ubo("missing_ubo", &ubo);          /* Should not crash. */
  pass.bind_ssbo("missing_ssbo", ssbo);        /* Should not crash. */
  pass.bind_ssbo("missing_ssbo", &ssbo);       /* Should not crash. */
  pass.bind_ssbo("missing_vbo_as_ssbo", vbo);  /* Should not crash. */
  pass.bind_ssbo("missing_vbo_as_ssbo", &vbo); /* Should not crash. */
  pass.bind_ssbo("missing_ibo_as_ssbo", ibo);  /* Should not crash. */
  pass.bind_ssbo("missing_ibo_as_ssbo", &ibo); /* Should not crash. */
  pass.push_constant("color", color);
  pass.push_constant("color", &color);
  pass.push_constant("ModelViewProjectionMatrix", float4x4::identity());
  pass.draw_procedural(GPU_PRIM_TRIS, 1, 3);

  /* Should not crash even if shader is not a compute. This is because we only serialize. */
  /* TODO(fclem): Use real compute shader. */
  pass.shader_set(GPU_shader_get_builtin_shader(GPU_SHADER_3D_IMAGE_COLOR));
  pass.dispatch(dispatch_size);
  pass.dispatch(&dispatch_size);
  pass.barrier(GPU_BARRIER_SHADER_IMAGE_ACCESS);

  /* Change references. */
  color[3] = 1.0f;
  dispatch_size = int3(2);

  std::string result = pass.serialize();
  std::stringstream expected;
  expected << ".test.all_commands" << std::endl;
  expected << "  .state_set(2147483654)" << std::endl;
  expected << "  .clear(color=(0.25, 0.5, 100, -2000), depth=0.5, stencil=0b11110000))"
           << std::endl;
  expected
      << "  .stencil_set(write_mask=0b10000000, reference=0b00001111, compare_mask=0b10001111)"
      << std::endl;
  expected << "  .shader_bind(gpu_shader_3D_image_color)" << std::endl;
  expected << "  .framebuffer_bind(nullptr)" << std::endl;
  expected << "  .subpass_transition(" << std::endl;
  expected << "depth=ignore," << std::endl;
  expected << "color0=write," << std::endl;
  expected << "color1=read," << std::endl;
  expected << "color2=ignore," << std::endl;
  expected << "color3=ignore," << std::endl;
  expected << "color4=ignore," << std::endl;
  expected << "color5=ignore," << std::endl;
  expected << "color6=ignore," << std::endl;
  expected << "color7=ignore" << std::endl;
  expected << ")" << std::endl;
  expected << "  .bind_texture(0, sampler=internal)" << std::endl;
  expected << "  .bind_texture_ref(0, sampler=internal)" << std::endl;
  expected << "  .bind_image(-1)" << std::endl;
  expected << "  .bind_image_ref(-1)" << std::endl;
  expected << "  .bind_uniform_buf(-1)" << std::endl;
  expected << "  .bind_uniform_buf_ref(-1)" << std::endl;
  expected << "  .bind_storage_buf(-1)" << std::endl;
  expected << "  .bind_storage_buf_ref(-1)" << std::endl;
  expected << "  .bind_vertbuf_as_ssbo(-1)" << std::endl;
  expected << "  .bind_vertbuf_as_ssbo_ref(-1)" << std::endl;
  expected << "  .bind_indexbuf_as_ssbo(-1)" << std::endl;
  expected << "  .bind_indexbuf_as_ssbo_ref(-1)" << std::endl;
  expected << "  .push_constant(" << color_location << ", data=(1, 1, 1, 0))" << std::endl;
  expected << "  .push_constant(" << color_location << ", data=(1, 1, 1, 1))" << std::endl;
  expected << "  .push_constant(" << mvp_location << ", data=(" << std::endl;
  expected << "(1, 0, 0, 0)," << std::endl;
  expected << "(0, 1, 0, 0)," << std::endl;
  expected << "(0, 0, 1, 0)," << std::endl;
  expected << "(0, 0, 0, 1)" << std::endl;
  expected << ")" << std::endl;
  expected << ")" << std::endl;
  expected << "  .draw(inst_len=1, vert_len=3, vert_first=0, res_id=0)" << std::endl;
  expected << "  .shader_bind(gpu_shader_3D_image_color)" << std::endl;
  expected << "  .dispatch(1, 1, 1)" << std::endl;
  expected << "  .dispatch_ref(2, 2, 2)" << std::endl;
  expected << "  .barrier(2)" << std::endl;

  EXPECT_EQ(result, expected.str());
}
DRAW_TEST(draw_pass_all_commands)

static void test_draw_pass_sub_ordering()
{
  PassSimple pass = {"test.sub_ordering"};
  pass.init();
  pass.shader_set(GPU_shader_get_builtin_shader(GPU_SHADER_3D_IMAGE_COLOR));
  pass.push_constant("test_pass", 1);

  PassSimple::Sub &sub1 = pass.sub("Sub1");
  sub1.push_constant("test_sub1", 11);

  PassSimple::Sub &sub2 = pass.sub("Sub2");
  sub2.push_constant("test_sub2", 21);

  /* Will execute after both sub. */
  pass.push_constant("test_pass", 2);

  /* Will execute after sub1. */
  sub2.push_constant("test_sub2", 22);

  /* Will execute before sub2. */
  sub1.push_constant("test_sub1", 12);

  /* Will execute before end of pass. */
  sub2.push_constant("test_sub2", 23);

  std::string result = pass.serialize();
  std::stringstream expected;
  expected << ".test.sub_ordering" << std::endl;
  expected << "  .shader_bind(gpu_shader_3D_image_color)" << std::endl;
  expected << "  .push_constant(-1, data=1)" << std::endl;
  expected << "  .Sub1" << std::endl;
  expected << "    .push_constant(-1, data=11)" << std::endl;
  expected << "    .push_constant(-1, data=12)" << std::endl;
  expected << "  .Sub2" << std::endl;
  expected << "    .push_constant(-1, data=21)" << std::endl;
  expected << "    .push_constant(-1, data=22)" << std::endl;
  expected << "    .push_constant(-1, data=23)" << std::endl;
  expected << "  .push_constant(-1, data=2)" << std::endl;

  EXPECT_EQ(result, expected.str());
}
DRAW_TEST(draw_pass_sub_ordering)

static void test_draw_pass_simple_draw()
{
  PassSimple pass = {"test.simple_draw"};
  pass.init();
  pass.shader_set(GPU_shader_get_builtin_shader(GPU_SHADER_3D_IMAGE_COLOR));
  /* Each draw procedural type uses a different batch. Groups are drawn in correct order. */
  pass.draw_procedural(GPU_PRIM_TRIS, 1, 10, 1, {1});
  pass.draw_procedural(GPU_PRIM_POINTS, 4, 20, 2, {2});
  pass.draw_procedural(GPU_PRIM_TRIS, 2, 30, 3, {3});
  pass.draw_procedural(GPU_PRIM_POINTS, 5, 40, 4, ResourceID(4, true));
  pass.draw_procedural(GPU_PRIM_LINES, 1, 50, 5, {5});
  pass.draw_procedural(GPU_PRIM_POINTS, 6, 60, 6, {5});
  pass.draw_procedural(GPU_PRIM_TRIS, 3, 70, 7, {6});

  PassSimple::Sub &sub = pass.sub("sub");
  sub.draw_procedural(GPU_PRIM_TRIS, 3, 80, 8, {8});

  std::string result = pass.serialize();
  std::stringstream expected;
  expected << ".test.simple_draw" << std::endl;
  expected << "  .shader_bind(gpu_shader_3D_image_color)" << std::endl;
  expected << "  .draw(inst_len=1, vert_len=10, vert_first=1, res_id=1)" << std::endl;
  expected << "  .draw(inst_len=4, vert_len=20, vert_first=2, res_id=2)" << std::endl;
  expected << "  .draw(inst_len=2, vert_len=30, vert_first=3, res_id=3)" << std::endl;
  expected << "  .draw(inst_len=5, vert_len=40, vert_first=4, res_id=4)" << std::endl;
  expected << "  .draw(inst_len=1, vert_len=50, vert_first=5, res_id=5)" << std::endl;
  expected << "  .draw(inst_len=6, vert_len=60, vert_first=6, res_id=5)" << std::endl;
  expected << "  .draw(inst_len=3, vert_len=70, vert_first=7, res_id=6)" << std::endl;
  expected << "  .sub" << std::endl;
  expected << "    .draw(inst_len=3, vert_len=80, vert_first=8, res_id=8)" << std::endl;

  EXPECT_EQ(result, expected.str());
}
DRAW_TEST(draw_pass_simple_draw)

static void test_draw_pass_multi_draw()
{
  PassMain pass = {"test.multi_draw"};
  pass.init();
  pass.shader_set(GPU_shader_get_builtin_shader(GPU_SHADER_3D_IMAGE_COLOR));
  /* Each draw procedural type uses a different batch. Groups are drawn in reverse order. */
  pass.draw_procedural(GPU_PRIM_TRIS, 1, -1, -1, {1});
  pass.draw_procedural(GPU_PRIM_POINTS, 4, -1, -1, {2});
  pass.draw_procedural(GPU_PRIM_TRIS, 2, -1, -1, {3});
  pass.draw_procedural(GPU_PRIM_POINTS, 5, -1, -1, ResourceID(4, true));
  pass.draw_procedural(GPU_PRIM_LINES, 1, -1, -1, {5});
  pass.draw_procedural(GPU_PRIM_POINTS, 6, -1, -1, {5});
  pass.draw_procedural(GPU_PRIM_TRIS, 3, -1, -1, {6});
  /* Custom calls should use their own group and never be batched. */
  pass.draw_procedural(GPU_PRIM_TRIS, 2, 2, 2, {7});
  pass.draw_procedural(GPU_PRIM_TRIS, 2, 2, 2, {8});

  std::string result = pass.serialize();
  std::stringstream expected;
  expected << ".test.multi_draw" << std::endl;
  expected << "  .shader_bind(gpu_shader_3D_image_color)" << std::endl;
  expected << "  .draw_multi(5)" << std::endl;
  expected << "    .group(id=4, len=2)" << std::endl;
  expected << "      .proto(instance_len=2, resource_id=8, front_face)" << std::endl;
  expected << "    .group(id=3, len=2)" << std::endl;
  expected << "      .proto(instance_len=2, resource_id=7, front_face)" << std::endl;
  expected << "    .group(id=2, len=1)" << std::endl;
  expected << "      .proto(instance_len=1, resource_id=5, front_face)" << std::endl;
  expected << "    .group(id=1, len=15)" << std::endl;
  expected << "      .proto(instance_len=5, resource_id=4, back_face)" << std::endl;
  expected << "      .proto(instance_len=6, resource_id=5, front_face)" << std::endl;
  expected << "      .proto(instance_len=4, resource_id=2, front_face)" << std::endl;
  expected << "    .group(id=0, len=6)" << std::endl;
  expected << "      .proto(instance_len=3, resource_id=6, front_face)" << std::endl;
  expected << "      .proto(instance_len=2, resource_id=3, front_face)" << std::endl;
  expected << "      .proto(instance_len=1, resource_id=1, front_face)" << std::endl;

  EXPECT_EQ(result, expected.str());
}
DRAW_TEST(draw_pass_multi_draw)

static void test_draw_pass_sortable()
{
  PassSortable pass = {"test.sortable"};
  pass.init();

  pass.sub("Sub3", 3.0f);
  pass.sub("Sub2", 2.0f);
  pass.sub("Sub5", 4.0f);
  pass.sub("Sub4", 3.0f);
  pass.sub("Sub1", 1.0f);

  std::string result = pass.serialize();
  std::stringstream expected;
  expected << ".test.sortable" << std::endl;
  expected << "  .Sub1" << std::endl;
  expected << "  .Sub2" << std::endl;
  expected << "  .Sub3" << std::endl;
  expected << "  .Sub4" << std::endl;
  expected << "  .Sub5" << std::endl;

  EXPECT_EQ(result, expected.str());
}
DRAW_TEST(draw_pass_sortable)

static void test_meshlet_requested_batch()
{
  /* A batch in the #DRW_batch_request state has no geometry: wrapping it must not read its
   * draw parameters, and the meshlet stays empty. */
  {
    Batch mesh(GPU_batch_calloc());
    const Span<DrawMeshlet> meshlets = mesh.meshlets();
    EXPECT_EQ(meshlets.size(), 1);
    EXPECT_EQ(meshlets[0].vertex_count, 0);
  }

  /* Once the batch carries geometry, #meshlet_resync reads its draw parameters. */
  GPUVertFormat format = {0};
  GPU_vertformat_attr_add(&format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  gpu::VertBuf *vbo = GPU_vertbuf_create_with_format(format);
  GPU_vertbuf_data_alloc(*vbo, 8);
  GPUIndexBufBuilder ibo_builder;
  GPU_indexbuf_init(&ibo_builder, GPU_PRIM_TRIS, 2, 8);
  for (uint i = 0; i < 6; i++) {
    GPU_indexbuf_add_generic_vert(&ibo_builder, i);
  }
  gpu::IndexBuf *ibo = GPU_indexbuf_build(&ibo_builder);
  gpu::Batch *batch = GPU_batch_create_ex(
      GPU_PRIM_TRIS, vbo, ibo, GPU_BATCH_OWNS_VBO | GPU_BATCH_OWNS_INDEX);
  {
    Batch mesh(batch, /*owns_batch=*/false);
    mesh.meshlet_resync();
    const Span<DrawMeshlet> meshlets = mesh.meshlets();
    EXPECT_EQ(meshlets[0].vertex_start, 0);
    EXPECT_EQ(meshlets[0].vertex_count, 6);
    EXPECT_EQ(meshlets[0].base_index, 0);
    /* The meshlet spans the whole object, so every axis stores the full quantized range. */
    EXPECT_EQ(meshlets[0].packed_bounds, DRW_MESHLET_BOUNDS_FULL);
  }
  GPU_batch_discard(batch);

  /* A procedural draw-mesh has no geometry of its own, so its meshlet is empty. */
  Batch mesh_procedural(GPU_PRIM_TRIS);
  const Span<DrawMeshlet> meshlets = mesh_procedural.meshlets();
  EXPECT_EQ(meshlets.size(), 1);
  EXPECT_EQ(meshlets[0].vertex_count, 0);
}
DRAW_TEST(meshlet_requested_batch)

static gpu::Batch *make_meshlet_test_batch(int vertex_count)
{
  GPUVertFormat format = {0};
  GPU_vertformat_attr_add(&format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  gpu::VertBuf *vbo = GPU_vertbuf_create_with_format(format);
  GPU_vertbuf_data_alloc(*vbo, 8);
  GPUIndexBufBuilder ibo_builder;
  GPU_indexbuf_init(&ibo_builder, GPU_PRIM_TRIS, vertex_count / 3, 8);
  for (uint i = 0; i < vertex_count; i++) {
    GPU_indexbuf_add_generic_vert(&ibo_builder, i);
  }
  gpu::IndexBuf *ibo = GPU_indexbuf_build(&ibo_builder);
  return GPU_batch_create_ex(GPU_PRIM_TRIS, vbo, ibo, GPU_BATCH_OWNS_VBO | GPU_BATCH_OWNS_INDEX);
}

static void test_meshlet_register_dedup()
{
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  float4x4 win_mat;
  orthographic_m4(win_mat.ptr(), -1, 1, -1, 1, -1, 1);
  float4x4 obmat = math::from_scale<float4x4>(float3(0.5f));

  gpu::Batch *batch_a = make_meshlet_test_batch(6);
  gpu::Batch *batch_b = make_meshlet_test_batch(3);

  View view("test_view");
  view.sync(float4x4::identity(), win_mat);

  Manager drw;
  gpu::Shader *sh = GPU_shader_get_builtin_shader(GPU_SHADER_3D_UNIFORM_COLOR);

  /* The mesh wrappers are the frame-to-frame identity the dedup rule relies on, as in the
   * caches that reuse them. */
  Batch mesh_a(batch_a, /*owns_batch=*/false);
  mesh_a.meshlet_resync();
  Batch mesh_b(batch_b, /*owns_batch=*/false);
  mesh_b.meshlet_resync();

  /* Frame 1: mesh A drawn by two resources. Its meshlet is stored once, and both resources
   * point at the same dense range. */
  {
    drw.begin_sync();
    ResourceHandleRange handle_a = drw.resource_handle(obmat);
    ResourceHandleRange handle_b = drw.resource_handle(obmat);
    drw.end_sync();

    PassMain pass = {"test.meshlet_dedup"};
    pass.init();
    pass.shader_set(sh);
    pass.draw(&mesh_a, handle_a);
    pass.draw(&mesh_a, handle_b);

    drw.submit(pass, view);

    Manager::DataDebugOutput data = drw.data_debug();
    EXPECT_EQ(data.meshlets.size(), 1);
    EXPECT_EQ(data.meshlets[0].vertex_count, 6);
    EXPECT_EQ(data.meshlet_instances.size(), 2);
    const uint id_a = static_cast<ResourceHandle>(handle_a).index();
    const uint id_b = static_cast<ResourceHandle>(handle_b).index();
    /* Both resources share the one stored meshlet, and each gets its own instance. */
    bool saw_a = false, saw_b = false;
    for (const MeshletInstance &instance : data.meshlet_instances) {
      EXPECT_EQ(instance.meshlet_id, 0);
      if (instance.resource_id == id_a) {
        saw_a = true;
      }
      else if (instance.resource_id == id_b) {
        saw_b = true;
      }
    }
    EXPECT_TRUE(saw_a);
    EXPECT_TRUE(saw_b);
  }

  /* Frame 2: the dense array does not accumulate across frames — mesh A re-registers in slot 0
   * and mesh B takes slot 1 — and each resource points at its own mesh's range. */
  {
    drw.begin_sync();
    ResourceHandleRange handle_a = drw.resource_handle(obmat);
    ResourceHandleRange handle_b = drw.resource_handle(obmat);
    drw.end_sync();

    PassMain pass = {"test.meshlet_dedup"};
    pass.init();
    pass.shader_set(sh);
    pass.draw(&mesh_a, handle_a);
    pass.draw(&mesh_b, handle_b);

    drw.submit(pass, view);

    Manager::DataDebugOutput data = drw.data_debug();
    EXPECT_EQ(data.meshlets.size(), 2);
    EXPECT_EQ(data.meshlets[0].vertex_count, 6);
    EXPECT_EQ(data.meshlets[1].vertex_count, 3);
    EXPECT_EQ(data.meshlet_instances.size(), 2);
    const uint id_a = static_cast<ResourceHandle>(handle_a).index();
    const uint id_b = static_cast<ResourceHandle>(handle_b).index();
    /* Mesh A's instance points at meshlet 0, mesh B's at meshlet 1. */
    bool saw_a = false, saw_b = false;
    for (const MeshletInstance &instance : data.meshlet_instances) {
      if (instance.resource_id == id_a) {
        EXPECT_EQ(instance.meshlet_id, 0);
        saw_a = true;
      }
      else if (instance.resource_id == id_b) {
        EXPECT_EQ(instance.meshlet_id, 1);
        saw_b = true;
      }
    }
    EXPECT_TRUE(saw_a);
    EXPECT_TRUE(saw_b);
  }

  GPU_batch_discard(batch_a);
  GPU_batch_discard(batch_b);
  DRW_shaders_free();
}
DRAW_TEST(meshlet_register_dedup)
static void test_meshlet_register_lazy_resync()
{
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  float4x4 obmat = math::from_scale<float4x4>(float3(0.5f));

  GPUVertFormat format = {0};
  GPU_vertformat_attr_add(&format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  gpu::VertBuf *vbo = GPU_vertbuf_create_with_format(format);
  GPU_vertbuf_data_alloc(*vbo, 8);
  GPUIndexBufBuilder ibo_builder;
  GPU_indexbuf_init(&ibo_builder, GPU_PRIM_TRIS, 2, 8);
  for (uint i = 0; i < 6; i++) {
    GPU_indexbuf_add_generic_vert(&ibo_builder, i);
  }
  gpu::IndexBuf *ibo = GPU_indexbuf_build(&ibo_builder);

  /* Wrap an empty batch: the whole-mesh meshlet stays empty. */
  gpu::Batch *batch = GPU_batch_calloc();
  Batch mesh(batch);
  EXPECT_EQ(mesh.meshlets()[0].vertex_count, 0);

  /* Fill the batch after wrapping, without calling #meshlet_resync(). */
  GPU_batch_init_ex(batch, GPU_PRIM_TRIS, vbo, ibo, GPU_BATCH_OWNS_VBO | GPU_BATCH_OWNS_INDEX);

  Manager drw;
  gpu::Shader *sh = GPU_shader_get_builtin_shader(GPU_SHADER_3D_UNIFORM_COLOR);

  float4x4 win_mat;
  orthographic_m4(win_mat.ptr(), -1, 1, -1, 1, -1, 1);
  View view("test_view");
  view.sync(float4x4::identity(), win_mat);

  drw.begin_sync();
  ResourceHandleRange handle = drw.resource_handle(obmat);
  drw.end_sync();

  PassMain pass = {"test.meshlet_lazy_resync"};
  pass.init();
  pass.shader_set(sh);
  pass.draw(&mesh, handle);
  drw.submit(pass, view);

  /* Registration filled the meshlet from the batch's draw parameters. */
  Manager::DataDebugOutput data = drw.data_debug();
  EXPECT_EQ(data.meshlets.size(), 1);
  EXPECT_EQ(data.meshlets[0].vertex_count, 6);
  EXPECT_EQ(data.meshlets[0].packed_bounds, DRW_MESHLET_BOUNDS_FULL);
  DRW_shaders_free();
}
DRAW_TEST(meshlet_register_lazy_resync)

static void test_meshlet_register_reordered()
{
  /* The group's meshlet offset must track the batch's registration offset across syncs: the
   * registration order follows the submit order, so a group must not keep the offset it was
   * assigned in an earlier sync when the order flips. */
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  float4x4 win_mat;
  orthographic_m4(win_mat.ptr(), -1, 1, -1, 1, -1, 1);
  View view("test_view");
  view.sync(float4x4::identity(), win_mat);

  /* Distinct vertex counts, so a group reading the wrong batch's meshlet is observable. */
  gpu::Batch *batch_a = make_meshlet_test_batch(6);
  gpu::Batch *batch_b = make_meshlet_test_batch(3);

  Manager drw;
  Batch mesh_a(batch_a, /*owns_batch=*/false);
  Batch mesh_b(batch_b, /*owns_batch=*/false);

  float4x4 obmat = math::from_scale<float4x4>(float3(0.5f));
  drw.begin_sync();
  /* No bounds: always visible. */
  ResourceHandleRange handle_a = drw.resource_handle(obmat);
  ResourceHandleRange handle_b = drw.resource_handle(obmat);
  drw.end_sync();

  Texture tex;
  tex.ensure_2d(gpu::TextureFormat::SFLOAT_16_16_16_16, int2(1));
  gpu::Shader *sh = GPU_shader_get_builtin_shader(GPU_SHADER_3D_IMAGE_COLOR);

  PassMain pass_a = {"test.meshlet_reordered_a"};
  pass_a.init();
  pass_a.shader_set(sh);
  pass_a.bind_texture("image", tex);
  pass_a.draw(&mesh_a, handle_a);
  PassMain pass_b = {"test.meshlet_reordered_b"};
  pass_b.init();
  pass_b.shader_set(sh);
  pass_b.bind_texture("image", tex);
  pass_b.draw(&mesh_b, handle_b);

  /* Sync 1: submit A first, so batch A registers its meshlets at offset 0. */
  drw.submit(pass_a, view);
  drw.submit(pass_b, view);

  /* Sync 2: the same resources, but submit B first, so batch B registers at offset 0. */
  drw.begin_sync();
  drw.resource_handle(obmat);
  drw.resource_handle(obmat);
  drw.end_sync();

  Manager::SubmitDebugOutput debug_b = drw.submit_debug(pass_b, view);
  Manager::SubmitDebugOutput debug_a = drw.submit_debug(pass_a, view);

  /* Each group draws its own batch's range despite the flipped registration order. */
  ASSERT_EQ(debug_b.commands.size(), 2);
  EXPECT_EQ(debug_b.commands[1].indexed.vertex_len, 3);
  ASSERT_EQ(debug_a.commands.size(), 2);
  EXPECT_EQ(debug_a.commands[1].indexed.vertex_len, 6);

  GPU_batch_discard(batch_a);
  GPU_batch_discard(batch_b);
  GPU_render_end();
  DRW_shaders_free();
}
DRAW_TEST(meshlet_register_reordered)

static void test_draw_resource_id_gen()
{
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  float4x4 win_mat;
  orthographic_m4(win_mat.ptr(), -1, 1, -1, 1, -1, 1);

  View view("test_view");
  view.sync(float4x4::identity(), win_mat);

  Manager drw;

  float4x4 obmat_1 = math::from_scale<float4x4>(float3(-0.5f));
  float4x4 obmat_2 = math::from_scale<float4x4>(float3(0.5f));

  drw.begin_sync();
  ResourceHandleRange handle1 = drw.resource_handle(obmat_1);
  ResourceHandleRange handle2 = drw.resource_handle(obmat_1);
  ResourceHandleRange handle3 = drw.resource_handle(obmat_2);
  drw.resource_handle(obmat_2, float3(2), float3(1));
  drw.end_sync();

  {
    /* Computed on CPU. */
    PassSimple pass = {"test.resource_id"};
    pass.init();
    pass.shader_set(
        GPU_shader_get_builtin_shader(GPU_SHADER_3D_POINT_UNIFORM_SIZE_UNIFORM_COLOR_AA));
    pass.draw_procedural(GPU_PRIM_TRIS, 1, -1, -1, handle2);
    pass.draw_procedural(GPU_PRIM_POINTS, 4, -1, -1, handle1);
    pass.draw_procedural(GPU_PRIM_TRIS, 2, -1, -1, handle3);
    pass.draw_procedural(GPU_PRIM_POINTS, 5, -1, -1, handle1);
    pass.draw_procedural(GPU_PRIM_LINES, 1, -1, -1, handle3);
    pass.draw_procedural(GPU_PRIM_POINTS, 6, -1, -1, handle2);
    pass.draw_procedural(GPU_PRIM_TRIS, 3, -1, -1, handle1);

    Manager::SubmitDebugOutput debug = drw.submit_debug(pass, view);

    std::stringstream result;
    for (auto val : debug.resource_id) {
      result << val << " ";
    }

    StringRefNull expected_simple = "0 2 1 1 1 1 3 3 1 1 1 1 1 3 2 2 2 2 2 2 1 1 1 ";
    EXPECT_EQ(result.str(), expected_simple);
  }

  {
    /* The same test with PassMain, computed on the GPU. */
    PassMain pass = {"test.resource_id"};
    pass.init();
    pass.shader_set(
        GPU_shader_get_builtin_shader(GPU_SHADER_3D_POINT_UNIFORM_SIZE_UNIFORM_COLOR_AA));
    pass.draw_procedural(GPU_PRIM_TRIS, 1, -1, -1, handle2);
    pass.draw_procedural(GPU_PRIM_POINTS, 4, -1, -1, handle1);
    pass.draw_procedural(GPU_PRIM_TRIS, 2, -1, -1, handle3);
    pass.draw_procedural(GPU_PRIM_POINTS, 5, -1, -1, handle1);
    pass.draw_procedural(GPU_PRIM_LINES, 1, -1, -1, handle3);
    pass.draw_procedural(GPU_PRIM_POINTS, 6, -1, -1, handle2);
    pass.draw_procedural(GPU_PRIM_TRIS, 3, -1, -1, handle1);

    Manager::SubmitDebugOutput debug = drw.submit_debug(pass, view);

    std::stringstream result;
    for (auto val : debug.resource_id) {
      result << val << " ";
    }

    /* PassMain sorts the handles by batch, so different primitives use different batches. */
    StringRefNull expected_main = "2 3 3 1 1 1 1 1 1 1 1 1 1 1 1 2 2 2 2 2 2 3 ";
    EXPECT_EQ(result.str(), expected_main);
  }

  GPU_render_end();
  DRW_shaders_free();
}
DRAW_TEST(draw_resource_id_gen)

static void test_draw_visibility()
{
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  float4x4 win_mat;
  orthographic_m4(win_mat.ptr(), -1, 1, -1, 1, -1, 1);

  View view("test_view");
  view.sync(float4x4::identity(), win_mat);

  Manager drw;

  float4x4 obmat_1 = math::from_scale<float4x4>(float3(-0.5f));
  float4x4 obmat_2 = math::from_scale<float4x4>(float3(0.5f));

  drw.begin_sync();
  ResourceHandleRange handle_1 = drw.resource_handle(obmat_1); /* No bounds, always visible. */
  ResourceHandleRange handle_2 = drw.resource_handle(
      obmat_1, float3(7), float3(1)); /* Out of view. */
  ResourceHandleRange handle_3 = drw.resource_handle(
      obmat_2, float3(0), float3(1)); /* Inside view. */
  drw.end_sync();

  Texture tex;
  tex.ensure_2d(gpu::TextureFormat::SFLOAT_16_16_16_16, int2(1));

  PassMain pass = {"test.visibility"};
  pass.init();
  pass.shader_set(GPU_shader_get_builtin_shader(GPU_SHADER_3D_IMAGE_COLOR));
  pass.bind_texture("image", tex);
  /* Each drawn (batch, resource) pair registers one whole-mesh instance: the visibility buffer
   * holds one visibility bit per drawn resource, in draw order (default {0} first). */
  pass.draw_procedural(GPU_PRIM_TRIS, 1, -1);
  pass.draw_procedural(GPU_PRIM_TRIS, 1, -1, -1, handle_1);
  pass.draw_procedural(GPU_PRIM_TRIS, 1, -1, -1, handle_2);
  pass.draw_procedural(GPU_PRIM_TRIS, 1, -1, -1, handle_3);

  Manager::SubmitDebugOutput debug = drw.submit_debug(pass, view);
  Vector<uint32_t> expected_visibility = {0};

  std::stringstream result;
  for (auto val : debug.visibility) {
    result << std::bitset<32>(val);
  }

  EXPECT_EQ(result.str(),
            "11111111111111111111111111111011"
            "11111111111111111111111111111111"
            "11111111111111111111111111111111"
            "11111111111111111111111111111111");

  GPU_render_end();
  DRW_shaders_free();
}
DRAW_TEST(draw_visibility)

static void test_draw_visibility_meshlet()
{
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  float4x4 win_mat;
  orthographic_m4(win_mat.ptr(), -1, 1, -1, 1, -1, 1);

  View view("test_view");
  view.sync(float4x4::identity(), win_mat);

  Manager drw;

  gpu::Batch *batch = make_meshlet_test_batch(6);
  Batch mesh(batch, /*owns_batch=*/false);
  mesh.meshlet_resync();

  float4x4 obmat_1 = math::from_scale<float4x4>(float3(-0.5f));
  float4x4 obmat_2 = math::from_scale<float4x4>(float3(0.5f));

  drw.begin_sync();
  /* Resource 0 (default) is always visible. */
  drw.resource_handle(obmat_1); /* Resource 1: no bounds, always visible. */
  ResourceHandleRange handle_in = drw.resource_handle(
      obmat_2, float3(0), float3(1)); /* Resource 2: in view. */
  ResourceHandleRange handle_out = drw.resource_handle(
      obmat_1, float3(7), float3(1)); /* Resource 3: out of view. */
  drw.end_sync();

  Texture tex;
  tex.ensure_2d(gpu::TextureFormat::SFLOAT_16_16_16_16, int2(1));

  PassMain pass = {"test.visibility_meshlet"};
  pass.init();
  pass.shader_set(GPU_shader_get_builtin_shader(GPU_SHADER_3D_IMAGE_COLOR));
  pass.bind_texture("image", tex);
  /* Both meshed resources carry exactly one full-span meshlet, so command generation gates on
   * the instance's visibility bit: the in-view one survives, the out-of-view one is culled. */
  pass.draw(&mesh, handle_in);
  pass.draw(&mesh, handle_out);

  Manager::SubmitDebugOutput debug = drw.submit_debug(pass, view);

  /* Instances in draw order: the in-view resource visible, the out-of-view one culled. The
   * buffer is cleared all-visible, so only the culled instance's bit is masked. */
  std::stringstream result;
  for (auto val : debug.visibility) {
    result << std::bitset<32>(val);
  }
  EXPECT_EQ(result.str(),
            "11111111111111111111111111111101"
            "11111111111111111111111111111111"
            "11111111111111111111111111111111"
            "11111111111111111111111111111111");

  /* Both resources draw the same one-meshlet batch and share one group: the in-view resource
   * is binned into the front-facing slot, the culled one adds no instance. */
  EXPECT_EQ(debug.resource_id.size(), 2);
  EXPECT_EQ(debug.resource_id[0], 2); /* The visible resource, compacted at the region start. */

  /* The matrix-based resource handles are not marked inverted, so both instances are
   * front-facing (back_len 0): the back-facing command is a no-op and the front-facing one
   * draws the single visible instance over the full vertex range. */
  ASSERT_EQ(debug.commands.size(), 2);
  for (const auto &cmd : debug.commands) {
    EXPECT_EQ(cmd.indexed.vertex_len, 6);
    EXPECT_EQ(cmd.indexed.vertex_first, 0);
    EXPECT_EQ(cmd.indexed.base_index, 0);
  }
  EXPECT_EQ(debug.commands[0].indexed.instance_len, 0);   /* Back-facing (none). */
  EXPECT_EQ(debug.commands[1].indexed.instance_len, 1);   /* Front-facing (in-view instance). */
  EXPECT_EQ(debug.commands[1].indexed.instance_first, 0); /* Front-facing region start. */

  GPU_batch_discard(batch);
  GPU_render_end();
  DRW_shaders_free();
}
DRAW_TEST(draw_visibility_meshlet)

static void test_draw_visibility_meshlet_redispatch()
{
  /* The visibility buffer grows only within a sync: 128 in-view instances fill the minimum
   * 4-word buffer, so the 129th instance forces a re-dispatch or command generation reads it
   * as culled. */
  constexpr int pass_a_instance_count = 128;

  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  float4x4 win_mat;
  orthographic_m4(win_mat.ptr(), -1, 1, -1, 1, -1, 1);

  View view("test_view");
  view.sync(float4x4::identity(), win_mat);

  Manager drw;

  gpu::Batch *batch_a = make_meshlet_test_batch(6);
  Batch mesh_a(batch_a, /*owns_batch=*/false);
  mesh_a.meshlet_resync();
  gpu::Batch *batch_b = make_meshlet_test_batch(6);
  Batch mesh_b(batch_b, /*owns_batch=*/false);
  mesh_b.meshlet_resync();

  float4x4 obmat_in = math::from_scale<float4x4>(float3(0.5f)); /* In view. */

  drw.begin_sync();
  Vector<ResourceHandleRange> handles;
  for (int i = 0; i < pass_a_instance_count; i++) {
    handles.append(drw.resource_handle(obmat_in, float3(0), float3(1)));
  }
  drw.end_sync();

  Texture tex;
  tex.ensure_2d(gpu::TextureFormat::SFLOAT_16_16_16_16, int2(1));

  /* The first submit is the view's first visibility dispatch, and its per-instance buffer is
   * sized for this pass's 128 instances (4 words). */
  PassMain pass_a = {"test.visibility_redispatch_a"};
  pass_a.init();
  pass_a.shader_set(GPU_shader_get_builtin_shader(GPU_SHADER_3D_IMAGE_COLOR));
  pass_a.bind_texture("image", tex);
  for (const ResourceHandleRange &handle : handles) {
    pass_a.draw(&mesh_a, handle);
  }
  Manager::SubmitDebugOutput debug_a = drw.submit_debug(pass_a, view);

  /* All in-view instances draw. */
  uint drawn_a = 0;
  for (const auto &cmd : debug_a.commands) {
    drawn_a += cmd.indexed.instance_len;
  }
  EXPECT_EQ(drawn_a, pass_a_instance_count);

  /* The second submit adds one in-view instance (a different batch under an existing resource,
   * so no counts change) at index 128, beyond the first dispatch's buffer: the view must
   * redispatch. */
  PassMain pass_b = {"test.visibility_redispatch_b"};
  pass_b.init();
  pass_b.shader_set(GPU_shader_get_builtin_shader(GPU_SHADER_3D_IMAGE_COLOR));
  pass_b.bind_texture("image", tex);
  pass_b.draw(&mesh_b, handles[0]);
  Manager::SubmitDebugOutput debug_b = drw.submit_debug(pass_b, view);

  /* The new instance is evaluated as in-view: the visibility buffer grew past the first dispatch's
   * 4 words (instance 128 lives in word 4) and the instance's own bit is set. */
  ASSERT_GE(debug_b.visibility.size(), 5u);
  EXPECT_EQ(debug_b.visibility[128u / 32u] & (1u << (128u % 32u)), 1u);

  uint drawn_b = 0;
  for (const auto &cmd : debug_b.commands) {
    drawn_b += cmd.indexed.instance_len;
  }
  EXPECT_EQ(drawn_b, 1);

  GPU_batch_discard(batch_a);
  GPU_batch_discard(batch_b);
  GPU_render_end();
  DRW_shaders_free();
}
DRAW_TEST(draw_visibility_meshlet_redispatch)

static void test_meshlet_instance_dedup()
{
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  float4x4 win_mat;
  orthographic_m4(win_mat.ptr(), -1, 1, -1, 1, -1, 1);

  View view("test_view");
  view.sync(float4x4::identity(), win_mat);

  Manager drw;

  gpu::Batch *batch = make_meshlet_test_batch(6);
  Batch mesh(batch, /*owns_batch=*/false);
  mesh.meshlet_resync();

  float4x4 obmat_in = math::from_scale<float4x4>(float3(0.5f)); /* In view. */
  drw.begin_sync();
  ResourceHandleRange handle = drw.resource_handle(obmat_in, float3(0), float3(1));
  drw.end_sync();

  Texture tex;
  tex.ensure_2d(gpu::TextureFormat::SFLOAT_16_16_16_16, int2(1));

  /* Two passes drawing the same (batch, resource): the instance list must hold the pair a
   * single time (not once per pass), so the visibility grid and the command buffers stay sized
   * for the scene's unique (mesh, object) set. */
  PassMain pass_a = {"test.instance_dedup_a"};
  pass_a.init();
  pass_a.shader_set(GPU_shader_get_builtin_shader(GPU_SHADER_3D_IMAGE_COLOR));
  pass_a.bind_texture("image", tex);
  pass_a.draw(&mesh, handle);
  Manager::SubmitDebugOutput debug_a = drw.submit_debug(pass_a, view);

  PassMain pass_b = {"test.instance_dedup_b"};
  pass_b.init();
  pass_b.shader_set(GPU_shader_get_builtin_shader(GPU_SHADER_3D_IMAGE_COLOR));
  pass_b.bind_texture("image", tex);
  pass_b.draw(&mesh, handle);
  Manager::SubmitDebugOutput debug_b = drw.submit_debug(pass_b, view);

  EXPECT_EQ(drw.data_debug().meshlet_instances.size(), 1);

  /* Both passes draw the shared instance. */
  for (const Manager::SubmitDebugOutput &debug : {debug_a, debug_b}) {
    uint drawn = 0;
    for (const auto &cmd : debug.commands) {
      drawn += cmd.indexed.instance_len;
    }
    EXPECT_EQ(drawn, 1);
  }

  GPU_batch_discard(batch);
  GPU_render_end();
  DRW_shaders_free();
}
DRAW_TEST(meshlet_instance_dedup)
/* Exposes the view's UBOs so the visibility pass can be dispatched manually. */
class CullingTestView : public View {
 public:
  using View::View;
  gpu::UniformBuf **ubo_data()
  {
    return &data_;
  }
  gpu::UniformBuf **ubo_culling()
  {
    return &culling_;
  }
  void upload()
  {
    data_.push_update();
    culling_.push_update();
  }
  /* Mark a view disabled, as the view finalize pass does for views that were never synced
   * (negative radius = disabled). */
  void disable_view(int view_id)
  {
    culling_[view_id].bound_sphere = float4(-1.0f);
    culling_.push_update();
  }
};

static void test_draw_visibility_split()
{
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  /* Dispatch the visibility pass directly: resource 0's out-of-frustum meshlet (instance 1) is
   * masked while its in-frustum meshlet and resource 1's full-span instance stay visible. */
  CullingTestView view("test_view");
  float4x4 win_mat;
  orthographic_m4(win_mat.ptr(), -1, 1, -1, 1, -1, 1);
  view.sync(float4x4::identity(), win_mat);
  view.upload();

  StorageArrayBuffer<ObjectBounds, 2> bounds_buf = {"bounds_buf"};
  StorageArrayBuffer<uint, 4> visibility_buf = {"visibility_buf"};
  StorageArrayBuffer<DrawMeshlet, 4> meshlet_buf = {"meshlet_buf"};
  StorageArrayBuffer<MeshletInstance, 4> meshlet_instance_buf = {"meshlet_instance_buf"};

  {
    /* Bounds in the form the resource-finalize pass produces: #bounding_corners hold the
     * origin, then the side vectors along x, y, z (not raw corner points), #bounding_sphere
     * holds the center and radius, and the inscribed-sphere radius of the quick test lives in
     * bounding_corners[3].w. */
    ObjectBounds &bounds_0 = bounds_buf[0];
    /* Box x [0, 4], y/z [-0.5, 0.5]: intersects the frustum, so it is not culled. */
    bounds_0.bounding_corners[0] = float4(0.0f, -0.5f, -0.5f, 0.0f);
    bounds_0.bounding_corners[1] = float4(4.0f, 0.0f, 0.0f, 0.0f);
    bounds_0.bounding_corners[2] = float4(0.0f, 1.0f, 0.0f, 0.0f);
    bounds_0.bounding_corners[3] = float4(0.0f, 0.0f, 1.0f, 0.0f);
    bounds_0.inner_sphere_radius_set(1.0f);
    bounds_0.bounding_sphere = float4(2.0f, 0.0f, 0.0f, 2.1213203f);

    /* Resource 1: box [-1, 1]^3, in view. */
    ObjectBounds &bounds_1 = bounds_buf[1];
    bounds_1.bounding_corners[0] = float4(-1.0f, -1.0f, -1.0f, 0.0f);
    bounds_1.bounding_corners[1] = float4(2.0f, 0.0f, 0.0f, 0.0f);
    bounds_1.bounding_corners[2] = float4(0.0f, 2.0f, 0.0f, 0.0f);
    bounds_1.bounding_corners[3] = float4(0.0f, 0.0f, 2.0f, 0.0f);
    bounds_1.inner_sphere_radius_set(2.0f);
    bounds_1.bounding_sphere = float4(0.0f, 0.0f, 0.0f, 1.7320508f);
    bounds_buf.push_update();
  }
  {
    /* Resource 0's meshlets, quantized against its object box x [0, 4]: meshlet 0 inside the
     * frustum, meshlet 1 outside it. */
    const float3 object_min(0.0f, -0.5f, -0.5f);
    const float3 object_max(4.0f, 0.5f, 0.5f);
    DrawMeshlet &m0 = meshlet_buf[0];
    m0.vertex_start = 0;
    m0.vertex_count = 1;
    m0.base_index = 0;
    m0.packed_bounds = drw_meshlet_bounds_pack(
        float3(0.2f, -0.5f, -0.5f), float3(0.8f, 0.5f, 0.5f), object_min, object_max);
    DrawMeshlet &m1 = meshlet_buf[1];
    m1.vertex_start = 1;
    m1.vertex_count = 1;
    m1.base_index = 0;
    m1.packed_bounds = drw_meshlet_bounds_pack(
        float3(1.5f, -0.5f, -0.5f), float3(2.5f, 0.5f, 0.5f), object_min, object_max);
    /* Resource 1's full-span meshlet: a full [0, 31] span decodes to whatever box it is tested
     * against, so it culls as resource 1's own bounds. */
    const float3 resource_1_min(-1.0f, -1.0f, -1.0f);
    const float3 resource_1_max(1.0f, 1.0f, 1.0f);
    DrawMeshlet &m2 = meshlet_buf.get_or_resize(2);
    m2.vertex_start = 0;
    m2.vertex_count = 1;
    m2.base_index = 0;
    m2.packed_bounds = drw_meshlet_bounds_pack(
        resource_1_min, resource_1_max, resource_1_min, resource_1_max);
    meshlet_buf.push_update();
  }
  {
    /* One #MeshletInstance per (resource, meshlet), with resource 0 holding two meshlets (one
     * in-frustum, one out of it) and resource 1 its full-span meshlet. */
    meshlet_instance_buf.get_or_resize(0) = MeshletInstance{0, 0}; /* res 0, meshlet 0 (in). */
    meshlet_instance_buf.get_or_resize(1) = MeshletInstance{1, 0}; /* res 0, meshlet 1 (out). */
    meshlet_instance_buf.get_or_resize(2) = MeshletInstance{2, 1}; /* res 1, full-span (in). */
    meshlet_instance_buf.push_update();
  }

  GPU_storagebuf_clear(visibility_buf, 0xFFFFFFFFu);

  PassSimple pass("test.visibility_split");
  pass.init();
  gpu::Shader *sh = GPU_shader_create_from_info_name("draw_visibility_compute");
  pass.shader_set(sh);
  pass.bind_ssbo("bounds_buf", bounds_buf);
  pass.bind_ssbo("visibility_buf", visibility_buf);
  pass.bind_ssbo("meshlet_buf", meshlet_buf);
  pass.bind_ssbo("meshlet_instance_buf", meshlet_instance_buf);
  pass.bind_ubo(DRW_VIEW_UBO_SLOT, view.ubo_data());
  pass.bind_ubo(DRW_VIEW_CULLING_UBO_SLOT, view.ubo_culling());
  pass.push_constant("view_len", 1);
  pass.push_constant("visibility_word_per_draw", 0);
  pass.push_constant("meshlet_instance_len", 3);
  pass.dispatch(int3(1, 1, 1));
  pass.barrier(GPU_BARRIER_SHADER_STORAGE);

  Manager manager;
  manager.submit(pass);

  visibility_buf.read();

  /* Per-instance bits: resource 0's in-frustum meshlet (instance 0) and resource 1's full-span
   * meshlet (instance 2) keep their bits, and resource 0's out-of-frustum meshlet (instance 1)
   * is masked. */
  EXPECT_EQ(visibility_buf[0] & 0b111u, 0b101u);

  GPU_render_end();
  GPU_shader_unbind();
  GPU_shader_free(sh);
  DRW_shaders_free();
}
DRAW_TEST(draw_visibility_split)

static void test_draw_visibility_disabled_view()
{
  /* A disabled view must never be counted visible, not even for the instances the cull keeps
   * visible: the invalid-bounds one (nothing to cull against) and the empty-meshlet one
   * (draws nothing). In multi-view the bits feed the command-gen's per-view instance count, so
   * a disabled view left set would draw the instance there. */
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  float4x4 win_mat;
  orthographic_m4(win_mat.ptr(), -1, 1, -1, 1, -1, 1);

  /* Two views, only view 0 is synced and view 1 is disabled. */
  CullingTestView view("test_view", 2);
  view.sync(float4x4::identity(), win_mat);
  view.upload();
  view.disable_view(1);

  StorageArrayBuffer<ObjectBounds, 2> bounds_buf = {"bounds_buf"};
  StorageArrayBuffer<uint, 4> visibility_buf = {"visibility_buf"};
  StorageArrayBuffer<DrawMeshlet, 4> meshlet_buf = {"meshlet_buf"};
  StorageArrayBuffer<MeshletInstance, 4> meshlet_instance_buf = {"meshlet_instance_buf"};
  {
    /* Resource 0: invalid bounds (the sentinel #drw_bounds_are_valid rejects). */
    bounds_buf[0].bounding_sphere = float4(0.0f, 0.0f, 0.0f, -1.0f);
    /* Resource 1: box [-1, 1]^3, intersects the (identity) view frustum. */
    ObjectBounds &bounds_1 = bounds_buf[1];
    bounds_1.bounding_corners[0] = float4(-1.0f, -1.0f, -1.0f, 0.0f);
    bounds_1.bounding_corners[1] = float4(2.0f, 0.0f, 0.0f, 0.0f);
    bounds_1.bounding_corners[2] = float4(0.0f, 2.0f, 0.0f, 0.0f);
    bounds_1.bounding_corners[3] = float4(0.0f, 0.0f, 2.0f, 0.0f);
    bounds_1.inner_sphere_radius_set(2.0f);
    bounds_1.bounding_sphere = float4(0.0f, 0.0f, 0.0f, 1.7320508f);
    bounds_buf.push_update();
  }
  {
    /* Instance 0: resource 0's full-span meshlet (with bounds invalid, its vertex_count must
     * not be 0, as that is the other keep-visible rule). */
    meshlet_buf[0] = DrawMeshlet{.vertex_start = 0,
                                 .vertex_count = 1,
                                 .base_index = 0,
                                 .packed_bounds = DRW_MESHLET_BOUNDS_FULL};
    /* Instance 1: resource 1's empty meshlet. Instance 2: resource 1's full-span meshlet,
     * the control that is culled through the regular path. */
    meshlet_buf[1] = DrawMeshlet{.vertex_start = 0,
                                 .vertex_count = 0,
                                 .base_index = 0,
                                 .packed_bounds = DRW_MESHLET_BOUNDS_FULL};
    meshlet_buf[2] = meshlet_buf[0];
    meshlet_buf.push_update();
  }
  {
    meshlet_instance_buf.get_or_resize(0) = MeshletInstance{0, 0}; /* invalid bounds. */
    meshlet_instance_buf.get_or_resize(1) = MeshletInstance{1, 1}; /* empty meshlet. */
    meshlet_instance_buf.get_or_resize(2) = MeshletInstance{2, 1}; /* full-span, in view. */
    meshlet_instance_buf.push_update();
  }

  GPU_storagebuf_clear(visibility_buf, 0xFFFFFFFFu);

  PassSimple pass("test.visibility_disabled_view");
  pass.init();
  gpu::Shader *sh = GPU_shader_create_from_info_name("draw_visibility_compute");
  pass.shader_set(sh);
  pass.bind_ssbo("bounds_buf", bounds_buf);
  pass.bind_ssbo("visibility_buf", visibility_buf);
  pass.bind_ssbo("meshlet_buf", meshlet_buf);
  pass.bind_ssbo("meshlet_instance_buf", meshlet_instance_buf);
  pass.bind_ubo(DRW_VIEW_UBO_SLOT, view.ubo_data());
  pass.bind_ubo(DRW_VIEW_CULLING_UBO_SLOT, view.ubo_culling());
  pass.push_constant("view_len", 2);
  /* Multi-view layout: one word per instance (view_len = 2 fits one word). */
  pass.push_constant("visibility_word_per_draw", 1);
  pass.push_constant("meshlet_instance_len", 3);
  pass.dispatch(int3(1, 1, 1));
  pass.barrier(GPU_BARRIER_SHADER_STORAGE);

  Manager manager;
  manager.submit(pass);

  visibility_buf.read();

  /* Bit 0 (view 0, enabled) stays set for all three instances, and bit 1 (view 1, disabled) is
   * masked for all three, including the two the cull keeps visible. */
  EXPECT_EQ(visibility_buf[0] & 0b11u, 0b01u);
  EXPECT_EQ(visibility_buf[1] & 0b11u, 0b01u);
  EXPECT_EQ(visibility_buf[2] & 0b11u, 0b01u);

  GPU_render_end();
  GPU_shader_unbind();
  GPU_shader_free(sh);
  DRW_shaders_free();
}
DRAW_TEST(draw_visibility_disabled_view)

static void test_draw_command_custom_ids()
{
  GPU_render_begin();
  Texture color_attachment;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  Framebuffer framebuffer;
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  float4x4 win_mat;
  orthographic_m4(win_mat.ptr(), -1, 1, -1, 1, -1, 1);

  View view("test_view");
  view.sync(float4x4::identity(), win_mat);

  Manager drw;

  gpu::Batch *batch = make_meshlet_test_batch(6);
  Batch mesh(batch, /*owns_batch=*/false);
  mesh.meshlet_resync();

  float4x4 obmat = math::from_scale<float4x4>(float3(0.5f));
  drw.begin_sync();
  /* No bounds: always visible. */
  ResourceHandleRange handle_1 = drw.resource_handle(obmat); /* Resource 1. */
  ResourceHandleRange handle_2 = drw.resource_handle(obmat); /* Resource 2. */
  ResourceHandleRange handle_3 = drw.resource_handle(obmat); /* Resource 3. */
  drw.end_sync();

  PassMain pass = {"test.command_custom_ids"};
  pass.init();
  pass.use_custom_ids = true;
  pass.shader_set(GPU_shader_get_builtin_shader(GPU_SHADER_3D_IMAGE_COLOR));
  Texture tex;
  tex.ensure_2d(gpu::TextureFormat::SFLOAT_16_16_16_16, int2(1));
  pass.bind_texture("image", tex);
  /* Every instance carries its own (resource_id, custom_id) pair, held contiguously: slot k is
   * instance k's pair, with no gaps. */
  pass.draw(&mesh, handle_1, 11);
  pass.draw(&mesh, handle_2, 22);
  pass.draw(&mesh, handle_3, 33);

  Manager::SubmitDebugOutput debug = drw.submit_debug(pass, view);

  /* With custom ids each instance occupies two entries, compacted contiguously from the region
   * start: six entries, three pairs, no gaps. */
  ASSERT_EQ(debug.resource_id.size(), 6);
  int pairs = 0;
  for (int k = 0; k < 3; k++) {
    const uint32_t resource_id = debug.resource_id[2 * k];
    const uint32_t custom_id = debug.resource_id[2 * k + 1];
    if ((resource_id == 1 && custom_id == 11) || (resource_id == 2 && custom_id == 22) ||
        (resource_id == 3 && custom_id == 33))
    {
      pairs++;
    }
  }
  EXPECT_EQ(pairs, 3);

  /* All three instances share the one front-facing command (instance_len 3 at the region
   * start), and the back-facing command is a no-op. */
  ASSERT_EQ(debug.commands.size(), 2);
  EXPECT_EQ(debug.commands[0].indexed.instance_len, 0);
  EXPECT_EQ(debug.commands[1].indexed.instance_len, 3);
  EXPECT_EQ(debug.commands[1].indexed.instance_first, 0);

  GPU_batch_discard(batch);
  GPU_render_end();
  DRW_shaders_free();
}
DRAW_TEST(draw_command_custom_ids)

static gpu::Batch *make_screen_triangle_batch()
{
  GPUVertFormat format = {0};
  GPU_vertformat_attr_add(&format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  gpu::VertBuf *vbo = GPU_vertbuf_create_with_format(format);
  GPU_vertbuf_data_alloc(*vbo, 3);
  /* A single triangle covering the whole NDC view. */
  const float3 v0(-1.0f, -1.0f, 0.0f);
  const float3 v1(3.0f, -1.0f, 0.0f);
  const float3 v2(-1.0f, 3.0f, 0.0f);
  GPU_vertbuf_vert_set(vbo, 0, &v0);
  GPU_vertbuf_vert_set(vbo, 1, &v1);
  GPU_vertbuf_vert_set(vbo, 2, &v2);
  GPUIndexBufBuilder ibo_builder;
  GPU_indexbuf_init(&ibo_builder, GPU_PRIM_TRIS, 1, 3);
  GPU_indexbuf_add_tri_verts(&ibo_builder, 0, 1, 2);
  gpu::IndexBuf *ibo = GPU_indexbuf_build(&ibo_builder);
  return GPU_batch_create_ex(GPU_PRIM_TRIS, vbo, ibo, GPU_BATCH_OWNS_VBO | GPU_BATCH_OWNS_INDEX);
}

static void test_draw_pass_multidraw_n1()
{
  GPU_render_begin();
  /* The command_slot_num == 1 invariant end to end: render an indexed batch and check the
   * pixel. Any layout or offset regression in the single-slot path drops the triangle. */
  Texture color_attachment;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32,
                             int2(1),
                             GPU_TEXTURE_USAGE_HOST_READ | GPU_TEXTURE_USAGE_ATTACHMENT |
                                 GPU_TEXTURE_USAGE_SHADER_READ | GPU_TEXTURE_USAGE_SHADER_WRITE);
  color_attachment.clear(float4(1.0f, 0.0f, 0.0f, 1.0f));
  Framebuffer framebuffer;
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  float4x4 win_mat;
  orthographic_m4(win_mat.ptr(), -1, 1, -1, 1, -1, 1);
  View view("test_view");
  view.sync(float4x4::identity(), win_mat);

  Manager drw;

  gpu::Batch *batch = make_screen_triangle_batch();
  Batch mesh(batch, /*owns_batch=*/false);
  mesh.meshlet_resync();

  float4x4 obmat = math::from_scale<float4x4>(float3(0.5f));
  drw.begin_sync();
  /* No bounds: always visible. */
  ResourceHandleRange handle = drw.resource_handle(obmat);
  drw.end_sync();

  PassMain pass = {"test.multidraw_n1"};
  pass.init();
  pass.state_set(DRW_STATE_WRITE_COLOR);
  pass.shader_set(GPU_shader_get_builtin_shader(GPU_SHADER_3D_UNIFORM_COLOR));
  float4 draw_color(0.0f, 1.0f, 0.0f, 1.0f);
  pass.push_constant("color", draw_color);
  pass.push_constant("ModelViewProjectionMatrix", float4x4::identity());
  pass.draw(&mesh, handle);

  Manager::SubmitDebugOutput debug = drw.submit_debug(pass, view);

  /* One whole-batch meshlet per resource, so command_slot_num == 1: the front-facing
   * command is the
   * full vertex range at the group start, byte-identical to the pre-meshlet layout. */
  ASSERT_EQ(debug.commands.size(), 2);
  EXPECT_EQ(debug.commands[0].indexed.instance_len, 0);
  EXPECT_EQ(debug.commands[0].indexed.instance_first, 0);
  EXPECT_EQ(debug.commands[1].indexed.vertex_len, 3);
  EXPECT_EQ(debug.commands[1].indexed.vertex_first, 0);
  EXPECT_EQ(debug.commands[1].indexed.base_index, 0);
  EXPECT_EQ(debug.commands[1].indexed.instance_len, 1);
  EXPECT_EQ(debug.commands[1].indexed.instance_first, 0);

  /* End to end: the indirect draw rendered the triangle over the clear color. */
  float4 *pixel = color_attachment.read<float4>(GPU_DATA_FLOAT);
  EXPECT_FLOAT_EQ(pixel->x, 0.0f);
  EXPECT_FLOAT_EQ(pixel->y, 1.0f);
  EXPECT_FLOAT_EQ(pixel->z, 0.0f);
  MEM_SAFE_DELETE(pixel);

  GPU_batch_discard(batch);
  GPU_render_end();
  DRW_shaders_free();
}
DRAW_TEST(draw_pass_multidraw_n1)

static void test_command_gen_meshlets()
{
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  /* Dispatch #command_gen directly with hand-built buffers: two groups of one mesh each, two
   * meshlets per resource (command_slot_num 2), covering per-meshlet culling, an empty
   * meshlet, and instance compaction of several prototypes into one meshlet command. */

  StorageArrayBuffer<DrawGroup, 2> group_buf = {"group_buf"};
  StorageArrayBuffer<DrawPrototype, 8> prototype_buf = {"prototype_buf"};
  StorageArrayBuffer<DrawCommand, 8> command_buf = {"command_buf"};
  StorageArrayBuffer<DrawMeshlet, 4> meshlet_buf = {"meshlet_buf"};
  StorageArrayBuffer<MeshletInstance, 4> meshlet_instance_buf = {"meshlet_instance_buf"};
  StorageArrayBuffer<uint, 4> visibility_buf = {"visibility_buf"};
  StorageArrayBuffer<uint, 8> resource_id_buf = {"resource_id_buf"};
  StorageArrayBuffer<uint, 8> instance_count_buf = {"instance_count_buf"};

  {
    DrawGroup &g0 = group_buf[0];
    g0.next = 1;
    g0.start = 0;
    g0.len = 2;
    g0.front_facing_len = 2;
    g0.vertex_len = 8;
    g0.vertex_first = 0;
    g0.base_index = 0;
    g0.meshlet_offset = 0;
    g0.meshlet_count = 2;
    g0.prototype_total = 4;
    g0.command_start = 0;
    g0.command_slot_num = 2;
    g0.total_counter = g0.front_facing_counter = g0.back_facing_counter = 0;

    DrawGroup &g1 = group_buf[1];
    g1.next = uint(-1);
    g1.start = 4;
    g1.len = 1;
    g1.front_facing_len = 1;
    g1.base_index = 0;
    g1.meshlet_offset = 2;
    g1.meshlet_count = 2;
    g1.prototype_total = 2;
    g1.command_start = 4;
    g1.command_slot_num = 2;
    g1.total_counter = g1.front_facing_counter = g1.back_facing_counter = 0;
    group_buf.push_update();
  }
  {
    /* Group 0: two front-facing instances of resource 0, expanded into one prototype per meshlet
     * (ids 0, 1 twice). Group 1: one of resource 1, expanded into two prototypes (ids 2, 3). */
    DrawPrototype &p0 = prototype_buf[0];
    p0.group_id = 0;
    p0.res_id = 0;
    p0.custom_id = 0;
    p0.instance_len = 1;
    p0.meshlet_instance_id = 0;
    DrawPrototype &p1 = prototype_buf[1];
    p1.group_id = 0;
    p1.res_id = 0;
    p1.custom_id = 0;
    p1.instance_len = 1;
    p1.meshlet_instance_id = 1;
    DrawPrototype &p2 = prototype_buf[2];
    p2.group_id = 0;
    p2.res_id = 0;
    p2.custom_id = 0;
    p2.instance_len = 1;
    p2.meshlet_instance_id = 0;
    DrawPrototype &p3 = prototype_buf[3];
    p3.group_id = 0;
    p3.res_id = 0;
    p3.custom_id = 0;
    p3.instance_len = 1;
    p3.meshlet_instance_id = 1;
    DrawPrototype &p4 = prototype_buf[4];
    p4.group_id = 1;
    p4.res_id = 1;
    p4.custom_id = 0;
    p4.instance_len = 1;
    p4.meshlet_instance_id = 2;
    DrawPrototype &p5 = prototype_buf[5];
    p5.group_id = 1;
    p5.res_id = 1;
    p5.custom_id = 0;
    p5.instance_len = 1;
    p5.meshlet_instance_id = 3;
    prototype_buf.push_update();
  }
  {
    DrawMeshlet &m0 = meshlet_buf[0];
    m0.vertex_start = 0;
    m0.vertex_count = 4;
    m0.base_index = 0;
    DrawMeshlet &m1 = meshlet_buf[1];
    m1.vertex_start = 4;
    m1.vertex_count = 4;
    m1.base_index = 0;
    DrawMeshlet &m2 = meshlet_buf[2];
    m2.vertex_start = 0;
    m2.vertex_count = 8;
    m2.base_index = 0;
    DrawMeshlet &m3 = meshlet_buf[3];
    m3.vertex_start = 8;
    m3.vertex_count = 0; /* Empty meshlet: visible bit set, but draws nothing. */
    m3.base_index = 0;
    meshlet_buf.push_update();
  }
  {
    /* One instance per (resource, meshlet), contiguous: resource 0 (meshlets 0, 1), then
     * resource 1 (meshlets 0, 1). The instance index is the per-resource bit index. */
    meshlet_instance_buf.get_or_resize(0) = MeshletInstance{0, 0};
    meshlet_instance_buf.get_or_resize(1) = MeshletInstance{1, 0};
    meshlet_instance_buf.get_or_resize(2) = MeshletInstance{2, 1};
    meshlet_instance_buf.get_or_resize(3) = MeshletInstance{3, 1};
    meshlet_instance_buf.push_update();
  }
  {
    /* One bit per instance, contiguous. Instance 0 (meshlet 0) visible, instance 1 (meshlet 1)
     * culled, instances 2, 3 (resource 1) visible. */
    visibility_buf[0] = 0b1101u;
    visibility_buf.push_update();
  }

  GPU_storagebuf_clear(command_buf, 0);
  GPU_storagebuf_clear(resource_id_buf, 0xFFFFFFFFu);
  GPU_storagebuf_clear(instance_count_buf, 0);

  PassSimple pass("test.command_gen_meshlets");
  pass.init();
  gpu::Shader *sh = GPU_shader_create_from_info_name("draw_command_generate");
  pass.shader_set(sh);
  pass.bind_ssbo("group_buf", group_buf);
  pass.bind_ssbo("prototype_buf", prototype_buf);
  pass.bind_ssbo("command_buf", command_buf);
  pass.bind_ssbo("meshlet_buf", meshlet_buf);
  pass.bind_ssbo("meshlet_instance_buf", meshlet_instance_buf);
  pass.bind_ssbo("visibility_buf", visibility_buf);
  pass.bind_ssbo("resource_id_buf", resource_id_buf);
  pass.bind_ssbo("instance_count_buf", instance_count_buf);
  pass.push_constant("prototype_len", 6);
  pass.push_constant("visibility_word_per_draw", 0);
  pass.push_constant("view_len", 1);
  pass.push_constant("view_shift", 0);
  pass.push_constant("use_custom_ids", false);
  pass.dispatch(int3(6, 1, 1));
  pass.barrier(GPU_BARRIER_SHADER_STORAGE);

  Manager manager;
  manager.submit(pass);

  command_buf.read();
  resource_id_buf.read();

  /* Layout: one command per (group, facing, meshlet), back-facing slots first: group 0 owns
   * [0, 4) ([0] back m0, [1] back m1, [2] front m0, [3] front m1), group 1 owns [4, 8)
   * ([4] back m0, [5] back m1, [6] front m0, [7] front m1). The back slots draw no instances
   * (no back-facing prototype). */
  ASSERT_EQ(command_buf.size(), 8);

  {
    /* Group 0 back-facing: no instances, meshlet ranges still filled. */
    EXPECT_EQ(command_buf[0].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[0].indexed.vertex_first, 0);
    EXPECT_EQ(command_buf[0].indexed.base_index, 0);
    EXPECT_EQ(command_buf[0].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[0].indexed.instance_first, 0);
    EXPECT_EQ(command_buf[1].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[1].indexed.vertex_first, 4);
    EXPECT_EQ(command_buf[1].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[1].indexed.instance_first, 0);
  }
  {
    /* Group 0 front-facing: both instances compact into the meshlet 0 command, the culled
     * meshlet 1 command keeps its meshlet range but draws no instance. */
    EXPECT_EQ(command_buf[2].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[2].indexed.vertex_first, 0);
    EXPECT_EQ(command_buf[2].indexed.base_index, 0);
    EXPECT_EQ(command_buf[2].indexed.instance_len, 2);
    EXPECT_EQ(command_buf[2].indexed.instance_first, 0);
    EXPECT_EQ(command_buf[3].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[3].indexed.vertex_first, 4);
    EXPECT_EQ(command_buf[3].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[3].indexed.instance_first, 2);
  }
  {
    /* Group 1: the back slots draw nothing. Front-facing, the whole-range meshlet draws its one
     * instance, and the empty meshlet draws nothing although its visibility bit is set. */
    EXPECT_EQ(command_buf[4].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[4].indexed.instance_first, 4);
    EXPECT_EQ(command_buf[5].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[5].indexed.instance_first, 4);
    EXPECT_EQ(command_buf[6].indexed.vertex_len, 8);
    EXPECT_EQ(command_buf[6].indexed.vertex_first, 0);
    EXPECT_EQ(command_buf[6].indexed.base_index, 0);
    EXPECT_EQ(command_buf[6].indexed.instance_len, 1);
    EXPECT_EQ(command_buf[6].indexed.instance_first, 4);
    EXPECT_EQ(command_buf[7].indexed.vertex_len, 0);
    EXPECT_EQ(command_buf[7].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[7].indexed.instance_first, 5);
  }

  /* Culled and empty meshlet slots keep the clear value, and drawn slots hold the resource id. */
  /* Six slots are used (group 0 owns [0,4), group 1 owns [4,6)), and the buffer is padded to a
   * float4-aligned length. */
  EXPECT_EQ(resource_id_buf[0], 0);
  EXPECT_EQ(resource_id_buf[1], 0);
  EXPECT_EQ(resource_id_buf[2], 0xFFFFFFFFu);
  EXPECT_EQ(resource_id_buf[3], 0xFFFFFFFFu);
  EXPECT_EQ(resource_id_buf[4], 1);
  EXPECT_EQ(resource_id_buf[5], 0xFFFFFFFFu);

  GPU_render_end();
  GPU_shader_unbind();
  GPU_shader_free(sh);
  DRW_shaders_free();
}
DRAW_TEST(command_gen_meshlets)

static void test_command_gen_meshlet_resource_gate()
{
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  /* Dispatch #command_gen directly with two split groups, and resource 0's instance bits are
   * cleared so nothing of resource 0 draws while resource 1 stays set as a control. */

  StorageArrayBuffer<DrawGroup, 2> group_buf = {"group_buf"};
  StorageArrayBuffer<DrawPrototype, 8> prototype_buf = {"prototype_buf"};
  StorageArrayBuffer<DrawCommand, 8> command_buf = {"command_buf"};
  StorageArrayBuffer<DrawMeshlet, 4> meshlet_buf = {"meshlet_buf"};
  StorageArrayBuffer<MeshletInstance, 4> meshlet_instance_buf = {"meshlet_instance_buf"};
  StorageArrayBuffer<uint, 4> visibility_buf = {"visibility_buf"};
  StorageArrayBuffer<uint, 8> resource_id_buf = {"resource_id_buf"};
  StorageArrayBuffer<uint, 8> instance_count_buf = {"instance_count_buf"};

  {
    DrawGroup &g0 = group_buf[0];
    g0.next = 1;
    g0.start = 0;
    g0.len = 2;
    g0.front_facing_len = 2;
    g0.vertex_len = 8;
    g0.vertex_first = 0;
    g0.base_index = 0;
    g0.meshlet_offset = 0;
    g0.meshlet_count = 2;
    g0.prototype_total = 4;
    g0.command_start = 0;
    g0.command_slot_num = 2;
    g0.total_counter = g0.front_facing_counter = g0.back_facing_counter = 0;

    DrawGroup &g1 = group_buf[1];
    g1.next = uint(-1);
    g1.start = 4;
    g1.len = 1;
    g1.front_facing_len = 1;
    g1.vertex_len = 8;
    g1.vertex_first = 0;
    g1.base_index = 0;
    g1.meshlet_offset = 2;
    g1.meshlet_count = 2;
    g1.prototype_total = 2;
    g1.command_start = 4;
    g1.command_slot_num = 2;
    g1.total_counter = g1.front_facing_counter = g1.back_facing_counter = 0;
    group_buf.push_update();
  }
  {
    /* Group 0: two front-facing instances of resource 0, expanded into one prototype per meshlet
     * (ids 0, 1 twice). Group 1: one of resource 1, expanded into two prototypes (ids 2, 3). */
    DrawPrototype &p0 = prototype_buf[0];
    p0.group_id = 0;
    p0.res_id = 0;
    p0.custom_id = 0;
    p0.instance_len = 1;
    p0.meshlet_instance_id = 0;
    DrawPrototype &p1 = prototype_buf[1];
    p1.group_id = 0;
    p1.res_id = 0;
    p1.custom_id = 0;
    p1.instance_len = 1;
    p1.meshlet_instance_id = 1;
    DrawPrototype &p2 = prototype_buf[2];
    p2.group_id = 0;
    p2.res_id = 0;
    p2.custom_id = 0;
    p2.instance_len = 1;
    p2.meshlet_instance_id = 0;
    DrawPrototype &p3 = prototype_buf[3];
    p3.group_id = 0;
    p3.res_id = 0;
    p3.custom_id = 0;
    p3.instance_len = 1;
    p3.meshlet_instance_id = 1;
    DrawPrototype &p4 = prototype_buf[4];
    p4.group_id = 1;
    p4.res_id = 1;
    p4.custom_id = 0;
    p4.instance_len = 1;
    p4.meshlet_instance_id = 2;
    DrawPrototype &p5 = prototype_buf[5];
    p5.group_id = 1;
    p5.res_id = 1;
    p5.custom_id = 0;
    p5.instance_len = 1;
    p5.meshlet_instance_id = 3;
    prototype_buf.push_update();
  }
  {
    DrawMeshlet &m0 = meshlet_buf[0];
    m0.vertex_start = 0;
    m0.vertex_count = 4;
    m0.base_index = 0;
    DrawMeshlet &m1 = meshlet_buf[1];
    m1.vertex_start = 4;
    m1.vertex_count = 4;
    m1.base_index = 0;
    DrawMeshlet &m2 = meshlet_buf[2];
    m2.vertex_start = 0;
    m2.vertex_count = 4;
    m2.base_index = 0;
    DrawMeshlet &m3 = meshlet_buf[3];
    m3.vertex_start = 4;
    m3.vertex_count = 4;
    m3.base_index = 0;
    meshlet_buf.push_update();
  }
  {
    /* Contiguous: instance id -> (group offset + local meshlet slot), matching the manager's
     * registration order the #command_gen slot derivation (meshlet_id - meshlet_offset) relies on.
     */
    meshlet_instance_buf.get_or_resize(0) = MeshletInstance{0, 0};
    meshlet_instance_buf.get_or_resize(1) = MeshletInstance{1, 0};
    meshlet_instance_buf.get_or_resize(2) = MeshletInstance{2, 1};
    meshlet_instance_buf.get_or_resize(3) = MeshletInstance{3, 1};
    meshlet_instance_buf.push_update();
  }
  {
    /* Instances 0, 1 (resource 0) culled, and instances 2, 3 (resource 1) visible. The instance
     * bit is the sole gate, so nothing of resource 0 draws while resource 1 draws both meshlets.
     */
    visibility_buf[0] = 0b1100u;
    visibility_buf.push_update();
  }

  GPU_storagebuf_clear(command_buf, 0);
  GPU_storagebuf_clear(resource_id_buf, 0xFFFFFFFFu);
  GPU_storagebuf_clear(instance_count_buf, 0);

  PassSimple pass("test.command_gen_meshlet_resource_gate");
  pass.init();
  gpu::Shader *sh = GPU_shader_create_from_info_name("draw_command_generate");
  pass.shader_set(sh);
  pass.bind_ssbo("group_buf", group_buf);
  pass.bind_ssbo("prototype_buf", prototype_buf);
  pass.bind_ssbo("command_buf", command_buf);
  pass.bind_ssbo("meshlet_buf", meshlet_buf);
  pass.bind_ssbo("meshlet_instance_buf", meshlet_instance_buf);
  pass.bind_ssbo("visibility_buf", visibility_buf);
  pass.bind_ssbo("resource_id_buf", resource_id_buf);
  pass.bind_ssbo("instance_count_buf", instance_count_buf);
  pass.push_constant("prototype_len", 6);
  pass.push_constant("visibility_word_per_draw", 0);
  pass.push_constant("view_len", 1);
  pass.push_constant("view_shift", 0);
  pass.push_constant("use_custom_ids", false);
  pass.dispatch(int3(6, 1, 1));
  pass.barrier(GPU_BARRIER_SHADER_STORAGE);

  Manager manager;
  manager.submit(pass);

  command_buf.read();
  resource_id_buf.read();

  ASSERT_EQ(command_buf.size(), 8);

  {
    /* Group 0: instances culled — every slot draws nothing although the
     * commands carry their meshlet ranges. */
    EXPECT_EQ(command_buf[0].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[0].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[1].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[1].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[2].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[2].indexed.vertex_first, 0);
    EXPECT_EQ(command_buf[2].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[3].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[3].indexed.vertex_first, 4);
    EXPECT_EQ(command_buf[3].indexed.instance_len, 0);
  }
  {
    /* Group 1 (control): resource visible — both meshlet slots draw their instance. */
    EXPECT_EQ(command_buf[6].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[6].indexed.instance_len, 1);
    EXPECT_EQ(command_buf[6].indexed.instance_first, 4);
    EXPECT_EQ(command_buf[7].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[7].indexed.instance_len, 1);
    EXPECT_EQ(command_buf[7].indexed.instance_first, 5);
  }

  /* Group 0's slots stay cleared, and group 1's two instances hold the resource id. */
  EXPECT_EQ(resource_id_buf[0], 0xFFFFFFFFu);
  EXPECT_EQ(resource_id_buf[1], 0xFFFFFFFFu);
  EXPECT_EQ(resource_id_buf[2], 0xFFFFFFFFu);
  EXPECT_EQ(resource_id_buf[3], 0xFFFFFFFFu);
  EXPECT_EQ(resource_id_buf[4], 1);
  EXPECT_EQ(resource_id_buf[5], 1);

  GPU_render_end();
  GPU_shader_unbind();
  GPU_shader_free(sh);
  DRW_shaders_free();
}
DRAW_TEST(command_gen_meshlet_resource_gate)

static void test_command_gen_fallback()
{
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  /* Dispatch #command_gen directly with a resource that has no meshlets (meshlet_count == 0),
   * a non-indexed draw (base_index == -1) and object-level visibility: the fallback path. The
   * prototypes reference the batch's whole-mesh instance (id 0), whose bit is the gate. */
  StorageArrayBuffer<DrawGroup, 1> group_buf = {"group_buf"};
  StorageArrayBuffer<DrawPrototype, 8> prototype_buf = {"prototype_buf"};
  StorageArrayBuffer<DrawCommand, 2> command_buf = {"command_buf"};
  StorageArrayBuffer<DrawMeshlet, 1> meshlet_buf = {"meshlet_buf"};
  StorageArrayBuffer<MeshletInstance, 2> meshlet_instance_buf = {"meshlet_instance_buf"};
  StorageArrayBuffer<uint, 4> visibility_buf = {"visibility_buf"};
  StorageArrayBuffer<uint, 4> resource_id_buf = {"resource_id_buf"};
  StorageArrayBuffer<uint, 4> instance_count_buf = {"instance_count_buf"};

  {
    DrawGroup &g0 = group_buf[0];
    g0.next = uint(-1);
    g0.start = 0;
    g0.len = 4;
    g0.front_facing_len = 4;
    g0.vertex_len = 8;
    g0.vertex_first = 2;
    g0.base_index = -1;
    g0.meshlet_offset = 0;
    g0.meshlet_count = 0;
    g0.prototype_total = 3;
    g0.command_start = 0;
    g0.command_slot_num = 1;
    g0.total_counter = g0.front_facing_counter = g0.back_facing_counter = 0;
    group_buf.push_update();
  }
  {
    DrawPrototype &p0 = prototype_buf[0];
    p0.group_id = 0;
    p0.res_id = 0;
    p0.custom_id = 0;
    p0.instance_len = 1;
    p0.meshlet_instance_id = 0;
    DrawPrototype &p1 = prototype_buf[1];
    p1.group_id = 0;
    p1.res_id = 0;
    p1.custom_id = 0;
    p1.instance_len = 2;
    p1.meshlet_instance_id = 0;
    DrawPrototype &p2 = prototype_buf[2];
    p2.group_id = 0;
    p2.res_id = 0;
    p2.custom_id = 0;
    p2.instance_len = 1;
    p2.meshlet_instance_id = 0;
    prototype_buf.push_update();
  }
  {
    /* The whole-mesh instance (0) is visible. */
    visibility_buf[0] = 0b001u;
    visibility_buf.push_update();
    meshlet_buf.push_update();
  }

  GPU_storagebuf_clear(command_buf, 0);
  GPU_storagebuf_clear(resource_id_buf, 0xFFFFFFFFu);
  GPU_storagebuf_clear(instance_count_buf, 0);

  PassSimple pass("test.command_gen_fallback");
  pass.init();
  gpu::Shader *sh = GPU_shader_create_from_info_name("draw_command_generate");
  pass.shader_set(sh);
  pass.bind_ssbo("group_buf", group_buf);
  pass.bind_ssbo("prototype_buf", prototype_buf);
  pass.bind_ssbo("command_buf", command_buf);
  pass.bind_ssbo("meshlet_buf", meshlet_buf);
  pass.bind_ssbo("visibility_buf", visibility_buf);
  pass.bind_ssbo("meshlet_instance_buf", meshlet_instance_buf);
  pass.bind_ssbo("resource_id_buf", resource_id_buf);
  pass.bind_ssbo("instance_count_buf", instance_count_buf);
  pass.push_constant("prototype_len", 3);
  pass.push_constant("visibility_word_per_draw", 0);
  pass.push_constant("view_len", 1);
  pass.push_constant("view_shift", 0);
  pass.push_constant("use_custom_ids", false);
  pass.dispatch(int3(3, 1, 1));
  pass.barrier(GPU_BARRIER_SHADER_STORAGE);

  Manager manager;
  manager.submit(pass);

  command_buf.read();
  resource_id_buf.read();

  /* One command per facing (command_slot_num == 1), and all four front-facing instances
   * compact into the front command. */
  EXPECT_EQ(command_buf[0].array.vertex_len, 8);
  EXPECT_EQ(command_buf[0].array.instance_len, 0);
  EXPECT_EQ(command_buf[0].array.vertex_first, 2);
  EXPECT_EQ(command_buf[0].array.instance_first, 0);
  EXPECT_EQ(command_buf[1].array.vertex_len, 8);
  EXPECT_EQ(command_buf[1].array.instance_len, 4);
  EXPECT_EQ(command_buf[1].array.vertex_first, 2);
  EXPECT_EQ(command_buf[1].array.instance_first, 0);

  for (int i = 0; i < 4; i++) {
    EXPECT_EQ(resource_id_buf[i], 0);
  }

  GPU_render_end();
  GPU_shader_unbind();
  GPU_shader_free(sh);
  DRW_shaders_free();
}
DRAW_TEST(command_gen_fallback)

static void test_command_gen_mixed()
{
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  /* Dispatch #command_gen directly with hand-built buffers: one full-span group (a single
   * meshlet, command_slot_num 1) and one split group (two meshlets, command_slot_num 2). The
   * full-span group is gated on its whole-mesh instance's bit — culled here — while
   * the split group is gated on each of its instances' bits. */

  StorageArrayBuffer<DrawGroup, 2> group_buf = {"group_buf"};
  StorageArrayBuffer<DrawPrototype, 8> prototype_buf = {"prototype_buf"};
  StorageArrayBuffer<DrawCommand, 6> command_buf = {"command_buf"};
  StorageArrayBuffer<DrawMeshlet, 3> meshlet_buf = {"meshlet_buf"};
  StorageArrayBuffer<MeshletInstance, 4> meshlet_instance_buf = {"meshlet_instance_buf"};
  StorageArrayBuffer<uint, 4> visibility_buf = {"visibility_buf"};
  StorageArrayBuffer<uint, 4> resource_id_buf = {"resource_id_buf"};
  StorageArrayBuffer<uint, 8> instance_count_buf = {"instance_count_buf"};

  {
    DrawGroup &g0 = group_buf[0];
    g0.next = 1;
    g0.start = 0;
    g0.len = 1;
    g0.front_facing_len = 1;
    g0.vertex_len = 4;
    g0.vertex_first = 0;
    g0.base_index = 0;
    g0.meshlet_offset = 0;
    g0.meshlet_count = 1; /* Full-span: one meshlet covering the whole batch. */
    g0.prototype_total = 1;
    g0.command_start = 0;
    g0.command_slot_num = 1;
    g0.total_counter = g0.front_facing_counter = g0.back_facing_counter = 0;

    DrawGroup &g1 = group_buf[1];
    g1.next = uint(-1);
    g1.start = 1;
    g1.len = 1;
    g1.front_facing_len = 1;
    g1.vertex_len = 8;
    g1.vertex_first = 0;
    g1.base_index = 0;
    g1.meshlet_offset = 1;
    g1.meshlet_count = 2; /* Split: two meshlets, culled independently. */
    g1.prototype_total = 2;
    g1.command_start = 2;
    g1.command_slot_num = 2;
    g1.total_counter = g1.front_facing_counter = g1.back_facing_counter = 0;
    group_buf.push_update();
  }
  {
    DrawPrototype &p0 = prototype_buf[0];
    p0.group_id = 0;
    p0.res_id = 0;
    p0.custom_id = 0;
    p0.instance_len = 1;
    p0.meshlet_instance_id = 0;
    DrawPrototype &p1 = prototype_buf[1];
    p1.group_id = 1;
    p1.res_id = 1;
    p1.custom_id = 0;
    p1.instance_len = 1;
    p1.meshlet_instance_id = 1;
    DrawPrototype &p2 = prototype_buf[2];
    p2.group_id = 1;
    p2.res_id = 1;
    p2.custom_id = 0;
    p2.instance_len = 1;
    p2.meshlet_instance_id = 2;
    prototype_buf.push_update();
  }
  {
    DrawMeshlet &m0 = meshlet_buf[0]; /* g0 full-span. */
    m0.vertex_start = 0;
    m0.vertex_count = 4;
    m0.base_index = 0;
    DrawMeshlet &m1 = meshlet_buf[1]; /* g1 meshlet 0. */
    m1.vertex_start = 0;
    m1.vertex_count = 4;
    m1.base_index = 0;
    DrawMeshlet &m2 = meshlet_buf[2]; /* g1 meshlet 1. */
    m2.vertex_start = 4;
    m2.vertex_count = 4;
    m2.base_index = 0;
    meshlet_buf.push_update();
  }
  {
    /* One instance per (group, meshlet): group 0 (full-span) has one, and group 1 (split) has
     * two. */
    meshlet_instance_buf.get_or_resize(0) = MeshletInstance{0, 0}; /* g0 full-span meshlet. */
    meshlet_instance_buf.get_or_resize(1) = MeshletInstance{1, 1}; /* g1 meshlet 0. */
    meshlet_instance_buf.get_or_resize(2) = MeshletInstance{2, 1}; /* g1 meshlet 1. */
    meshlet_instance_buf.push_update();
  }
  {
    /* Instance 0 (g0's whole-mesh instance) culled, instance 1 (g1 meshlet 0) visible, and
     * instance 2 (g1 meshlet 1) culled. */
    visibility_buf[0] = 0b010u;
    visibility_buf.push_update();
  }

  GPU_storagebuf_clear(command_buf, 0);
  GPU_storagebuf_clear(resource_id_buf, 0xFFFFFFFFu);
  GPU_storagebuf_clear(instance_count_buf, 0);

  PassSimple pass("test.command_gen_mixed");
  pass.init();
  gpu::Shader *sh = GPU_shader_create_from_info_name("draw_command_generate");
  pass.shader_set(sh);
  pass.bind_ssbo("group_buf", group_buf);
  pass.bind_ssbo("prototype_buf", prototype_buf);
  pass.bind_ssbo("command_buf", command_buf);
  pass.bind_ssbo("meshlet_buf", meshlet_buf);
  pass.bind_ssbo("meshlet_instance_buf", meshlet_instance_buf);
  pass.bind_ssbo("visibility_buf", visibility_buf);
  pass.bind_ssbo("resource_id_buf", resource_id_buf);
  pass.bind_ssbo("instance_count_buf", instance_count_buf);
  pass.push_constant("prototype_len", 3);
  pass.push_constant("visibility_word_per_draw", 0);
  pass.push_constant("view_len", 1);
  pass.push_constant("view_shift", 0);
  pass.push_constant("use_custom_ids", false);
  pass.dispatch(int3(3, 1, 1));
  pass.barrier(GPU_BARRIER_SHADER_STORAGE);

  Manager manager;
  manager.submit(pass);

  command_buf.read();
  resource_id_buf.read();

  /* Layout: [0] g0 back, [1] g0 front, [2] g1 back m0, [3] g1 back m1,
   * [4] g1 front m0, [5] g1 front m1. Each group owns one slot per meshlet, so the mixed
   * pass reserves six slots instead of the eight of a uniform two-meshlet stride. */
  ASSERT_EQ(command_buf.size(), 6);

  {
    /* Group 0: culled by its whole-mesh instance's bit — all three of its prototypes gate on it.
     * The full-range command is still written for its single meshlet, with no instance. */
    EXPECT_EQ(command_buf[0].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[0].indexed.vertex_first, 0);
    EXPECT_EQ(command_buf[0].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[0].indexed.instance_first, 0);
    EXPECT_EQ(command_buf[1].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[1].indexed.vertex_first, 0);
    EXPECT_EQ(command_buf[1].indexed.base_index, 0);
    EXPECT_EQ(command_buf[1].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[1].indexed.instance_first, 0);
    EXPECT_EQ(resource_id_buf[0], 0xFFFFFFFFu);
  }
  {
    /* Group 1: the visible meshlet draws its instance in its own region, the culled one keeps
     * its range but draws nothing. */
    EXPECT_EQ(command_buf[2].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[2].indexed.vertex_first, 0);
    EXPECT_EQ(command_buf[2].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[2].indexed.instance_first, 1);
    EXPECT_EQ(command_buf[3].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[3].indexed.vertex_first, 4);
    EXPECT_EQ(command_buf[3].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[3].indexed.instance_first, 1);
    EXPECT_EQ(command_buf[4].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[4].indexed.vertex_first, 0);
    EXPECT_EQ(command_buf[4].indexed.base_index, 0);
    EXPECT_EQ(command_buf[4].indexed.instance_len, 1);
    EXPECT_EQ(command_buf[4].indexed.instance_first, 1);
    EXPECT_EQ(command_buf[5].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[5].indexed.vertex_first, 4);
    EXPECT_EQ(command_buf[5].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[5].indexed.instance_first, 2);
    EXPECT_EQ(resource_id_buf[1], 1);
    EXPECT_EQ(resource_id_buf[2], 0xFFFFFFFFu);
  }

  GPU_render_end();
  GPU_shader_unbind();
  GPU_shader_free(sh);
  DRW_shaders_free();
}
DRAW_TEST(command_gen_mixed)

static void test_command_gen_multiview_expanded()
{
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  /* Dispatch #command_gen directly with a multi-view group whose vertex range is an expanded
   * one (base_index == -2): its batch is the non-indexed procedural one, so the emitted
   * commands must use the array layout. A layout regression (treating base_index != -1 as
   * indexed) would put 0xFFFFFFFE in the #base_index slot, aliasing the #instance_first
   * field asserted below. */
  StorageArrayBuffer<DrawGroup, 1> group_buf = {"group_buf"};
  StorageArrayBuffer<DrawPrototype, 8> prototype_buf = {"prototype_buf"};
  StorageArrayBuffer<DrawCommand, 2> command_buf = {"command_buf"};
  StorageArrayBuffer<DrawMeshlet, 1> meshlet_buf = {"meshlet_buf"};
  StorageArrayBuffer<MeshletInstance, 2> meshlet_instance_buf = {"meshlet_instance_buf"};
  StorageArrayBuffer<uint, 4> visibility_buf = {"visibility_buf"};
  StorageArrayBuffer<uint, 4> resource_id_buf = {"resource_id_buf"};
  StorageArrayBuffer<uint, 4> instance_count_buf = {"instance_count_buf"};

  {
    DrawGroup &g0 = group_buf[0];
    g0.next = uint(-1);
    g0.start = 0;
    g0.len = 1;
    g0.front_facing_len = 1;
    g0.vertex_len = 6; /* Expanded vertex range. */
    g0.vertex_first = 0;
    g0.base_index = -2; /* Expanded group: not indexed. */
    g0.meshlet_offset = 0;
    g0.meshlet_count = 0;
    g0.prototype_total = 1;
    g0.command_start = 0;
    g0.command_slot_num = 1;
    g0.total_counter = g0.front_facing_counter = g0.back_facing_counter = 0;
    group_buf.push_update();
  }
  {
    DrawPrototype &p0 = prototype_buf[0];
    p0.group_id = 0;
    p0.res_id = 1;
    p0.custom_id = 0;
    p0.instance_len = 1;
    p0.meshlet_instance_id = 0;
    prototype_buf.push_update();
  }
  {
    /* Both views visible for the single whole-mesh instance (word 0): the draw compacts two
     * instances (one per view). */
    visibility_buf[0] = 0b11u;
    visibility_buf.push_update();
  }

  GPU_storagebuf_clear(command_buf, 0);
  GPU_storagebuf_clear(resource_id_buf, 0xFFFFFFFFu);
  GPU_storagebuf_clear(instance_count_buf, 0);

  PassSimple pass("test.command_gen_multiview_expanded");
  pass.init();
  gpu::Shader *sh = GPU_shader_create_from_info_name("draw_command_generate");
  pass.shader_set(sh);
  pass.bind_ssbo("group_buf", group_buf);
  pass.bind_ssbo("prototype_buf", prototype_buf);
  pass.bind_ssbo("command_buf", command_buf);
  pass.bind_ssbo("meshlet_buf", meshlet_buf);
  pass.bind_ssbo("meshlet_instance_buf", meshlet_instance_buf);
  pass.bind_ssbo("visibility_buf", visibility_buf);
  pass.bind_ssbo("resource_id_buf", resource_id_buf);
  pass.bind_ssbo("instance_count_buf", instance_count_buf);
  pass.push_constant("prototype_len", 1);
  pass.push_constant("visibility_word_per_draw", 1);
  pass.push_constant("view_len", 2);
  pass.push_constant("view_shift", 1);
  pass.push_constant("use_custom_ids", false);
  pass.dispatch(int3(1, 1, 1));
  pass.barrier(GPU_BARRIER_SHADER_STORAGE);

  Manager manager;
  manager.submit(pass);

  command_buf.read();
  resource_id_buf.read();

  /* Layout: [0] back-facing (draws nothing), [1] front-facing, both array-layout commands
   * (base_index == -2). */
  ASSERT_EQ(command_buf.size(), 2);
  {
    EXPECT_EQ(command_buf[0].array.vertex_len, 6);
    EXPECT_EQ(command_buf[0].array.instance_len, 0);
    /* #instance_first aliases the #indexed.base_index slot: a layout regression would leave
     * the expanded sentinel 0xFFFFFFFE here. */
    EXPECT_EQ(command_buf[0].array.instance_first, 0);
    EXPECT_EQ(command_buf[0].indexed.base_index, 0);
  }
  {
    /* Front-facing: one instance per visible view, compacted from instance 0. */
    EXPECT_EQ(command_buf[1].array.vertex_len, 6);
    EXPECT_EQ(command_buf[1].array.vertex_first, 0);
    EXPECT_EQ(command_buf[1].array.instance_len, 2);
    EXPECT_EQ(command_buf[1].array.instance_first, 0);
    EXPECT_EQ(command_buf[1].indexed.base_index, 0);
  }

  /* One slot per visible view, tagged with the resource id. */
  EXPECT_EQ(resource_id_buf[0], 0u | (1u << 1));
  EXPECT_EQ(resource_id_buf[1], 1u | (1u << 1));

  GPU_render_end();
  GPU_shader_unbind();
  GPU_shader_free(sh);
  DRW_shaders_free();
}
DRAW_TEST(command_gen_multiview_expanded)

static void test_command_gen_multiview_meshlets()
{
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  /* Dispatch #command_gen directly in multi-view mode (visibility_word_per_draw = 1, view_len =
   * 2): each meshlet command owns its own slot, vertex range, and visible-view count. */
  StorageArrayBuffer<DrawGroup, 1> group_buf = {"group_buf"};
  StorageArrayBuffer<DrawPrototype, 4> prototype_buf = {"prototype_buf"};
  StorageArrayBuffer<DrawCommand, 4> command_buf = {"command_buf"};
  StorageArrayBuffer<DrawMeshlet, 2> meshlet_buf = {"meshlet_buf"};
  StorageArrayBuffer<MeshletInstance, 2> meshlet_instance_buf = {"meshlet_instance_buf"};
  StorageArrayBuffer<uint, 4> visibility_buf = {"visibility_buf"};
  StorageArrayBuffer<uint, 8> resource_id_buf = {"resource_id_buf"};
  StorageArrayBuffer<uint, 4> instance_count_buf = {"instance_count_buf"};

  {
    DrawGroup &g0 = group_buf[0];
    g0.next = uint(-1);
    g0.start = 0;
    g0.len = 2;
    g0.front_facing_len = 2;
    g0.vertex_len = 8;
    g0.vertex_first = 0;
    g0.base_index = 0;
    g0.meshlet_offset = 0;
    g0.meshlet_count = 2;
    g0.prototype_total = 2;
    g0.command_start = 0;
    g0.command_slot_num = 2;
    g0.total_counter = g0.front_facing_counter = g0.back_facing_counter = 0;
    group_buf.push_update();
  }
  {
    /* Two meshlet copies of one recorded prototype, each owning its own command slot. */
    DrawPrototype &p0 = prototype_buf[0];
    p0.group_id = 0;
    p0.res_id = 1;
    p0.custom_id = 0;
    p0.instance_len = 1;
    p0.meshlet_instance_id = 0;
    DrawPrototype &p1 = prototype_buf[1];
    p1.group_id = 0;
    p1.res_id = 1;
    p1.custom_id = 0;
    p1.instance_len = 1;
    p1.meshlet_instance_id = 1;
    prototype_buf.push_update();
  }
  {
    DrawMeshlet &m0 = meshlet_buf[0];
    m0.vertex_start = 0;
    m0.vertex_count = 4;
    m0.base_index = 0;
    DrawMeshlet &m1 = meshlet_buf[1];
    m1.vertex_start = 4;
    m1.vertex_count = 4;
    m1.base_index = 0;
    meshlet_buf.push_update();
  }
  {
    meshlet_instance_buf.get_or_resize(0) = MeshletInstance{0, 0};
    meshlet_instance_buf.get_or_resize(1) = MeshletInstance{1, 0};
    meshlet_instance_buf.push_update();
  }
  {
    /* Per-instance visibility words: instance 0 has view 0 visible, instance 1 both views. */
    visibility_buf[0] = 0b01u;
    visibility_buf[1] = 0b11u;
    visibility_buf.push_update();
  }

  GPU_storagebuf_clear(command_buf, 0);
  GPU_storagebuf_clear(resource_id_buf, 0xFFFFFFFFu);
  GPU_storagebuf_clear(instance_count_buf, 0);

  PassSimple pass("test.command_gen_multiview_meshlets");
  pass.init();
  gpu::Shader *sh = GPU_shader_create_from_info_name("draw_command_generate");
  pass.shader_set(sh);
  pass.bind_ssbo("group_buf", group_buf);
  pass.bind_ssbo("prototype_buf", prototype_buf);
  pass.bind_ssbo("command_buf", command_buf);
  pass.bind_ssbo("meshlet_buf", meshlet_buf);
  pass.bind_ssbo("meshlet_instance_buf", meshlet_instance_buf);
  pass.bind_ssbo("visibility_buf", visibility_buf);
  pass.bind_ssbo("resource_id_buf", resource_id_buf);
  pass.bind_ssbo("instance_count_buf", instance_count_buf);
  pass.push_constant("prototype_len", 2);
  pass.push_constant("visibility_word_per_draw", 1);
  pass.push_constant("view_len", 2);
  pass.push_constant("view_shift", 1);
  pass.push_constant("use_custom_ids", false);
  pass.dispatch(int3(2, 1, 1));
  pass.barrier(GPU_BARRIER_SHADER_STORAGE);

  Manager manager;
  manager.submit(pass);

  command_buf.read();
  resource_id_buf.read();

  /* Layout: [0], [1] back-facing (no instances), [2], [3] front-facing, one per meshlet. */
  ASSERT_EQ(command_buf.size(), 4);
  {
    EXPECT_EQ(command_buf[0].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[0].indexed.vertex_first, 0);
    EXPECT_EQ(command_buf[0].indexed.base_index, 0);
    EXPECT_EQ(command_buf[0].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[0].indexed.instance_first, 0);
    EXPECT_EQ(command_buf[1].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[1].indexed.vertex_first, 4);
    EXPECT_EQ(command_buf[1].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[1].indexed.instance_first, 0);
  }
  {
    /* Front meshlet 0 carries instance 0's single visible view, front meshlet 1 instance 1's
     * two visible views. */
    EXPECT_EQ(command_buf[2].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[2].indexed.vertex_first, 0);
    EXPECT_EQ(command_buf[2].indexed.base_index, 0);
    EXPECT_EQ(command_buf[2].indexed.instance_len, 1);
    EXPECT_EQ(command_buf[2].indexed.instance_first, 0);
    EXPECT_EQ(command_buf[3].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[3].indexed.vertex_first, 4);
    EXPECT_EQ(command_buf[3].indexed.base_index, 0);
    EXPECT_EQ(command_buf[3].indexed.instance_len, 2);
    EXPECT_EQ(command_buf[3].indexed.instance_first, 4);
  }

  /* View-encoded resource entries: view_index | (resource_id << view_shift), one region per
   * meshlet. */
  EXPECT_EQ(resource_id_buf[0], 0u | (1u << 1));
  EXPECT_EQ(resource_id_buf[4], 0u | (1u << 1));
  EXPECT_EQ(resource_id_buf[5], 1u | (1u << 1));

  GPU_render_end();
  GPU_shader_unbind();
  GPU_shader_free(sh);
  DRW_shaders_free();
}
DRAW_TEST(command_gen_multiview_meshlets)

static void test_command_gen_meshlets_singleview()
{
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  /* Same shape as #test_command_gen_multiview_meshlets in single-view mode (packed visibility
   * bits, view_len = 1): guards the main viewport path for when meshlet splitting lands. */
  StorageArrayBuffer<DrawGroup, 1> group_buf = {"group_buf"};
  StorageArrayBuffer<DrawPrototype, 4> prototype_buf = {"prototype_buf"};
  StorageArrayBuffer<DrawCommand, 4> command_buf = {"command_buf"};
  StorageArrayBuffer<DrawMeshlet, 2> meshlet_buf = {"meshlet_buf"};
  StorageArrayBuffer<MeshletInstance, 2> meshlet_instance_buf = {"meshlet_instance_buf"};
  StorageArrayBuffer<uint, 4> visibility_buf = {"visibility_buf"};
  StorageArrayBuffer<uint, 8> resource_id_buf = {"resource_id_buf"};
  StorageArrayBuffer<uint, 4> instance_count_buf = {"instance_count_buf"};

  {
    DrawGroup &g0 = group_buf[0];
    g0.next = uint(-1);
    g0.start = 0;
    g0.len = 2;
    g0.front_facing_len = 2;
    g0.vertex_len = 8;
    g0.vertex_first = 0;
    g0.base_index = 0;
    g0.meshlet_offset = 0;
    g0.meshlet_count = 2;
    g0.prototype_total = 2;
    g0.command_start = 0;
    g0.command_slot_num = 2;
    g0.total_counter = g0.front_facing_counter = g0.back_facing_counter = 0;
    group_buf.push_update();
  }
  {
    DrawPrototype &p0 = prototype_buf[0];
    p0.group_id = 0;
    p0.res_id = 1;
    p0.custom_id = 0;
    p0.instance_len = 1;
    p0.meshlet_instance_id = 0;
    DrawPrototype &p1 = prototype_buf[1];
    p1.group_id = 0;
    p1.res_id = 1;
    p1.custom_id = 0;
    p1.instance_len = 1;
    p1.meshlet_instance_id = 1;
    prototype_buf.push_update();
  }
  {
    DrawMeshlet &m0 = meshlet_buf[0];
    m0.vertex_start = 0;
    m0.vertex_count = 4;
    m0.base_index = 0;
    DrawMeshlet &m1 = meshlet_buf[1];
    m1.vertex_start = 4;
    m1.vertex_count = 4;
    m1.base_index = 0;
    meshlet_buf.push_update();
  }
  {
    meshlet_instance_buf.get_or_resize(0) = MeshletInstance{0, 0};
    meshlet_instance_buf.get_or_resize(1) = MeshletInstance{1, 0};
    meshlet_instance_buf.push_update();
  }
  {
    /* One packed bit per instance: both visible. */
    visibility_buf[0] = 0b11u;
    visibility_buf.push_update();
  }

  GPU_storagebuf_clear(command_buf, 0);
  GPU_storagebuf_clear(resource_id_buf, 0xFFFFFFFFu);
  GPU_storagebuf_clear(instance_count_buf, 0);

  PassSimple pass("test.command_gen_meshlets_singleview");
  pass.init();
  gpu::Shader *sh = GPU_shader_create_from_info_name("draw_command_generate");
  pass.shader_set(sh);
  pass.bind_ssbo("group_buf", group_buf);
  pass.bind_ssbo("prototype_buf", prototype_buf);
  pass.bind_ssbo("command_buf", command_buf);
  pass.bind_ssbo("meshlet_buf", meshlet_buf);
  pass.bind_ssbo("meshlet_instance_buf", meshlet_instance_buf);
  pass.bind_ssbo("visibility_buf", visibility_buf);
  pass.bind_ssbo("resource_id_buf", resource_id_buf);
  pass.bind_ssbo("instance_count_buf", instance_count_buf);
  pass.push_constant("prototype_len", 2);
  pass.push_constant("visibility_word_per_draw", 0);
  pass.push_constant("view_len", 1);
  pass.push_constant("view_shift", 0);
  pass.push_constant("use_custom_ids", false);
  pass.dispatch(int3(2, 1, 1));
  pass.barrier(GPU_BARRIER_SHADER_STORAGE);

  Manager manager;
  manager.submit(pass);

  command_buf.read();
  resource_id_buf.read();

  /* Layout: [0], [1] back-facing (no instances), [2], [3] front-facing, one per meshlet. */
  ASSERT_EQ(command_buf.size(), 4);
  {
    EXPECT_EQ(command_buf[0].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[0].indexed.vertex_first, 0);
    EXPECT_EQ(command_buf[0].indexed.base_index, 0);
    EXPECT_EQ(command_buf[0].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[0].indexed.instance_first, 0);
    EXPECT_EQ(command_buf[1].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[1].indexed.vertex_first, 4);
    EXPECT_EQ(command_buf[1].indexed.instance_len, 0);
    EXPECT_EQ(command_buf[1].indexed.instance_first, 0);
  }
  {
    /* Each front meshlet command draws its one visible instance. */
    EXPECT_EQ(command_buf[2].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[2].indexed.vertex_first, 0);
    EXPECT_EQ(command_buf[2].indexed.base_index, 0);
    EXPECT_EQ(command_buf[2].indexed.instance_len, 1);
    EXPECT_EQ(command_buf[2].indexed.instance_first, 0);
    EXPECT_EQ(command_buf[3].indexed.vertex_len, 4);
    EXPECT_EQ(command_buf[3].indexed.vertex_first, 4);
    EXPECT_EQ(command_buf[3].indexed.base_index, 0);
    EXPECT_EQ(command_buf[3].indexed.instance_len, 1);
    EXPECT_EQ(command_buf[3].indexed.instance_first, 2);
  }

  /* Plain resource ids, one region per meshlet. */
  EXPECT_EQ(resource_id_buf[0], 1u);
  EXPECT_EQ(resource_id_buf[2], 1u);

  GPU_render_end();
  GPU_shader_unbind();
  GPU_shader_free(sh);
  DRW_shaders_free();
}
DRAW_TEST(command_gen_meshlets_singleview)

static void test_meshlet_multi_mesh_resource()
{
  GPU_render_begin();
  /* Each mesh gets its own resource and group, so the four commands split by mesh and facing:
   * [0] mesh_a back, [1] mesh_a front, [2] mesh_b back, [3] mesh_b front, each front command
   * carrying its own mesh's range. */
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  float4x4 win_mat;
  orthographic_m4(win_mat.ptr(), -1, 1, -1, 1, -1, 1);
  View view("test_view");
  view.sync(float4x4::identity(), win_mat);

  gpu::Batch *batch_a = make_meshlet_test_batch(6);
  gpu::Batch *batch_b = make_meshlet_test_batch(3);

  Manager drw;
  gpu::Shader *sh = GPU_shader_get_builtin_shader(GPU_SHADER_3D_UNIFORM_COLOR);

  /* The mesh wrappers are the frame-to-frame identity the dedup rule relies on. */
  Batch mesh_a(batch_a, /*owns_batch=*/false);
  mesh_a.meshlet_resync();
  Batch mesh_b(batch_b, /*owns_batch=*/false);
  mesh_b.meshlet_resync();

  float4x4 obmat = math::from_scale<float4x4>(float3(0.5f));
  drw.begin_sync();
  /* No bounds: always visible. */
  ResourceHandleRange handle_a = drw.resource_handle(obmat);
  ResourceHandleRange handle_b = drw.resource_handle(obmat);
  drw.end_sync();

  PassMain pass = {"test.meshlet_multi_mesh_resource"};
  pass.init();
  pass.state_set(DRW_STATE_WRITE_COLOR);
  pass.shader_set(sh);
  pass.push_constant("color", float4(0.0f, 1.0f, 0.0f, 1.0f));
  pass.push_constant("ModelViewProjectionMatrix", float4x4::identity());
  pass.draw(&mesh_a, handle_a);
  pass.draw(&mesh_b, handle_b);

  Manager::SubmitDebugOutput debug = drw.submit_debug(pass, view);

  ASSERT_EQ(debug.commands.size(), 4);
  /* Front-facing mesh_a: its own full batch of 6 vertices. */
  EXPECT_EQ(debug.commands[1].indexed.vertex_len, 6);
  EXPECT_EQ(debug.commands[1].indexed.vertex_first, 0);
  EXPECT_EQ(debug.commands[1].indexed.instance_len, 1);
  /* Front-facing mesh_b: its own full batch of 3 vertices. */
  EXPECT_EQ(debug.commands[3].indexed.vertex_len, 3);
  EXPECT_EQ(debug.commands[3].indexed.vertex_first, 0);
  EXPECT_EQ(debug.commands[3].indexed.instance_len, 1);
  /* Both meshes drawn, one resource id each. */
  ASSERT_EQ(debug.resource_id.size(), 2);
  EXPECT_EQ(debug.resource_id[0],
            static_cast<uint>(static_cast<ResourceHandle>(handle_a).index()));
  EXPECT_EQ(debug.resource_id[1],
            static_cast<uint>(static_cast<ResourceHandle>(handle_b).index()));
  GPU_batch_discard(batch_a);
  GPU_batch_discard(batch_b);
  GPU_render_end();
  DRW_shaders_free();
}
/* Same setup as #test_meshlet_multi_mesh_resource but the two meshes are recorded into two
 * separate draw commands (a state change splits the command stream), mirroring Workbench
 * material mode where each material slot is its own subpass/command under one resource. */
static void test_meshlet_multi_mesh_two_commands()
{
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  float4x4 win_mat;
  orthographic_m4(win_mat.ptr(), -1, 1, -1, 1, -1, 1);
  View view("test_view");
  view.sync(float4x4::identity(), win_mat);

  gpu::Batch *batch_a = make_meshlet_test_batch(6);
  gpu::Batch *batch_b = make_meshlet_test_batch(3);

  Manager drw;
  gpu::Shader *sh = GPU_shader_get_builtin_shader(GPU_SHADER_3D_UNIFORM_COLOR);

  Batch mesh_a(batch_a, /*owns_batch=*/false);
  mesh_a.meshlet_resync();
  Batch mesh_b(batch_b, /*owns_batch=*/false);
  mesh_b.meshlet_resync();

  float4x4 obmat = math::from_scale<float4x4>(float3(0.5f));
  drw.begin_sync();
  ResourceHandleRange handle = drw.resource_handle(obmat);
  drw.end_sync();

  PassMain pass = {"test.meshlet_multi_mesh_two_commands"};
  pass.init();
  /* Material 0: its own command. */
  pass.state_set(DRW_STATE_WRITE_COLOR);
  pass.shader_set(sh);
  pass.push_constant("color", float4(0.0f, 1.0f, 0.0f, 1.0f));
  pass.push_constant("ModelViewProjectionMatrix", float4x4::identity());
  pass.draw(&mesh_a, handle);
  /* Material 1: a state change forces a second command, same as Workbench's per-material
   * subpass (different render state under the same resource). */
  pass.state_set(DRW_STATE_WRITE_COLOR | DRW_STATE_CULL_BACK);
  pass.draw(&mesh_b, handle);

  Manager::SubmitDebugOutput debug = drw.submit_debug(pass, view);

  /* Two groups (one per command), two facings, one meshlet each: 2 * 2 * 1 = 4 commands.
   * Each front command must carry its own mesh's vertex range. */
  ASSERT_EQ(debug.commands.size(), 4);
  uint len_a = 0, len_b = 0;
  for (const auto &cmd : debug.commands) {
    if (cmd.indexed.instance_len == 0) {
      continue;
    }
    /* Identify which mesh each command draws by its vertex_first/len pair. */
    if (cmd.indexed.vertex_len == 6) {
      len_a = cmd.indexed.vertex_len;
    }
    else if (cmd.indexed.vertex_len == 3) {
      len_b = cmd.indexed.vertex_len;
    }
  }
  /* Both materials' batches must be drawn in full: mesh_a (6 verts) and mesh_b (3 verts). */
  EXPECT_EQ(len_a, 6);
  EXPECT_EQ(len_b, 3);

  GPU_batch_discard(batch_a);
  GPU_batch_discard(batch_b);
  GPU_render_end();
  DRW_shaders_free();
}
/* Reproduce the Workbench prepass shape: per-material batches under one resource with
 * #use_custom_ids set, and the per-instance slot must carry a valid resource id and the
 * per-material #custom_id. */
static void test_meshlet_multi_mesh_custom_ids()
{
  GPU_render_begin();
  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  float4x4 win_mat;
  orthographic_m4(win_mat.ptr(), -1, 1, -1, 1, -1, 1);
  View view("test_view");
  view.sync(float4x4::identity(), win_mat);

  gpu::Batch *batch_a = make_meshlet_test_batch(6);
  gpu::Batch *batch_b = make_meshlet_test_batch(3);

  Manager drw;
  gpu::Shader *sh = GPU_shader_get_builtin_shader(GPU_SHADER_3D_UNIFORM_COLOR);

  Batch mesh_a(batch_a, /*owns_batch=*/false);
  mesh_a.meshlet_resync();
  Batch mesh_b(batch_b, /*owns_batch=*/false);
  mesh_b.meshlet_resync();

  float4x4 obmat = math::from_scale<float4x4>(float3(0.5f));
  drw.begin_sync();
  ResourceHandleRange handle = drw.resource_handle(obmat);
  drw.end_sync();
  const uint res_id = static_cast<ResourceHandle>(handle).index();

  PassMain pass = {"test.meshlet_multi_mesh_custom_ids"};
  pass.init();
  pass.use_custom_ids = true; /* Workbench #MeshPass shape. */
  pass.state_set(DRW_STATE_WRITE_COLOR);
  pass.shader_set(sh);
  pass.push_constant("color", float4(0.0f, 1.0f, 0.0f, 1.0f));
  pass.push_constant("ModelViewProjectionMatrix", float4x4::identity());
  /* Per-material #custom_id (the Workbench material index). */
  pass.draw(&mesh_a, handle, /*custom_id=*/0);
  pass.draw(&mesh_b, handle, /*custom_id=*/1);

  Manager::SubmitDebugOutput debug = drw.submit_debug(pass, view);

  ASSERT_EQ(debug.commands.size(), 4);
  /* Both front commands draw their own mesh's full range. */
  EXPECT_EQ(debug.commands[1].indexed.vertex_len, 6);
  EXPECT_EQ(debug.commands[1].indexed.instance_len, 1);
  EXPECT_EQ(debug.commands[3].indexed.vertex_len, 3);
  EXPECT_EQ(debug.commands[3].indexed.instance_len, 1);

  /* Each material's instance base must point at its own slot in the two-entry (#use_custom_ids)
   * buffer: a base of 2 for material 1 reads out of bounds, so the shader reads back a cleared
   * slot. */
  EXPECT_EQ(debug.commands[1].indexed.instance_first, 0u);
  EXPECT_EQ(debug.commands[3].indexed.instance_first, 1u);

  /* Each per-instance slot is [resource_id, custom_id]. Both must be valid, and a 0xFFFFFFFF
   * slot is the cleared, never-written state reported for the lost material. */
  ASSERT_EQ(debug.resource_id.size() >= 4, true);
  EXPECT_EQ(debug.resource_id[0], res_id);
  EXPECT_EQ(debug.resource_id[1], 0u);
  /* Locate the second material's slot by its custom_id (1). */
  bool found_b = false;
  for (size_t i = 0; i + 1 < debug.resource_id.size(); i += 2) {
    if (debug.resource_id[i + 1] == 1u) {
      found_b = true;
      EXPECT_EQ(debug.resource_id[i], res_id);
    }
  }
  EXPECT_TRUE(found_b);

  GPU_batch_discard(batch_a);
  GPU_batch_discard(batch_b);
  GPU_render_end();
  DRW_shaders_free();
}
DRAW_TEST(meshlet_multi_mesh_custom_ids)
DRAW_TEST(meshlet_multi_mesh_two_commands)
DRAW_TEST(meshlet_multi_mesh_resource)

static void test_draw_manager_sync()
{
  float4x4 obmat_1 = math::from_scale<float4x4>(float3(-0.5f));
  float4x4 obmat_2 = math::from_scale<float4x4>(float3(0.5f));

  /* TODO find a way to create a minimum object to test resource handle creation on it. */
  Manager drw;

  drw.begin_sync();
  drw.resource_handle(obmat_1);
  drw.resource_handle(obmat_2, float3(2), float3(1));
  drw.end_sync();

  Manager::DataDebugOutput debug = drw.data_debug();

  std::stringstream result;
  for (const auto &val : debug.matrices) {
    result << val;
  }
  for (const auto &val : debug.bounds) {
    result << val;
  }
  for (const auto &val : debug.infos) {
    result << val;
  }

  std::stringstream expected;
  expected << "ObjectMatrices(" << std::endl;
  expected << "model=(" << std::endl;
  expected << "(1, 0, 0, 0)," << std::endl;
  expected << "(0, 1, 0, 0)," << std::endl;
  expected << "(0, 0, 1, 0)," << std::endl;
  expected << "(0, 0, 0, 1)" << std::endl;
  expected << ")" << std::endl;
  expected << ", " << std::endl;
  expected << "model_inverse=(" << std::endl;
  expected << "(1, -0, 0, -0)," << std::endl;
  expected << "(-0, 1, -0, 0)," << std::endl;
  expected << "(0, -0, 1, -0)," << std::endl;
  expected << "(-0, 0, -0, 1)" << std::endl;
  expected << ")" << std::endl;
  expected << ")" << std::endl;
  expected << "ObjectMatrices(" << std::endl;
  expected << "model=(" << std::endl;
  expected << "(-0.5, 0, 0, 0)," << std::endl;
  expected << "(0, -0.5, 0, 0)," << std::endl;
  expected << "(0, 0, -0.5, 0)," << std::endl;
  expected << "(0, 0, 0, 1)" << std::endl;
  expected << ")" << std::endl;
  expected << ", " << std::endl;
  expected << "model_inverse=(" << std::endl;
  expected << "(-2, -0, -0, 0)," << std::endl;
  expected << "(-0, -2, 0, -0)," << std::endl;
  expected << "(-0, 0, -2, 0)," << std::endl;
  expected << "(0, -0, 0, 1)" << std::endl;
  expected << ")" << std::endl;
  expected << ")" << std::endl;
  expected << "ObjectMatrices(" << std::endl;
  expected << "model=(" << std::endl;
  expected << "(0.5, 0, 0, 0)," << std::endl;
  expected << "(0, 0.5, 0, 0)," << std::endl;
  expected << "(0, 0, 0.5, 0)," << std::endl;
  expected << "(0, 0, 0, 1)" << std::endl;
  expected << ")" << std::endl;
  expected << ", " << std::endl;
  expected << "model_inverse=(" << std::endl;
  expected << "(2, -0, 0, -0)," << std::endl;
  expected << "(-0, 2, -0, 0)," << std::endl;
  expected << "(0, -0, 2, -0)," << std::endl;
  expected << "(-0, 0, -0, 1)" << std::endl;
  expected << ")" << std::endl;
  expected << ")" << std::endl;
  expected << "ObjectBounds(skipped)" << std::endl;
  expected << "ObjectBounds(skipped)" << std::endl;
  expected << "ObjectBounds(" << std::endl;
  expected << ".bounding_corners[0](1.5, 0.5, 0.5)" << std::endl;
  expected << ".bounding_corners[1](-1, -0, -0)" << std::endl;
  expected << ".bounding_corners[2](0, 1, 0)" << std::endl;
  expected << ".bounding_corners[3](0, 0, 1)" << std::endl;
  expected << ".sphere=(pos=(1, 1, 1), rad=0.866025" << std::endl;
  expected << ")" << std::endl;
  expected << "ObjectInfos(skipped)" << std::endl;
  expected << "ObjectInfos(skipped)" << std::endl;
  expected << "ObjectInfos(skipped)" << std::endl;

  EXPECT_EQ(result.str(), expected.str());

  DRW_shaders_free();
}
DRAW_TEST(draw_manager_sync)

static void test_draw_submit_only()
{
  float4x4 projmat = math::projection::orthographic(-1.0f, 1.0f, -1.0f, 1.0f, -1.0f, 1.0f);
  float4x4 viewmat = float4x4::identity();

  Texture color_attachment;
  Framebuffer framebuffer;
  color_attachment.ensure_2d(gpu::TextureFormat::SFLOAT_32_32_32_32, int2(1));
  framebuffer.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(color_attachment));
  framebuffer.bind();

  Manager manager;
  View view = {"Test"};
  View view_other = {"Test"};
  PassSimple pass = {"Test"};
  PassMain pass_main = {"Test"};
  PassMain pass_manual = {"Test"};
  PassMain pass_a = {"Test"};
  PassMain pass_b = {"Test"};

  manager.begin_sync();
  manager.end_sync();
  view.sync(viewmat, projmat);
  view_other.sync(viewmat, projmat);

  /* Add some draws to prevent empty pass optimization. */
  gpu::Shader *sh = GPU_shader_get_builtin_shader(GPU_SHADER_3D_UNIFORM_COLOR);
  pass.init();
  pass.shader_set(sh);
  pass.draw_procedural(GPU_PRIM_TRIS, 1, 3);
  pass_main.init();
  pass_main.shader_set(sh);
  pass_main.draw_procedural(GPU_PRIM_TRIS, 1, 3);
  pass_manual.init();
  pass_manual.shader_set(sh);
  pass_manual.draw_procedural(GPU_PRIM_TRIS, 1, 3);

  /* Auto command and visibility computation. */
  manager.submit(pass);
  manager.submit(pass_main, view);

  /* Update manager. */
  manager.begin_sync();
  manager.end_sync();

  /* Auto command and visibility computation. */
  manager.submit(pass);
  manager.submit(pass_main, view);

  /* Update view. */
  view.sync(viewmat, projmat);

  /* Auto command and visibility computation. */
  manager.submit(pass);
  manager.submit(pass_main, view);

  /* Update both. */
  manager.begin_sync();
  manager.end_sync();
  view.sync(viewmat, projmat);

  /* Auto command and visibility computation. */
  manager.submit(pass);
  manager.submit(pass_main, view);

  /* Update both. */
  manager.begin_sync();
  manager.end_sync();
  view.sync(viewmat, projmat);

  {
    /* Manual command and visibility computation. */
    manager.compute_visibility(view);
    manager.generate_commands(pass_manual, view);
    manager.submit_only(pass_manual, view);

    /* Redundant updates. */
    EXPECT_BLI_ASSERT(manager.compute_visibility(view),
                      "Resources did not changed, no need to update");
    EXPECT_BLI_ASSERT(manager.generate_commands(pass_manual, view),
                      "Resources and view did not changed no need to update");
  }
  {
    /* Update view. */
    view.sync(viewmat, projmat);

    /* Submit before visibility: the pass's view fingerprint is stale. */
    EXPECT_BLI_ASSERT(manager.submit_only(pass_manual, view),
                      "View have changed since last generate_commands");

    manager.compute_visibility(view);

    /* Submit before command generation. */
    EXPECT_BLI_ASSERT(manager.submit_only(pass_manual, view),
                      "View have changed since last generate_commands");

    manager.generate_commands(pass_manual, view);
    manager.submit_only(pass_manual, view);
  }
  {
    /* Update manager. */
    manager.begin_sync();
    manager.end_sync();

    /* Generate with a stale manager state: the pass's instances re-register, the visibility
     * recomputes, and the commands regenerate. */
    manager.generate_commands(pass_manual, view);

    /* The manager moved on after the generation: the instances are re-cleared, so the submit
     * asserts the unregistered state. */
    manager.begin_sync();
    manager.end_sync();
    EXPECT_BLI_ASSERT(manager.submit_only(pass_manual, view),
                      "The pass's instances are not registered in this sync");

    manager.generate_commands(pass_manual, view);
    manager.submit_only(pass_manual, view);
  }
  {
    /* Add some draws to prevent empty pass optimization. */
    pass_manual.init();
    pass_manual.shader_set(sh);
    pass_manual.draw_procedural(GPU_PRIM_TRIS, 1, 3);

    /* Submit before command generation. */
    EXPECT_BLI_ASSERT(manager.submit_only(pass_manual, view),
                      "generate_command was not called on this pass");
    manager.generate_commands(pass_manual, view);
    manager.submit_only(pass_manual, view);
  }
  {
    manager.compute_visibility(view_other);

    /* Submit with a different view before command generation. */
    EXPECT_BLI_ASSERT(manager.submit_only(pass_manual, view_other),
                      "submitting with a different view");
    manager.generate_commands(pass_manual, view_other);
    manager.submit_only(pass_manual, view_other);
  }
  {
    /* Interleaved manual passes as the overlay engine submits them: the second pass's generation
     * registers a new instance and recomputes visibility, which must not invalidate the first
     * pass, whose prototypes gate on their own bits. */
    ResourceHandleRange handle_1 = manager.resource_handle(
        math::from_scale<float4x4>(float3(0.5f)));
    pass_a.init();
    pass_a.shader_set(sh);
    pass_a.draw_procedural(GPU_PRIM_TRIS, 1, 3);
    pass_b.init();
    pass_b.shader_set(sh);
    pass_b.draw_procedural(GPU_PRIM_TRIS, 1, 3, -1, handle_1);

    manager.generate_commands(pass_a, view);
    manager.generate_commands(pass_b, view);

    manager.submit_only(pass_a, view);
    manager.submit_only(pass_b, view);
  }

  DRW_shaders_free();
}
DRAW_TEST(draw_submit_only)

}  // namespace blender::draw
