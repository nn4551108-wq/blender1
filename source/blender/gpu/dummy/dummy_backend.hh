/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup gpu
 */

#pragma once

#include "gpu_backend.hh"
#include "gpu_platform_private.hh"

#include "dummy_batch.hh"
#include "dummy_context.hh"
#include "dummy_framebuffer.hh"
#include "dummy_vertex_buffer.hh"

namespace blender::gpu {

class DummyBackend : public GPUBackend {
 public:
  DummyBackend()
  {
    GPG.init(GPU_DEVICE_ANY,
             GPU_OS_ANY,
             GPU_DRIVER_ANY,
             GPU_SUPPORT_LEVEL_UNSUPPORTED,
             GPU_BACKEND_NONE,
             "Unknown",
             "",
             "",
             GPU_ARCHITECTURE_IMR);
  }
  void init_resources() override {}
  void delete_resources() override {}
  void compute_dispatch(int /*groups_x_len*/, int /*groups_y_len*/, int /*groups_z_len*/) override
  {
  }
  void compute_dispatch_indirect(StorageBuf * /*indirect_buf*/) override {}
  Context *context_alloc(GHOST_IWindow * /*ghost_window*/,
                         GHOST_IContext * /*ghost_context*/) override
  {
    return new DummyContext;
  }
  Batch *batch_alloc() const override
  {
    return new DummyBatch;
  }
  Fence *fence_alloc() const override
  {
    return nullptr;
  }
  WorkInFlight *work_in_flight_alloc(unsigned int /*max_in_flight*/) const override
  {
    return nullptr;
  }
  FrameBuffer *framebuffer_alloc(const char *name) const override
  {
    return new DummyFrameBuffer(name);
  }
  IndexBuf *indexbuf_alloc() const override
  {
    return nullptr;
  }
  PixelBuffer *pixelbuf_alloc(size_t /*size*/) const override
  {
    return nullptr;
  }
  QueryPool *querypool_alloc() const override
  {
    return nullptr;
  }
  Shader *shader_alloc(const char * /*name*/) const override
  {
    return nullptr;
  }
  Texture *texture_alloc(const char * /*name*/) override
  {
    return nullptr;
  }
  TexturePool *texturepool_alloc() const override
  {
    return nullptr;
  }
  UniformBuf *uniformbuf_alloc(size_t /*size*/, const char * /*name*/) const override
  {
    return nullptr;
  }
  StorageBuf *storagebuf_alloc(size_t /*size*/,
                               GPUUsageType /*usage*/,
                               const char * /*name*/) const override
  {
    return nullptr;
  }
  VertBuf *vertbuf_alloc() const override
  {
    return new DummyVertexBuffer;
  }
  TopLevelAS *tlas_alloc(const char * /*name*/) const override
  {
    return nullptr;
  }
  BottomLevelAS *blas_alloc(const char * /*name*/) const override
  {
    return nullptr;
  }
  void shader_cache_dir_clear_old() override {}
  void render_begin() override {}
  void render_end() override {}
  void render_step(bool /*force_resource_release*/) override {}
};

}  // namespace blender::gpu
