/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup draw
 */

#include "BLI_assert.hh"

#include "draw_meshlet.hh"
#include "draw_meshlet_shared.hh"

namespace blender::draw {

namespace {
/** Resolve the procedural batch for \a primitive from the active GPU context. */
gpu::Batch *procedural_batch_get(GPUPrimType primitive)
{
  switch (primitive) {
    case GPU_PRIM_POINTS:
      return GPU_batch_procedural_points_get();
    case GPU_PRIM_LINES:
      return GPU_batch_procedural_lines_get();
    case GPU_PRIM_TRIS:
      return GPU_batch_procedural_triangles_get();
    case GPU_PRIM_TRI_STRIP:
      return GPU_batch_procedural_triangle_strips_get();
    default:
      BLI_assert_unreachable();
      return nullptr;
  }
}
}  // namespace

Batch::Batch(gpu::Batch *batch, bool owns_batch) : gpu_batch_(batch), owns_batch_(owns_batch)
{
  meshlet_resync();
}

Batch::Batch(GPUPrimType batch_prim) : batch_prim_(batch_prim)
{
  BLI_assert(batch_prim != GPU_PRIM_NONE);
  whole_mesh_ = DrawMeshlet();
}

gpu::Batch *Batch::gpu_batch() const
{
  if (batch_prim_ != GPU_PRIM_NONE) {
    return procedural_batch_get(batch_prim_);
  }
  return gpu_batch_;
}

void Batch::meshlet_resync()
{
  gpu::Batch *batch = gpu_batch();
  if (batch == nullptr) {
    whole_mesh_ = DrawMeshlet();
    return;
  }
  /* A batch in the #DRW_batch_request state has neither vertex nor index buffer. Leave the meshlet
   * empty as the manager refills it during registration (see #Manager::meshlet_register). */
  if (batch->procedural_vertices < 0 && batch->elem == nullptr && batch->verts[0] == nullptr) {
    whole_mesh_ = DrawMeshlet();
    return;
  }
  int vertex_count, vertex_first, base_index, instance_count;
  GPU_batch_draw_parameter_get(batch, &vertex_count, &vertex_first, &base_index, &instance_count);
  whole_mesh_.vertex_start = vertex_first;
  whole_mesh_.vertex_count = vertex_count;
  whole_mesh_.base_index = base_index;
  whole_mesh_.packed_bounds = DRW_MESHLET_BOUNDS_FULL;
}

}  // namespace blender::draw
