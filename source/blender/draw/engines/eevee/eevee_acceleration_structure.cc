/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup eevee
 */

#include "GPU_capabilities.hh"
#include "GPU_index_buffer.hh"
#include "GPU_vertex_buffer.hh"

#include "draw_cache.hh"
#include "draw_cache_extract.hh"
#include "draw_cache_impl.hh"

#include "eevee_acceleration_structure.hh"
#include "eevee_acceleration_structure_shared.hh"
#include "eevee_instance.hh"

namespace blender::eevee {

/* -------------------------------------------------------------------- */
/** \name AccelerationStructureModule
 * \{ */

void AccelerationStructureModule::init()
{
  enabled_ = (inst_.scene->eevee.flag & SCE_EEVEE_HARDWARE_RAYTRACING) &&
             GPU_ray_query_support() && !inst_.is_baking();

  if (!enabled_) {
    tlas_ = nullptr;
    normals_ = nullptr;
    indices_ = nullptr;
  }
}

void AccelerationStructureModule::begin_sync()
{
  if (!enabled_) {
    return;
  }

  if (inst_.is_depsgraph_updated() || inst_.is_image_render) {
    needs_update_ = true;
    tlas_.reset(GPU_ray_tracing_tlas_alloc("EEVEE.SceneTLAS"));
    if (!normals_) {
      normals_.reset(GPU_buffer_binding_array_create("EEVEE.NormalsBindingArray", 1024));
      indices_.reset(GPU_buffer_binding_array_create("EEVEE.IndicesBindingArray", 1024));
    }
    else {
      normals_->clear();
      indices_->clear();
    }
    mesh_to_custom_index_.clear();
  }
}

void AccelerationStructureModule::sync_object(const ObjectHandle &ob_handle)
{
  if (!needs_update_) {
    return;
  }

  Object *ob = ob_handle.object;

  RayQueryVisibilityMask mask = RAY_QUERY_VISIBILITY_NONE;
  SET_FLAG_FROM_TEST(mask, !(ob->visibility_flag & OB_HIDE_RAYCAST), RAY_QUERY_VISIBILITY_RAYCAST);

  if (mask == RAY_QUERY_VISIBILITY_NONE) {
    return;
  }

  if (gpu::BottomLevelAS *blas = DRW_cache_object_surface_blas_get(ob)) {
    /** TODO: This doesn't handle implicit sharing. */
    /* Using per-mesh custom index for now. */
    const uint32_t custom_index = mesh_to_custom_index_.lookup_or_add(
        &DRW_object_get_data_for_drawing<Mesh>(*ob), mesh_to_custom_index_.size());
    for (int i : IndexRange(ob_handle.instances_count())) {
      gpu::InstanceID instance_id = tlas_->add_instance(
          *blas, ob_handle.object_to_world(i), custom_index, mask);
      /** NOTE: Use index instead of raw, since the handedness bit is cleared at command
       * generation. */
      const uint resource_id = ob_handle.res_handle.sub_handle(i).index();
      instance_id_to_resource_id_.get_or_resize(instance_id.id) = resource_id;
    }
  }
}

void AccelerationStructureModule::end_sync()
{
  if (!needs_update_) {
    return;
  }

  /* Setup the descriptor array now that the mesh buffers have been generated. */
  for (const auto &[mesh, custom_index] : mesh_to_custom_index_.items()) {
    MeshBatchCache &cache = *mesh->runtime->batch_cache;

    gpu::VertBuf *normals = cache.final.buff.vbos.lookup(VBOType::CornerNormal).get();
    gpu::IndexBuf *indices = cache.final.buff.ibos.lookup(IBOType::Tris).get();
    normals_->set(custom_index, normals);
    indices_->set(custom_index, indices);

    RayQueryMeshInfo &info = mesh_infos_.get_or_resize(custom_index);
    info.index_is_32bit = indices->is_32bit();
    info.index_base = indices->index_base_get();
    switch (GPU_vertbuf_get_format(normals)->attrs[0].type.format) {
      case gpu::VertAttrType::SNORM_10_10_10_2:
        info.normal_format = NORMAL_FORMAT_SNORM_10_10_10_2;
        break;
      case gpu::VertAttrType::SNORM_16_16_16_16:
        info.normal_format = NORMAL_FORMAT_SNORM_16_16_16_16;
        break;
      default:
        BLI_assert_unreachable();
    }
  }
  mesh_infos_.push_update();
  instance_id_to_resource_id_.push_update();

  tlas_->build();
  needs_update_ = false;
}

draw::ObjectBoundsBuf &AccelerationStructureModule::bounds_get()
{
  return inst_.manager->bounds_buf.current();
}

/** \} */

}  // namespace blender::eevee
