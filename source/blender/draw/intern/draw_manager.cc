/* SPDX-FileCopyrightText: 2022 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup draw
 */

#include "DNA_userdef_types.h"

#include "BKE_image.hh"
#include "BKE_image_gpu.hh"
#include "BKE_paint.hh"
#include "BKE_paint_bvh.hh"

#include "BLI_math_base_c.hh"
#include "BLI_task.hh"

#include "GPU_compute.hh"
#include "GPU_shader.hh"
#include "GPU_texture.hh"

#include "draw_common.hh"
#include "draw_context_private.hh"
#include "draw_debug.hh"
#include "draw_defines.hh"
#include "draw_manager.hh"
#include "draw_meshlet.hh"
#include "draw_pass.hh"
#include "draw_shader.hh"

namespace blender::draw {

std::atomic<uint32_t> Manager::global_sync_counter_ = 1;

Manager::~Manager()
{
  for (gpu::Texture *texture : acquired_textures) {
    /* Decrease refcount and free if 0. */
    GPU_texture_free(texture);
  }
}

void Manager::begin_sync(Object *object_active)
{
  /* Add 2 to always have a non-null number even in case of overflow. */
  sync_counter_ = (global_sync_counter_ += 2);

  matrix_buf.swap();
  bounds_buf.swap();
  infos_buf.swap();
  meshlet_buf.swap();
  meshlet_instance_buf.swap();

  matrix_buf.current().trim_to_next_power_of_2(resource_len_);
  bounds_buf.current().trim_to_next_power_of_2(resource_len_);
  infos_buf.current().trim_to_next_power_of_2(resource_len_);
  meshlet_buf.current().trim_to_next_power_of_2(meshlet_len_);
  meshlet_instance_buf.current().trim_to_next_power_of_2(meshlet_instance_len_);
  attributes_buf.trim_to_next_power_of_2(attribute_len_);

  /* TODO: This means the reference is kept until further redraw or manager tear-down. Instead,
   * they should be released after each draw loop. But for now, mimics old DRW behavior. */
  for (gpu::Texture *texture : acquired_textures) {
    /* Decrease refcount and free if 0. */
    GPU_texture_free(texture);
  }

  acquired_textures.clear();
  deferred_textures_.clear();
  layer_attributes.clear();

/* For some reason, if this uninitialized data pattern was enabled (ie release asserts enabled),
 * The viewport just gives up rendering objects on ARM64 devices. Possibly Mesa GLOn12-related. */
#if !defined(NDEBUG) && !defined(_M_ARM64)
  /* Detect uninitialized data. */
  memset(matrix_buf.current().data(),
         0xF0,
         matrix_buf.current().size() * sizeof(*matrix_buf.current().data()));
  memset(bounds_buf.current().data(),
         0xF0,
         matrix_buf.current().size() * sizeof(*bounds_buf.current().data()));
  memset(infos_buf.current().data(),
         0xF0,
         matrix_buf.current().size() * sizeof(*infos_buf.current().data()));
  memset(meshlet_buf.current().data(),
         0xF0,
         meshlet_buf.current().size() * sizeof(*meshlet_buf.current().data()));
  memset(meshlet_instance_buf.current().data(),
         0xF0,
         meshlet_instance_buf.current().size() * sizeof(*meshlet_instance_buf.current().data()));
#endif
  resource_len_ = 0;
  attribute_len_ = 0;
  meshlet_len_ = 0;
  meshlet_count_max_ = 0;
  meshlet_instance_len_ = 0;
  meshlet_instance_map_.clear_and_keep_capacity();
  /* TODO(fclem): Resize buffers if too big, but with an hysteresis threshold. */

  this->object_active = object_active;

  /* Init the 0 resource. */
  resource_handle(float4x4::identity());
}

void Manager::sync_layer_attributes()
{
  /* Sort the attribute IDs - the shaders use binary search. */
  Vector<uint32_t> id_list;

  id_list.reserve(layer_attributes.size());

  for (uint32_t id : layer_attributes.keys()) {
    id_list.append(id);
  }

  std::ranges::sort(id_list);

  /* Look up the attributes. */
  int count = 0, size = layer_attributes_buf.end() - layer_attributes_buf.begin();

  for (uint32_t id : id_list) {
    if (layer_attributes_buf[count].sync(
            drw_get().scene, drw_get().view_layer, layer_attributes.lookup(id)))
    {
      /* Check if the buffer is full. */
      if (++count == size) {
        break;
      }
    }
  }

  layer_attributes_buf[0].buffer_length = count;
}

void Manager::load_deferred_textures()
{
  if (deferred_textures_.is_empty()) {
    return;
  }

  GPU_debug_group_begin("Texture Loading");

  /* Load files from disk in a multithreaded manner. Allow better parallelism. */
  threading::parallel_for(deferred_textures_.index_range(), 1, [&](const IndexRange range) {
    for (const int i : range) {
      DeferredTexture &deferred = *deferred_textures_[i];
      BKE_image_get_tile(deferred.image, 0);
      threading::isolate_task([&]() {
        ImBuf *imbuf = BKE_image_acquire_ibuf(deferred.image, deferred.image_user, nullptr);
        BKE_image_release_ibuf(deferred.image, imbuf, nullptr);
      });
    }
  });

  /* Avoid any leftover bind before GPU texture creation which could cause assert
   * about missing specialization constants. */
  GPU_shader_unbind();

  /* Upload to the GPU (create gpu::Texture). This part still requires a valid GPU context and
   * is not easily parallelized. */
  for (std::unique_ptr<DeferredTexture> &deferred : deferred_textures_) {
    const ImageGPUTextures textures = BKE_image_acquire_gpu_material_texture(
        deferred->image, deferred->image_user, deferred->use_tile_mapping, false);
    deferred->texture = textures.texture;
    deferred->tile_mapping = textures.tile_mapping;
    hold_texture(textures.texture);
    hold_texture(textures.tile_mapping);
  }

  GPU_debug_group_end();
}

void Manager::end_sync()
{
  GPU_debug_group_begin("Manager.end_sync");

  load_deferred_textures();

  sync_layer_attributes();

  matrix_buf.current().push_update();
  bounds_buf.current().push_update();
  infos_buf.current().push_update();
  meshlet_instance_buf.current().push_update();
  attributes_buf.push_update();
  layer_attributes_buf.push_update();
  /* Note the absence of #meshlet_buf: it is uploaded at submit time by
   * #Manager::meshlets_register_pass, just before the compute passes read it. */

  /* Useful for debugging the following resource finalize. But will trigger the drawing of the GPU
   * debug draw/print buffers for every frame. Not nice for performance. */
  // debug_bind();

  DRW_submission_start();

  /* Dispatch compute to finalize the resources on GPU. Save a bit of CPU time. */
  uint thread_groups = divide_ceil_u(resource_len_, DRW_FINALIZE_GROUP_SIZE);
  gpu::Shader *shader = DRW_shader_draw_resource_finalize_get();
  GPU_shader_bind(shader);
  GPU_shader_uniform_1i(shader, "resource_len", resource_len_);
  GPU_storagebuf_bind(matrix_buf.current(), GPU_shader_get_ssbo_binding(shader, "matrix_buf"));
  GPU_storagebuf_bind(bounds_buf.current(), GPU_shader_get_ssbo_binding(shader, "bounds_buf"));
  GPU_storagebuf_bind(infos_buf.current(), GPU_shader_get_ssbo_binding(shader, "infos_buf"));
  GPU_compute_dispatch(shader, thread_groups, 1, 1);
  GPU_memory_barrier(GPU_BARRIER_SHADER_STORAGE);

  DRW_submission_end();

  GPU_debug_group_end();
}

void Manager::debug_bind()
{
  gpu::StorageBuf *gpu_buf = DebugDraw::get().gpu_draw_buf_get();
  if (gpu_buf == nullptr) {
    return;
  }
  GPU_storagebuf_bind(gpu_buf, DRW_DEBUG_DRAW_SLOT);
#ifndef DISABLE_DEBUG_SHADER_PRINT_BARRIER
  /* Add a barrier to allow multiple shader writing to the same buffer. */
  GPU_memory_barrier(GPU_BARRIER_SHADER_STORAGE);
#endif
}

void Manager::resource_bind()
{
  GPU_storagebuf_bind(matrix_buf.current(), DRW_OBJ_MAT_SLOT);
  GPU_storagebuf_bind(infos_buf.current(), DRW_OBJ_INFOS_SLOT);
  GPU_storagebuf_bind(attributes_buf, DRW_OBJ_ATTR_SLOT);
  GPU_uniformbuf_bind(layer_attributes_buf, DRW_LAYER_ATTR_UBO_SLOT);
}

uint4 Manager::fingerprint_get()
{
  /* Covers new sync cycle, added resources and different #Manager. */
  return uint4(sync_counter_, resource_len_, meshlet_count_max_, meshlet_instance_len_);
}

ResourceHandleRange Manager::unique_handle_for_sculpt(const ObjectRef &ref)
{
  if (ref.sculpt_handle_.is_valid()) {
    return ref.sculpt_handle_;
  }
  const bke::pbvh::Tree &pbvh = *bke::object::pbvh_get(*ref.object);
  const Bounds<float3> bounds = bke::pbvh::bounds_get(pbvh);
  const float3 center = math::midpoint(bounds.min, bounds.max);
  const float3 half_extent = bounds.max - center;
  /* WORKAROUND: Instead of breaking const correctness everywhere, we only break it for this. */
  const_cast<ObjectRef &>(ref).sculpt_handle_ = resource_handle(
      ref, nullptr, &center, &half_extent);
  return ref.sculpt_handle_;
}

void Manager::compute_visibility(View &view)
{
  bool freeze_culling = (USER_DEVELOPER_TOOL_TEST(&U, use_viewport_debug) && drw_get().v3d &&
                         (drw_get().v3d->debug_flag & V3D_DEBUG_FREEZE_CULLING) != 0);

  BLI_assert_msg(view.manager_fingerprint_ != this->fingerprint_get(),
                 "Resources did not changed, no need to update");

  view.manager_fingerprint_ = this->fingerprint_get();

  /* Trim once per sync, like the manager's buffers. Within a sync the buffer only grows (see
   * #View::visibility_setup). */
  if (view.visibility_trimmed_sync_ != sync_counter_) {
    view.visibility_trim();
    view.visibility_trimmed_sync_ = sync_counter_;
  }

  view.bind();
  view.compute_visibility(bounds_buf.current(),
                          infos_buf.current(),
                          meshlet_buf.current(),
                          meshlet_instance_buf.current(),
                          meshlet_instance_len_,
                          freeze_culling);
}

void Manager::ensure_visibility(View &view)
{
  if (view.manager_fingerprint_ != this->fingerprint_get()) {
    compute_visibility(view);
  }
}

void Manager::generate_commands(PassMain &pass, View &view)
{
  if (pass.is_empty()) {
    return;
  }

  BLI_assert_msg((pass.manager_fingerprint_ != this->fingerprint_get()) ||
                     (pass.view_fingerprint_ != view.fingerprint_get()),
                 "Resources and view did not changed no need to update");
  /* Register the pass's (batch, resource) instances so every prototype maps to a registered
   * instance, and if that grew the instance list, recompute the visibility so the visibility
   * buffer covers it. */
  this->meshlets_register_pass(pass);
  if (view.manager_fingerprint_ != this->fingerprint_get()) {
    compute_visibility(view);
  }

  pass.manager_fingerprint_ = this->fingerprint_get();
  pass.view_fingerprint_ = view.fingerprint_get();

  this->meshlet_prototypes_expand(pass);
  pass.draw_commands_buf_.generate_commands(pass.headers_,
                                            pass.commands_,
                                            view.get_visibility_buffer(),
                                            view.visibility_word_per_draw(),
                                            view.view_len_,
                                            pass.use_custom_ids,
                                            meshlet_buf.current(),
                                            meshlet_instance_buf.current());
}

void Manager::generate_commands(PassSortable &pass, View &view)
{
  if (pass.is_empty()) {
    return;
  }

  pass.sort();
  generate_commands(static_cast<PassMain &>(pass), view);
}

void Manager::generate_commands(PassSimple &pass)
{
  if (pass.is_empty()) {
    return;
  }

  BLI_assert_msg(pass.manager_fingerprint_ != this->fingerprint_get(),
                 "Resources did not changed since last generate_command, no need to update");
  pass.manager_fingerprint_ = this->fingerprint_get();

  pass.draw_commands_buf_.generate_commands(pass.headers_, pass.commands_, pass.sub_passes_);
}

void Manager::warm_shader_specialization(PassMain &pass)
{
  if (pass.is_empty()) {
    return;
  }
  command::RecordingState state;
  pass.warm_shader_specialization(state);
}

void Manager::warm_shader_specialization(PassSimple &pass)
{
  if (pass.is_empty()) {
    return;
  }
  command::RecordingState state;
  pass.warm_shader_specialization(state);
}

void Manager::submit_only(PassMain &pass, View &view)
{
  if (pass.is_empty()) {
    return;
  }
  BLI_assert_msg(pass.manager_fingerprint_ != uint4(0),
                 "generate_command was not called on this pass");
#ifndef NDEBUG
  /* The pass's own instances must exist in this sync: begin_sync clears the instance map, so this
   * also catches a submit spanning a sync boundary. Another pass registering instances does not
   * invalidate this pass, whose prototypes gate on their own bits. */
  {
    command::DrawMultiBuf &buf = pass.draw_commands_buf_;
    for (const command::DrawPrototype &prototype : buf.recorded_prototypes_) {
      const command::DrawGroup &group = buf.group_buf_[prototype.group_id];
      if (group.desc.batch != nullptr) {
        BLI_assert_msg(
            meshlet_instance_map_.lookup_ptr(std::pair<const Batch *, uint>(
                group.desc.batch, ResourceID(prototype.res_id & 0x7FFFFFFFu).index())) != nullptr,
            "The pass's instances are not registered in this sync; "
            "call generate_commands first");
      }
    }
  }
#endif
  /* The function generate_commands needs to be called for each view this pass is going to be
   * submitted with. This is because the commands are stored inside the pass and not per view. */
  BLI_assert_msg(pass.view_fingerprint_ == view.fingerprint_get(),
                 "View have changed since last generate_commands or "
                 "submitting with a different view");

  debug_bind();

  command::RecordingState state;
  state.inverted_view = view.is_inverted();

  view.bind();
  pass.draw_commands_buf_.bind(state);

  resource_bind();

  pass.submit(state);

  state.cleanup();
}

void Manager::submit(PassMain &pass, View &view)
{
  if (pass.is_empty()) {
    return;
  }

  /* Generation registers the pass's instances and runs the view's visibility if the state
   * changed, so a pass generated for the current state submits as is. */
  if (pass.manager_fingerprint_ != this->fingerprint_get() ||
      pass.view_fingerprint_ != view.fingerprint_get())
  {
    generate_commands(pass, view);
  }

  this->submit_only(pass, view);
}

void Manager::submit(PassSortable &pass, View &view)
{
  if (pass.is_empty()) {
    return;
  }

  pass.sort();

  this->submit(static_cast<PassMain &>(pass), view);
}

void Manager::submit(PassSimple &pass, bool inverted_view)
{
  if (pass.is_empty()) {
    return;
  }

  meshlets_register_pass(pass);

  if (!pass.has_generated_commands()) {
    generate_commands(pass);
  }

  debug_bind();

  command::RecordingState state;
  state.inverted_view = inverted_view;

  pass.draw_commands_buf_.bind(state);

  resource_bind();

  pass.submit(state);

  state.cleanup();
}

void Manager::submit(PassSimple &pass, View &view)
{
  if (pass.is_empty()) {
    return;
  }

  debug_bind();

  view.bind();

  this->submit(pass, view.is_inverted());
}

Manager::SubmitDebugOutput Manager::submit_debug(PassSimple &pass, View &view)
{
  submit(pass, view);

  pass.draw_commands_buf_.resource_id_buf_.read();

  Manager::SubmitDebugOutput output;
  output.resource_id = {pass.draw_commands_buf_.resource_id_buf_.data(),
                        pass.draw_commands_buf_.resource_id_count_};
  /* There is no command or visibility data for PassSimple. */
  output.commands = {nullptr, 0};
  output.visibility = {static_cast<uint *>(view.get_visibility_buffer().data()), 0};
  return output;
}

Manager::SubmitDebugOutput Manager::submit_debug(PassMain &pass, View &view)
{
  submit(pass, view);

  GPU_memory_barrier(GPU_BARRIER_BUFFER_UPDATE);

  pass.draw_commands_buf_.resource_id_buf_.read();
  view.get_visibility_buffer().read();
  pass.draw_commands_buf_.command_buf_.read();
  Manager::SubmitDebugOutput output;
  output.resource_id = {pass.draw_commands_buf_.resource_id_buf_.data(),
                        pass.draw_commands_buf_.resource_id_entry_count_};
  output.visibility = {static_cast<uint *>(view.get_visibility_buffer().data()),
                       view.get_visibility_buffer().size()};
  output.commands = {pass.draw_commands_buf_.command_buf_.data(),
                     pass.draw_commands_buf_.command_slot_count_};
  return output;
}

Manager::DataDebugOutput Manager::data_debug()
{
  matrix_buf.current().read();
  bounds_buf.current().read();
  infos_buf.current().read();
  meshlet_buf.current().read();
  meshlet_instance_buf.current().read();

  Manager::DataDebugOutput output;
  output.matrices = {matrix_buf.current().data(), resource_len_};
  output.bounds = {bounds_buf.current().data(), resource_len_};
  output.infos = {infos_buf.current().data(), resource_len_};
  output.meshlets = {meshlet_buf.current().data(), meshlet_len_};
  output.meshlet_instances = {meshlet_instance_buf.current().data(), meshlet_instance_len_};
  return output;
}

MeshletID Manager::meshlet_register(Batch *batch, ResourceID resource_id)
{
  if (batch->meshlet_registered_sync_ != sync_counter_) {
    if (batch->batch_prim_ != GPU_PRIM_NONE) {
      /* Procedural draw-meshes are whole-batch instanced draws and get a synthetic whole-mesh
       * entry: resolving the GPU batch through the active context is fragile before the first
       * draw, and the geometry fields are never read (fallback commands use the group's range).
       * The non-zero vertex_count keeps the empty-meshlet rule from applying, and the full bounds
       * give object-level visibility from the first frame. */
      batch->whole_mesh_ = DrawMeshlet{.vertex_start = 0,
                                       .vertex_count = 1,
                                       .base_index = -1,
                                       .packed_bounds = DRW_MESHLET_BOUNDS_FULL};
    }
    else {
      batch->meshlet_resync();
    }
    batch->meshlet_registered_sync_ = sync_counter_;
    batch->meshlet_id_ = meshlet_len_;
    for (const DrawMeshlet &draw_meshlet : batch->meshlets()) {
      meshlet_buf.current().get_or_resize(meshlet_len_) = draw_meshlet;
      meshlet_len_++;
    }
    if (batch->meshlets_.is_empty() == false) {
      /* Split batch: append the whole-mesh entry last, and the fallback prototypes (custom range,
       * expanded draw) gate on that instance. */
      meshlet_buf.current().get_or_resize(meshlet_len_) = batch->whole_mesh_;
      meshlet_len_++;
    }
  }
  /* One #MeshletInstance per meshlet of this batch under this resource, plus the whole-mesh
   * instance last for split batches. */
  const uint meshlet_count = uint(batch->meshlets().size()) +
                             (batch->meshlets_.is_empty() ? 0u : 1u);
  MeshletID &first = meshlet_instance_map_.lookup_or_add(
      std::pair<const Batch *, uint>(batch, resource_id.index()), meshlet_instance_len_);
  if (first == meshlet_instance_len_) {
    for (uint j = 0; j < meshlet_count; j++) {
      meshlet_instance_buf.current().get_or_resize(meshlet_instance_len_) = MeshletInstance{
          batch->meshlet_id_ + j, resource_id.index()};
      meshlet_instance_len_++;
    }
    meshlet_count_max_ = max_uu(meshlet_count_max_, meshlet_count);
  }
  return first;
}

bool Manager::meshlets_register_commands(detail::PassBase<command::DrawCommandBuf> &pass_base)
{
  bool registered = false;
  for (const command::Header &header : pass_base.headers_) {
    if (header.type == command::Type::SubPass) {
      registered = this->meshlets_register_commands(
                       pass_base.sub_passes_[int64_t(header.index)]) ||
                   registered;
    }
    else if (header.type == command::Type::Draw) {
      const command::Draw &cmd = pass_base.commands_[int64_t(header.index)].draw;
      if (cmd.batch != nullptr) {
        this->meshlet_register(cmd.batch, cmd.res_id);
        registered = true;
      }
    }
  }
  return registered;
}

void Manager::meshlets_register_pass(PassSimple &pass)
{
  if (this->meshlets_register_commands(pass)) {
    meshlet_buf.current().push_update();
    meshlet_instance_buf.current().push_update();
  }
}

bool Manager::group_uses_meshlets(const command::DrawGroup &group)
{
  const Batch *batch = group.desc.batch;
  if (batch == nullptr || batch->batch_prim_ != GPU_PRIM_NONE) {
    return false;
  }
  const bool custom_range = (group.desc.vertex_len != 0) ||
                            (group.desc.vertex_first != 0 && group.desc.vertex_first != -1);
  return !custom_range;
}

/* Expand each recorded (group, resource) prototype into one per meshlet. Fallback groups
 * (custom range, procedural batch, expanded draw) keep one prototype on the batch's whole-mesh
 * instance, so every prototype gates on a #MeshletInstance bit. Rebuilt from the recorded list
 * on every call, which keeps repeated submits idempotent. */
void Manager::meshlet_prototypes_expand(PassMain &pass)
{
  command::DrawMultiBuf &buf = pass.draw_commands_buf_;
  const Vector<command::DrawPrototype> &recorded = buf.recorded_prototypes_;
  Map<uint, uint> group_totals;
  uint count = 0;
  for (const command::DrawPrototype &prototype : recorded) {
    const command::DrawGroup &group = buf.group_buf_[prototype.group_id];
    const Batch *batch = group.desc.batch;
    bool use_meshlets = false;
    if (batch != nullptr && group_uses_meshlets(group) &&
        (group.desc.expand_prim_type == GPU_PRIM_NONE) && (group.meshlet_count > 0))
    {
      use_meshlets = true;
    }

    const auto key = std::pair<const Batch *, uint>(
        batch, ResourceID(prototype.res_id & 0x7FFFFFFFu).index());
    const uint *first_ptr = batch != nullptr ? meshlet_instance_map_.lookup_ptr(key) : nullptr;
    BLI_assert_msg(batch == nullptr || first_ptr != nullptr,
                   "The pass's instances are not registered in this sync; generate_commands "
                   "registers them before expand");
    const uint first = (first_ptr != nullptr) ? *first_ptr : 0u;
    const bool split = (batch != nullptr) && (batch->meshlets_.is_empty() == false);
    const uint copies = use_meshlets ? group.meshlet_count : 1u;
    /* Fallback: the batch's whole-mesh instance, appended after its explicit meshlets when
     * split. */
    const uint fallback_instance = first + (split ? uint(batch->meshlets_.size()) : 0u);

    for (uint m = 0; m < copies; m++) {
      command::DrawPrototype &dst = buf.prototype_buf_.get_or_resize(count++);
      dst = prototype;
      dst.meshlet_instance_id = use_meshlets ? first + m : fallback_instance;
    }
    group_totals.lookup_or_add(prototype.group_id, 0) += copies;
  }
  buf.prototype_count_ = count;
  for (const auto &item : group_totals.items()) {
    buf.group_buf_[item.key].prototype_total = item.value;
  }
}

void Manager::meshlets_register_pass(PassMain &pass)
{
  command::DrawMultiBuf &buf = pass.draw_commands_buf_;
  bool registered = false;
  for (const command::DrawPrototype &prototype : buf.recorded_prototypes_) {
    command::DrawGroup &group = buf.group_buf_[prototype.group_id];
    if (group.desc.batch == nullptr) {
      continue;
    }
    Batch *mesh = group.desc.batch;
    meshlet_register(mesh, prototype.res_id);
    /* The manager's meshlet and instance buffers may have grown (procedural batches register
     * their whole-mesh instance too), and re-upload them so the GPU passes read the new data. */
    registered = true;
    /* Fallback groups (custom vertex range, procedural batch, expanded draw) keep the
     * whole-batch range, and their prototypes gate on the batch's whole-mesh instance. */
    if (group_uses_meshlets(group)) {
      /* Note the group's meshlet count persists across syncs in #group_buf_, so this guard
       * assumes it never shrinks to zero and rebuilds (Batch wrappers are stable per cache
       * entry). If that ever changes, compare against the batch's count instead. */
      if (group.meshlet_count == 0) {
        /* All instances of the group share the batch, so the group's meshlet list is the
         * batch's (whole-mesh instance excluded): one meshlet slot per (facing, meshlet), with
         * every visible instance of the group compacted into the slot's single instanced draw. */
        group.meshlet_offset = mesh->meshlet_id_;
        group.meshlet_count = uint(mesh->meshlets().size());
      }
    }
  }
  if (registered) {
    /* The group's meshlet list was rewritten on the CPU, and re-upload so the GPU #command_gen
     * reads the updated values instead of the stale whole-batch fallback. */
    pass.draw_commands_buf_.group_buf_.push_update();
    meshlet_buf.current().push_update();
    meshlet_instance_buf.current().push_update();
  }
}

}  // namespace blender::draw
