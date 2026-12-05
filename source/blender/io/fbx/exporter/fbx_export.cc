/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#include "fbx_export.hh"

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

#include "fbx_export_anim.hh"
#include "fbx_export_scene.hh"
#include "fbx_export_skin.hh"
#include "fbx_export_transform.hh"
#include "fbx_export_texture.hh"

#include "MEM_guardedalloc.h"

#include "BKE_blender_version.h"
#include "BKE_context.hh"
#include "BKE_lib_id.hh"
#include "BKE_report.hh"
#include "BKE_scene.hh"
#include "BLI_math_vector.hh"
#include "BLI_path_utils.hh"
#include "BLI_task_c.hh"
#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_collection_types.h"
#include "DNA_modifier_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "ED_object.hh"
#include "IO_path_util.hh"
#include "IO_subdiv_disabler.hh"

#include <fmt/format.h>
#define UFBXW_FMTLIB_IMPLEMENTATION
#include "ufbxw_fmtlib.h"

namespace blender::io::fbx {

bool build_export_depsgraph(Main *bmain, Depsgraph *depsgraph, const FBXExportParams &params)
{
  if (params.collection[0]) {
    Collection *collection = reinterpret_cast<Collection *>(
        BKE_libblock_find_name(bmain, ID_GR, params.collection));
    if (!collection) {
      BKE_reportf(params.reports,
                  RPT_ERROR,
                  "FBX Export: Unable to find collection '%s'",
                  params.collection);
      return false;
    }
    DEG_graph_build_from_collection(depsgraph, collection);
  }
  else if (params.visible_objects_only) {
    DEG_graph_build_from_view_layer(depsgraph);
  }
  else {
    DEG_graph_build_for_all_objects(depsgraph);
  }
  return true;
}

struct ObjectModeRestore {
  bContext *context;
  eObjectMode mode;

  explicit ObjectModeRestore(bContext *context)
      : context(context),
        mode(CTX_data_active_object(context) ? CTX_data_active_object(context)->mode :
                                               OB_MODE_OBJECT)
  {
  }
  ~ObjectModeRestore()
  {
    if (this->mode != OB_MODE_OBJECT) {
      ed::object::mode_set(this->context, this->mode);
    }
  }
};

/* FBX coordinate axis for a unit axis vector. */
static ufbxw_coordinate_axis fbx_coordinate_axis(const float3 &axis)
{
  const int index = math::dominant_axis(axis);
  return ufbxw_coordinate_axis(index * 2 + (axis[index] < 0.0f ? 1 : 0));
}

/* ------------------------------------------------------------- */
/* ufbx_write threading: similar to their upstream `extra/ufbxw_cpp_threads.h`,
 * except using our own task pool. */

struct UfbxwThreadSync {
  struct Slot {
    std::mutex mutex;
    std::condition_variable cv;
  };
  static constexpr int slot_bits = 4;
  Slot slots[1 << slot_bits];

  Slot &slot_for(const uint32_t *ptr)
  {
    const uint64_t hash = uint64_t(uintptr_t(ptr)) * 0x9E3779B97F4A7C15ull;
    return this->slots[hash >> (64 - slot_bits)];
  }
};

static void *ufbxw_sync_init(void * /*user*/)
{
  return MEM_new<UfbxwThreadSync>(__func__);
}

static void ufbxw_sync_wait(void * /*user*/, void *ctx, uint32_t *p_value, uint32_t ref_value)
{
  UfbxwThreadSync::Slot &slot = static_cast<UfbxwThreadSync *>(ctx)->slot_for(p_value);
  std::unique_lock lock(slot.mutex);
  while (std::atomic_ref(*p_value).load(std::memory_order_acquire) == ref_value) {
    slot.cv.wait(lock);
  }
}

static void ufbxw_sync_notify(void * /*user*/,
                              void *ctx,
                              uint32_t *p_value,
                              uint32_t /*wake_count*/)
{
  UfbxwThreadSync::Slot &slot = static_cast<UfbxwThreadSync *>(ctx)->slot_for(p_value);
  /* Taking the mutex makes sure that any waiter that saw the old value is already waiting on
   * the condition variable, so the notification below is not lost. Other addresses can
   * share the slot, so wake all waiters; they re-check their values. */
  {
    std::lock_guard lock(slot.mutex);
  }
  slot.cv.notify_all();
}

static void ufbxw_sync_free(void * /*user*/, void *ctx)
{
  MEM_delete(static_cast<UfbxwThreadSync *>(ctx));
}

static void ufbxw_pool_task_run(TaskPool *__restrict pool, void * /*taskdata*/)
{
  const ufbxw_thread_pool_context ctx = ufbxw_thread_pool_context(
      uintptr_t(BLI_task_pool_user_data(pool)));
  /* Hint to reuse the same ufbx_write thread context (e.g. deflate state) on the same thread. */
  const uint32_t thread_hint = uint32_t(std::hash<std::thread::id>()(std::this_thread::get_id()));
  ufbxw_thread_pool_try_run_tasks(ctx, thread_hint, 1);
}

static bool ufbxw_pool_init(void * /*user*/, ufbxw_thread_pool_context ctx, size_t /*num_threads*/)
{
  TaskPool *pool = BLI_task_pool_create(reinterpret_cast<void *>(uintptr_t(ctx)),
                                        TASK_PRIORITY_HIGH);
  ufbxw_thread_pool_set_user_ptr(ctx, pool);
  return pool != nullptr;
}

static void ufbxw_pool_run(void * /*user*/, ufbxw_thread_pool_context ctx, uint32_t count)
{
  TaskPool *pool = static_cast<TaskPool *>(ufbxw_thread_pool_get_user_ptr(ctx));
  for (uint32_t i = 0; i < count; i++) {
    BLI_task_pool_push(pool, ufbxw_pool_task_run, nullptr, false, nullptr);
  }
}

static void ufbxw_pool_free(void * /*user*/, ufbxw_thread_pool_context ctx)
{
  TaskPool *pool = static_cast<TaskPool *>(ufbxw_thread_pool_get_user_ptr(ctx));
  BLI_task_pool_work_and_wait(pool);
  BLI_task_pool_free(pool);
}

static void setup_ufbxw_threading(ufbxw_save_opts &opts)
{
  opts.thread_sync.init_fn = ufbxw_sync_init;
  opts.thread_sync.wait_fn = ufbxw_sync_wait;
  opts.thread_sync.notify_fn = ufbxw_sync_notify;
  opts.thread_sync.free_fn = ufbxw_sync_free;
  opts.thread_pool.init_fn = ufbxw_pool_init;
  opts.thread_pool.run_fn = ufbxw_pool_run;
  opts.thread_pool.free_fn = ufbxw_pool_free;
  /* Smaller than default cutoff for when arrays are compressed on worker threads. */
  opts.threaded_min_deflate_bytes = 16;
}

void exporter_main(bContext *C, const FBXExportParams &params)
{
  if (!export_axes_valid(params)) {
    BKE_report(params.reports, RPT_ERROR, "FBX Export: Forward and Up axes must be different");
    return;
  }
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  using DepsgraphPtr = std::unique_ptr<Depsgraph, decltype(&DEG_graph_free)>;
  DepsgraphPtr depsgraph(
      DEG_graph_new(bmain, scene, CTX_data_view_layer(C), params.evaluation_mode), DEG_graph_free);
  if (!build_export_depsgraph(bmain, depsgraph.get(), params)) {
    return;
  }
  ObjectModeRestore restore(C);
  if (!ed::object::mode_set(C, OB_MODE_OBJECT)) {
    if (restore.mode & OB_MODE_EDIT) {
      BKE_report(params.reports, RPT_ERROR, "FBX Export: Could not leave Edit Mode");
      return;
    }
    BKE_report(params.reports, RPT_WARNING, "FBX Export: Could not leave the current object mode");
  }
  /* Export the subdivision cage, with the modifier written as subdivision surface info. */
  std::optional<io::SubdivModifierDisabler> subdiv_disabler;
  if (params.export_subdivision && params.apply_modifiers) {
    subdiv_disabler.emplace(depsgraph.get());
    subdiv_disabler->disable_modifiers();
  }
  BKE_scene_graph_update_tagged(depsgraph.get(), bmain);

  FbxExportContext ctx(bmain, depsgraph.get(), params);
  if (!ctx.fbx) {
    BKE_report(params.reports, RPT_ERROR, "FBX Export: Could not allocate the FBX scene");
    return;
  }
  /* Blender's right (+X), up (+Z) and front (-Y) axes, in exported space. */
  ufbxw_scene_set_coordinate_axes(ctx.fbx,
                                  {fbx_coordinate_axis(ctx.axis_rotation.x_axis()),
                                   fbx_coordinate_axis(ctx.axis_rotation.z_axis()),
                                   fbx_coordinate_axis(-ctx.axis_rotation.y_axis())});
  /* FBX expresses units in centimeters. */
  ufbxw_scene_set_unit_scale_factor(ctx.fbx, 100.0 * ctx.meters_per_unit);

  FbxHierarchyIterator iterator(ctx);
  iterator.collect();
  find_skin_armatures(ctx);
  create_export_nodes(ctx);
  export_transforms(ctx);
  export_object_data(ctx);
  if (params.export_animation) {
    if (!export_animation(ctx, iterator)) {
      export_bones_static_pose(ctx);
    }
  }

  ufbxw_save_info info = {};
  /* Only store the filename, not absolute path (the latter might disclose user name etc.). */
  info.document_url = ufbxw_str(BLI_path_basename(params.filepath));
  info.application_name = ufbxw_str("Blender (FBX IO)");
  info.application_vendor = ufbxw_str("Blender Foundation");
  info.application_version = ufbxw_str(BKE_blender_version_string_compact());
  ufbxw_set_save_info(ctx.fbx, &info);

  ufbxw_prepare_scene(ctx.fbx, nullptr);
  ufbxw_validate_scene(ctx.fbx);

  ufbxw_save_opts opts = {};
  opts.format = params.ascii_format ? UFBXW_SAVE_FORMAT_ASCII : UFBXW_SAVE_FORMAT_BINARY;

  const std::string creator = fmt::format("Blender (ufbx_write) - {}.{}.{} - {}",
                                          ufbxw_version_major(UFBXW_VERSION),
                                          ufbxw_version_minor(UFBXW_VERSION),
                                          ufbxw_version_patch(UFBXW_VERSION),
                                          BKE_blender_version_string_compact());
  opts.enable_override_creator = true;
  opts.override_creator = ufbxw_str(creator.c_str());
  opts.debug_comments = false;
  opts.compression_level = 4;
  opts.ascii_float_format = UFBXW_ASCII_FLOAT_FORMAT_ROUND_TRIP;
  ufbxw_fmtlib_setup(&opts.ascii_formatter);
  setup_ufbxw_threading(opts);
  ufbxw_error error = {};
  if (ufbxw_get_error(ctx.fbx, &error) ||
      !ufbxw_save_file(ctx.fbx, params.filepath, &opts, &error))
  {
    BKE_reportf(params.reports, RPT_ERROR, "FBX Export: %s", error.description);
    return;
  }
  if (params.texture_mode == eFBXTextureMode::Copy) {
    write_texture_copies(ctx);
  }
}

}  // namespace blender::io::fbx
