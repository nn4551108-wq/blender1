/* SPDX-FileCopyrightText: 2001-2002 NaN Holding BV. All rights reserved.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */
#include <chrono>
#include <thread>

#include "BLI_bounds.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_threads.hh"
#include "BLI_vector.hh"

#include "DNA_action_types.h"
#include "DNA_object_types.h"

#include "BLT_translation.hh"

#include "BKE_anim_visualization.h"
#include "BKE_report.hh"
#include "BKE_scene.hh"

#include "BLO_read_write.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"
#include "DEG_depsgraph_query.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "MEM_guardedalloc.h"

namespace blender::bke {

namespace animviz {

struct TargetData {
  EvaluationTarget target;
  EvalCallback eval;
  UpdateCallback update;
  FinishCallback finish;

  TargetData(const EvaluationTarget &target,
             EvalCallback eval,
             UpdateCallback update,
             FinishCallback finish)
      : target(target), eval(eval), update(update), finish(finish)
  {
  }
};

/* Data visible to the worker thread. */
struct WorkerData {
  /* Can be set from the main thread to tell the evaluating thread to start over.
   * Is used because we cannot just stop the depsgraph evaluation. */
  std::atomic<bool> restart;
  /* The frame of the scene at the last registration. Is used to compute the dirty frames in a
   * reasonable order. */
  std::atomic<int> current_frame;

  TicketMutex *data_mutex;
  /* The depsgraph to evaluate in the background. All copy on eval nodes have to be
   * evaluated before it is sent to the thread. */
  Depsgraph *dg = nullptr;
  Vector<TargetData> target_data;
  /* All frames on which animation data was changed. The range around those frames will be
   * evaluated. */
  VectorSet<int> dirty_frames;

  WorkerData()
  {
    data_mutex = BLI_ticket_mutex_alloc();
  }

  ~WorkerData()
  {
    BLI_ticket_mutex_free(data_mutex);
  }

  void lock()
  {
    BLI_ticket_mutex_lock(data_mutex);
  }
  void unlock()
  {
    BLI_ticket_mutex_unlock(data_mutex);
  }

  int find_target_index(const EvaluationTarget &target) const
  {
    for (const int i : this->target_data.index_range()) {
      if (this->target_data[i].target == target) {
        return i;
      }
    }
    return -1;
  }
};

struct BGEvalJobData {
  /* Has to stay first. */
  WorkerData worker_data;
  /* All targets currently evaluating. */
  Set<EvaluationTarget> active_targets;
};

/* Evaluate all dirty frames and a range around them for which the `eval` callback returns true. */
static bool evaluate_dirty_frames(WorkerData *eval_data, wmJobWorkerStatus *worker_status)
{
  eval_data->lock();
  /* Making a copy for threadsafe access. */
  VectorSet<int> dirty_frames = eval_data->dirty_frames;
  eval_data->unlock();

  /* At least 2 frames need to return a result different from the currently buffered values. This
   * is because FCURVE_SMOOTH can affect the interpolation beyond a key, but on said key it will
   * be on the exact value of the key. */
  constexpr int stable_result_threshold = 2;

  const int cfra = eval_data->current_frame.load(std::memory_order_acquire);
  while (!dirty_frames.is_empty() && !worker_status->stop) {
    Vector<int> dirty_frames_in_range;

    /* Start with the dirty frame closest to the current scene frame. */
    int center_frame = dirty_frames[0];
    for (const int frame : dirty_frames) {
      if (abs(frame - cfra) < abs(center_frame - cfra)) {
        center_frame = frame;
      }
    }
    dirty_frames_in_range.append(center_frame);

    eval_data->lock();
    /* Always evaluate center frame. */
    DEG_evaluate_on_framechange(eval_data->dg, center_frame);
    for (TargetData &target_data : eval_data->target_data) {
      const EvaluationTarget &target = target_data.target;
      target_data.eval(eval_data->dg, target, center_frame);
    }
    eval_data->unlock();

    Bounds<int> evaluated_range = {center_frame, center_frame};

    bool stable_result = false;
    int stable_result_counter_left = 0;
    int stable_result_counter_right = 0;
    while ((stable_result_counter_left < stable_result_threshold ||
            stable_result_counter_right < stable_result_threshold) &&
           !worker_status->stop)
    {
      int frame;
      const bool range_favors_left = abs(evaluated_range.min - center_frame) <
                                     abs(evaluated_range.max - center_frame);
      const bool is_stable_left = stable_result_counter_left >= stable_result_threshold;
      const bool update_left = range_favors_left && !is_stable_left;
      int *stable_result_counter;
      if (update_left) {
        stable_result_counter = &stable_result_counter_left;
        frame = evaluated_range.min - 1;
        evaluated_range.min -= 1;
      }
      else {
        stable_result_counter = &stable_result_counter_right;
        frame = evaluated_range.max + 1;
        evaluated_range.max += 1;
      }

      if (dirty_frames.contains(frame)) {
        /* Happens if the modifications overlap in their affected range. */
        dirty_frames_in_range.append(frame);
      }

      if (worker_status->stop) {
        return true;
      }

      stable_result = true;
      eval_data->lock();
      DEG_graph_relations_update(eval_data->dg);
      DEG_evaluate_on_framechange(eval_data->dg, frame);
      for (TargetData &target_data : eval_data->target_data) {
        const EvaluationTarget &target = target_data.target;
        const bool modified_data = target_data.eval(eval_data->dg, target, frame);
        if (modified_data) {
          stable_result = false;
        }
      }
      eval_data->unlock();

      if (stable_result) {
        (*stable_result_counter)++;
      }
      else {
        *stable_result_counter = 0;
      }
      worker_status->do_update = true;
      if (eval_data->restart.load(std::memory_order_acquire)) {
        return false;
      }

      /* TODO remove before flight. */
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    /* Only remove dirty frames when their full range was evaluated. */
    for (const int frame : dirty_frames_in_range) {
      dirty_frames.remove(frame);
    }
  }
  BLI_assert(dirty_frames.is_empty());
  eval_data->lock();
  eval_data->dirty_frames.clear();
  eval_data->unlock();

  return true;
}

static void run_job(void *job_data, wmJobWorkerStatus *worker_status)
{
  WorkerData *eval_data = static_cast<WorkerData *>(job_data);
  bool completed = false;
  while (!completed && !worker_status->stop) {
    eval_data->restart.store(false, std::memory_order_release);
    completed = evaluate_dirty_frames(eval_data, worker_status);
  }
}

static Depsgraph *build_worker_depsgraph(Main &bmain,
                                         Scene &scene,
                                         ViewLayer &view_layer,
                                         const Set<EvaluationTarget> &targets)
{
  Vector<ID *> ids;
  ids.reserve(targets.size());
  for (const EvaluationTarget &target : targets) {
    ids.append(target.id);
  }
  Depsgraph *dg = DEG_graph_new(&bmain, &scene, &view_layer, DAG_EVAL_VIEWPORT);
  DEG_graph_build_from_ids(dg, ids);
  /* Evaluate once on the main thread so the copy on eval nodes have run. */
  DEG_evaluate_from_main(dg);
  /* Don't allow reading main from the worker thread. */
  DEG_set_allow_read_from_main(dg, false);
  return dg;
}

static void update_job(void *job_data)
{
  WorkerData *eval_data = static_cast<WorkerData *>(job_data);
  for (TargetData &target_data : eval_data->target_data) {
    target_data.update(target_data.target);
  }
}

static void finish_job(void *job_data)
{
  WorkerData *eval_data = static_cast<WorkerData *>(job_data);
  for (TargetData &target_data : eval_data->target_data) {
    target_data.finish(target_data.target);
  }
}

static void free_job_data(void *job_data)
{
  BGEvalJobData *eval_data = static_cast<BGEvalJobData *>(job_data);
  DEG_graph_free(eval_data->worker_data.dg);
  MEM_delete(eval_data);
}

constexpr const char *job_name = "Async Evaluate Frame Range";

void background_eval_register(Main &bmain,
                              wmWindowManager &wm,
                              wmWindow &window,
                              Scene &scene,
                              ViewLayer &view_layer,
                              const Span<EvaluationTarget> targets,
                              EvalCallback eval_cb,
                              UpdateCallback update_cb,
                              FinishCallback free_cb)
{
  if (targets.size() == 0) {
    return;
  }

  wmJob *wm_job = WM_jobs_get(
      &wm, &window, &scene, job_name, eWM_JobFlag(0), WM_JOB_TYPE_MOTION_PATH_EVAL);

  /* Explicitly passing in a dirty frame lets us compute the depsgraph from an
   * arbitrary frame, not just the scene frame. This could be useful when modifying data in the
   * Graph Editor. */
  const int dirty_frame = BKE_scene_frame_get(&scene);
  const int current_frame = BKE_scene_frame_get(&scene);
  if (WM_jobs_is_running(wm_job)) {
    BGEvalJobData *eval_data = static_cast<BGEvalJobData *>(WM_jobs_customdata_get(wm_job));

    for (const EvaluationTarget &target : targets) {
      if (eval_data->active_targets.contains(target)) {
        eval_data->worker_data.lock();
        const int target_index = eval_data->worker_data.find_target_index(target);
        BLI_assert(target_index != -1);
        eval_data->worker_data.dirty_frames.add(dirty_frame);
        eval_data->worker_data.current_frame.store(current_frame, std::memory_order_release);
        DEG_set_allow_read_from_main(eval_data->worker_data.dg, true);
        DEG_evaluate_from_main(eval_data->worker_data.dg);
        DEG_set_allow_read_from_main(eval_data->worker_data.dg, false);
        eval_data->worker_data.restart.store(true, std::memory_order_release);
        eval_data->worker_data.unlock();
        continue;
      }

      eval_data->worker_data.lock();

      /* Add the target to the target list. */
      eval_data->active_targets.add(target);
      DEG_graph_free(eval_data->worker_data.dg);
      eval_data->worker_data.dg = build_worker_depsgraph(
          bmain, scene, view_layer, eval_data->active_targets);
      eval_data->worker_data.target_data.append({target, eval_cb, update_cb, free_cb});
      eval_data->worker_data.dirty_frames.add(dirty_frame);
      eval_data->worker_data.current_frame.store(current_frame, std::memory_order_release);

      eval_data->worker_data.restart.store(true, std::memory_order_release);
      eval_data->worker_data.unlock();
    }

    return;
  }

  BGEvalJobData *eval_data = MEM_new<BGEvalJobData>(__func__);
  eval_data->active_targets.add_multiple(targets);
  for (const EvaluationTarget &target : targets) {
    eval_data->worker_data.target_data.append({target, eval_cb, update_cb, free_cb});
  }
  eval_data->worker_data.dg = build_worker_depsgraph(
      bmain, scene, view_layer, eval_data->active_targets);
  eval_data->worker_data.dirty_frames.add(dirty_frame);
  eval_data->worker_data.current_frame.store(current_frame, std::memory_order_release);

  WM_jobs_customdata_set(wm_job, eval_data, free_job_data);
  WM_jobs_callbacks(wm_job, run_job, nullptr, update_job, finish_job);
  WM_jobs_start(&wm, wm_job);
}

void background_eval_deregister(wmWindowManager &wm,
                                wmWindow &window,
                                Scene &scene,
                                const EvaluationTarget &target)
{
  wmJob *wm_job = WM_jobs_get(
      &wm, &window, &scene, job_name, eWM_JobFlag(0), WM_JOB_TYPE_MOTION_PATH_EVAL);

  if (!WM_jobs_is_running(wm_job)) {
    /* No job to deregister from. */
    return;
  }

  BGEvalJobData *eval_data = static_cast<BGEvalJobData *>(WM_jobs_customdata_get(wm_job));
  if (!eval_data->active_targets.contains(target)) {
    /* Given target not registered. */
    return;
  }
  eval_data->active_targets.remove(target);

  if (eval_data->active_targets.size() > 0) {
    eval_data->worker_data.lock();
    const int target_index = eval_data->worker_data.find_target_index(target);
    BLI_assert(target_index != -1);
    eval_data->worker_data.target_data.remove_and_reorder(target_index);
    Main *bmain = DEG_get_bmain(eval_data->worker_data.dg);
    ViewLayer *view_layer = DEG_get_input_view_layer(eval_data->worker_data.dg);
    DEG_graph_free(eval_data->worker_data.dg);
    eval_data->worker_data.dg = build_worker_depsgraph(
        *bmain, scene, *view_layer, eval_data->active_targets);
    /* No need to restart the job since no data was added to the worker that would need
     * evaluation. */
    eval_data->worker_data.unlock();
  }
  else {
    WM_jobs_kill_type(&wm, &scene, WM_JOB_TYPE_MOTION_PATH_EVAL);
  }
}

/* ******************************************************************** */
/* Animation Visualization */

void settings_init(bAnimVizSettings *avs)
{
  if (avs == nullptr) {
    return;
  }

  /* Path settings. */
  avs->path_bc = avs->path_ac = 10;

  avs->path_sf = 1;   /* XXX: Take from scene instead? */
  avs->path_ef = 250; /* XXX: Take from scene instead? */

  avs->path_viewflag = MOTIONPATH_VIEW_KFRAS | MOTIONPATH_VIEW_KFNOS;

  avs->path_step = 1;

  avs->path_bakeflag |= MOTIONPATH_BAKE_HEADS;
}

}  // namespace animviz

}  // namespace blender::bke
