/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_tpms.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

wmOperatorStatus ed_sheet_tpms_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  const CurveHistInput *input = step->inputs.first();
  Object *ob = step->out_surf;
  if (input == nullptr || input->ob == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Missing TPMS control archive; previous result retained");
    return OPERATOR_CANCELLED;
  }
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "A surface output and a control archive mesh are required");
    return OPERATOR_CANCELLED;
  }
  sheet_op::Body body = sheet_op::body_of(ob);
  const sheet_op::Result r = sheet_op::tpms(body,
                                            input->ob,
                                            step->param_radius,
                                            step->param_depth > 0.5f,
                                            sheet_op::replay_context(*step));
  sheet_tag(C, ob);
  if (!r.ok) {
    BKE_report(op->reports, RPT_ERROR, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus tpms_patch_network_import_exec(bContext *C, wmOperator *op)
{
  Object *ob = CTX_data_active_object(C);
  const std::string name = RNA_string_get(op->ptr, "controls_object_name");
  Object *controls = id_cast<Object *>(
      BKE_libblock_find_name(CTX_data_main(C), ID_OB, name.c_str()));
  const float tolerance = RNA_float_get(op->ptr, "tolerance");
  const bool solid = RNA_boolean_get(op->ptr, "require_solid");
  if (RNA_boolean_get(op->ptr, "replace_base")) {
    Curve *cu = id_cast<Curve *>(ob->data);
    CurveHistStep *base = nullptr;
    for (CurveHistStep &candidate : cu->hist_steps) {
      if (candidate.type == CU_HIST_TPMS_RECONSTRUCT) {
        base = &candidate;
        break;
      }
    }
    if (base == nullptr || base->inputs.is_empty()) {
      BKE_report(op->reports, RPT_ERROR, "Missing reconstruction base history");
      return OPERATOR_CANCELLED;
    }
    Curve *before = sheet_snapshot(ob);
    CurveHistInput *input = base->inputs.first();
    Object *old_controls = input->ob;
    const float old_radius = base->param_radius, old_depth = base->param_depth;
    Vector<int> flags;
    for (const CurveHistStep &step : cu->hist_steps) {
      flags.append(step.flag);
    }
    input->ob = controls;
    base->param_radius = tolerance;
    base->param_depth = solid ? 1.0f : 0.0f;
    base->flag |= CU_HIST_RERUN;
    const wmOperatorStatus status = ed_curve_history_replay_owner(C, op, ob);
    if (status != OPERATOR_FINISHED) {
      sheet_restore(ob, before);
      ed_curve_history_cache_invalidate(ob);
      input->ob = old_controls;
      base->param_radius = old_radius;
      base->param_depth = old_depth;
      int i = 0;
      for (CurveHistStep &step : cu->hist_steps) {
        step.flag = flags[i++];
      }
      base->flag |= CU_HIST_RERUN;
      BKE_report(op->reports, RPT_ERROR, "Downstream history failed; previous body retained");
    }
    BKE_id_free(nullptr, before);
    sheet_tag(C, ob);
    return status;
  }
  const int step = ed_curve_history_step_id_now(C);
  const char *error = "TPMS import failed";
  const bool built = tpms_patch_network_build(ob, controls, tolerance, solid, step, &error);
  sheet_tag(C, ob);
  if (!built) {
    BKE_report(op->reports, RPT_ERROR, error);
    return OPERATOR_CANCELLED;
  }
  ed_curve_history_append_sheet_jewel(C,
                                      ob,
                                      CU_HIST_TPMS_RECONSTRUCT,
                                      6,
                                      tolerance,
                                      solid ? 1.0f : 0.0f,
                                      0.0f,
                                      0,
                                      controls,
                                      "TPMS NURBS");
  return OPERATOR_FINISHED;
}

static bool tpms_patch_network_poll(bContext *C)
{
  const Object *ob = CTX_data_active_object(C);
  return CTX_data_mode_enum(C) == CTX_MODE_OBJECT && ob != nullptr && ob->type == OB_SURF &&
         ob->data != nullptr && !ID_IS_LINKED(ob) && !ID_IS_LINKED(ob->data);
}

void SURFACE_OT_tpms_patch_network_import(wmOperatorType *ot)
{
  ot->name = "Import TPMS NURBS Patch Network";
  ot->idname = "SURFACE_OT_tpms_patch_network_import";
  ot->description =
      "Build a validated native body using explicit chart adjacency and shared pcurves";
  ot->poll = tpms_patch_network_poll;
  ot->exec = tpms_patch_network_import_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_string(
      ot->srna, "controls_object_name", nullptr, MAX_ID_NAME - 2, "Control Archive", "");
  RNA_def_float(ot->srna, "tolerance", 1e-5f, 1e-7f, 1.0f, "Sewing Tolerance", "", 1e-7f, .01f);
  RNA_def_boolean(ot->srna, "require_solid", false, "Require Solid", "Reject unpaired coedges");
  RNA_def_boolean(ot->srna,
                  "replace_base",
                  false,
                  "Replace Base",
                  "Replay this body's downstream history atomically");
}

/** Publish a worker-validated body without recomputing its mass/trim integrals on the UI thread.
 */
static wmOperatorStatus tpms_patch_network_publish_exec(bContext *C, wmOperator *op)
{
  Object *staged = CTX_data_active_object(C);
  const std::string destination = RNA_string_get(op->ptr, "destination_object_name");
  Object *target = destination.empty() ? staged :
                                         id_cast<Object *>(BKE_libblock_find_name(
                                             CTX_data_main(C), ID_OB, destination.c_str()));
  if (target == nullptr || target->type != OB_SURF || target->data == nullptr ||
      ID_IS_LINKED(target) || ID_IS_LINKED(target->data))
  {
    BKE_report(op->reports, RPT_ERROR, "Invalid reconstruction destination");
    return OPERATOR_CANCELLED;
  }
  Curve *incoming = id_cast<Curve *>(staged->data);
  Curve *previous = id_cast<Curve *>(target->data);
  if (!ed_sheet_is_body(staged) || incoming->hist_steps.is_empty() ||
      incoming->hist_steps.first()->type != CU_HIST_TPMS_RECONSTRUCT ||
      incoming->sheet_flag & (CU_SHEET_OPEN_LOOP | CU_SHEET_MISORIENTED))
  {
    BKE_report(op->reports, RPT_ERROR, "The staged reconstruction is not a validated body");
    return OPERATOR_CANCELLED;
  }
  if (target != staged) {
    /* Inputs of downstream steps point at the existing modeling tools, not the
     * private copies loaded by the worker. The base keeps its new archive. */
    for (CurveHistStep &step : incoming->hist_steps) {
      if (step.type == CU_HIST_TPMS_RECONSTRUCT) {
        continue;
      }
      CurveHistStep *old = nullptr;
      for (CurveHistStep &candidate : previous->hist_steps) {
        if (candidate.step_id == step.step_id && candidate.type == step.type) {
          old = &candidate;
          break;
        }
      }
      if (old == nullptr || BLI_listbase_count(&old->inputs) != BLI_listbase_count(&step.inputs)) {
        BKE_report(op->reports, RPT_ERROR, "Downstream history changed during reconstruction");
        return OPERATOR_CANCELLED;
      }
    }
    for (CurveHistStep &step : incoming->hist_steps) {
      if (step.type == CU_HIST_TPMS_RECONSTRUCT) {
        continue;
      }
      for (CurveHistStep &old : previous->hist_steps) {
        if (old.step_id != step.step_id) {
          continue;
        }
        int index = 0;
        for (CurveHistInput &input : step.inputs) {
          const CurveHistInput *old_input = static_cast<const CurveHistInput *>(
              BLI_findlink(&old.inputs, index++));
          input.ob = old_input->ob == target ? staged : old_input->ob;
        }
      }
    }
  }
  else {
    Map<int, int> ids;
    int next = ed_curve_history_step_id_now(C);
    for (CurveHistStep &step : incoming->hist_steps) {
      ids.add(step.step_id, next);
      step.step_id = next++;
    }
    for (CurveSheetTag &tag : incoming->sheet_tags) {
      tag.step_id = ids.lookup_default(tag.step_id, tag.step_id);
    }
    for (CurveHistStep &step : incoming->hist_steps) {
      for (CurveHistRef &ref : step.refs) {
        for (int &id : ref.step_id) {
          id = ids.lookup_default(id, id);
        }
      }
    }
  }
  if (target != staged) {
    BKE_curve_sheet_swap(previous, incoming);
    std::swap(previous->hist_steps, incoming->hist_steps);
  }
  for (CurveHistStep &step : previous->hist_steps) {
    if (step.out_surf == staged) {
      step.out_surf = target;
    }
    for (CurveHistInput &input : step.inputs) {
      if (input.ob == staged) {
        input.ob = target;
      }
    }
  }
  for (CurveSharedEdge &edge : previous->shared_edges) {
    if (edge.ob_a == staged) {
      edge.ob_a = target;
    }
    if (edge.ob_b == staged) {
      edge.ob_b = target;
    }
  }
  sheet_delta_begin(previous);
  ed_curve_history_cache_invalidate(target);
  sheet_tag(C, target);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_tpms_patch_network_publish(wmOperatorType *ot)
{
  ot->name = "Publish TPMS Patch Network";
  ot->idname = "SURFACE_OT_tpms_patch_network_publish";
  ot->description = "Publish an isolated worker's completed body and remap its native history";
  ot->poll = tpms_patch_network_poll;
  ot->exec = tpms_patch_network_publish_exec;
  ot->flag = OPTYPE_INTERNAL | OPTYPE_UNDO;
  RNA_def_string(ot->srna, "destination_object_name", nullptr, MAX_ID_NAME - 2, "Destination", "");
}
