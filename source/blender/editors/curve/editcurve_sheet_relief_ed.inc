/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_relief.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

/* -------------------------------------------------------------------- */
/** \name Units
 * \{ */

/**
 * The length of a unit of `scene` (Scene > Units), or 0 when it has no unit system: what an
 * operation reads off the scene for its lengths in millimetres (#sheet_op::Context::unit_scale).
 */
static float relief_unit_scale(const Scene *scene)
{
  if (scene == nullptr || scene->unit.system == USER_UNIT_NONE ||
      !(scene->unit.scale_length > 0.0f))
  {
    return 0.0f;
  }
  return scene->unit.scale_length;
}

/** The pattern and the body it goes on: the active object is the body, the pattern is the other
 * selected sheet. */
static bool sheet_flow_objects(bContext *C, Object **r_pattern, Object **r_target)
{
  *r_target = CTX_data_active_object(C);
  *r_pattern = nullptr;
  CTX_DATA_BEGIN (C, Object *, ob, selected_objects) {
    if (ob != *r_target && ob->type == OB_SURF) {
      *r_pattern = ob;
    }
  }
  CTX_DATA_END;
  return *r_target != nullptr && (*r_target)->type == OB_SURF && *r_pattern != nullptr;
}

/** The one selected face of `ob`, or 0. */
static int sheet_flow_selected_face(Object *ob)
{
  int found = 0;
  for (const CurveSheetFace &face : id_cast<Curve *>(ob->data)->sheet_faces) {
    if (face.flag & CU_SHEET_FACE_SELECT) {
      if (found != 0) {
        return 0;
      }
      found = face.face_id;
    }
  }
  return found;
}

static ReliefFlowParams sheet_flow_params(wmOperator *op)
{
  ReliefFlowParams params;
  params.face_id = RNA_int_get(op->ptr, "face_id");
  RNA_float_get_array(op->ptr, "anchor", params.anchor);
  params.angle = RNA_float_get(op->ptr, "angle");
  params.scale = RNA_float_get(op->ptr, "scale");
  params.height = RNA_float_get(op->ptr, "height");
  params.center = RNA_enum_get(op->ptr, "center");
  params.overlap = RNA_float_get(op->ptr, "overlap");
  return params;
}

static wmOperatorStatus sheet_flow_exec(bContext *C, wmOperator *op)
{
  Object *pattern, *target;
  if (!sheet_flow_objects(C, &pattern, &target)) {
    BKE_report(op->reports, RPT_ERROR, "Select the pattern, then the body it goes on (active)");
    return OPERATOR_CANCELLED;
  }
  ReliefFlowParams params = sheet_flow_params(op);
  if (params.face_id == 0) {
    params.face_id = sheet_flow_selected_face(target);
    if (params.face_id == 0) {
      BKE_report(op->reports, RPT_ERROR, "Pick one face of the body to put the pattern on");
      return OPERATOR_CANCELLED;
    }
  }
  /* The face is named before the pattern changes: replay finds it again by what it came from. */
  CurveHistRef face_ref;
  sheet_ref_make(id_cast<Curve *>(target->data), params.face_id, CU_SHEET_TAG_FACE, face_ref);
  const bool had_history = !BLI_listbase_is_empty(&id_cast<Curve *>(pattern->data)->hist_steps);
  const char *msg = "Flow failed";
  float stretch = 0.0f;
  if (sheet_flow_apply(
          relief_unit_scale(CTX_data_scene(C)), pattern, target, params, &msg, &stretch) < 0)
  {
    BKE_report(op->reports, RPT_ERROR, msg);
    return OPERATOR_CANCELLED;
  }
  bool recorded = false;
  if (!ed_curve_history_replaying() && had_history) {
    recorded = ed_curve_history_append_sheet_flow(C,
                                                  pattern,
                                                  target,
                                                  &face_ref,
                                                  params.anchor,
                                                  params.angle,
                                                  params.scale,
                                                  params.height,
                                                  params.center,
                                                  params.overlap);
  }
  sheet_tag(C, pattern);
  BKE_reportf(op->reports,
              RPT_INFO,
              "Flowed the pattern onto face %d, lengths stretched up to %.1f%%%s",
              params.face_id,
              100.0f * stretch,
              (recorded || ed_curve_history_replaying()) ?
                  "" :
                  "; the pattern has no history, so it will not follow the face");
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_flow_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  Object *pattern, *target;
  ARegion *region = CTX_wm_region(C);
  if (sheet_flow_objects(C, &pattern, &target) && region != nullptr &&
      CTX_wm_view3d(C) != nullptr && !RNA_struct_property_is_set(op->ptr, "face_id"))
  {
    /* The face under the mouse, and the place on it, when the mouse is over the body. */
    float orig[3], dir[3];
    const float mval[2] = {float(event->mval[0]), float(event->mval[1])};
    ED_view3d_win_to_ray(region, mval, orig, dir);
    SheetFaceHit hit;
    if (ed_sheet_ray_face(target, orig, dir, &hit)) {
      RNA_int_set(op->ptr, "face_id", hit.face_id);
      if (!RNA_struct_property_is_set(op->ptr, "anchor")) {
        RNA_float_set_array(op->ptr, "anchor", hit.uv);
      }
    }
  }
  return sheet_flow_exec(C, op);
}

void SURFACE_OT_sheet_flow(wmOperatorType *ot)
{
  ot->name = "Flow Along Face";
  ot->idname = "SURFACE_OT_sheet_flow";
  ot->description =
      "Carry a pattern drawn flat (X, Y on its plane, Z its height) onto a face of the active "
      "body: X and Y by arc length along the face from the anchor, Z along its normal";
  ot->exec = sheet_flow_exec;
  ot->invoke = sheet_flow_invoke;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  PropertyRNA *prop = RNA_def_int(ot->srna,
                                  "face_id",
                                  0,
                                  0,
                                  INT_MAX,
                                  "Face",
                                  "Face of the active body; 0 takes its selected face, or the one "
                                  "under the mouse",
                                  0,
                                  INT_MAX);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_float_vector(ot->srna,
                              "anchor",
                              2,
                              nullptr,
                              -1.0f,
                              1.0f,
                              "Anchor",
                              "Where the middle of the pattern goes, in the face's normalized "
                              "parameters; negative takes the middle of the face",
                              -1.0f,
                              1.0f);
  /* RNA keeps the pointer. */
  static const float anchor_default[2] = {-1.0f, -1.0f};
  RNA_def_property_float_array_default(prop, anchor_default);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  RNA_def_float_rotation(ot->srna,
                         "angle",
                         0,
                         nullptr,
                         -2.0f * float(M_PI),
                         2.0f * float(M_PI),
                         "Angle",
                         "Turn of the pattern on the face",
                         -float(M_PI),
                         float(M_PI));
  RNA_def_float(
      ot->srna, "scale", 1.0f, 1.0e-3f, 1.0e3f, "Scale", "Size of the pattern", 0.1f, 10.0f);
  RNA_def_float(ot->srna,
                "height",
                0.0f,
                0.0f,
                1.0e3f,
                "Height Scale",
                "The heights of the pattern scaled on their own; zero scales them with Scale",
                0.0f,
                10.0f);
  static const EnumPropertyItem center_items[] = {
      {0, "BOUNDS", 0, "Bounds", "The middle of the pattern's bounds goes on the anchor"},
      {1, "ORIGIN", 0, "Origin", "The origin of the pattern's object goes on the anchor"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna,
               "center",
               center_items,
               0,
               "Center",
               "Which point of the pattern goes on the anchor");
  RNA_def_float_distance(ot->srna,
                         "overlap",
                         0.0f,
                         0.0f,
                         1.0e4f,
                         "Overlap",
                         "How far the side of the pattern on the face goes into the body, so a "
                         "Relief Layer joins or cuts it; zero picks 0.02 mm, or three sheet "
                         "tolerances of the body when that is more",
                         0.0f,
                         1.0f);
}

wmOperatorStatus ed_sheet_flow_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *pattern = step->out_surf;
  const CurveHistInput *in = step->inputs.first();
  Object *target = (in != nullptr) ? in->ob : nullptr;
  const CurveHistRef *ref = step->refs.first();
  if (pattern == nullptr || target == nullptr || target->type != OB_SURF ||
      target->data == nullptr || ref == nullptr)
  {
    BKE_reportf(op->reports,
                RPT_WARNING,
                "Step %d: the body the pattern flowed onto is gone",
                step->step_id);
    return OPERATOR_CANCELLED;
  }
  if (pattern->type != OB_SURF || pattern->data == nullptr) {
    BKE_reportf(op->reports,
                RPT_WARNING,
                "Step %d: Flow needs a pattern body and another body to put it on",
                step->step_id);
    return OPERATOR_CANCELLED;
  }
  sheet_op::Context ctx = sheet_op::replay_context(*step);
  ctx.unit_scale = relief_unit_scale(CTX_data_scene(C));
  sheet_op::Body body = sheet_op::body_of(pattern);
  const sheet_op::Result r = sheet_op::flow(
      body, sheet_op::tool_of(target), *ref, sheet_op::flow_params_from_step(*step), ctx);
  if (!r.ok) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}

/** The overlap a wrap step pushes its pattern into the cylinder by; an older step kept a larger
 * one, the sag of its chords and more, elsewhere. */

/**
 * Push a sheet already wrapped onto the cylinder of `radius` into it by `overlap`, radially, as
 * #ReliefPush pushes the heights before a wrap. \return 1 when it moved, 0 when the sheet neither
 * stands on the cylinder nor hangs below it, -1 with `r_msg`.
 */
static int sheet_wrap_push(
    Object *ob, const Curve *host, const float radius, const float overlap, const char **r_msg)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float fit_tol = relief_fit_tol(cu, host);
  double lo = 1.0e30, hi = -1.0e30;
  for (const CurveSheetCurve &curve : cu->sheet_curves) {
    for (int i = 0; curve.co != nullptr && i < curve.co_num; i++) {
      const double rad = double(
          math::length(float2(curve.co[size_t(i) * 3], curve.co[size_t(i) * 3 + 1])));
      lo = std::min(lo, rad - double(radius));
      hi = std::max(hi, rad - double(radius));
    }
  }
  if (!(lo < hi)) {
    *r_msg = "The layer has no edges to measure";
    return -1;
  }
  ReliefPush push;
  /* Measured on faces fitted as close as twice the fit tolerance. */
  const double eps = 4.0 * double(fit_tol);
  push.set(fabs(lo) <= eps ? 0.0 : lo, fabs(hi) <= eps ? 0.0 : hi, double(overlap));
  if (push.mode == 0) {
    return 0;
  }
  const Map<int, CurveSheetCarrier> was = relief_carriers_of(cu);
  const SheetLocalResult result = relief_map_body(
      ob,
      [&](const float3 &co, const bool /*check*/, float3 &r_co, const char **r_why) {
        const double rad = double(math::length(float2(co.x, co.y)));
        if (rad < 1.0e-9) {
          *r_why = "The layer reaches the axis of the cylinder";
          return false;
        }
        const double s = (double(radius) + push.at(rad - double(radius))) / rad;
        r_co = float3(float(co.x * s), float(co.y * s), co.z);
        return true;
      },
      [&](Curve *cu_now) {
        for (CurveSheetCarrier &carrier : cu_now->sheet_carriers) {
          const CurveSheetCarrier *old = was.lookup_ptr(carrier.carrier_id);
          if (old == nullptr) {
            continue;
          }
          const float3 axis = math::normalize(d3f(old->axis));
          const float3 origin = d3f(old->origin);
          if (old->kind == CU_SHEET_CARRIER_CYLINDER && fabsf(axis.z) >= 1.0f - 1.0e-6f &&
              math::length(float2(origin.x, origin.y)) < 1.0e-5f)
          {
            const float rad = float(double(radius) + push.at(old->radius - double(radius)));
            carrier_set_cylinder(cu_now, &carrier, origin, axis, rad, 0);
          }
          else if (old->kind == CU_SHEET_CARRIER_PLANE) {
            /* Planes across the axis and through it go to themselves. */
            const float3 n = math::normalize(d3f(old->normal));
            if (fabsf(n.z) >= 1.0f - 1.0e-6f ||
                (fabsf(n.z) <= 1.0e-6f && fabsf(math::dot(n, origin)) <= 1.0e-5f))
            {
              carrier_set_plane(cu_now, &carrier, origin, n, 0);
            }
          }
        }
      },
      "wrap-push",
      fit_tol);
  if (!result.ok()) {
    *r_msg = result.why;
    return -1;
  }
  return 1;
}

static wmOperatorStatus sheet_wrap_exec(bContext *C, wmOperator *op)
{
  Object *ob = CTX_data_active_object(C);
  const float radius = RNA_float_get(op->ptr, "radius");
  const char *msg = "Wrap failed";
  if (sheet_wrap_apply(ob, radius, 0.0f, &msg) < 0) {
    BKE_report(op->reports, RPT_ERROR, msg);
    return OPERATOR_CANCELLED;
  }
  if (!ed_curve_history_replaying()) {
    ed_curve_history_append_sheet_wrap(C, ob, radius);
  }
  sheet_tag(C, ob);
  BKE_report(op->reports, RPT_INFO, msg);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_wrap(wmOperatorType *ot)
{
  ot->name = "Wrap on Cylinder";
  ot->idname = "SURFACE_OT_sheet_wrap";
  ot->description =
      "Bend a planar sheet onto a cylinder. X becomes arc length, Z the thickness above the "
      "cylinder, Y the axis";
  ot->exec = sheet_wrap_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float_distance(ot->srna,
                         "radius",
                         2.0f,
                         1.0e-4f,
                         1.0e6f,
                         "Radius",
                         "Cylinder the sheet's base lands on",
                         0.01f,
                         100.0f);
}

wmOperatorStatus ed_sheet_wrap_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  const float radius = ed_curve_history_radius(
      CTX_data_main(C), step, float(CTX_data_scene(C)->r.cfra));
  Object *ob = step->out_surf;
  sheet_op::Result r;
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr || radius < 1.0e-4f) {
    r.why = "Wrap needs a sheet body and a cylinder radius";
  }
  else {
    sheet_op::Body body = sheet_op::body_of(ob);
    r = sheet_op::wrap(body, radius, sheet_op::wrap_overlap_from_step(*step), sheet_op::replay_context(*step));
  }
  if (!r.ok) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Relief layer
 * \{ */

static wmOperatorStatus sheet_relief_layer_exec(bContext *C, wmOperator *op)
{
  Object *host = CTX_data_active_object(C);
  Object *tool = nullptr;
  CTX_DATA_BEGIN (C, Object *, ob, selected_objects) {
    if (ob != host && ob->type == OB_SURF) {
      tool = ob;
    }
  }
  CTX_DATA_END;
  if (host == nullptr || host->type != OB_SURF || tool == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Select the layer and the sheet it joins");
    return OPERATOR_CANCELLED;
  }
  const int mode = RNA_enum_get(op->ptr, "mode");
  /* A solid keeps the higher of two layers where they join, the lower where they overlap. */
  const int op_type = (mode == 1) ? 1 : (mode == 3) ? 2 : 0;
  /* A wrapped layer lies on the cylinder and only touches the body. Push it in so the Boolean
   * meets a real overlap, and keep the overlap on the wrap: its replay pushes it again. A
   * flowed layer was pushed in by the flow. */
  Curve *pattern = id_cast<Curve *>(tool->data);
  for (CurveHistStep &step : listbase_typed<CurveHistStep>(pattern->hist_steps)) {
    if (step.type != CU_HIST_SHEET_WRAP || sheet_op::wrap_overlap_from_step(step) > 0.0f) {
      continue;
    }
    const Curve *host_cu = id_cast<const Curve *>(host->data);
    const float overlap = relief_overlap_of(relief_unit_scale(CTX_data_scene(C)), host_cu);
    const float radius = ed_curve_history_radius(
        CTX_data_main(C), &step, float(CTX_data_scene(C)->r.cfra));
    const char *why = "The layer could not be pushed into the cylinder";
    const int pushed = sheet_wrap_push(tool, host_cu, radius, overlap, &why);
    if (pushed < 0) {
      BKE_report(op->reports, RPT_ERROR, why);
      return OPERATOR_CANCELLED;
    }
    if (pushed > 0) {
      step.param_depth = overlap;
    }
    break;
  }
  const char *msg = "The layer did not combine";
  if (ed_sheet_boolean_tool(host, tool, op_type, &msg) < 0) {
    BKE_report(op->reports, RPT_ERROR, msg);
    return OPERATOR_CANCELLED;
  }
  Object *tools[] = {tool};
  sheet_history_record_boolean(C, host, Span<Object *>(tools, 1), op_type, nullptr, false);
  BKE_report(op->reports,
             RPT_INFO,
             mode == 1 ? "Cut the layer" :
             mode == 3 ? "Kept the lower of the two" :
                         "Added the layer");
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_relief_layer(wmOperatorType *ot)
{
  ot->name = "Relief Layer";
  ot->idname = "SURFACE_OT_sheet_relief_layer";
  ot->description =
      "Combine a second relief with the active sheet: add it, cut it, keep the higher of the two "
      "(their join) or the lower (their overlap)";
  ot->exec = sheet_relief_layer_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  static const EnumPropertyItem items[] = {
      {0, "ADD", 0, "Add", "Join the layer onto the sheet"},
      {1, "CUT", 0, "Cut", "Cut the layer out of the sheet"},
      {2, "HIGH", 0, "Higher", "Keep whichever of the two stands higher: their join"},
      {3, "LOW", 0, "Lower", "Keep whichever of the two stands lower: their overlap"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "mode", items, 0, "Mode", "How the second layer combines");
}

/** \} */
