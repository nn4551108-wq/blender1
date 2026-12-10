/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_relief_ops.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

/* -------------------------------------------------------------------- */
/** \name Properties
 * \{ */

void ed_sheet_relief_props_define(wmOperatorType *ot, const int profile, const bool pillow)
{
  static const EnumPropertyItem profile_items[] = {
      {CU_RELIEF_ROUND, "ROUND", 0, "Round", "An arc of a circle, level where it reaches the width"},
      {CU_RELIEF_CHAMFER, "CHAMFER", 0, "Chamfer", "A straight slope over the width"},
      {CU_RELIEF_FADE,
       "FADE",
       0,
       "Fade",
       "Level at both ends of the width, so it meets the face around it tangent"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_float_distance(ot->srna,
                         "rise",
                         pillow ? 0.1f : 0.05f,
                         -1.0e4f,
                         1.0e4f,
                         "Rise",
                         pillow ? "Pillow section: how much higher the middle is than the walls; "
                                  "negative sinks it" :
                                  "How high the face rises; negative goes into the body",
                         -10.0f,
                         10.0f);
  RNA_def_float_distance(ot->srna,
                         "width",
                         0.0f,
                         0.0f,
                         1.0e4f,
                         "Width",
                         pillow ? "Pillow section: how far in from the outline the rise takes; "
                                  "zero is as far as the outline reaches" :
                                  "How far in from the outline the rise takes; zero is as far as "
                                  "the outline reaches (an image fades over a quarter of that)",
                         0.0f,
                         10.0f);
  RNA_def_enum(ot->srna,
               "profile",
               profile_items,
               profile,
               "Profile",
               pillow ? "Pillow section: the shape across the width" : "The shape across the width");
  PropertyRNA *prop = RNA_def_string_file_path(
      ot->srna,
      "image",
      nullptr,
      FILE_MAX,
      "Image",
      pillow ? "Pillow section: a grayscale image the height comes from instead of the outline; "
               "black is Base, white Base + Rise" :
               "A grayscale image the height comes from instead of the outline; black is Base, "
               "white Base + Rise, faded out to the outline over the width");
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  RNA_def_float(ot->srna,
                "blur",
                0.0f,
                0.0f,
                1000.0f,
                "Blur",
                "Blur of the image in pixels before it is read",
                0.0f,
                20.0f);
  RNA_def_float_distance(
      ot->srna, "base", 0.0f, -1.0e4f, 1.0e4f, "Base", "Height where the image is black", -10.0f, 10.0f);
  RNA_def_boolean(ot->srna, "invert", false, "Invert", "White is low and black is high");
}

void ed_sheet_relief_props_read(wmOperator *op, SheetReliefParams &r)
{
  r.rise = RNA_float_get(op->ptr, "rise");
  r.width = RNA_float_get(op->ptr, "width");
  r.profile = RNA_enum_get(op->ptr, "profile");
  RNA_string_get(op->ptr, "image", r.image);
  r.source = (r.image[0] != '\0') ? CU_RELIEF_SOURCE_IMAGE : CU_RELIEF_SOURCE_OUTLINE;
  r.blur = RNA_float_get(op->ptr, "blur");
  r.base = RNA_float_get(op->ptr, "base");
  r.invert = RNA_boolean_get(op->ptr, "invert");
  STRNCPY(r.image_base, BKE_main_blendfile_path_from_global());
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Face references for the sketch side
 * \{ */

void ed_sheet_ref_face_make(Object *ob, const int face_id, CurveHistRef &r_ref)
{
  sheet_ref_make(id_cast<Curve *>(ob->data), face_id, CU_SHEET_TAG_FACE, r_ref);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Raise Face
 * \{ */

void ed_sheet_relief_report_store(bContext *C, const SheetReliefReport &report)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr) {
    return;
  }
  IDProperty *props = IDP_ID_system_properties_ensure(&scene->id);
  if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sheet_relief_last")) {
    IDP_FreeFromGroup(props, old);
  }
  const double values[5] = {double(report.height),
                            double(report.width),
                            double(report.rows_u),
                            double(report.rows_v),
                            double(report.image_step)};
  IDP_AddToGroup(props, bke::idprop::create("sheet_relief_last", Span<double>(values, 5)).release());
}

/** The words of a report on a raise. */
static void relief_report(wmOperator *op, const SheetReliefReport &report, const char *what)
{
  if (report.image_step > 0.0f && report.image_step > 1.0e-4f * std::max(report.height, 1.0e-30f))
  {
    BKE_reportf(op->reports,
                RPT_INFO,
                "%s: up to %.4g, %dx%d rows; the image steps by %.3g (8 bit), a 16 bit image is "
                "smooth",
                what,
                report.height,
                report.rows_u,
                report.rows_v,
                report.image_step);
    return;
  }
  BKE_reportf(op->reports,
              RPT_INFO,
              "%s: up to %.4g over a width of %.4g, %dx%d rows",
              what,
              report.height,
              report.width,
              report.rows_u,
              report.rows_v);
}

static wmOperatorStatus sheet_relief_raise_exec(bContext *C, wmOperator *op)
{
  Object *ob = CTX_data_active_object(C);
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr ||
      BLI_listbase_is_empty(&id_cast<Curve *>(ob->data)->sheet_faces))
  {
    BKE_report(op->reports, RPT_ERROR, "Select a sheet body");
    return OPERATOR_CANCELLED;
  }
  int face_id = RNA_int_get(op->ptr, "face_id");
  if (face_id == 0) {
    face_id = sheet_flow_selected_face(ob);
  }
  if (face_id == 0) {
    BKE_report(op->reports, RPT_ERROR, "Pick one face to raise");
    return OPERATOR_CANCELLED;
  }
  SheetReliefParams params;
  ed_sheet_relief_props_read(op, params);
  CurveHistRef face_ref;
  sheet_ref_make(id_cast<Curve *>(ob->data), face_id, CU_SHEET_TAG_FACE, face_ref);
  const char *msg = "Raise failed";
  SheetReliefReport report;
  if (ed_sheet_relief_raise(ob, face_id, params, &msg, &report) < 0) {
    BKE_report(op->reports, RPT_ERROR, msg);
    return OPERATOR_CANCELLED;
  }
  if (!ed_curve_history_replaying() &&
      !BLI_listbase_is_empty(&id_cast<Curve *>(ob->data)->hist_steps))
  {
    ed_curve_history_append_sheet_pillow(C, ob, &face_ref, params);
  }
  sheet_tag(C, ob);
  ed_sheet_relief_report_store(C, report);
  relief_report(op, report, "Raised the face");
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_relief_raise_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  Object *ob = CTX_data_active_object(C);
  ARegion *region = CTX_wm_region(C);
  if (ob != nullptr && ob->type == OB_SURF && region != nullptr && CTX_wm_view3d(C) != nullptr &&
      !RNA_struct_property_is_set(op->ptr, "face_id") && sheet_flow_selected_face(ob) == 0)
  {
    float orig[3], dir[3];
    const float mval[2] = {float(event->mval[0]), float(event->mval[1])};
    ED_view3d_win_to_ray(region, mval, orig, dir);
    SheetFaceHit hit;
    if (ed_sheet_ray_face(ob, orig, dir, &hit)) {
      RNA_int_set(op->ptr, "face_id", hit.face_id);
    }
  }
  return sheet_relief_raise_exec(C, op);
}

void SURFACE_OT_sheet_relief_raise(wmOperatorType *ot)
{
  ot->name = "Raise Face Relief";
  ot->idname = "SURFACE_OT_sheet_relief_raise";
  ot->description =
      "Raise a face of the active body along its normal by a height that is zero on its outline: "
      "a pillow from the distance to the outline, or a grayscale image faded out to it. The edges "
      "and the faces around stay; no Boolean";
  ot->exec = sheet_relief_raise_exec;
  ot->invoke = sheet_relief_raise_invoke;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  PropertyRNA *prop = RNA_def_int(ot->srna,
                                  "face_id",
                                  0,
                                  0,
                                  INT_MAX,
                                  "Face",
                                  "Face to raise; 0 takes the selected face, or the one under the "
                                  "mouse",
                                  0,
                                  INT_MAX);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  ed_sheet_relief_props_define(ot, CU_RELIEF_ROUND, false);
}

wmOperatorStatus ed_sheet_pillow_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *ob = step->out_surf;
  const CurveHistRef *ref = step->refs.first();
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr || ref == nullptr) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: the body to raise is gone", step->step_id);
    return OPERATOR_CANCELLED;
  }
  sheet_op::Body body = sheet_op::body_of(ob);
  const sheet_op::Result r = sheet_op::pillow(
      body, *ref, ed_curve_history_relief_read(step), sheet_op::replay_context(*step));
  if (!r.ok) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  sheet_tag(C, ob);
  return OPERATOR_FINISHED;
}

/** \} */
