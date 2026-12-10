/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edobj
 *
 * Create an analytic solid and append shell, draft, hole, and pattern features.
 * Each operator stores the feature on the ID; the depsgraph rebuilds the
 * display tessellation.
 */

#include "DNA_object_types.h"
#include "DNA_solid_types.h"

#include "BLI_math_constants.hh"

#include "BKE_context.hh"
#include "BKE_solid.hh"

#include "DEG_depsgraph.hh"

#include "ED_object.hh"
#include "ED_screen.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "object_intern.hh"

namespace blender::ed::object {

static const EnumPropertyItem solid_primitive_items[] = {
    {ANALYTIC_SOLID_PLANE, "PLANE", 0, "Plane", "Exact planar rectangle"},
    {ANALYTIC_SOLID_CYLINDER, "CYLINDER", 0, "Cylinder", "Exact cylinder"},
    {ANALYTIC_SOLID_SPHERE, "SPHERE", 0, "Sphere", "Exact sphere"},
    {ANALYTIC_SOLID_TORUS, "TORUS", 0, "Torus", "Exact torus"},
    {0, nullptr, 0, nullptr, nullptr},
};

static bool solid_feature_poll(bContext *C)
{
  if (!ED_operator_objectmode(C)) {
    return false;
  }
  Object *ob = CTX_data_active_object(C);
  if (ob == nullptr || ob->type != OB_ANALYTIC || ob->data == nullptr) {
    return false;
  }
  if (ID_IS_LINKED(ob->data) || ID_IS_OVERRIDE_LIBRARY(ob->data)) {
    return false;
  }
  return true;
}

static void solid_tag_rebuild(bContext *C, Object *ob, AnalyticSolid *solid)
{
  DEG_id_tag_update(&solid->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&ob->id, ID_RECALC_GEOMETRY);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, ob);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, solid);
}

static wmOperatorStatus solid_primitive_add_exec(bContext *C, wmOperator *op)
{
  ushort local_view_bits;
  float loc[3], rot[3];
  add_generic_get_opts(C, op, 'Z', loc, rot, nullptr, nullptr, &local_view_bits, nullptr);

  const int primitive = RNA_enum_get(op->ptr, "primitive");
  const char *name = "Solid";
  switch (primitive) {
    case ANALYTIC_SOLID_PLANE:
      name = "Plane";
      break;
    case ANALYTIC_SOLID_CYLINDER:
      name = "Cylinder";
      break;
    case ANALYTIC_SOLID_SPHERE:
      name = "Sphere";
      break;
    case ANALYTIC_SOLID_TORUS:
      name = "Torus";
      break;
  }

  Object *ob = add_type(C, OB_ANALYTIC, name, loc, rot, false, local_view_bits);
  AnalyticSolid *solid = id_cast<AnalyticSolid *>(ob->data);
  solid->primitive = primitive;
  solid->radius = RNA_float_get(op->ptr, "radius");
  solid->radius_minor = RNA_float_get(op->ptr, "radius_minor");
  solid->height = RNA_float_get(op->ptr, "height");
  solid->width = RNA_float_get(op->ptr, "width");
  solid->depth = RNA_float_get(op->ptr, "depth");
  solid_tag_rebuild(C, ob, solid);
  return OPERATOR_FINISHED;
}

void OBJECT_OT_solid_primitive_add(wmOperatorType *ot)
{
  ot->name = "Add Analytic Solid";
  ot->description = "Add an exact plane, cylinder, sphere, or torus solid";
  ot->idname = "OBJECT_OT_solid_primitive_add";

  ot->exec = solid_primitive_add_exec;
  ot->poll = ED_operator_objectmode;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  RNA_def_enum(ot->srna,
               "primitive",
               solid_primitive_items,
               ANALYTIC_SOLID_CYLINDER,
               "Primitive",
               "Exact analytic type stored on the solid");
  RNA_def_float(ot->srna,
                "radius",
                1.0f,
                0.0f,
                1000.0f,
                "Radius",
                "Cylinder, sphere, or torus major radius",
                0.0f,
                10.0f);
  RNA_def_float(ot->srna,
                "radius_minor",
                0.25f,
                0.0f,
                1000.0f,
                "Minor Radius",
                "Torus tube radius",
                0.0f,
                10.0f);
  RNA_def_float(ot->srna,
                "height",
                2.0f,
                0.0f,
                1000.0f,
                "Height",
                "Cylinder height",
                0.0f,
                10.0f);
  RNA_def_float(ot->srna,
                "width",
                2.0f,
                0.0f,
                1000.0f,
                "Width",
                "Plane width",
                0.0f,
                10.0f);
  RNA_def_float(ot->srna,
                "depth",
                2.0f,
                0.0f,
                1000.0f,
                "Depth",
                "Plane depth",
                0.0f,
                10.0f);
  add_generic_props(ot, false);
}

static wmOperatorStatus solid_shell_exec(bContext *C, wmOperator *op)
{
  Object *ob = CTX_data_active_object(C);
  AnalyticSolid *solid = id_cast<AnalyticSolid *>(ob->data);
  AnalyticFeature *feature = BKE_solid_feature_add(solid, ANALYTIC_FEATURE_SHELL);
  feature->thickness = RNA_float_get(op->ptr, "thickness");
  solid_tag_rebuild(C, ob, solid);
  return OPERATOR_FINISHED;
}

void OBJECT_OT_solid_shell(wmOperatorType *ot)
{
  ot->name = "Solid Shell";
  ot->description = "Store a shell thickness on the analytic solid and rebuild its display";
  ot->idname = "OBJECT_OT_solid_shell";

  ot->exec = solid_shell_exec;
  ot->poll = solid_feature_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  RNA_def_float(ot->srna,
                "thickness",
                0.2f,
                0.0f,
                100.0f,
                "Thickness",
                "Wall thickness of the shell",
                0.0f,
                10.0f);
}

static wmOperatorStatus solid_draft_exec(bContext *C, wmOperator *op)
{
  Object *ob = CTX_data_active_object(C);
  AnalyticSolid *solid = id_cast<AnalyticSolid *>(ob->data);
  AnalyticFeature *feature = BKE_solid_feature_add(solid, ANALYTIC_FEATURE_DRAFT);
  feature->angle = RNA_float_get(op->ptr, "angle");
  solid_tag_rebuild(C, ob, solid);
  return OPERATOR_FINISHED;
}

void OBJECT_OT_solid_draft(wmOperatorType *ot)
{
  PropertyRNA *prop;

  ot->name = "Solid Draft";
  ot->description = "Store a draft angle on the analytic solid and rebuild its display";
  ot->idname = "OBJECT_OT_solid_draft";

  ot->exec = solid_draft_exec;
  ot->poll = solid_feature_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  prop = RNA_def_float(ot->srna,
                       "angle",
                       DEG2RADF(10.0f),
                       DEG2RADF(-89.0f),
                       DEG2RADF(89.0f),
                       "Angle",
                       "Draft angle. Positive opens toward +Z",
                       DEG2RADF(-45.0f),
                       DEG2RADF(45.0f));
  RNA_def_property_subtype(prop, PROP_ANGLE);
}

static wmOperatorStatus solid_hole_exec(bContext *C, wmOperator *op)
{
  Object *ob = CTX_data_active_object(C);
  AnalyticSolid *solid = id_cast<AnalyticSolid *>(ob->data);
  AnalyticFeature *feature = BKE_solid_feature_add(solid, ANALYTIC_FEATURE_HOLE);
  feature->radius = RNA_float_get(op->ptr, "radius");
  feature->depth = RNA_float_get(op->ptr, "depth");
  RNA_float_get_array(op->ptr, "center", feature->center);
  RNA_float_get_array(op->ptr, "axis", feature->axis);
  solid_tag_rebuild(C, ob, solid);
  return OPERATOR_FINISHED;
}

void OBJECT_OT_solid_hole(wmOperatorType *ot)
{
  static const float default_center[3] = {0.0f, 0.0f, 0.0f};
  static const float default_axis[3] = {0.0f, 0.0f, 1.0f};

  ot->name = "Solid Hole";
  ot->description = "Store a cylindrical hole on the analytic solid and rebuild its display";
  ot->idname = "OBJECT_OT_solid_hole";

  ot->exec = solid_hole_exec;
  ot->poll = solid_feature_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  RNA_def_float(ot->srna,
                "radius",
                0.35f,
                0.0f,
                100.0f,
                "Radius",
                "Hole radius",
                0.0f,
                10.0f);
  RNA_def_float(ot->srna,
                "depth",
                100.0f,
                0.0f,
                10000.0f,
                "Depth",
                "Hole length along its axis. A large value passes through the solid",
                0.0f,
                100.0f);
  RNA_def_float_vector(ot->srna,
                       "center",
                       3,
                       default_center,
                       -1000.0f,
                       1000.0f,
                       "Center",
                       "Hole center in object space",
                       -10.0f,
                       10.0f);
  RNA_def_float_vector(ot->srna,
                       "axis",
                       3,
                       default_axis,
                       -1.0f,
                       1.0f,
                       "Axis",
                       "Hole direction in object space",
                       -1.0f,
                       1.0f);
}

static wmOperatorStatus solid_pattern_exec(bContext *C, wmOperator *op)
{
  Object *ob = CTX_data_active_object(C);
  AnalyticSolid *solid = id_cast<AnalyticSolid *>(ob->data);
  AnalyticFeature *feature = BKE_solid_feature_add(solid, ANALYTIC_FEATURE_PATTERN);
  feature->count = RNA_int_get(op->ptr, "count");
  feature->spacing = RNA_float_get(op->ptr, "spacing");
  RNA_float_get_array(op->ptr, "axis", feature->axis);
  solid_tag_rebuild(C, ob, solid);
  return OPERATOR_FINISHED;
}

void OBJECT_OT_solid_pattern(wmOperatorType *ot)
{
  static const float default_axis[3] = {1.0f, 0.0f, 0.0f};

  ot->name = "Solid Pattern";
  ot->description = "Store a linear pattern on the analytic solid and rebuild its display";
  ot->idname = "OBJECT_OT_solid_pattern";

  ot->exec = solid_pattern_exec;
  ot->poll = solid_feature_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  RNA_def_int(ot->srna,
              "count",
              3,
              1,
              64,
              "Count",
              "Number of copies, including the original",
              1,
              16);
  RNA_def_float(ot->srna,
                "spacing",
                3.0f,
                -1000.0f,
                1000.0f,
                "Spacing",
                "Distance between copies",
                -10.0f,
                10.0f);
  RNA_def_float_vector(ot->srna,
                       "axis",
                       3,
                       default_axis,
                       -1.0f,
                       1.0f,
                       "Axis",
                       "Pattern direction in object space",
                       -1.0f,
                       1.0f);
}

}  // namespace blender::ed::object
