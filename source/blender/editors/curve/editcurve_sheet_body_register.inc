/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The operator types and their properties.
 * Part of editcurve_sheet.cc; included there in the order the bodies ran in.
 */

static void sheet_tol_rna(wmOperatorType *ot)
{
  RNA_def_float(ot->srna,
                "tolerance",
                0.01f,
                0.0f,
                10.0f,
                "Tolerance",
                "Edges closer than this are the same edge",
                1.0e-5f,
                1.0f);
}

void SURFACE_OT_sheet_sew(wmOperatorType *ot)
{
  ot->name = "Sew Sheet";
  ot->idname = "SURFACE_OT_sheet_sew";
  ot->description =
      "Copy selected surfaces into the active sheet and glue edges that meet within tolerance";
  ot->exec = sheet_sew_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  sheet_tol_rna(ot);
}

static wmOperatorStatus sheet_boolean_invoke(bContext *C, wmOperator *op, const wmEvent *event);
static wmOperatorStatus sheet_boolean_modal(bContext *C, wmOperator *op, const wmEvent *event);
static void sheet_boolean_cancel(bContext *C, wmOperator *op);

void SURFACE_OT_sheet_boolean(wmOperatorType *ot)
{
  sheet_node_command_rna(ot);
  ot->name = "Sheet Boolean";
  ot->idname = "SURFACE_OT_sheet_boolean";
  ot->description =
      "Union, difference, or intersection on this sheet. Intersecting faces are imprinted "
      "and classified. Faces that only meet at an edge are sewn. The result is shown where "
      "the other selected bodies already are. G moves them, Q, W and E switch the operation, "
      "and T keeps the tools";
  ot->invoke = sheet_boolean_invoke;
  ot->modal = sheet_boolean_modal;
  ot->cancel = sheet_boolean_cancel;
  ot->exec = sheet_boolean_exec;
  ot->poll = sheet_node_command_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO | OPTYPE_BLOCKING;
  static const EnumPropertyItem items[] = {
      {0, "UNION", 0, "Union", "Sew faces into one body"},
      {1, "DIFFERENCE", 0, "Difference", "Cut the second face out of the first"},
      {2, "INTERSECT", 0, "Intersect", "Keep the overlap on the first face"},
      {3,
       "SPLIT",
       0,
       "Split",
       "Cut the active body in two: the part outside the other bodies stays, the part inside "
       "them becomes a new object"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "operation", items, 0, "Operation", "Boolean on this sheet");
  RNA_def_boolean(ot->srna,
                  "keep_tools",
                  false,
                  "Keep Tools",
                  "Leave the tool bodies in place after the boolean");
  sheet_tol_rna(ot);
}

static wmOperatorStatus sheet_fillet_invoke(bContext *C, wmOperator *op, const wmEvent *event);
static wmOperatorStatus sheet_fillet_modal(bContext *C, wmOperator *op, const wmEvent *event);
static void sheet_fillet_cancel(bContext *C, wmOperator *op);

static void sheet_fillet_ui(bContext * /*C*/, wmOperator *op)
{
  ui::Layout *layout = op->layout;
  layout->use_property_split_set(true);
  layout->use_property_decorate_set(false);
  layout->prop(op->ptr, "edge_id", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  const bool signed_distance = RNA_struct_property_is_set(op->ptr, "distance");
  if (signed_distance) {
    layout->prop(op->ptr, "distance", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  else {
    layout->prop(op->ptr, "radius", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    layout->prop(op->ptr, "profile", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  const bool chamfer = signed_distance ? RNA_float_get(op->ptr, "distance") < 0.0f :
                                         RNA_enum_get(op->ptr, "profile") == 1;
  if (chamfer) {
    layout->prop(op->ptr, "distance_b", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    layout->prop(op->ptr, "angle", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  layout->prop(op->ptr, "tangent_chain", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  layout->prop(op->ptr, "setback", UI_ITEM_NONE, std::nullopt, ICON_NONE);
}

void SURFACE_OT_sheet_edge_fillet(wmOperatorType *ot)
{
  sheet_node_command_rna(ot);
  ot->name = "Edge Fillet";
  ot->idname = "SURFACE_OT_sheet_edge_fillet";
  ot->description =
      "Round or chamfer the selected shared edges. Grab the yellow point repeatedly to set "
      "a signed distance: positive rounds, negative chamfers. Ctrl-click toggles edges, "
      "T toggles tangent propagation. Enter or right-click confirms, Esc restores the original. "
      "All requested edges and corners must succeed before committing";
  ot->invoke = sheet_fillet_invoke;
  ot->modal = sheet_fillet_modal;
  ot->cancel = sheet_fillet_cancel;
  ot->exec = sheet_fillet_exec;
  ot->ui = sheet_fillet_ui;
  ot->poll = sheet_node_command_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna,
              "edge_id",
              0,
              0,
              1000000,
              "Edge",
              "Shared edge id. Zero uses the selected edges, or the first",
              0,
              1000);
  PropertyRNA *radius_prop = RNA_def_float_distance(
      ot->srna, "radius", 0.1f, 0.0f, 1000.0f, "Radius", "Fillet radius", 0.0f, 10.0f);
  RNA_def_property_ui_range(radius_prop, 1.0e-4f, 10.0f, 1.0, 4);
  static const EnumPropertyItem items[] = {
      {0, "FILLET", 0, "Fillet", "Rounded section"},
      {1, "CHAMFER", 0, "Chamfer", "Straight section"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "profile", items, 0, "Profile", "Section between the two faces");
  RNA_def_float_distance(
      ot->srna,
      "distance",
      0.0f,
      -1000.0f,
      1000.0f,
      "Distance",
      "Positive rounds the edges, negative chamfers them, zero leaves them unchanged",
      -10.0f,
      10.0f);
  PropertyRNA *handle_prop = RNA_def_boolean(
      ot->srna, "from_handle", false, "From Handle", "Begin a grab on the ready point");
  RNA_def_property_flag(handle_prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
  RNA_def_float(ot->srna,
                "distance_b",
                0.0f,
                0.0f,
                1000.0f,
                "Second Distance",
                "Chamfer distance on the other face. Zero uses the same distance for both",
                0.0f,
                10.0f);
  RNA_def_float(
      ot->srna,
      "angle",
      0.0f,
      0.0f,
      1.57f,
      "Angle",
      "Chamfer angle from the first face, in radians. Sets the second distance when that is zero",
      0.0f,
      1.2f);
  RNA_def_boolean(ot->srna,
                  "tangent_chain",
                  true,
                  "Tangent Chain",
                  "Also round the edges that carry on from each edge tangentially");
  RNA_def_float_distance(ot->srna,
                         "setback",
                         0.0f,
                         0.0f,
                         1000.0f,
                         "Setback",
                         "How far the fillets stop short of a corner where three or more meet. "
                         "Zero stops them as close as the corner allows",
                         0.0f,
                         10.0f);
  static const EnumPropertyItem solver_items[] = {
      {0, "AUTO", 0, "Auto", "Analytic sections where they fit, the rolling ball elsewhere"},
      {1, "NUMERIC", 0, "Numeric", "The rolling ball on every edge, also where a section fits"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  PropertyRNA *prop = RNA_def_enum(
      ot->srna, "solver", solver_items, 0, "Solver", "How the fillet section is found");
  RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
}

void SURFACE_OT_sheet_extend(wmOperatorType *ot)
{
  sheet_node_command_rna(ot);
  ot->name = "Extend Sheet";
  ot->idname = "SURFACE_OT_sheet_extend";
  ot->description = "Move a laminar edge outward along the face";
  ot->exec = sheet_extend_exec;
  ot->poll = sheet_node_command_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(
      ot->srna, "edge_id", 0, 0, 1000000, "Edge", "Laminar edge id. Zero uses the first", 0, 1000);
  RNA_def_float(ot->srna,
                "distance",
                0.1f,
                -1000.0f,
                1000.0f,
                "Distance",
                "Distance to extend. Negative shortens the face",
                -10.0f,
                10.0f);
}

void SURFACE_OT_sheet_thicken(wmOperatorType *ot)
{
  sheet_node_command_rna(ot);
  ot->name = "Thicken Sheet";
  ot->idname = "SURFACE_OT_sheet_thicken";
  ot->description =
      "Offset every face and add wall faces along the boundary. The result is a solid";
  ot->exec = sheet_thicken_exec;
  ot->poll = sheet_node_command_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float(ot->srna,
                "thickness",
                0.1f,
                -1000.0f,
                1000.0f,
                "Thickness",
                "Signed wall thickness along the sheet normal",
                -10.0f,
                10.0f);
}

void SURFACE_OT_sheet_hollow(wmOperatorType *ot)
{
  sheet_node_command_rna(ot);
  ot->name = "Hollow Sheet";
  ot->idname = "SURFACE_OT_sheet_hollow";
  ot->description = "Offset every face inward and add wall faces. The result is a solid shell";
  ot->exec = sheet_hollow_exec;
  ot->poll = sheet_node_command_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float(ot->srna,
                "thickness",
                0.1f,
                1.0e-5f,
                1000.0f,
                "Thickness",
                "Wall thickness",
                1.0e-4f,
                10.0f);
}

void SURFACE_OT_sheet_edge_set(wmOperatorType *ot)
{
  ot->name = "Set Sheet Edge";
  ot->idname = "SURFACE_OT_sheet_edge_set";
  ot->description =
      "Relax one laminar edge before Patch Fill. G0 skips tangency. G1 skips curvature. "
      "G2 follows the global smoothness";
  ot->exec = sheet_edge_set_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "edge_id", 1, 1, 1000000, "Edge", "Sheet edge id", 1, 1000);
  static const EnumPropertyItem items[] = {
      {0, "G0", 0, "G0", "This edge is not tangent"},
      {1, "G1", 0, "G1", "This edge is tangent but not curvature continuous"},
      {2, "G2", 0, "G2", "This edge uses the global smoothness"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "level", items, 2, "Level", "Exception for this edge");
}
