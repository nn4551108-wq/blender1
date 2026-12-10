/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Local topological edits on CurveSheet coedges. Every action calls the sheet operation kernel;
 * this editor fragment only resolves selection and records construction history.
 */

static const EnumPropertyItem sheet_topology_actions[] = {
    {CU_SHEET_TOPOLOGY_SPLIT_EDGE, "SPLIT_EDGE", 0, "Split Edge", "Split one selected curve edge"},
    {CU_SHEET_TOPOLOGY_CONNECT_VERTICES,
     "CONNECT_VERTICES",
     0,
     "Connect Vertices",
     "Add a curve edge between two vertices on one planar face"},
    {CU_SHEET_TOPOLOGY_MERGE_FACES,
     "MERGE_FACES",
     0,
     "Merge Faces",
     "Dissolve one shared edge between faces on the same planar carrier"},
    {CU_SHEET_TOPOLOGY_DISSOLVE_VERTEX,
     "DISSOLVE_VERTEX",
     0,
     "Dissolve Vertex",
     "Join the two compatible curve intervals through one two-valent vertex"},
    {CU_SHEET_TOPOLOGY_INSET_REGION,
     "INSET_REGION",
     0,
     "Inset Region",
     "Imprint an exact parallel loop into one planar face"},
    {CU_SHEET_TOPOLOGY_OFFSET_LOOP,
     "OFFSET_LOOP",
     0,
     "Offset Edge Loop",
     "Imprint an exact offset of one selected planar edge loop"},
    {0, nullptr, 0, nullptr, nullptr},
};

static wmOperatorStatus sheet_topology_exec(bContext *C, wmOperator *op)
{
  if (const auto status = sheet_node_command(C, op)) {
    return *status;
  }
  const char *error = "CurveSheet topology edit failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &error) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, error);
    return OPERATOR_CANCELLED;
  }
  sheet_rebuild(ob);
  Curve *cu = id_cast<Curve *>(ob->data);
  const int action = RNA_enum_get(op->ptr, "action");
  Vector<int> ids;
  short elem_kind = 0;
  switch (action) {
    case CU_SHEET_TOPOLOGY_SPLIT_EDGE:
    case CU_SHEET_TOPOLOGY_MERGE_FACES: {
      int edge_id = 0;
      if (ed_sheet_selected_physical_edge_count(cu, &edge_id) == 1 && edge_id != 0) {
        ids.append(edge_id);
        elem_kind = CU_SHEET_TAG_EDGE;
      }
      else {
        error = "Select exactly one physical sheet edge";
      }
      break;
    }
    case CU_SHEET_TOPOLOGY_CONNECT_VERTICES:
      for (const CurveSheetVertex &vert : cu->sheet_verts) {
        if (vert.flag & CU_SHEET_VERT_SELECT) {
          ids.append(vert.vert_id);
        }
      }
      elem_kind = CU_SHEET_TAG_VERT;
      if (ids.size() != 2) {
        error = "Select exactly two sheet vertices";
      }
      break;
    case CU_SHEET_TOPOLOGY_DISSOLVE_VERTEX:
      for (const CurveSheetVertex &vert : cu->sheet_verts) {
        if (vert.flag & CU_SHEET_VERT_SELECT) {
          ids.append(vert.vert_id);
        }
      }
      elem_kind = CU_SHEET_TAG_VERT;
      if (ids.size() != 1) {
        error = "Select one sheet vertex";
      }
      break;
    case CU_SHEET_TOPOLOGY_INSET_REGION:
      for (const CurveSheetFace &face : cu->sheet_faces) {
        if (face.flag & CU_SHEET_FACE_SELECT) {
          ids.append(face.face_id);
        }
      }
      elem_kind = CU_SHEET_TAG_FACE;
      if (ids.size() != 1) {
        error = "Select one sheet face to inset";
      }
      break;
    case CU_SHEET_TOPOLOGY_OFFSET_LOOP: {
      CurveSheetEdge *first = nullptr;
      for (CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.flag & CU_SHEET_EDGE_SELECT) {
          first = &edge;
          break;
        }
      }
      if (first != nullptr) {
        for (const CurveSheetEdge &edge : cu->sheet_edges) {
          if ((edge.flag & CU_SHEET_EDGE_SELECT) && edge.face_id == first->face_id &&
              edge.loop_id == first->loop_id)
          {
            ids.append(edge.edge_id);
          }
        }
        elem_kind = CU_SHEET_TAG_EDGE;
      }
      if (ids.size() < 3) {
        error = "Select the complete sheet edge loop to offset";
      }
      break;
    }
    default:
      error = "Unknown CurveSheet topology edit";
      break;
  }
  if (ids.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, error);
    return OPERATOR_CANCELLED;
  }

  Vector<CurveHistRef> refs;
  for (const int id : ids) {
    CurveHistRef ref;
    sheet_ref_make(cu, id, elem_kind, ref);
    refs.append(ref);
  }
  sheet_op::TopologyParams params;
  params.operation = action;
  params.distance = RNA_float_get(op->ptr, "distance");
  params.fraction = RNA_float_get(op->ptr, "fraction");
  sheet_op::Body body = sheet_op::body_of(ob);
  const sheet_op::Result result = sheet_op::topology(body, refs, params, sheet_op::Context{});
  if (!result.ok) {
    sheet_tag(C, ob);
    BKE_report(op->reports, RPT_ERROR, result.why.c_str());
    return OPERATOR_CANCELLED;
  }
  ed_curve_history_append_sheet_topology(C, ob, action, refs, params.distance, params.fraction);
  sheet_tag(C, ob);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_topology(wmOperatorType *ot)
{
  ot->name = "Edit Sheet Topology";
  ot->idname = "SURFACE_OT_sheet_topology";
  ot->description = "Edit CurveSheet coedges with exact curve and pcurve topology operations";
  ot->exec = sheet_topology_exec;
  ot->invoke = WM_operator_props_popup;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna,
               "action",
               sheet_topology_actions,
               CU_SHEET_TOPOLOGY_SPLIT_EDGE,
               "Action",
               "Sheet topology operation");
  RNA_def_float(ot->srna,
                "distance",
                0.1f,
                -1000.0f,
                1000.0f,
                "Distance",
                "Inset or offset distance in the face plane",
                -10.0f,
                10.0f);
  RNA_def_float(ot->srna,
                "fraction",
                0.5f,
                1.0e-4f,
                0.9999f,
                "Fraction",
                "Position along the selected edge from its directed start",
                0.0f,
                1.0f);
}
