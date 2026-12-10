/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_kernel_shell.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

/**
 * A5 of memo/local_ops_api_plan.md: hollow a body bounded by planes through any number of
 * openings, every wall `thickness` unless a face is given its own. No history step yet: the shell
 * step records one opening and one thickness.
 */
static wmOperatorStatus sheet_body_hollow_exec(bContext *C, wmOperator *op)
{
  KProfile profile("body_hollow");
  const char *err = "Hollow failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  sheet_rebuild(ob);
  int open_ids[16], wall_ids[16];
  float wall_values[16];
  RNA_int_get_array(op->ptr, "openings", open_ids);
  RNA_int_get_array(op->ptr, "wall_faces", wall_ids);
  RNA_float_get_array(op->ptr, "walls", wall_values);
  Vector<int> openings;
  for (const int id : open_ids) {
    if (id != 0 && !openings.contains(id)) {
      openings.append(id);
    }
  }
  Vector<std::pair<int, float>> walls;
  for (int i = 0; i < 16; i++) {
    if (wall_ids[i] != 0) {
      walls.append({wall_ids[i], wall_values[i]});
    }
  }
  const float thickness = RNA_float_get(op->ptr, "thickness");
  const char *why = "Hollow failed";
  const int made = sheet_shell_planar_faces(ob, openings, thickness, walls, &why);
  sheet_tag(C, ob);
  if (made <= 0) {
    BKE_report(op->reports,
               RPT_ERROR,
               made == 0 ? "Hollow with openings or walls of their own works on bodies bounded by "
                           "planes so far" :
                           why);
    return OPERATOR_CANCELLED;
  }
  sheet_validate(ob, "shell.commit");
  BKE_reportf(op->reports,
              RPT_INFO,
              "Hollowed through %d opening(s), %d wall(s) of their own",
              int(openings.size()),
              int(walls.size()));
  profile.ok = true;
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_body_hollow(wmOperatorType *ot)
{
  ot->name = "Hollow Sheet Body";
  ot->idname = "SURFACE_OT_sheet_body_hollow";
  ot->description =
      "Hollow a body bounded by planes through any number of openings, each wall the thickness "
      "or its own. With no opening the cavity is closed inside";
  ot->exec = sheet_body_hollow_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  static const int none[16] = {0};
  static const float zero[16] = {0.0f};
  RNA_def_int_array(ot->srna, "openings", 16, none, 0, 1000000, "Openings", "Faces left open; zero ends the list", 0, 1000);
  RNA_def_float(ot->srna, "thickness", 0.1f, 1.0e-4f, 1000.0f, "Thickness", "Wall thickness of every face without one of its own", 0.01f, 1.0f);
  RNA_def_int_array(ot->srna, "wall_faces", 16, none, 0, 1000000, "Wall Faces", "Faces with a wall of their own; zero ends the list", 0, 1000);
  RNA_def_float_array(ot->srna, "walls", 16, zero, 0.0f, 1000.0f, "Walls", "The wall of each of Wall Faces", 0.0f, 1.0f);
}
