/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Surface quality: report what the knots of a surface say about it against the role it has, and
 * set that role. The judging itself lives in #bke::nurbs_quality; nothing here moves a point.
 */

#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BLI_listbase.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_main.hh"
#include "BKE_nurbs_quality.hh"
#include "BKE_report.hh"

#include "DEG_depsgraph.hh"

#include "ED_curve.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "curve_intern.hh"

namespace blender {

namespace nq = bke::nurbs_quality;

/** Index of \a nu among the splines of \a ob, in the edit list while it is edited. */
static int surface_index(Object *ob, const Nurb *nu)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  if (ListBaseT<Nurb> *edit = BKE_curve_editNurbs_get(cu)) {
    const int index = BLI_findindex(edit, nu);
    if (index >= 0) {
      return index;
    }
  }
  return BLI_findindex(&cu->nurb, nu);
}

static nq::Quality surface_quality(Main *bmain, Object *ob, const Nurb *nu, int &r_index)
{
  r_index = surface_index(ob, nu);
  const Curve *cu = id_cast<const Curve *>(ob->data);
  return nq::evaluate(nu, nq::role_get(bmain, ob, r_index), nq::surface_is_exact(cu, r_index));
}

void ed_surface_quality_note(bContext *C,
                             wmOperator *op,
                             Object *ob,
                             const Nurb *nu,
                             const bool only_if_notable)
{
  int index = 0;
  const nq::Quality q = surface_quality(CTX_data_main(C), ob, nu, index);
  if (!q.knots.valid || (only_if_notable && q.status == nq::Status::Ok)) {
    return;
  }
  char text[256];
  nq::describe(q, text, sizeof(text));
  BKE_reportf(op->reports, q.status == nq::Status::Ok ? RPT_INFO : RPT_WARNING, "%s", text);
}

/** The surfaces a quality tool looks at: the selected ones, or the active one as a fallback. */
static void collect_surfaces(bContext *C, Vector<EdSurfPick> &r_surfs)
{
  Vector<EdSurfPick> curves;
  ed_surface_collect(C, curves, r_surfs);
  if (r_surfs.is_empty()) {
    Object *ob = nullptr;
    Nurb *nu = nullptr;
    const char *err = nullptr;
    if (ed_surface_active(C, &ob, &nu, &err)) {
      r_surfs.append({ob, nu});
    }
  }
}

/* -------------------------------------------------------------------- */
/** \name Quality Check
 * \{ */

/** Lines a check prints before it only counts the rest. */
constexpr int check_max_lines = 12;

static wmOperatorStatus quality_check_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  Vector<EdSurfPick> surfs;
  collect_surfaces(C, surfs);
  if (surfs.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "Select a NURBS surface");
    return OPERATOR_CANCELLED;
  }
  int ok = 0, warn = 0, fail = 0, unusable = 0, shown = 0;
  for (const EdSurfPick &pick : surfs) {
    int index = 0;
    const nq::Quality q = surface_quality(bmain, pick.ob, pick.nu, index);
    if (!q.knots.valid) {
      unusable++;
      continue;
    }
    switch (q.status) {
      case nq::Status::Ok:
        ok++;
        break;
      case nq::Status::Warning:
        warn++;
        break;
      case nq::Status::Fail:
        fail++;
        break;
    }
    if (shown < check_max_lines) {
      char text[256];
      nq::describe(q, text, sizeof(text));
      BKE_reportf(op->reports,
                  q.status == nq::Status::Ok ? RPT_INFO : RPT_WARNING,
                  "%s #%d: %s",
                  pick.ob->id.name + 2,
                  index,
                  text);
      shown++;
    }
  }
  BKE_reportf(op->reports,
              fail > 0 ? RPT_WARNING : RPT_INFO,
              "Quality: %d surfaces, %d OK, %d with interior knots, %d fail their role%s",
              int(surfs.size()),
              ok,
              warn,
              fail,
              unusable > 0 ? ", some are not usable surfaces" : "");
  return OPERATOR_FINISHED;
}

void SURFACE_OT_quality_check(wmOperatorType *ot)
{
  ot->name = "Quality Check";
  ot->idname = "SURFACE_OT_quality_check";
  ot->description =
      "Report what the knots of the selected surfaces say about them: single segment or interior "
      "knots with their continuity, and whether that is enough for the role of the surface. "
      "A surface with no role is only measured";
  ot->exec = quality_check_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Set Role
 * \{ */

static const EnumPropertyItem role_items[] = {
    {CU_SURF_ROLE_UNSET, "UNSET", 0, "Unset", "Measured, never judged"},
    {CU_SURF_ROLE_MAIN, "MAIN", 0, "Main Surface", "A body panel. Asks for G2 across its seams"},
    {CU_SURF_ROLE_BLEND, "BLEND", 0, "Transition", "A transition between panels. G2"},
    {CU_SURF_ROLE_HIGHLIGHT, "HIGHLIGHT", 0, "Highlight", "A highlight band. G3"},
    {CU_SURF_ROLE_FILLET, "FILLET", 0, "Fillet", "A rolling fillet. G1"},
    {CU_SURF_ROLE_FLANGE, "FLANGE", 0, "Flange", "A flange: the fold at its edge is meant. G0"},
    {0, nullptr, 0, nullptr, nullptr},
};

static wmOperatorStatus role_set_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  const int role = RNA_enum_get(op->ptr, "role");
  Object *active = ed_surface_object_mode(C) ? CTX_data_active_object(C) :
                                              CTX_data_edit_object(C);
  /* Faces picked in a sheet take the role, and nothing else does. */
  if (active != nullptr && active->type == OB_SURF && ed_sheet_is_body(active)) {
    Curve *cu = id_cast<Curve *>(active->data);
    const ToolSettings *tool_settings = CTX_data_tool_settings(C);
    if (tool_settings != nullptr && tool_settings->sheet_select_mode == CU_SHEET_SEL_FACE) {
      int picked = 0;
      for (CurveSheetFace &face : cu->sheet_faces) {
        if (face.flag & CU_SHEET_FACE_SELECT) {
          face.role = char(role);
          picked++;
        }
      }
      if (picked > 0) {
        DEG_id_tag_update(&cu->id, ID_RECALC_SYNC_TO_EVAL);
        WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
        BKE_reportf(op->reports,
                    RPT_INFO,
                    "%s: %d sheet faces",
                    nq::role_name(role),
                    picked);
        return OPERATOR_FINISHED;
      }
    }
  }
  Vector<EdSurfPick> surfs;
  collect_surfaces(C, surfs);
  if (surfs.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "Select a NURBS surface");
    return OPERATOR_CANCELLED;
  }
  int count = 0;
  Vector<Curve *> curves_done;
  for (const EdSurfPick &pick : surfs) {
    if (nq::role_set(bmain, pick.ob, surface_index(pick.ob, pick.nu), role)) {
      count++;
    }
    Curve *cu = id_cast<Curve *>(pick.ob->data);
    if (!curves_done.contains(cu)) {
      curves_done.append(cu);
      DEG_id_tag_update(&cu->id, ID_RECALC_SYNC_TO_EVAL);
      WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
    }
  }
  if (count == 0) {
    BKE_report(op->reports, RPT_ERROR, "Could not set the role");
    return OPERATOR_CANCELLED;
  }
  BKE_reportf(op->reports, RPT_INFO, "%s: %d surfaces", nq::role_name(role), count);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_role_set(wmOperatorType *ot)
{
  ot->name = "Set Surface Role";
  ot->idname = "SURFACE_OT_role_set";
  ot->description =
      "Say what a surface is for, which sets the continuity asked of it and of its seams: "
      "main surface and transition G2, highlight G3, fillet G1, flange G0. "
      "Sheet faces picked in face mode take the role; otherwise every surface of the selected "
      "objects does";
  ot->exec = role_set_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna, "role", role_items, CU_SURF_ROLE_MAIN, "Role", "What the surface is for");
}

/** \} */

}  // namespace blender
