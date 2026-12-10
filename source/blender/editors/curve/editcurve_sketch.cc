/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Add a 2D sketch, solve its constraints, and write a degree-1 NURBS curve.
 * Extrude and Revolve already consume that curve; this file does not rebuild them.
 */

#include <string>
#include <utility>
#include <cstdlib>
#include <cctype>
#include <exception>

#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_sketch_types.h"
#include "DNA_view3d_types.h"

#include <algorithm>
#include <functional>
#include <cmath>
#include <vector>

#include "BLI_listbase.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_rotation.hh"
#include "BLI_math_rotation_c.hh"

#include "BKE_object.hh"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_idprop.hh"
#include "BKE_layer.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_report.hh"
#include "BKE_sketch.hh"
#include "BKE_sketch_geom.hh"
#include "BKE_sketch_pattern.hh"
#include "BKE_unit.hh"
#include "BKE_vfont.hh"
#include "BKE_screen.hh"
#include "BKE_mesh.h"
#include "BKE_mesh.hh"
#include "BKE_mesh_mapping.hh"

#include "DEG_depsgraph_query.hh"

#include "BLI_math_vector.hh"
#include "BLI_polyfill_2d.hh"
#include "BLI_rect.hh"
#include "BLI_scanfill.hh"
#include "BLI_map.hh"
#include "BLI_set.hh"
#include "BLI_vector.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"

#include "ED_curve.hh"
#include "ED_object.hh"
#include "ED_screen.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"
#include "RNA_types.hh"

#include "WM_api.hh"
#include "WM_toolsystem.hh"
#include "WM_types.hh"

#include "DNA_workspace_types.h"

#include "ED_view3d.hh"
#include "ED_numinput.hh"
#include "ED_space_api.hh"
#include "ED_transform_snap_object_context.hh"

#include "BLF_api.hh"
#include "ED_blf_legacy.hh"

#include "BLI_time.hh"
#include "BLI_string.hh"
#include "BLI_string_utf8.hh"
#include "BLI_math_matrix_c.hh"

#include "DNA_userdef_types.h"

#include "GPU_immediate.hh"
#include "GPU_matrix.hh"
#include "GPU_state.hh"

#include "UI_resources.hh"
#include "UI_interface_layout.hh"

#include "curve_intern.hh"
#include "editcurve_match.hh"
#include "GEO_sheet_op.hh"
#include "GEO_sheet_imprint.hh"
#include "GEO_sheet_planar.hh"
#include "GEO_sheet_construct.hh"
#include "view_chip.hh"

#include "BLI_math_base_c.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector_c.hh"

/* Corner detection for freehand strokes. */
extern "C" {
#include "curve_fit_nd.h"
}

namespace blender {

bool ed_sketch_region_tris(const Sketch *sk,
                           const SketchRegions *regions,
                           int region,
                           Vector<float2> &r_tris)
{
  r_tris.clear();
  if (sk == nullptr || regions == nullptr || region < 0 || region >= regions->region_num) {
    return false;
  }
  ScanFillContext sf_ctx;
  BLI_scanfill_begin(&sf_ctx);
  int verts = 0;
  for (int loop = regions->region_loops[region]; loop < regions->region_loops[region + 1]; loop++) {
    static float poly[1024][2];
    const int n = BKE_sketch_region_loop_sample(sk, regions, loop, poly, 1024);
    if (n < 3) {
      continue;
    }
    sf_ctx.poly_nr++;
    ScanFillVert *first = nullptr;
    ScanFillVert *last = nullptr;
    for (int i = 0; i < n; i++) {
      const float co[3] = {poly[i][0], poly[i][1], 0.0f};
      ScanFillVert *v = BLI_scanfill_vert_add(&sf_ctx, co);
      if (last != nullptr) {
        BLI_scanfill_edge_add(&sf_ctx, last, v);
      }
      else {
        first = v;
      }
      last = v;
      verts++;
    }
    BLI_scanfill_edge_add(&sf_ctx, last, first);
  }
  const float normal[3] = {0.0f, 0.0f, 1.0f};
  const int tris = (verts >= 3) ? int(BLI_scanfill_calc_ex(&sf_ctx, BLI_SCANFILL_CALC_HOLES, normal)) : 0;
  for (const ScanFillFace &face : sf_ctx.fillfacebase) {
    r_tris.append(float2(face.v1->co[0], face.v1->co[1]));
    r_tris.append(float2(face.v2->co[0], face.v2->co[1]));
    r_tris.append(float2(face.v3->co[0], face.v3->co[1]));
  }
  BLI_scanfill_end(&sf_ctx);
  return tris > 0;
}

struct SketchSession;
static SketchSession *session_live = nullptr;
static int session_insert_preset(bContext *C,
                                 int preset,
                                 float width,
                                 float height,
                                 float radius,
                                 int resolution);

static bool sketch_definition_blank(const std::string &text)
{
  for (const char c : text) {
    if (c != ' ' && c != '\t' && c != '\n' && c != '\r') {
      return false;
    }
  }
  return true;
}

static void sketch_tag_curve(bContext *C, Object *ob)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&ob->id, ID_RECALC_GEOMETRY);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, ob);
}

static bool sketch_replace_splines(bContext *C, Object *ob, const Sketch *sk, const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const short resolu = cu->resolu;
  ListBaseT<Nurb> built = {nullptr, nullptr};
  if (BKE_sketch_append_nurbs(sk, &built, resolu, r_err) < 1) {
    BKE_nurbList_free(&built);
    return false;
  }
  if (cu->editnurb != nullptr) {
    BKE_nurbList_free(&cu->editnurb->nurbs);
    BLI_movelisttolist(&cu->editnurb->nurbs, &built);
    ED_curve_editnurb_load(CTX_data_main(C), ob);
  }
  else {
    BKE_nurbList_free(&cu->nurb);
    BLI_movelisttolist(&cu->nurb, &built);
  }
  cu->actnu = 0;
  sketch_tag_curve(C, ob);
  return true;
}

static void sketch_note_history(bContext *C, Object *ob)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  ListBase *nurbs = (cu->editnurb != nullptr) ? &cu->editnurb->nurbs : &cu->nurb;
  Nurb *nu = static_cast<Nurb *>(nurbs->first_);
  if (nu == nullptr) {
    return;
  }
  EdCurveHistParams params = {};
  blender::Vector<EdSurfPick> inputs;
  inputs.append({ob, nu});
  ed_curve_history_append(C, CU_HIST_SKETCH, inputs, params);
  /* Nothing replays this step now: left marked as just appended, the next Replay would rebuild
   * only it and skip the surfaces made from the sketch. */
  ed_curve_history_clear_appended();
}

static void sketch_report_solved(wmOperator *op, const SketchSolveResult &info, int curves)
{
  BKE_reportf(op->reports,
              (info.conflict_num > 0) ? RPT_WARNING : RPT_INFO,
              "Solved sketch (%d equations, rank %d, %d degrees of freedom, %d redundant, %d conflicting, %d curve%s)",
              info.equations,
              info.rank,
              info.dof,
              info.redundant_num,
              info.conflict_num,
              curves,
              curves == 1 ? "" : "s");
}

static wmOperatorStatus sketch_add_exec(bContext *C, wmOperator *op)
{
  WM_operator_view3d_unit_defaults(C, op);

  const int preset = RNA_enum_get(op->ptr, "preset");
  const float width = RNA_float_get(op->ptr, "width");
  const float height = RNA_float_get(op->ptr, "height");
  const float radius = RNA_float_get(op->ptr, "radius");
  const int resolution = RNA_int_get(op->ptr, "resolution");
  const std::string definition = RNA_string_get(op->ptr, "definition");

  int inserted = 0;
  if (sketch_definition_blank(definition)) {
    inserted = session_insert_preset(C, preset, width, height, radius, resolution);
  }
  if (inserted > 0) {
    return OPERATOR_FINISHED;
  }
  if (inserted < 0) {
    return OPERATOR_CANCELLED;
  }

  Sketch *sk = BKE_sketch_new();
  const char *err = nullptr;
  bool built = false;
  if (!sketch_definition_blank(definition)) {
    built = BKE_sketch_parse(sk, definition.c_str(), resolution, &err);
  }
  else if (preset == SKETCH_PRESET_CIRCLE) {
    built = BKE_sketch_build_circle(sk, radius, resolution);
    if (!built) {
      err = "Radius must be positive";
    }
  }
  else if (preset == SKETCH_PRESET_SLOT) {
    built = BKE_sketch_build_slot(sk, width, radius, resolution, &err);
  }
  else {
    built = BKE_sketch_build_rectangle(sk, width, height, resolution);
    if (!built) {
      err = "Width and height must be positive";
    }
  }
  if (!built) {
    BKE_report(op->reports, RPT_ERROR, err != nullptr ? err : "Could not build the sketch");
    BKE_sketch_free(sk);
    return OPERATOR_CANCELLED;
  }

  SketchSolveResult info;
  if (!BKE_sketch_solve(sk, &info, &err)) {
    BKE_report(op->reports, RPT_ERROR, err != nullptr ? err : "Sketch solver failed");
    BKE_sketch_free(sk);
    return OPERATOR_CANCELLED;
  }

  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  float loc[3], rot[3];
  bool enter_editmode = false;
  unsigned short local_view_bits = 0;
  blender::ed::object::add_generic_get_opts(
      C, op, 'Z', loc, rot, nullptr, &enter_editmode, &local_view_bits, nullptr);

  Object *ob = blender::ed::object::add_type(
      C, OB_CURVES_LEGACY, "Sketch", loc, rot, enter_editmode, local_view_bits);
  Curve *cu = id_cast<Curve *>(ob->data);
  cu->flag |= CU_3D;

  float mat[4][4];
  blender::ed::object::new_primitive_matrix(C, ob, loc, rot, nullptr, mat);
  copy_m4_m4(sk->basis, mat);

  if (!sketch_replace_splines(C, ob, sk, &err)) {
    BKE_report(op->reports, RPT_ERROR, err != nullptr ? err : "Sketch did not produce a curve");
    BKE_sketch_free(sk);
    blender::ed::object::base_free_and_unlink(bmain, scene, ob);
    return OPERATOR_CANCELLED;
  }
  if (!BKE_sketch_write_id(&cu->id, sk)) {
    BKE_report(op->reports, RPT_WARNING, "Solved the curve, but could not store the sketch");
  }
  sketch_report_solved(op, info, BLI_listbase_count(cu->editnurb ? &cu->editnurb->nurbs : &cu->nurb));
  sketch_note_history(C, ob);
  BKE_sketch_free(sk);
  return OPERATOR_FINISHED;
}

static bool sketch_solve_poll(bContext *C)
{
  if (!ED_operator_object_active_editable(C)) {
    return false;
  }
  const Object *ob = CTX_data_active_object(C);
  if (ob == nullptr || ob->type != OB_CURVES_LEGACY || ob->data == nullptr) {
    CTX_wm_operator_poll_msg_set(C, "Active object must be a curve");
    return false;
  }
  if (!BKE_id_is_editable(CTX_data_main(C), static_cast<const ID *>(ob->data))) {
    CTX_wm_operator_poll_msg_set(C, "Curve data is not editable");
    return false;
  }
  return true;
}

static wmOperatorStatus sketch_solve_exec(bContext *C, wmOperator *op)
{
  Object *ob = CTX_data_active_object(C);
  if (ob == nullptr || ob->type != OB_CURVES_LEGACY || ob->data == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Active object must be a curve");
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const char *err = nullptr;
  Sketch *sk = BKE_sketch_read_id(&cu->id, &err);
  if (sk == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err != nullptr ? err : "Curve has no stored sketch");
    return OPERATOR_CANCELLED;
  }

  const float width = RNA_float_get(op->ptr, "width");
  const float height = RNA_float_get(op->ptr, "height");
  const float radius = RNA_float_get(op->ptr, "radius");
  const int resolution = RNA_int_get(op->ptr, "resolution");
  const int res = resolution > 0 ? resolution : sk->arc_resolution;
  if (sk->preset == SKETCH_PRESET_RECTANGLE) {
    const float w = width >= 0.0f ? width : sk->param_width;
    const float h = height >= 0.0f ? height : sk->param_height;
    if (!BKE_sketch_build_rectangle(sk, w, h, res)) {
      BKE_report(op->reports, RPT_ERROR, "Width and height must be positive");
      BKE_sketch_free(sk);
      return OPERATOR_CANCELLED;
    }
  }
  else if (sk->preset == SKETCH_PRESET_CIRCLE) {
    const float r = radius >= 0.0f ? radius : sk->param_radius;
    if (!BKE_sketch_build_circle(sk, r, res)) {
      BKE_report(op->reports, RPT_ERROR, "Radius must be positive");
      BKE_sketch_free(sk);
      return OPERATOR_CANCELLED;
    }
  }
  else if (sk->preset == SKETCH_PRESET_SLOT) {
    const float w = width >= 0.0f ? width : sk->param_width;
    const float r = radius >= 0.0f ? radius : sk->param_radius;
    if (!BKE_sketch_build_slot(sk, w, r, res, &err)) {
      BKE_report(op->reports, RPT_ERROR, err != nullptr ? err : "Could not rebuild the slot");
      BKE_sketch_free(sk);
      return OPERATOR_CANCELLED;
    }
  }
  else if (resolution > 0) {
    sk->arc_resolution = resolution;
  }

  SketchSolveResult info;
  if (!BKE_sketch_solve(sk, &info, &err)) {
    BKE_report(op->reports, RPT_ERROR, err != nullptr ? err : "Sketch solver failed");
    BKE_sketch_free(sk);
    return OPERATOR_CANCELLED;
  }
  if (!sketch_replace_splines(C, ob, sk, &err)) {
    BKE_report(op->reports, RPT_ERROR, err != nullptr ? err : "Sketch did not produce a curve");
    BKE_sketch_free(sk);
    return OPERATOR_CANCELLED;
  }
  if (!BKE_sketch_write_id(&cu->id, sk)) {
    BKE_report(op->reports, RPT_WARNING, "Solved the curve, but could not store the sketch");
  }
  const ListBase *nurbs = (cu->editnurb != nullptr) ? &cu->editnurb->nurbs : &cu->nurb;
  sketch_report_solved(op, info, BLI_listbase_count(nurbs));
  sketch_note_history(C, ob);
  BKE_sketch_free(sk);
  return OPERATOR_FINISHED;
}

static void sketch_add_props(wmOperatorType *ot)
{
  static const EnumPropertyItem preset_items[] = {
      {SKETCH_PRESET_RECTANGLE,
       "RECTANGLE",
       0,
       "Rectangle",
       "Width, height, a fixed corner, and a right angle"},
      {SKETCH_PRESET_CIRCLE, "CIRCLE", 0, "Circle", "Circle dimensioned by radius"},
      {SKETCH_PRESET_SLOT,
       "SLOT",
       0,
       "Slot",
       "Straight slot with equal semicircle caps tangent to the sides"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna,
               "preset",
               preset_items,
               SKETCH_PRESET_RECTANGLE,
               "Preset",
               "Sketch to build when Definition is empty");
  RNA_def_float_distance(ot->srna,
                         "width",
                         2.0f,
                         0.0f,
                         OBJECT_ADD_SIZE_MAXF,
                         "Width",
                         "Rectangle width, or overall slot length",
                         0.001f,
                         100.0f);
  RNA_def_float_distance(ot->srna,
                         "height",
                         1.0f,
                         0.0f,
                         OBJECT_ADD_SIZE_MAXF,
                         "Height",
                         "Rectangle height",
                         0.001f,
                         100.0f);
  RNA_def_float_distance(ot->srna,
                         "radius",
                         0.5f,
                         0.0f,
                         OBJECT_ADD_SIZE_MAXF,
                         "Radius",
                         "Circle radius, or slot cap radius",
                         0.001f,
                         100.0f);
  RNA_def_int(ot->srna,
              "resolution",
              16,
              4,
              256,
              "Resolution",
              "Samples on a full circle when writing the polyline",
              4,
              64);
  RNA_def_string(ot->srna,
                 "definition",
                 nullptr,
                 8192,
                 "Definition",
                 "Optional sketch. One command per line, used instead of the preset: "
                 "point x y [fixed|lockx|locky]; "
                 "line p0 p1 [construct]; "
                 "arc center start end sweep_degrees [construct]; "
                 "circle center radius [fixed] [construct]; "
                 "vertex point_index [construct]; "
                 "distance entity sub entity sub value; "
                 "angle entity entity_or_x degrees; "
                 "tangent entity entity [internal]; "
                 "coincident entity sub entity sub; "
                 "concentric entity entity; "
                 "equal entity entity; "
                 "resolution samples. "
                 "Subs are p0, p1, p2, body. Indexes follow creation order");
}

void CURVE_OT_sketch_add(wmOperatorType *ot)
{
  ot->name = "Add Sketch";
  ot->idname = "CURVE_OT_sketch_add";
  ot->description =
      "Add a solved 2D sketch as a degree-1 NURBS curve for Extrude and Revolve";
  ot->exec = sketch_add_exec;
  ot->poll = ED_operator_scene_editable;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  sketch_add_props(ot);
  blender::ed::object::add_generic_props(ot, true);
}

void CURVE_OT_sketch_solve(wmOperatorType *ot)
{
  ot->name = "Solve Sketch";
  ot->idname = "CURVE_OT_sketch_solve";
  ot->description =
      "Solve the sketch stored on the active curve and replace its control points";
  ot->exec = sketch_solve_exec;
  ot->poll = sketch_solve_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  RNA_def_float(ot->srna,
                "width",
                -1.0f,
                -1.0f,
                OBJECT_ADD_SIZE_MAXF,
                "Width",
                "Preset width. Negative keeps the stored value",
                -1.0f,
                100.0f);
  RNA_def_float(ot->srna,
                "height",
                -1.0f,
                -1.0f,
                OBJECT_ADD_SIZE_MAXF,
                "Height",
                "Preset height. Negative keeps the stored value",
                -1.0f,
                100.0f);
  RNA_def_float(ot->srna,
                "radius",
                -1.0f,
                -1.0f,
                OBJECT_ADD_SIZE_MAXF,
                "Radius",
                "Preset radius. Negative keeps the stored value",
                -1.0f,
                100.0f);
  RNA_def_int(ot->srna,
              "resolution",
              0,
              0,
              256,
              "Resolution",
              "Samples on a full circle. Zero keeps the stored value",
              0,
              64);
}

#include "editcurve_sketch_session.inc"
#include "editcurve_sketch_feature.inc"
#include "editcurve_sketch_planar.inc"

static float sketch_curvature(const float a[3], const float b[3], const float c[3])
{
  float ab[3], bc[3];
  sub_v3_v3v3(ab, b, a);
  sub_v3_v3v3(bc, c, b);
  const float lab = len_v3(ab);
  const float lbc = len_v3(bc);
  if (lab < 1.0e-8f || lbc < 1.0e-8f) {
    return 0.0f;
  }
  float cr[3];
  cross_v3_v3v3(cr, ab, bc);
  return len_v3(cr) / (lab * lbc * std::max(lab, lbc));
}

void CURVE_OT_continuity_query(wmOperatorType *ot)
{
  ot->name = "Curve Continuity";
  ot->idname = "CURVE_OT_continuity_query";
  ot->description = "Report G0 to G3 where two curve ends meet, and optionally match the free end";
  ot->exec = [](bContext *C, wmOperator *op) -> wmOperatorStatus {
    Object *ob = CTX_data_active_object(C);
    if (ob == nullptr || ob->data == nullptr) {
      return OPERATOR_CANCELLED;
    }
    Curve *cu = id_cast<Curve *>(ob->data);
    ListBase *nurbs = (cu->editnurb != nullptr) ? &cu->editnurb->nurbs : &cu->nurb;
    Nurb *a = nullptr;
    Nurb *b = nullptr;
    for (Nurb &nu : listbase_typed<Nurb>(*nurbs)) {
      if (nu.bp == nullptr || nu.pntsu < 2 || nu.pntsv > 1) {
        continue;
      }
      if (a == nullptr) {
        a = &nu;
      }
      else if (b == nullptr) {
        b = &nu;
        break;
      }
    }
    if (a == nullptr || b == nullptr) {
      BKE_report(op->reports, RPT_ERROR, "Need two curve splines");
      return OPERATOR_CANCELLED;
    }
    const float *a0 = a->bp[a->pntsu - 2].vec;
    const float *a1 = a->bp[a->pntsu - 1].vec;
    const float *b0 = b->bp[0].vec;
    const float *b1 = b->bp[1].vec;
    const float g0 = len_v3v3(a1, b0);
    float ta[3], tb[3];
    sub_v3_v3v3(ta, a1, a0);
    sub_v3_v3v3(tb, b1, b0);
    normalize_v3(ta);
    normalize_v3(tb);
    const float g1 = 1.0f - fabsf(dot_v3v3(ta, tb));
    const float ka = (a->pntsu >= 3) ? sketch_curvature(a->bp[a->pntsu - 3].vec, a0, a1) : 0.0f;
    const float kb = (b->pntsu >= 3) ? sketch_curvature(b0, b1, b->bp[std::min(2, b->pntsu - 1)].vec) :
                                       0.0f;
    const float g2 = std::fabs(ka - kb);
    int level = -1;
    if (g0 <= 1.0e-4f) {
      level = 0;
    }
    if (level == 0 && g1 <= 1.0e-3f) {
      level = 1;
    }
    if (level == 1 && g2 <= 1.0e-3f) {
      level = 2;
    }
    if (level == 2 && b->pntsu >= 4 && a->pntsu >= 4) {
      const float kda = sketch_curvature(a->bp[a->pntsu - 4].vec, a->bp[a->pntsu - 3].vec, a0);
      const float kdb = sketch_curvature(b1, b->bp[2].vec, b->bp[3].vec);
      if (std::fabs(kda - kdb) <= 1.0e-3f) {
        level = 3;
      }
    }
    if (RNA_boolean_get(op->ptr, "apply") && b->pntsu >= 2) {
      float gap = len_v3v3(a1, a0);
      copy_v3_v3(b->bp[0].vec, a1);
      copy_v3_v3(b->bp[1].vec, a1);
      madd_v3_v3fl(b->bp[1].vec, ta, std::max(gap, 1.0e-3f));
      if (b->orderu >= 3 && b->pntsu >= 3) {
        madd_v3_v3fl(b->bp[2].vec, ta, std::max(gap, 1.0e-3f) * (1.0f + ka));
      }
      DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
      level = std::max(level, 1);
    }
    BKE_reportf(op->reports,
                RPT_INFO,
                "Continuity G%d (position %.3g, tangent %.3g, curvature %.3g)",
                level,
                g0,
                g1,
                g2);
    return OPERATOR_FINISHED;
  };
  ot->poll = ED_operator_object_active_editable;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_boolean(ot->srna, "apply", false, "Apply", "Move the second curve so its end matches G1");
}
}  // namespace blender
