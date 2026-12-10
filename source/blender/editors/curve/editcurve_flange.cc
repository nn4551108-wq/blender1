/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Flange, hem and gap: three construction steps on an open edge, replayable like blend and match.
 *
 * - Flange: a ruled surface between the edge and its offset by a length, in a direction turned by
 *   an angle about the edge. Its role is flange, so the seam to its parent asks G0 only: the bend
 *   is meant.
 * - Hem: a flange folded back over itself by the material thickness, two or three ruled segments
 *   in one surface (C0 at the folds). A round outer fold is the existing fillet.
 * - Gap: no surface. It measures two open edges against a nominal width: the width in the tangent
 *   plane, the flush along the average normal, and the angle between the two tangent planes. Its
 *   ticks draw with the shared edges; the strip between the edges is only drawn, never sewn in.
 *
 * Each runs in Object Mode on world-space surfaces and keeps its settings in its step.
 */

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstring>

#include "DNA_curve_types.h"
#include "DNA_layer_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_space_types.h"
#include "DNA_view3d_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_layer.hh"
#include "BKE_main.hh"
#include "BKE_nurbs_deriv.hh"
#include "BKE_nurbs_quality.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"

#include "DEG_depsgraph.hh"

#include "ED_screen.hh"
#include "ED_space_api.hh"

#include "GPU_immediate.hh"
#include "GPU_state.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "curve_intern.hh"
#include "editcurve_match.hh"
#include "GEO_sheet_surface_flange.hh"

namespace blender {
using namespace surface_flange;

static const EnumPropertyItem side_items[] = {
    {FL_SIDE_AUTO, "AUTO", 0, "Auto", "The open edge nearest the 3D cursor"},
    {FL_SIDE_U0, "U_START", 0, "U Start", ""},
    {FL_SIDE_U1, "U_END", 0, "U End", ""},
    {FL_SIDE_V0, "V_START", 0, "V Start", ""},
    {FL_SIDE_V1, "V_END", 0, "V End", ""},
    {0, nullptr, 0, nullptr, nullptr},
};

/** An edge station: point, unit along tangent, unit outward tangent in the tangent plane, normal. */
/** The open side of \a nu whose middle is nearest \a near. */
static int nearest_side(const Object *ob, Nurb *nu, const float3 &near)
{
  int sides[8];
  const int n = ED_patch_list_sides(nu, sides, 8);
  int best = -1;
  float best_d = FLT_MAX;
  for (int i = 0; i < n; i++) {
    if (sides[i] > FL_SIDE_V1) {
      continue;
    }
    EdgeFrame f;
    if (edge_frame(ob, nu, sides[i], 0.5f, f) && math::distance(f.p, near) < best_d) {
      best_d = math::distance(f.p, near);
      best = sides[i];
    }
  }
  return best;
}

/** The step's input surface and the side it names (AUTO resolved and written back). */
static bool step_source(bContext *C, wmOperator *op, Object **r_ob, Nurb **r_nu, int &r_side, const bool replay)
{
  const char *err = "Select a NURBS surface";
  if (replay) {
    Vector<EdSurfPick> picks;
    if (!ed_curve_history_replay_picks(picks) || picks[0].nu == nullptr || picks[0].nu->pntsv < 2) {
      BKE_report(op->reports, RPT_ERROR, "History step is missing its surface");
      return false;
    }
    *r_ob = picks[0].ob;
    *r_nu = picks[0].nu;
    return true;
  }
  if (!ed_surface_object_mode(C)) {
    BKE_report(op->reports, RPT_ERROR, "Run in Object Mode");
    return false;
  }
  if (!ed_surface_active(C, r_ob, r_nu, &err) || (*r_nu)->pntsv < 2) {
    BKE_report(op->reports, RPT_ERROR, err);
    return false;
  }
  if (r_side == FL_SIDE_AUTO) {
    const Scene *scene = CTX_data_scene(C);
    r_side = nearest_side(*r_ob, *r_nu, float3(scene->cursor.location));
    if (r_side < 0) {
      BKE_report(op->reports, RPT_ERROR, "The surface has no open edge");
      return false;
    }
  }
  return true;
}

/** Put the flange role on what a step made, on its curve and in its step. */
static void mark_flange(Object *out)
{
  if (out == nullptr || out->data == nullptr) {
    return;
  }
  id_cast<Curve *>(out->data)->surf_role = CU_SURF_ROLE_FLANGE;
  if (CurveHistStep *step = ed_curve_history_replay_step()) {
    step->out_role = CU_SURF_ROLE_FLANGE;
  }
}

/* -------------------------------------------------------------------- */
/** \name Flange
 * \{ */

wmOperatorStatus ED_surface_flange_exec(bContext *C, wmOperator *op)
{
  const bool replay = ed_curve_history_replaying();
  int side = replay ? ed_curve_history_replay_step()->param_operation : RNA_enum_get(op->ptr, "edge");
  Object *ob = nullptr;
  Nurb *src = nullptr;
  if (!step_source(C, op, &ob, &src, side, replay)) {
    return OPERATOR_CANCELLED;
  }
  float length, angle;
  int mode;
  float3 vec;
  if (replay) {
    /* Length and angle go through the step's dimensions, so a dimension or an expression drives
     * them as it drives a fillet radius. */
    const CurveHistStep *step = ed_curve_history_replay_step();
    const float frame = float(CTX_data_scene(C)->r.cfra);
    length = ed_curve_history_radius(CTX_data_main(C), step, frame);
    angle = ed_curve_history_angle(step, frame);
    mode = step->param_profile;
    vec = float3(step->extrude_dir);
  }
  else {
    length = RNA_float_get(op->ptr, "length");
    angle = RNA_float_get(op->ptr, "angle");
    mode = RNA_enum_get(op->ptr, "direction");
    RNA_float_get_array(op->ptr, "vector", vec);
    EdCurveHistParams hp = {};
    hp.radius = length;
    hp.angle = angle;
    hp.profile = mode;
    hp.operation = side;
    copy_v3_v3(hp.dir, vec);
    hp.clamp_end = -1;
    Vector<EdSurfPick> inputs;
    inputs.append({ob, src});
    if (ed_curve_history_append(C, CU_HIST_FLANGE, inputs, hp)) {
      const wmOperatorStatus st = ed_curve_history_replay(C, op);
      if (st == OPERATOR_FINISHED) {
        return st;
      }
      ed_curve_history_pop_appended();
    }
  }
  const char *err = "Flange failed";
  Nurb *nu = surface_flange::build_flange(ob, src, side, length, angle, mode, vec, &err);
  if (nu == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Object *out = ed_curve_history_finish_surface(C, ob, nu, "Flange");
  if (out == nullptr) {
    BKE_nurb_free(nu);
    BKE_report(op->reports, RPT_ERROR, "Could not create the flange object");
    return OPERATOR_CANCELLED;
  }
  mark_flange(out);
  BKE_reportf(op->reports, RPT_INFO, "Flange %.4g long at %.1f degrees, role flange (G0 to its edge)", length,
              RAD2DEGF(angle));
  return OPERATOR_FINISHED;
}

/** The flange settings;  angle_default is where the angle starts. */
static void def_flange_props(wmOperatorType *ot, const float angle_default)
{
  static const EnumPropertyItem dir_items[] = {
      {FL_DIR_NORMAL, "NORMAL", 0, "Normal Side", "Turn from the surface's own continuation toward its normal"},
      {FL_DIR_REVERSE, "REVERSE", 0, "Reverse Side", "Turn from the continuation away from the normal"},
      {FL_DIR_VECTOR, "VECTOR", 0, "Vector", "Start from a world direction (square to the edge), turned by the angle"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "edge", side_items, FL_SIDE_AUTO, "Edge", "The open edge to flange");
  RNA_def_float_distance(ot->srna, "length", 0.01f, 0.0f, FLT_MAX, "Length", "", 0.0f, 1.0f);
  PropertyRNA *prop = RNA_def_float_rotation(ot->srna, "angle", 0, nullptr, -float(M_PI), float(M_PI), "Angle",
                                             "Turn about the edge from the start direction", -float(M_PI),
                                             float(M_PI));
  RNA_def_property_float_default(prop, angle_default);
  RNA_def_enum(ot->srna, "direction", dir_items, FL_DIR_NORMAL, "Direction", "");
  RNA_def_float_vector(ot->srna, "vector", 3, nullptr, -FLT_MAX, FLT_MAX, "Vector",
                       "World direction for the Vector start", -1.0f, 1.0f);
}

void SURFACE_OT_flange(wmOperatorType *ot)
{
  ot->name = "Flange";
  ot->idname = "SURFACE_OT_flange";
  ot->description =
      "A ruled flange on an open edge: a length, an angle about the edge and a direction. Its role "
      "is flange, so the seam asks G0 only. A construction step: replay keeps it";
  ot->exec = ED_surface_flange_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  /* A flange stands square to its panel unless told otherwise. */
  def_flange_props(ot, float(M_PI_2));
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Hem
 * \{ */

wmOperatorStatus ED_surface_hem_exec(bContext *C, wmOperator *op)
{
  const bool replay = ed_curve_history_replaying();
  int side = replay ? ed_curve_history_replay_step()->param_operation : RNA_enum_get(op->ptr, "edge");
  Object *ob = nullptr;
  Nurb *src = nullptr;
  if (!step_source(C, op, &ob, &src, side, replay)) {
    return OPERATOR_CANCELLED;
  }
  float length, angle, thickness, back;
  int mode, segments;
  bool flip;
  float3 vec;
  if (replay) {
    const CurveHistStep *step = ed_curve_history_replay_step();
    const float frame = float(CTX_data_scene(C)->r.cfra);
    length = ed_curve_history_radius(CTX_data_main(C), step, frame);
    angle = ed_curve_history_angle(step, frame);
    thickness = ed_curve_history_depth(step, frame);
    back = step->patch_tension;
    mode = step->param_profile;
    segments = ed_curve_history_count(step, frame);
    flip = step->param_reverse != 0;
    vec = float3(step->extrude_dir);
  }
  else {
    length = RNA_float_get(op->ptr, "length");
    angle = RNA_float_get(op->ptr, "angle");
    thickness = RNA_float_get(op->ptr, "thickness");
    back = RNA_float_get(op->ptr, "return_length");
    mode = RNA_enum_get(op->ptr, "direction");
    segments = RNA_int_get(op->ptr, "segments");
    flip = RNA_boolean_get(op->ptr, "flip");
    RNA_float_get_array(op->ptr, "vector", vec);
    EdCurveHistParams hp = {};
    hp.radius = length;
    hp.angle = angle;
    hp.depth = thickness;
    hp.tension = back;
    hp.profile = mode;
    hp.count = segments;
    hp.reverse = flip ? 1 : 0;
    hp.operation = side;
    copy_v3_v3(hp.dir, vec);
    hp.clamp_end = -1;
    Vector<EdSurfPick> inputs;
    inputs.append({ob, src});
    if (ed_curve_history_append(C, CU_HIST_HEM, inputs, hp)) {
      const wmOperatorStatus st = ed_curve_history_replay(C, op);
      if (st == OPERATOR_FINISHED) {
        return st;
      }
      ed_curve_history_pop_appended();
    }
  }
  const char *err = "Hem failed";
  Nurb *nu = surface_flange::build_hem(ob, src, side, length, angle, thickness, back,
                                      mode, segments, flip, vec, &err);
  if (nu == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Object *out = ed_curve_history_finish_surface(C, ob, nu, "Hem");
  if (out == nullptr) {
    BKE_nurb_free(nu);
    BKE_report(op->reports, RPT_ERROR, "Could not create the hem object");
    return OPERATOR_CANCELLED;
  }
  mark_flange(out);
  BKE_reportf(op->reports, RPT_INFO, "Hem of %d segments: flange %.4g, thickness %.4g, return %.4g", (segments >= 3) ? 3 : 2,
              length, thickness, back);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_hem(wmOperatorType *ot)
{
  ot->name = "Hem";
  ot->idname = "SURFACE_OT_hem";
  ot->description =
      "A flange folded back by the material thickness: two ruled segments (the return leg closing "
      "onto the tip) or three (with a square nose). A round outer fold is a fillet afterwards. A "
      "construction step";
  ot->exec = ED_surface_hem_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  /* A hem folds flat: its flange goes on in the panel's own direction. */
  def_flange_props(ot, 0.0f);
  RNA_def_float_distance(ot->srna, "thickness", 0.0008f, 0.0f, FLT_MAX, "Thickness", "Material thickness",
                         0.0f, 0.01f);
  RNA_def_float_distance(ot->srna, "return_length", 0.0f, 0.0f, FLT_MAX, "Return Length",
                         "Length of the folded-back leg; zero is the flange length less the thickness", 0.0f, 1.0f);
  RNA_def_int(ot->srna, "segments", 3, 2, 3, "Segments", "Two: the return leg closes onto the tip. Three: a nose",
              2, 3);
  RNA_def_boolean(ot->srna, "flip", false, "Flip", "Fold to the other side of the flange");
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Gap
 * \{ */

struct GapStation {
  float3 a, b;
  float width = 0.0f, flush = 0.0f, angle = 0.0f;
};

struct GapMeasure {
  Vector<GapStation> stations;
  float nominal = 0.0f, tol = 0.0f;
  float width_min = FLT_MAX, width_max = 0.0f, width_mean = 0.0f;
  float flush_max = 0.0f, angle_max = 0.0f;
  /** Fraction along the first edge of the width farthest from nominal. */
  float worst_at = 0.0f;
  bool ok = false;
};

/** The closest point on side \a side of \a nu to \a p: coarse samples, then a golden search. */
static float closest_on_side(const Object *ob, const Nurb *nu, const int side, const float3 &p, EdgeFrame &r)
{
  constexpr int coarse = 128;
  float best_t = 0.0f, best = FLT_MAX;
  EdgeFrame f;
  for (int i = 0; i <= coarse; i++) {
    const float t = float(i) / float(coarse);
    if (edge_frame(ob, nu, side, t, f) && math::distance(f.p, p) < best) {
      best = math::distance(f.p, p);
      best_t = t;
    }
  }
  float lo = std::max(best_t - 1.0f / coarse, 0.0f), hi = std::min(best_t + 1.0f / coarse, 1.0f);
  const float g = 0.6180339887f;
  for (int it = 0; it < 40; it++) {
    const float x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo);
    EdgeFrame f1, f2;
    const float d1 = edge_frame(ob, nu, side, x1, f1) ? math::distance(f1.p, p) : FLT_MAX;
    const float d2 = edge_frame(ob, nu, side, x2, f2) ? math::distance(f2.p, p) : FLT_MAX;
    if (d1 < d2) {
      hi = x2;
    }
    else {
      lo = x1;
    }
  }
  edge_frame(ob, nu, side, 0.5f * (lo + hi), r);
  return math::distance(r.p, p);
}

static bool gap_measure(const Object *ob_a,
                        const Nurb *nu_a,
                        const int side_a,
                        const Object *ob_b,
                        const Nurb *nu_b,
                        const int side_b,
                        const float nominal,
                        const float tol,
                        GapMeasure &r)
{
  r = GapMeasure();
  r.nominal = nominal;
  r.tol = tol > 0.0f ? tol : 0.1f * nominal;
  constexpr int n = 33;
  double sum = 0.0;
  float worst = -1.0f;
  for (int i = 0; i < n; i++) {
    const float t = float(i) / float(n - 1);
    EdgeFrame fa, fb;
    if (!edge_frame(ob_a, nu_a, side_a, t, fa)) {
      continue;
    }
    closest_on_side(ob_b, nu_b, side_b, fa.p, fb);
    float3 nb = fb.n;
    if (math::dot(nb, fa.n) < 0.0f) {
      nb = -nb;
    }
    const float3 avg = math::normalize(fa.n + nb);
    const float3 d = fb.p - fa.p;
    GapStation s;
    s.a = fa.p;
    s.b = fb.p;
    s.flush = math::dot(d, avg);
    s.width = math::length(d - avg * s.flush);
    s.angle = std::atan2(math::length(math::cross(fa.n, nb)), math::dot(fa.n, nb));
    r.width_min = std::min(r.width_min, s.width);
    r.width_max = std::max(r.width_max, s.width);
    r.flush_max = std::max(r.flush_max, std::fabs(s.flush));
    r.angle_max = std::max(r.angle_max, s.angle);
    if (std::fabs(s.width - nominal) > worst) {
      worst = std::fabs(s.width - nominal);
      r.worst_at = t;
    }
    sum += s.width;
    r.stations.append(s);
  }
  if (r.stations.is_empty()) {
    return false;
  }
  r.width_mean = float(sum / double(r.stations.size()));
  r.ok = true;
  return true;
}

/** The pair of open sides of two surfaces whose ends are closest. */
static bool nearest_pair(const Object *ob_a, Nurb *nu_a, const Object *ob_b, Nurb *nu_b, int &r_a, int &r_b)
{
  int sa[8], sb[8];
  const int na = ED_patch_list_sides(nu_a, sa, 8), nb = ED_patch_list_sides(nu_b, sb, 8);
  float best = FLT_MAX;
  for (int i = 0; i < na; i++) {
    for (int j = 0; j < nb; j++) {
      if (sa[i] > FL_SIDE_V1 || sb[j] > FL_SIDE_V1) {
        continue;
      }
      EdgeFrame a0, a1, am, b0, b1, bm;
      if (!edge_frame(ob_a, nu_a, sa[i], 0.0f, a0) || !edge_frame(ob_a, nu_a, sa[i], 1.0f, a1) ||
          !edge_frame(ob_a, nu_a, sa[i], 0.5f, am) || !edge_frame(ob_b, nu_b, sb[j], 0.0f, b0) ||
          !edge_frame(ob_b, nu_b, sb[j], 1.0f, b1) || !edge_frame(ob_b, nu_b, sb[j], 0.5f, bm))
      {
        continue;
      }
      const float score = math::distance(am.p, bm.p) +
                          std::min(math::distance(a0.p, b0.p) + math::distance(a1.p, b1.p),
                                   math::distance(a0.p, b1.p) + math::distance(a1.p, b0.p));
      if (score < best) {
        best = score;
        r_a = sa[i];
        r_b = sb[j];
      }
    }
  }
  return best < FLT_MAX;
}

wmOperatorStatus ED_surface_gap_exec(bContext *C, wmOperator *op)
{
  const bool replay = ed_curve_history_replaying();
  Object *ob_a = nullptr, *ob_b = nullptr;
  Nurb *nu_a = nullptr, *nu_b = nullptr;
  const char *err = "Gap failed";
  if (!replay && !ed_surface_object_mode(C)) {
    BKE_report(op->reports, RPT_ERROR, "Run in Object Mode");
    return OPERATOR_CANCELLED;
  }
  if (!ed_surf_pair_find(C, &ob_a, &nu_a, &ob_b, &nu_b, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  int side_a, side_b;
  float nominal, tol;
  if (replay) {
    const CurveHistStep *step = ed_curve_history_replay_step();
    const float frame = float(CTX_data_scene(C)->r.cfra);
    side_a = step->param_operation;
    side_b = step->param_reverse;
    nominal = ed_curve_history_radius(CTX_data_main(C), step, frame);
    tol = ed_curve_history_depth(step, frame);
  }
  else {
    side_a = RNA_enum_get(op->ptr, "edge");
    side_b = RNA_enum_get(op->ptr, "target_edge");
    nominal = RNA_float_get(op->ptr, "nominal");
    tol = RNA_float_get(op->ptr, "tolerance");
    if (side_a == FL_SIDE_AUTO || side_b == FL_SIDE_AUTO) {
      int a = 0, b = 0;
      if (!nearest_pair(ob_a, nu_a, ob_b, nu_b, a, b)) {
        BKE_report(op->reports, RPT_ERROR, "Could not find two open edges facing each other");
        return OPERATOR_CANCELLED;
      }
      side_a = (side_a == FL_SIDE_AUTO) ? a : side_a;
      side_b = (side_b == FL_SIDE_AUTO) ? b : side_b;
    }
    EdCurveHistParams hp = {};
    hp.radius = nominal;
    hp.depth = tol;
    hp.operation = side_a;
    hp.reverse = side_b;
    hp.clamp_end = -1;
    Vector<EdSurfPick> inputs;
    inputs.append({ob_a, nu_a});
    inputs.append({ob_b, nu_b});
    if (ed_curve_history_append(C, CU_HIST_GAP, inputs, hp)) {
      const wmOperatorStatus st = ed_curve_history_replay(C, op);
      if (st == OPERATOR_FINISHED) {
        WM_main_add_notifier(NC_OBJECT | ND_DRAW, nullptr);
        return st;
      }
      ed_curve_history_pop_appended();
    }
  }
  GapMeasure m;
  if (!gap_measure(ob_a, nu_a, side_a, ob_b, nu_b, side_b, nominal, tol, m)) {
    BKE_report(op->reports, RPT_ERROR, "Could not measure the two edges");
    return OPERATOR_CANCELLED;
  }
  const bool within = m.width_min >= nominal - m.tol && m.width_max <= nominal + m.tol;
  BKE_reportf(op->reports,
              within ? RPT_INFO : RPT_WARNING,
              "Gap width %.4g to %.4g (mean %.4g) against %.4g ± %.3g%s, worst at %.2f; flush up to %.4g; "
              "angle up to %.3f deg",
              m.width_min,
              m.width_max,
              m.width_mean,
              nominal,
              m.tol,
              within ? "" : ", OUT",
              m.worst_at,
              m.flush_max,
              RAD2DEGF(m.angle_max));
  return OPERATOR_FINISHED;
}

void SURFACE_OT_gap(wmOperatorType *ot)
{
  ot->name = "Gap";
  ot->idname = "SURFACE_OT_gap";
  ot->description =
      "Measure the gap between two open edges against a nominal width: the width in the tangent "
      "plane, the flush along the average normal and the angle between the surfaces. A "
      "construction step with no surface; its ticks draw with the shared edges";
  ot->exec = ED_surface_gap_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna, "edge", side_items, FL_SIDE_AUTO, "Edge", "Edge of the first surface");
  RNA_def_enum(ot->srna, "target_edge", side_items, FL_SIDE_AUTO, "Target Edge", "Edge of the second surface");
  RNA_def_float_distance(ot->srna, "nominal", 0.004f, 0.0f, FLT_MAX, "Nominal Width", "", 0.0f, 0.1f);
  RNA_def_float_distance(ot->srna, "tolerance", 0.0f, 0.0f, FLT_MAX, "Tolerance",
                         "How far the width may be off nominal; zero is a tenth of it", 0.0f, 0.01f);
}

/** The gap steps of the visible surfaces, as ticks across the gap colored by the width. */
static void gap_draw(const bContext *C, ARegion * /*region*/, void * /*arg*/)
{
  const View3D *v3d = CTX_wm_view3d(C);
  Main *bmain = CTX_data_main(C);
  if (v3d == nullptr || bmain == nullptr || (v3d->overlay.flag & V3D_OVERLAY_SURF_EDGES) == 0) {
    return;
  }
  Vector<std::pair<float3, float3>> lines;
  Vector<float4> colors;
  for (Curve &cu : bmain->curves) {
    for (CurveHistStep &step : cu.hist_steps) {
      if (step.type != CU_HIST_GAP || (step.flag & CU_HIST_SUPPRESSED)) {
        continue;
      }
      const CurveHistInput *ia = static_cast<const CurveHistInput *>(step.inputs.first_);
      const CurveHistInput *ib = ia ? ia->next : nullptr;
      EdSurfPick pa{nullptr, nullptr}, pb{nullptr, nullptr};
      if (ib == nullptr || !ed_curve_history_input_pick(ia, pa) || !ed_curve_history_input_pick(ib, pb) ||
          pa.nu == nullptr || pb.nu == nullptr)
      {
        continue;
      }
      GapMeasure m;
      const float frame = float(CTX_data_scene(C)->r.cfra);
      if (!gap_measure(pa.ob, pa.nu, step.param_operation, pb.ob, pb.nu, step.param_reverse,
                       ed_curve_history_radius(bmain, &step, frame), ed_curve_history_depth(&step, frame), m))
      {
        continue;
      }
      for (const GapStation &s : m.stations) {
        const float off = (s.width - m.nominal) / std::max(m.tol, 1.0e-12f);
        float4 c(0.25f, 0.85f, 0.3f, 1.0f);
        if (off > 1.0f) {
          c = float4(0.95f, 0.25f, 0.15f, 1.0f);
        }
        else if (off < -1.0f) {
          c = float4(0.2f, 0.45f, 0.95f, 1.0f);
        }
        lines.append({s.a, s.b});
        colors.append(c);
      }
    }
  }
  if (lines.is_empty()) {
    return;
  }
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_line_width(2.0f);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  const uint col = GPU_vertformat_attr_add(format, "color", gpu::VertAttrType::SFLOAT_32_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_SMOOTH_COLOR);
  immBegin(GPU_PRIM_LINES, uint(lines.size() * 2));
  for (const int i : lines.index_range()) {
    immAttr4fv(col, colors[i]);
    immVertex3fv(pos, lines[i].first);
    immAttr4fv(col, colors[i]);
    immVertex3fv(pos, lines[i].second);
  }
  immEnd();
  immUnbindProgram();
  GPU_line_width(1.0f);
  GPU_blend(GPU_BLEND_NONE);
}

void ED_surface_gap_draw_register()
{
  SpaceType *st = BKE_spacetype_from_id(SPACE_VIEW3D);
  ARegionType *art = st ? BKE_regiontype_from_id(st, RGN_TYPE_WINDOW) : nullptr;
  if (art != nullptr) {
    ED_region_draw_cb_activate(art, gap_draw, nullptr, REGION_DRAW_POST_VIEW);
  }
}

/** \} */

}  // namespace blender
