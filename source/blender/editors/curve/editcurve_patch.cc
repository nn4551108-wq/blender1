/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Four-sided NURBS patch. Boundary rows reuse the match/blend construction
 * (Greville fit, lambda-scaled cross derivatives). Interior control points
 * minimize the thin-plate energy
 * \f$\int\int(\|S_{uu}\|^2 + 2\|S_{uv}\|^2 + \|S_{vv}\|^2)\,du\,dv\f$,
 * which is a quadratic form on a clamped knot vector and reduces to a
 * linear system. The Coons control net is the initial interior and the
 * fallback when that system is singular.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "DNA_curve_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_windowmanager_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_base.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_utildefines.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_global.hh"
#include "BKE_displist.h"
#include "BKE_idprop.hh"
#include "BKE_mesh.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"

#include "DEG_depsgraph.hh"

#include "DNA_ID.h"

#include "MEM_guardedalloc.h"

#include "ED_screen.hh"
#include "ED_space_api.hh"
#include "ED_view3d.hh"

#include "GPU_immediate.hh"
#include "GPU_matrix.hh"
#include "GPU_state.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"
#include "RNA_types.hh"

#include "curve_intern.hh"
#include "editcurve_match.hh"
#include "view_chip.hh"

#include "BLI_math_base_c.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector_c.hh"
#include "GEO_sheet_patch_fill.hh"

namespace blender {
static const char *NOTE_CURVE_G0 =
    "A curve boundary has no cross-derivative, so that edge stays at G0";
static const char *NOTE_BRIDGE =
    "The four boundaries do not meet; the patch bridges the gaps";
static const char *NOTE_RAISED =
    "Raised the control-point count so the degree and the continuity rows fit";
static const char *NOTE_NO_FREE =
    "No free interior points, so the patch is fixed by the boundary rows";
static const char *NOTE_SINGULAR =
    "The energy system was singular, so the interior stays on the Coons patch";

static const EnumPropertyItem patch_continuity_items[] = {
    {0, "G0", 0, "G0", "Position"},
    {1, "G1", 0, "G1", "Tangent plane"},
    {2, "G2", 0, "G2", "Curvature"},
    {0, nullptr, 0, nullptr, nullptr},
};

/** Side \a side of a surface boundary, or for -1 its open side whose middle is nearest \a near. */
static int input_side(const PatchSrc &src, int side, const float near[3], float r_co[3])
{
  float d1[3], d2[3];
  int sides[5];
  int n = 0;
  if (side >= 0 && side < 4) {
    sides[n++] = side;
  }
  else {
    n = ED_patch_list_sides(src.nu, sides, 5);
    if (n == 0) {
      for (int s = 0; s < 4; s++) {
        sides[n++] = s;
      }
    }
  }
  float best = FLT_MAX;
  int found = -1;
  for (int i = 0; i < n; i++) {
    float p[3];
    if (!sample_raw(src, sides[i], 0.5f, p, d1, d2)) {
      continue;
    }
    const float d = (near != nullptr) ? len_squared_v3v3(p, near) : 0.0f;
    if (d < best) {
      best = d;
      copy_v3_v3(r_co, p);
      found = sides[i];
    }
  }
  return found;
}

bool ED_patch_input_anchor(Object *ob, Nurb *nu, int side, const float near[3], float r_co[3], bool *r_curve)
{
  if (ob == nullptr || nu == nullptr) {
    return false;
  }
  PatchSrc src;
  src.ob = ob;
  src.nu = nu;
  src.curve = nu->pntsv <= 1;
  *r_curve = src.curve;
  if (src.curve) {
    float d1[3], d2[3];
    return sample_raw(src, 0, 0.5f, r_co, d1, d2);
  }
  return input_side(src, side, near, r_co) >= 0;
}

bool ED_patch_input_deviation(Object *ob,
                              Nurb *nu,
                              int side,
                              const float near[3],
                              Object *ob_out,
                              const Nurb *nu_out,
                              EdSeamDeviation &r)
{
  if (ob == nullptr || nu == nullptr) {
    return false;
  }
  PatchSrc src;
  src.ob = ob;
  src.nu = nu;
  src.curve = nu->pntsv <= 1;
  float co[3];
  const int chosen = src.curve ? 0 : input_side(src, side, near, co);
  if (chosen < 0) {
    return false;
  }
  constexpr int samples = 25;
  Vector<float3> pts;
  for (int i = 0; i < samples; i++) {
    float p[3], d1[3], d2[3];
    if (sample_raw(src, chosen, float(i) / float(samples - 1), p, d1, d2)) {
      pts.append(float3(p));
    }
  }
  return ED_surface_seam_deviation(pts, src.curve ? nullptr : ob, src.curve ? nullptr : nu, ob_out, nu_out, r);
}

static bool collect_sources(bContext *C, PatchSrc *src, int &n, const int continuity[16], const char **r_err)
{
  Vector<EdSurfPick> curves;
  Vector<EdSurfPick> surfs;
  Vector<EdSurfPick> all;
  if (ed_curve_history_replaying()) {
    if (!ed_curve_history_replay_picks(all)) {
      *r_err = "History step is missing its patch inputs";
      return false;
    }
  }
  else {
    ed_surface_collect(C, curves, surfs);
    for (const EdSurfPick &pick : curves) {
      all.append(pick);
    }
    for (const EdSurfPick &pick : surfs) {
      all.append(pick);
    }
  }
  if (all.size() < 2 || all.size() > 16) {
    *r_err = "Select two to sixteen curves, or three to twelve surfaces";
    return false;
  }
  n = int(all.size());
  int surfaces = 0;
  for (int i = 0; i < n; i++) {
    src[i].ob = all[i].ob;
    src[i].nu = all[i].nu;
    src[i].curve = all[i].nu->pntsv <= 1;
    src[i].continuity = clamp_i(continuity[i], 0, 2);
    if (src[i].curve) {
      if (src[i].nu->pntsu < 2 || (src[i].nu->flagu & CU_NURB_CYCLIC) != 0) {
        *r_err = "A boundary curve is closed or too short";
        return false;
      }
      if (src[i].continuity > 0) {
        src[i].continuity = 0;
      }
    }
    else {
      surfaces++;
      int sides[5];
      if (ED_patch_list_sides(src[i].nu, sides, 5) <= 0) {
        *r_err = "A surface has no open boundary";
        return false;
      }
    }
  }
  if (surfaces > 0 && n < 3) {
    *r_err = "Select three to twelve surfaces";
    return false;
  }
  return true;
}

static float undirected_gap(const PatchCand &p, const PatchCand &q)
{
  return min_ff(len_v3v3(p.a, q.a) + len_v3v3(p.b, q.b), len_v3v3(p.a, q.b) + len_v3v3(p.b, q.a));
}

static double plate_energy(const double *Gu0,
                           const double *Gu1,
                           const double *Gu2,
                           const double *Gv0,
                           const double *Gv1,
                           const double *Gv2,
                           const Nurb *nu)
{
  const int nu_u = nu->pntsu;
  const int nu_v = nu->pntsv;
  double energy = 0.0;
  for (int j = 0; j < nu_v; j++) {
    for (int i = 0; i < nu_u; i++) {
      const float *pij = nu->bp[j * nu_u + i].vec;
      for (int l = 0; l < nu_v; l++) {
        for (int k = 0; k < nu_u; k++) {
          const double c = energy_coeff(Gu0, Gu1, Gu2, Gv0, Gv1, Gv2, nu_u, nu_v, i, j, k, l);
          if (c == 0.0) {
            continue;
          }
          const float *pkl = nu->bp[l * nu_u + k].vec;
          energy += c * (double(pij[0]) * double(pkl[0]) + double(pij[1]) * double(pkl[1]) +
                         double(pij[2]) * double(pkl[2]));
        }
      }
    }
  }
  return energy;
}

static void boundary_uv(float s, float &u, float &v, bool &deriv_u, float &sign)
{
  s = s - 4.0f * floorf(s / 4.0f);
  if (s < 0.0f) {
    s += 4.0f;
  }
  if (s < 1.0f) {
    u = s;
    v = 0.0f;
    deriv_u = false;
    sign = 1.0f;
  }
  else if (s < 2.0f) {
    u = 1.0f;
    v = s - 1.0f;
    deriv_u = true;
    sign = -1.0f;
  }
  else if (s < 3.0f) {
    u = 3.0f - s;
    v = 1.0f;
    deriv_u = false;
    sign = -1.0f;
  }
  else {
    u = 0.0f;
    v = 4.0f - s;
    deriv_u = true;
    sign = 1.0f;
  }
}

/** #build_patch_fill_sources over the given sides, or else over what the user picked. */
static Nurb *build_patch_fill(bContext *C,
                              const int degree_in,
                              const int points_u_in,
                              const int points_v_in,
                              const int continuity_in[16],
                              const float tangent_scale,
                              const float tension,
                              const int uv_flow,
                              const float tol_g0,
                              const float tol_g1,
                              const bool quad_corners,
                              const Vector<PatchPoint> &points,
                              const int energy_mode,
                              PatchNotes &notes,
                              PatchStats &stats,
                              const char **r_err,
                              const PatchGiven *given = nullptr,
                              const bool one_trimmed = false)
{
  PatchSrc src[16];
  int nsrc = 0;
  if (given != nullptr) {
    std::copy_n(given->src, 4, src);
    nsrc = 4;
  }
  else if (!collect_sources(C, src, nsrc, continuity_in, r_err)) {
    return nullptr;
  }
  return build_patch_fill_sources(src,
                                  nsrc,
                                  degree_in,
                                  points_u_in,
                                  points_v_in,
                                  continuity_in,
                                  tangent_scale,
                                  tension,
                                  uv_flow,
                                  tol_g0,
                                  tol_g1,
                                  quad_corners,
                                  points,
                                  energy_mode,
                                  notes,
                                  stats,
                                  r_err,
                                  given,
                                  one_trimmed);
}

static void id_set_float(ID *id, const char *name, const float value)
{
  IDProperty *group = IDP_EnsureProperties(id);
  IDPropertyTemplate val{};
  val.f = value;
  IDProperty *prop = IDP_New(IDP_FLOAT, &val, name);
  IDP_ReplaceInGroup(group, prop);
}

static void id_set_int(ID *id, const char *name, const int value)
{
  IDProperty *group = IDP_EnsureProperties(id);
  IDPropertyTemplate val{};
  val.i = value;
  IDProperty *prop = IDP_New(IDP_INT, &val, name);
  IDP_ReplaceInGroup(group, prop);
}

static void id_set_float_array(ID *id, const char *name, const float *data, const int len)
{
  IDProperty *group = IDP_EnsureProperties(id);
  IDProperty *old = IDP_GetPropertyFromGroup(group, name);
  if (len <= 0) {
    if (old != nullptr) {
      IDP_FreeFromGroup(group, old);
    }
    return;
  }
  IDPropertyTemplate val{};
  val.array.len = len;
  val.array.type = IDP_FLOAT;
  IDProperty *prop = IDP_New(IDP_ARRAY, &val, name);
  memcpy(prop->data.pointer, data, sizeof(float) * size_t(len));
  IDP_ReplaceInGroup(group, prop);
}

static void collect_empty_points(bContext *C, Vector<PatchPoint> &points)
{
  if (ed_curve_history_replaying()) {
    if (const CurveHistStep *step = ed_curve_history_replay_step()) {
      for (const CurveHistInput &input : listbase_typed<CurveHistInput>(step->inputs)) {
        if (input.ob && input.role == CU_HIST_INPUT_POINT) {
          float mat[4][4];
          BKE_object_to_mat4(input.ob, mat);
          PatchPoint point;
          copy_v3_v3(point.v, mat[3]);
          points.append(point);
        }
      }
    }
    return;
  }
  Vector<PointerRNA> selected;
  CTX_data_selected_objects(C, &selected);
  for (const PointerRNA &ptr : selected) {
    Object *ob = static_cast<Object *>(ptr.data);
    if (ob == nullptr || ob->type != OB_EMPTY) {
      continue;
    }
    float mat[4][4];
    BKE_object_to_mat4(ob, mat);
    PatchPoint p;
    copy_v3_v3(p.v, mat[3]);
    points.append(p);
  }
}

#include "editcurve_patch_modal.inc"

wmOperatorStatus ED_surface_patch_fill_exec(bContext *C, wmOperator *op)
{
  const bool replaying = ed_curve_history_replaying();
  if (!replaying && ed_sheet_patch_wants(C, op)) {
    return ed_sheet_patch_exec(C, op);
  }
  int continuity[16];
  int degree = 3;
  int points_u = 7;
  int points_v = 7;
  int uv_flow = 0;
  int energy = 0;
  bool planar = false;
  float tangent_scale = 1.0f;
  float tension = 0.0f;
  float tol_g0 = 0.01f;
  float tol_g1 = 0.1f;
  bool quad_corners = false;
  if (replaying) {
    const CurveHistStep *step = ed_curve_history_replay_step();
    if (step == nullptr) {
      BKE_report(op->reports, RPT_ERROR, "Patch history step is missing");
      return OPERATOR_CANCELLED;
    }
    degree = step->patch_degree > 0 ? step->patch_degree : 3;
    points_u = step->patch_points_u > 0 ? int(step->patch_points_u) : 7;
    points_v = step->patch_points_v > 0 ? int(step->patch_points_v) : 7;
    uv_flow = step->patch_uv_flow;
    energy = step->patch_energy;
    planar = step->patch_planar != 0;
    tension = step->patch_tension;
    tol_g0 = step->patch_tol_g0 > 0.0f ? step->patch_tol_g0 : 0.01f;
    tol_g1 = step->patch_tol_g1 > 0.0f ? step->patch_tol_g1 : 0.1f;
    quad_corners = step->patch_quad_corners != 0;
    tangent_scale = step->param_radius > 0.0f ? step->param_radius : 1.0f;
    for (int i = 0; i < 16; i++) {
      continuity[i] = 1;
    }
    int index = 0;
    for (CurveHistInput &in_ref : listbase_typed<CurveHistInput>(step->inputs)) {
      if (index < 16) {
        continuity[index] = int(in_ref.continuity);
      }
      index++;
    }
  }
  else {
    continuity[0] = RNA_enum_get(op->ptr, "continuity_0");
    continuity[1] = RNA_enum_get(op->ptr, "continuity_1");
    continuity[2] = RNA_enum_get(op->ptr, "continuity_2");
    continuity[3] = RNA_enum_get(op->ptr, "continuity_3");
    continuity[4] = RNA_enum_get(op->ptr, "continuity_4");
    continuity[5] = RNA_enum_get(op->ptr, "continuity_5");
    for (int i = 6; i < 16; i++) {
      continuity[i] = continuity[0];
    }
    /* Per input, for any number of inputs: set by the view chips, -1 leaves the setting above. */
    int edges[16];
    RNA_int_get_array(op->ptr, "continuity_edges", edges);
    for (int i = 0; i < 16; i++) {
      if (edges[i] >= 0) {
        continuity[i] = clamp_i(edges[i], 0, 2);
      }
    }
    degree = RNA_int_get(op->ptr, "degree");
    points_u = RNA_int_get(op->ptr, "points_u");
    points_v = RNA_int_get(op->ptr, "points_v");
    uv_flow = RNA_enum_get(op->ptr, "uv_flow");
    energy = RNA_enum_get(op->ptr, "energy");
    tangent_scale = RNA_float_get(op->ptr, "tangent_scale");
    tension = RNA_float_get(op->ptr, "tension");
    tol_g0 = RNA_float_get(op->ptr, "tolerance_g0");
    tol_g1 = RNA_float_get(op->ptr, "tolerance_g1");
    quad_corners = RNA_boolean_get(op->ptr, "quad_corners");
    planar = RNA_enum_get(op->ptr, "preference") == 3;
    Vector<EdSurfPick> curves, surfs, all;
    ed_surface_collect(C, curves, surfs);
    for (const EdSurfPick &pick : curves) {
      all.append(pick);
    }
    for (const EdSurfPick &pick : surfs) {
      all.append(pick);
    }
    /* A curve boundary has no cross-derivative: its edge is G0, and recorded so, so its chip and
     * the history agree. */
    bool curve_asked_smooth = false;
    for (int i = 0; i < std::min(int(all.size()), 16); i++) {
      if (all[i].nu != nullptr && all[i].nu->pntsv <= 1) {
        curve_asked_smooth |= continuity[i] > 0;
        continuity[i] = 0;
      }
    }
    if (curve_asked_smooth) {
      BKE_report(op->reports, RPT_WARNING, NOTE_CURVE_G0);
    }
    if (all.size() >= 3) {
      EdCurveHistParams params = {};
      params.radius = tangent_scale;
      params.tension = tension;
      params.tol_g0 = tol_g0;
      params.tol_g1 = tol_g1;
      params.uv_flow = uv_flow;
      params.degree = degree;
      params.points_u = points_u;
      params.points_v = points_v;
      params.energy = energy;
      params.quad_corners = quad_corners ? 1 : 0;
      params.planar = planar ? 1 : 0;
      params.continuity = continuity;
      params.keep_original = 1;
      Vector<PointerRNA> selected;
      CTX_data_selected_objects(C, &selected);
      for (const PointerRNA &ptr : selected) {
        Object *ob = static_cast<Object *>(ptr.data);
        if (ob && ob->type == OB_EMPTY) {
          all.append({ob, nullptr});
        }
      }
      if (ed_curve_history_append(C, CU_HIST_PATCH, all, params)) {
        const wmOperatorStatus st = ed_curve_history_replay(C, op);
        if (st == OPERATOR_FINISHED) {
          return st;
        }
        ed_curve_history_pop_appended();
      }
    }
  }
  const char *err = "Patch fill failed";
  PatchNotes notes;
  PatchStats stats;
  Vector<PatchPoint> points;
  collect_empty_points(C, points);
  Nurb *nu = build_patch_fill(C,
                              degree,
                              points_u,
                              points_v,
                              continuity,
                              tangent_scale,
                              tension,
                              uv_flow,
                              tol_g0,
                              tol_g1,
                              quad_corners,
                              points,
                              energy,
                              notes,
                              stats,
                              &err);
  if (nu == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (planar) {
    PatchSrc src[16];
    int nsrc = 0;
    if (!collect_sources(C, src, nsrc, continuity, &err) ||
        !sheet_patch_project_planar(nu, src, nsrc, &err))
    {
      free_nurb_chain(nu);
      BKE_report(op->reports, RPT_ERROR, err);
      return OPERATOR_CANCELLED;
    }
  }
  Nurb *extra = nu->next;
  nu->next = nullptr;
  nu->prev = nullptr;
  Object *ob = ed_curve_history_finish_surface(C, nullptr, nu, "Patch Fill");
  if (ob == nullptr || ob->data == nullptr) {
    free_nurb_chain(extra);
    BKE_nurb_free(nu);
    BKE_report(op->reports, RPT_ERROR, "Could not create the patch object");
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const bool joined = extra != nullptr;
  while (extra != nullptr) {
    Nurb *next = extra->next;
    extra->next = nullptr;
    extra->prev = nullptr;
    BLI_addtail(&cu->nurb, extra);
    extra = next;
  }
  if (joined) {
    ed_sheet_note_new_object(C, ob);
    DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
    BKE_curve_batch_cache_dirty_tag(cu, BKE_CURVE_BATCH_DIRTY_ALL);
  }
  id_set_float(&cu->id, "patch_g0", stats.g0);
  id_set_float(&cu->id, "patch_g1", stats.g1);
  id_set_float(&cu->id, "patch_point_error", stats.point_error);
  id_set_int(&cu->id, "patch_trim_edges", stats.trim_edges);
  id_set_int(&cu->id, "patch_free_arcs", stats.free_arcs);
  id_set_float_array(&cu->id,
                     "patch_conflicts",
                     stats.conflicts.data(),
                     int(stats.conflicts.size()));
  BKE_reportf(op->reports,
              RPT_INFO,
              "G0 %.4f, G1 %.4f rad, free arcs %d, trim edges %d",
              stats.g0,
              stats.g1,
              stats.free_arcs,
              stats.trim_edges);
  if (notes.curve_g0) {
    BKE_report(op->reports, RPT_WARNING, NOTE_CURVE_G0);
  }
  if (notes.bridged) {
    BKE_report(op->reports, RPT_WARNING, NOTE_BRIDGE);
  }
  if (notes.raised) {
    BKE_report(op->reports, RPT_WARNING, NOTE_RAISED);
  }
  if (notes.no_free) {
    BKE_report(op->reports, RPT_WARNING, NOTE_NO_FREE);
  }
  if (notes.singular) {
    BKE_report(op->reports, RPT_WARNING, NOTE_SINGULAR);
  }
  if (stats.have_zebra) {
    BKE_reportf(op->reports, RPT_INFO,
                "Zebra variation %.4f, Coons %.4f",
                stats.zebra, stats.zebra_coons);
  }
  return OPERATOR_FINISHED;
}

static Vector<EdSurfPick> patch_construction_inputs(bContext *C, const bool meshes)
{
  Vector<EdSurfPick> curves, surfaces;
  ed_surface_collect(C, curves, surfaces);
  curves.extend(surfaces);
  Vector<PointerRNA> selected;
  CTX_data_selected_objects(C, &selected);
  for (const PointerRNA &ptr : selected) {
    Object *ob = static_cast<Object *>(ptr.data);
    if (ob && (ob->type == OB_EMPTY || (meshes && ob->type == OB_MESH))) {
      curves.append({ob, nullptr});
    }
  }
  return curves;
}

static wmOperatorStatus xnurbs_exec(bContext *C, wmOperator *op)
{
  int continuity[16];
  std::fill_n(continuity, 16, RNA_enum_get(op->ptr, "continuity"));
  if (ed_surface_object_mode(C)) {
    Vector<EdSurfPick> inputs = patch_construction_inputs(C, false);
    EdCurveHistParams p = {};
    p.degree = 3;
    p.points_u = p.points_v = 7;
    p.radius = 1.0f;
    p.tol_g0 = 0.01f;
    p.tol_g1 = 0.1f;
    p.continuity = continuity;
    p.keep_original = 1;
    return ed_surface_construct(C, op, CU_HIST_XNURBS, inputs, p, "XNurbs") ?
               OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  const char *err = "XNurbs failed";
  PatchNotes notes;
  PatchStats stats;
  Vector<PatchPoint> points;
  collect_empty_points(C, points);
  Nurb *nu = build_patch_fill(
      C, 3, 7, 7, continuity, 1.0f, 0.0f, 0, 0.01f, 0.1f, false, points, 0, notes, stats, &err, nullptr, true);
  if (nu == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Object *ob = ed_curve_history_finish_surface(C, nullptr, nu, "XNurbs");
  if (ob == nullptr || ob->data == nullptr) {
    BKE_nurb_free(nu);
    BKE_report(op->reports, RPT_ERROR, "Could not create the surface object");
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  id_set_float(&cu->id, "patch_g0", stats.g0);
  id_set_float(&cu->id, "patch_g1", stats.g1);
  id_set_int(&cu->id, "patch_trim_edges", stats.trim_edges);
  BKE_reportf(op->reports,
              RPT_INFO,
              "G0 %.4f, G1 %.4f rad, %d sides, %d by %d points",
              stats.g0,
              stats.g1,
              stats.trim_edges,
              nu->pntsu,
              nu->pntsv);
  if (notes.curve_g0) {
    BKE_report(op->reports, RPT_WARNING, NOTE_CURVE_G0);
  }
  if (notes.bridged) {
    BKE_report(op->reports, RPT_WARNING, NOTE_BRIDGE);
  }
  return OPERATOR_FINISHED;
}

void SURFACE_OT_xnurbs(wmOperatorType *ot)
{
  ot->name = "XNurbs";
  ot->idname = "SURFACE_OT_xnurbs";
  ot->description =
      "One smoothest surface over a closed loop of any number of selected curves or surface edges: "
      "a cubic B-spline over the loop's plane, trimmed by the loop, whose boundary "
      "is held exactly (G0, and G1 to surface edges) while its thin plate energy is least. "
      "Selected empties are points it passes through";
  ot->exec = xnurbs_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna,
               "continuity",
               patch_continuity_items,
               1,
               "Continuity",
               "At surface edges: G0 position, G1 tangent plane (G2 is held as G1). Curves are G0");
}

void SURFACE_OT_patch_fill(wmOperatorType *ot)
{
  ot->name = "Patch Fill";
  ot->idname = "SURFACE_OT_patch_fill";
  ot->description =
      "Build one tensor NURBS from boundary curves or surface edges by minimizing thin-plate "
      "energy together with G0/G1/G2 penalties. Separated edges get a generated concave arc "
      "between them, so n faces become one trim loop of 2n edges. "
      "Each of the first six selected boundaries has its own G0, G1, or G2 setting. "
      "Later boundaries follow Continuity 1. "
      "An empty is an interior point constraint. "
      "Degree 3 or 5 is typical. The evaluator stores orders below 10, so the maximum degree is 8";
  ot->exec = ED_surface_patch_fill_exec;
  ot->invoke = patch_fill_invoke;
  ot->modal = patch_fill_modal;
  ot->cancel = patch_modal_cancel;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO | OPTYPE_BLOCKING;
  RNA_def_int(ot->srna, "degree", 3, 2, 8, "Degree",
              "Degree in both directions. 3 or 5 is typical", 3, 5);
  RNA_def_int(ot->srna, "points_u", 7, 4, 20, "Points U",
              "Control points across the first pair of opposite edges", 4, 12);
  RNA_def_int(ot->srna, "points_v", 7, 4, 20, "Points V",
              "Control points across the other pair", 4, 12);
  RNA_def_enum(ot->srna, "continuity_0", patch_continuity_items, 1, "Continuity 1",
               "Continuity of the first selected boundary");
  RNA_def_enum(ot->srna, "continuity_1", patch_continuity_items, 1, "Continuity 2",
               "Continuity of the second selected boundary");
  RNA_def_enum(ot->srna, "continuity_2", patch_continuity_items, 1, "Continuity 3",
               "Continuity of the third selected boundary");
  RNA_def_enum(ot->srna, "continuity_3", patch_continuity_items, 1, "Continuity 4",
               "Continuity of the fourth selected boundary");
  RNA_def_enum(ot->srna, "continuity_4", patch_continuity_items, 1, "Continuity 5",
               "Continuity of the fifth selected boundary");
  RNA_def_enum(ot->srna, "continuity_5", patch_continuity_items, 1, "Continuity 6",
               "Continuity of the sixth selected boundary");
  {
    static const int unset[16] = {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
    PropertyRNA *prop = RNA_def_int_array(ot->srna,
                                          "continuity_edges",
                                          16,
                                          unset,
                                          -1,
                                          2,
                                          "Edge Continuity",
                                          "Continuity of each selected boundary, 0 to 2; -1 uses the setting above. "
                                          "The view chips on a patch edit this per edge",
                                          -1,
                                          2);
    /* Levels for the edges of one patch: a new patch starts from the setting above. */
    RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
  }
  RNA_def_float(ot->srna, "tangent_scale", 1.0f, 0.01f, 10.0f, "Tangent Scale",
                "Scales the cross-boundary tangent by the distance between opposite edges", 0.1f, 4.0f);
  static const EnumPropertyItem energy_items[] = {
      {0, "THIN_PLATE", 0, "Thin Plate", "Linear bending energy"},
      {1, "CURVATURE", 0, "Curvature", "Nonlinear curvature variation, with G2 as a penalty"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "energy", energy_items, 0, "Energy",
               "Thin plate is the linear fairness energy. Curvature minimizes curvature variation");
  RNA_def_float(ot->srna, "tension", 0.0f, 0.0f, 10.0f, "Tension",
                "Weight of the membrane energy mixed into the thin plate", 0.0f, 4.0f);
  static const EnumPropertyItem uv_items[] = {
      {0, "NATURAL", 0, "Natural", "No extra UV direction"},
      {1, "NORMAL", 0, "Normal to Curve", "Cross derivative leans toward the opening"},
      {2, "ALIGN", 0, "Align", "Same direction penalty as Normal to Curve"},
      {3, "ALIGN_NEXT", 0, "Align to Next", "Same direction penalty as Normal to Curve"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "uv_flow", uv_items, 0, "UV Flow",
               "Extra direction penalty on edges that have no cross-derivative constraint");
  RNA_def_float(ot->srna, "tolerance_g0", 0.01f, 0.0f, 10.0f, "G0 Tolerance",
                "Position residual that triggers a local knot insertion", 1.0e-4f, 1.0f);
  RNA_def_float(ot->srna, "tolerance_g1", 0.1f, 0.0f, 3.14f, "G1 Tolerance",
                "Angle residual, in radians, that triggers a local knot insertion", 1.0e-3f, 1.0f);
  RNA_def_boolean(ot->srna, "quad_corners", false, "Quad Corners",
                  "Place the four parameter corners on the sharpest turns. "
                  "Off lays the loop around the rectangle by arc length");
  static const EnumPropertyItem method_items[] = {
      {0, "CREATE", 0, "Create", "Generate a patch for the laminar hole"},
      {1, "TRIM_HOLE", 0, "Trim to Hole", "Trim a selected surface to the hole"},
      {2, "TRIM_SHEET", 0, "Trim to Sheet", "Trim the sheet faces to a selected surface"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "method", method_items, 0, "Method",
               "Used when the active object is a sheet with a laminar hole");
  static const EnumPropertyItem topol_items[] = {
      {0, "SINGLE", 0, "Single", "One face, or fail"},
      {1, "MINIMAL", 0, "Minimal", "Fewer faces when one face misses the tolerance"},
      {2, "MULTIPLE", 0, "Multiple", "One face per boundary edge when one face is not used"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "topology", topol_items, 0, "Faces",
               "How many faces the sheet hole may become");
  static const EnumPropertyItem pref_items[] = {
      {0, "SMOOTH", 0, "Smooth", "Match the boundary smoothness"},
      {1, "NON_SMOOTH", 0, "Non-smooth", "Position only"},
      {2, "PLANE_ONLY", 0, "Plane Only", "Fail when the hole is not planar"},
      {3, "PREFER_PLANE", 0, "Prefer Plane", "Use a plane when the hole is planar"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "preference", pref_items, 0, "Preference", "Planar or smooth fill");
  static const EnumPropertyItem smooth_items[] = {
      {1, "G1", 0, "G1", "Tangent to the surrounding faces"},
      {2, "G2", 0, "G2", "Curvature, relaxed by edges set to G0 or G1"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "smoothness", smooth_items, 1, "Smoothness",
               "Global continuity. Individual edges can be relaxed");
  RNA_def_float(ot->srna, "tolerance", 0.01f, 0.0f, 10.0f, "Tolerance",
                "Distance and tangency residual allowed for the sheet hole", 1.0e-5f, 1.0f);
  static const EnumPropertyItem behave_items[] = {
      {0, "FAIL", 0, "Fail", "Stop when the boundary is not smooth enough"},
      {1, "ALLOW", 0, "Allow", "Fill anyway and report the relaxed edges"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "non_g1", behave_items, 0, "Non G1",
               "What to do when a G1 edge is not tangent");
  RNA_def_enum(ot->srna, "non_g2", behave_items, 0, "Non G2",
               "What to do when a G2 edge is not curvature continuous");
}

static void collect_mesh_points(bContext *C, Vector<PatchPoint> &points)
{
  Vector<PointerRNA> selected;
  CTX_data_selected_objects(C, &selected);
  constexpr int cap = 400;
  for (const PointerRNA &ptr : selected) {
    Object *ob = static_cast<Object *>(ptr.data);
    if (ob == nullptr || ob->type != OB_MESH || ob->data == nullptr) {
      continue;
    }
    if (int(points.size()) >= cap) {
      break;
    }
    Mesh *me = id_cast<Mesh *>(ob->data);
    const Span<float3> pos = me->vert_positions();
    const int total = int(pos.size());
    if (total <= 0) {
      continue;
    }
    const int room = cap - int(points.size());
    const int stride = std::max(1, (total + room - 1) / room);
    float mat[4][4];
    BKE_object_to_mat4(ob, mat);
    for (int i = 0; i < total && int(points.size()) < cap; i += stride) {
      PatchPoint p;
      p.v[0] = pos[i].x;
      p.v[1] = pos[i].y;
      p.v[2] = pos[i].z;
      mul_m4_v3(mat, p.v);
      points.append(p);
    }
  }
}

static wmOperatorStatus fit_mesh_exec(bContext *C, wmOperator *op)
{
  if (ed_surface_object_mode(C)) {
    Vector<EdSurfPick> inputs = patch_construction_inputs(C, true);
    bool has_mesh = false;
    for (const EdSurfPick &input : inputs) {
      has_mesh |= input.ob->type == OB_MESH;
    }
    if (!has_mesh) {
      BKE_report(op->reports, RPT_ERROR, "Select a mesh to fit");
      return OPERATOR_CANCELLED;
    }
    int continuity[16];
    std::fill_n(continuity, 16, RNA_enum_get(op->ptr, "continuity"));
    EdCurveHistParams p = {};
    p.degree = RNA_int_get(op->ptr, "degree");
    p.points_u = RNA_int_get(op->ptr, "points_u");
    p.points_v = RNA_int_get(op->ptr, "points_v");
    p.tol_g0 = RNA_float_get(op->ptr, "tolerance");
    p.tol_g1 = std::max(p.tol_g0 * 10.0f, 0.1f);
    p.radius = 1.0f;
    p.continuity = continuity;
    p.keep_original = 1;
    return ed_surface_construct(C, op, CU_HIST_FIT_MESH, inputs, p, "Fit Mesh") ?
               OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  Vector<PatchPoint> points;
  collect_empty_points(C, points);
  const int empties = int(points.size());
  collect_mesh_points(C, points);
  if (int(points.size()) == empties) {
    BKE_report(op->reports, RPT_ERROR, "Select a mesh to fit");
    return OPERATOR_CANCELLED;
  }
  int continuity[16];
  const int cont = RNA_enum_get(op->ptr, "continuity");
  for (int i = 0; i < 16; i++) {
    continuity[i] = cont;
  }
  const char *err = "Fit mesh failed";
  PatchNotes notes;
  PatchStats stats;
  const float tol = RNA_float_get(op->ptr, "tolerance");
  Nurb *nu = build_patch_fill(C,
                              RNA_int_get(op->ptr, "degree"),
                              RNA_int_get(op->ptr, "points_u"),
                              RNA_int_get(op->ptr, "points_v"),
                              continuity,
                              1.0f,
                              0.0f,
                              0,
                              tol,
                              std::max(tol * 10.0f, 0.1f),
                              false,
                              points,
                              0,
                              notes,
                              stats,
                              &err);
  if (nu == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Object *ob = ed_curve_history_finish_surface(C, nullptr, nu, "Fit Mesh");
  if (ob == nullptr || ob->data == nullptr) {
    BKE_nurb_free(nu);
    BKE_report(op->reports, RPT_ERROR, "Could not create the fitted surface");
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  id_set_float(&cu->id, "patch_g0", stats.g0);
  id_set_float(&cu->id, "patch_g1", stats.g1);
  id_set_float(&cu->id, "patch_point_error", stats.point_error);
  BKE_reportf(op->reports,
              RPT_INFO,
              "Fit %d points, error %.4f",
              int(points.size()) - empties,
              stats.point_error);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_fit_mesh(wmOperatorType *ot)
{
  ot->name = "Fit Mesh";
  ot->idname = "SURFACE_OT_fit_mesh";
  ot->description =
      "Build one tensor NURBS from the selected boundary curves or surface edges, "
      "using vertices of the selected mesh as interior point constraints";
  ot->exec = fit_mesh_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "degree", 3, 2, 8, "Degree", "Degree in both directions", 3, 5);
  RNA_def_int(ot->srna, "points_u", 8, 4, 20, "Points U", "Control points in U", 4, 12);
  RNA_def_int(ot->srna, "points_v", 8, 4, 20, "Points V", "Control points in V", 4, 12);
  static const EnumPropertyItem fit_cont_items[] = {
      {0, "G0", 0, "G0", "Position"},
      {1, "G1", 0, "G1", "Tangent plane"},
      {2, "G2", 0, "G2", "Curvature"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "continuity", fit_cont_items, 0, "Continuity",
               "Continuity of every selected boundary");
  RNA_def_float(ot->srna, "tolerance", 0.05f, 0.0f, 10.0f, "Tolerance",
                "Position residual that triggers a local knot insertion", 1.0e-4f, 1.0f);
}

}  // namespace blender
