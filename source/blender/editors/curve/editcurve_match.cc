/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Baked constructors for matching an edge, blending two edges, a
 * variable-radius fillet, and a three-edge corner patch. Each one reads
 * boundary samples (point, du, dv, duu, duv, dvv from #BKE_nurb_eval_surface
 * when that span is in range) and writes a new #Nurb plus a #NurbTrim.
 * Match and Blend are stored as construction history.
 *
 * G3 cannot be an exact extension of #BKE_nurb_eval_surface: that function
 * stops at order 2. Third derivatives come from #ED_nurb_eval_surface_d3 and
 * are matched at samples only.
 */

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

#include "MEM_guardedalloc.h"

#include "DNA_ID.h"
#include "DNA_curve_types.h"
#include "DNA_layer_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_windowmanager_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_base.hh"
#include "BLI_string.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_utildefines.hh"
#include "BLI_array.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_global.hh"
#include "BKE_nurbs_deriv.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_nurbs_quality.hh"
#include "BKE_nurbs_seam.hh"
#include "BKE_idprop.hh"
#include "BKE_layer.hh"
#include "BKE_main.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"

#include "DEG_depsgraph.hh"

#include "ED_screen.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"
#include "RNA_types.hh"

#include "curve_intern.hh"
#include "editcurve_match.hh"

using blender::Vector;

#include "BLI_math_base_c.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector_c.hh"
#include "GEO_sheet_match.hh"
#include "GEO_sheet_surface_match.hh"

namespace blender {
using namespace surface_match;
static const char *NOTE_G3 =
    "G3 is best-effort: the third cross-derivative comes from a separate evaluator and is "
    "matched at samples, not identically along the edge";
static const char *NOTE_BLEND_G3_EXACT =
    "G3 rows are exact: the two edges share their control polygon, so the blend's rows hold "
    "both edges' cross derivatives along the whole edge";
static const char *NOTE_G3_EXACT =
    "G3 rows are exact: both edges are single segments, so the four rows hold the target's cross "
    "derivatives along the whole edge, corners included";
static const char *NOTE_CORNER =
    "Corner continuity above G1 is best-effort: the cross derivatives fade out near the "
    "corners and the cubic follows them within the fit tolerance, so curvature is not "
    "identical along the edges";
static const char *NOTE_CORNER_G3 =
    "G3 on the corner patch is best-effort: the third cross derivative comes from a separate "
    "evaluator, fades out near the corners, and the cubic follows it within the fit tolerance";
static const char *NOTE_APPROX =
    "Edge rows were copied onto control points because the Greville fit was singular; the "
    "match is a sample fit";
static const char *NOTE_MATCH_ROWS =
    "The two edges share a control polygon, so the blend keeps those points and knots";
static constexpr int SIDE_AUTO = 4;

static const char *NOTE_TRIM =
    "The matched edge is an exterior trim, so the result is a strip along that trim "
    "rather than a copy of the untrimmed parameter rectangle";

/**
 * One polynomial span each way and no weights: the k-th row from an edge is then the k-th cross
 * derivative there, and a row fitted at the Greville points holds a polynomial edge exactly.
 */
static Object *publish_surface(bContext *C, Nurb *nu, const char *name, const char **r_err)
{
  if (!attach_domain_trim(nu, r_err)) {
    return nullptr;
  }
  return ed_nurb_new_surface_object_world(C, nu, name);
}

static bool section_row(const float co[3],
                        const float na_in[3],
                        const float nb_in[3],
                        const float radius,
                        const bool chamfer,
                        float a[3],
                        float mid[3],
                        float b[3],
                        float &weight,
                        const char **r_err)
{
  float na[3], nb[3];
  copy_v3_v3(na, na_in);
  copy_v3_v3(nb, nb_in);
  if (len_v3(na) < 1.0e-8f || len_v3(nb) < 1.0e-8f) {
    *r_err = "A surface normal on the intersection is degenerate";
    return false;
  }
  normalize_v3(na);
  normalize_v3(nb);
  const float c = dot_v3v3(na, nb);
  if (fabsf(1.0f - c) < 1.0e-4f) {
    *r_err = "The surfaces are tangent; this fillet does not build a section there";
    return false;
  }
  if (fabsf(1.0f + c) < 1.0e-3f) {
    *r_err = "The surface normals are opposite; the fillet is undefined";
    return false;
  }
  const float ang = angle_v3v3(na, nb);
  const float half = ang * 0.5f;
  weight = cosf(half);
  if (!chamfer && weight < 0.05f) {
    *r_err = "The angle between the surfaces is too large for one rational arc";
    return false;
  }
  const float k = radius / (1.0f + c);
  float center[3];
  copy_v3_v3(center, co);
  madd_v3_v3fl(center, na, k);
  madd_v3_v3fl(center, nb, k);
  copy_v3_v3(a, center);
  madd_v3_v3fl(a, na, -radius);
  copy_v3_v3(b, center);
  madd_v3_v3fl(b, nb, -radius);
  if (chamfer) {
    mid_v3_v3v3(mid, a, b);
    weight = 1.0f;
    return true;
  }
  float bis[3];
  add_v3_v3v3(bis, na, nb);
  if (normalize_v3(bis) < 1.0e-8f) {
    *r_err = "Could not build the fillet section";
    return false;
  }
  copy_v3_v3(mid, center);
  madd_v3_v3fl(mid, bis, -radius / weight);
  return true;
}

static float surface_diag(Object *ob, const Nurb *nu)
{
  float mn[3] = {1.0e20f, 1.0e20f, 1.0e20f};
  float mx[3] = {-1.0e20f, -1.0e20f, -1.0e20f};
  float mat[4][4];
  BKE_object_to_mat4(ob, mat);
  const int n = nu->pntsu * nu->pntsv;
  for (int i = 0; i < n; i++) {
    float p[3];
    copy_v3_v3(p, nu->bp[i].vec);
    mul_m4_v3(mat, p);
    minmax_v3v3_v3(mn, mx, p);
  }
  return max_ff(len_v3v3(mn, mx), 1.0e-4f);
}

static bool project_world(Object *ob,
                          const Nurb *nu,
                          const float world[3],
                          float &u,
                          float &v,
                          const float tol)
{
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  u = clamp_f(u, umin, umax);
  v = clamp_f(v, vmin, vmax);
  for (int iter = 0; iter < 16; iter++) {
    Jet jet;
    if (!eval_jet(ob, nu, u, v, false, jet)) {
      return false;
    }
    float r[3];
    sub_v3_v3v3(r, world, jet.p);
    if (len_v3(r) <= tol) {
      return true;
    }
    const float a = dot_v3v3(jet.du, jet.du);
    const float b = dot_v3v3(jet.du, jet.dv);
    const float c = dot_v3v3(jet.dv, jet.dv);
    const float rhs_u = dot_v3v3(jet.du, r);
    const float rhs_v = dot_v3v3(jet.dv, r);
    const float det = a * c - b * b;
    if (fabsf(det) < 1.0e-14f) {
      break;
    }
    u = clamp_f(u + (rhs_u * c - rhs_v * b) / det, umin, umax);
    v = clamp_f(v + (a * rhs_v - b * rhs_u) / det, vmin, vmax);
  }
  Jet jet;
  if (!eval_jet(ob, nu, u, v, false, jet)) {
    return false;
  }
  return len_v3v3(jet.p, world) <= tol * 4.0f;
}

static bool uv_poly_contains(const float *xy, const int count, const float test[2])
{
  bool in = false;
  for (int i = 0, j = count - 1; i < count; j = i++) {
    const float xi = xy[i * 2 + 0];
    const float yi = xy[i * 2 + 1];
    const float xj = xy[j * 2 + 0];
    const float yj = xy[j * 2 + 1];
    const bool hit = ((yi > test[1]) != (yj > test[1])) &&
                     (test[0] < (xj - xi) * (test[1] - yi) / (yj - yi + 1.0e-20f) + xi);
    if (hit) {
      in = !in;
    }
  }
  return in;
}

static bool normal_at_uv(Object *ob,
                         const Nurb *nu,
                         const float uv[2],
                         const bool reverse,
                         float n[3])
{
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  const float u = umin + clamp_f(uv[0], 0.0f, 1.0f) * (umax - umin);
  const float v = vmin + clamp_f(uv[1], 0.0f, 1.0f) * (vmax - vmin);
  Jet jet;
  if (!eval_jet(ob, nu, u, v, false, jet)) {
    return false;
  }
  cross_v3_v3v3(n, jet.du, jet.dv);
  if (normalize_v3(n) < 1.0e-8f) {
    return false;
  }
  if (reverse) {
    negate_v3(n);
  }
  return true;
}

static Nurb *build_variable_fillet(bContext *C,
                                   Object *ob_a,
                                   Nurb *nu_a,
                                   Object *ob_b,
                                   Nurb *nu_b,
                                   const EdSSIResult &ssi,
                                   const float radius0,
                                   const float radius1,
                                   const bool chamfer,
                                   const bool reverse,
                                   const char **r_err)
{
  const int nV = ssi.count;
  if (nV < 2) {
    *r_err = "The intersection curve is too short";
    return nullptr;
  }
  const short vflag = ssi.closed ? short(CU_NURB_CYCLIC) : short(CU_NURB_ENDPOINT);
  const int pntsu = chamfer ? 2 : 3;
  const short orderu = chamfer ? 2 : 3;
  Nurb *fillet = ed_nurb_new_surface(pntsu, nV, orderu, 2, CU_NURB_ENDPOINT, vflag);
  if (fillet == nullptr) {
    *r_err = "Could not allocate the fillet surface";
    return nullptr;
  }
  const float tol = max_ff(1.0e-4f, 1.0e-3f * max_ff(surface_diag(ob_a, nu_a), surface_diag(ob_b, nu_b)));
  struct Row {
    float a[3];
    float mid[3];
    float b[3];
    float w;
    float uv_a[2];
    float uv_b[2];
  };
  Vector<Row> rows(nV);
  Vector<float> uva;
  Vector<float> uvb;
  for (int i = 0; i < nV; i++) {
    const float t = ssi.closed ? (float(i) / float(nV)) : (float(i) / float(max_ii(nV - 1, 1)));
    const float radius = radius0 + (radius1 - radius0) * t;
    if (!(radius > 1.0e-8f)) {
      BKE_nurb_free(fillet);
      *r_err = "Fillet radius must be positive along the whole curve";
      return nullptr;
    }
    float na[3], nb[3];
    if (!normal_at_uv(ob_a, nu_a, ssi.points[i].uv_a, reverse, na)) {
      copy_v3_v3(na, ssi.points[i].n_a);
      if (reverse) {
        negate_v3(na);
      }
    }
    if (!normal_at_uv(ob_b, nu_b, ssi.points[i].uv_b, reverse, nb)) {
      copy_v3_v3(nb, ssi.points[i].n_b);
      if (reverse) {
        negate_v3(nb);
      }
    }
    Row &row = rows[i];
    if (!section_row(ssi.points[i].co, na, nb, radius, chamfer, row.a, row.mid, row.b, row.w, r_err))
    {
      BKE_nurb_free(fillet);
      return nullptr;
    }
    float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
    BKE_nurbs_domain(nu_a, &umin, &umax, &vmin, &vmax);
    float ua = umin + ssi.points[i].uv_a[0] * (umax - umin);
    float va = vmin + ssi.points[i].uv_a[1] * (vmax - vmin);
    BKE_nurbs_domain(nu_b, &umin, &umax, &vmin, &vmax);
    float ub = umin + ssi.points[i].uv_b[0] * (umax - umin);
    float vb = vmin + ssi.points[i].uv_b[1] * (vmax - vmin);
    if (!project_world(ob_a, nu_a, row.a, ua, va, tol) ||
        !project_world(ob_b, nu_b, row.b, ub, vb, tol))
    {
      BKE_nurb_free(fillet);
      *r_err = "Could not place the fillet on the surfaces";
      return nullptr;
    }
    float aumin = 0.0f, aumax = 1.0f, avmin = 0.0f, avmax = 1.0f;
    BKE_nurbs_domain(nu_a, &aumin, &aumax, &avmin, &avmax);
    float bumin = 0.0f, bumax = 1.0f, bvmin = 0.0f, bvmax = 1.0f;
    BKE_nurbs_domain(nu_b, &bumin, &bumax, &bvmin, &bvmax);
    row.uv_a[0] = (fabsf(aumax - aumin) < 1.0e-8f) ? 0.0f : clamp_f((ua - aumin) / (aumax - aumin), 0.0f, 1.0f);
    row.uv_a[1] = (fabsf(avmax - avmin) < 1.0e-8f) ? 0.0f : clamp_f((va - avmin) / (avmax - avmin), 0.0f, 1.0f);
    row.uv_b[0] = (fabsf(bumax - bumin) < 1.0e-8f) ? 0.0f : clamp_f((ub - bumin) / (bumax - bumin), 0.0f, 1.0f);
    row.uv_b[1] = (fabsf(bvmax - bvmin) < 1.0e-8f) ? 0.0f : clamp_f((vb - bvmin) / (bvmax - bvmin), 0.0f, 1.0f);
    uva.append(row.uv_a[0]);
    uva.append(row.uv_a[1]);
    uvb.append(row.uv_b[0]);
    uvb.append(row.uv_b[1]);
  }
  if (rows.size() >= 2) {
    float na[3], nb[3], bis[3];
    const int mid = nV / 2;
    if (normal_at_uv(ob_a, nu_a, ssi.points[mid].uv_a, reverse, na) &&
        normal_at_uv(ob_b, nu_b, ssi.points[mid].uv_b, reverse, nb))
    {
      add_v3_v3v3(bis, na, nb);
      for (int i = 0; i < nV; i++) {
        const int j = (i + 1) % nV;
        if (!ssi.closed && j == 0) {
          continue;
        }
        float su[3], sv[3], nsec[3];
        sub_v3_v3v3(su, rows[i].b, rows[i].a);
        sub_v3_v3v3(sv, rows[j].a, rows[i].a);
        if (len_v3(su) < 1.0e-8f || len_v3(sv) < 1.0e-8f) {
          continue;
        }
        cross_v3_v3v3(nsec, su, sv);
        if (dot_v3v3(nsec, bis) < 0.0f) {
          for (Row &row : rows) {
            float tmp[3];
            copy_v3_v3(tmp, row.a);
            copy_v3_v3(row.a, row.b);
            copy_v3_v3(row.b, tmp);
            float tuv[2];
            copy_v2_v2(tuv, row.uv_a);
            copy_v2_v2(row.uv_a, row.uv_b);
            copy_v2_v2(row.uv_b, tuv);
          }
          uva.clear();
          uvb.clear();
          for (const Row &row : rows) {
            uva.append(row.uv_a[0]);
            uva.append(row.uv_a[1]);
            uvb.append(row.uv_b[0]);
            uvb.append(row.uv_b[1]);
          }
        }
        break;
      }
    }
  }
  for (int i = 0; i < nV; i++) {
    const Row &row = rows[i];
    auto write = [&](const int u, const float co[3], const float weight) {
      BPoint *bp = &fillet->bp[i * pntsu + u];
      copy_v3_v3(bp->vec, co);
      bp->vec[3] = weight;
      bp->f1 = SELECT;
      bp->radius = 1.0f;
      bp->weight = 1.0f;
    };
    write(0, row.a, 1.0f);
    if (chamfer) {
      write(1, row.b, 1.0f);
    }
    else {
      write(1, row.mid, row.w);
      write(2, row.b, 1.0f);
    }
  }
  /* Rows are exact sections at each trace point. Fit them along the spine as
   * one cubic instead of a ruled strip. */
  {
    const float diag = max_ff(surface_diag(ob_a, nu_a), surface_diag(ob_b, nu_b));
    bke::nurbs_fit::FitStats stats;
    Nurb *fit = bke::nurbs_fit::fit_rows_v(*fillet,
                                           {},
                                           bke::nurbs_fit::default_order,
                                           bke::nurbs_fit::tolerance_from_size(diag),
                                           bke::nurbs_fit::max_fit_rows,
                                           &stats);
    if (fit != nullptr) {
      fit->resolv = short(bke::nurbs_fit::display_resolution(stats));
      BKE_nurb_free(fillet);
      fillet = fit;
    }
  }

  const float test_a[2] = {ssi.points[nV / 2].uv_a[0], ssi.points[nV / 2].uv_a[1]};
  const float test_b[2] = {ssi.points[nV / 2].uv_b[0], ssi.points[nV / 2].uv_b[1]};
  float *loop_a = nullptr;
  float *loop_b = nullptr;
  int na = 0;
  int nb = 0;
  Vector<float> closed_a, closed_b;
  int type_a = CU_TRIM_EXTERIOR;
  int type_b = CU_TRIM_EXTERIOR;
  if (!ssi.closed) {
    if (!ed_uv_kept_loop(nu_a, uva.data(), int(uva.size() / 2), test_a, false, true, &loop_a, &na,
                         r_err) ||
        !ed_uv_kept_loop(nu_b, uvb.data(), int(uvb.size() / 2), test_b, false, true, &loop_b, &nb,
                         r_err))
    {
      if (loop_a != nullptr) {
        MEM_freeN(loop_a);
      }
      if (loop_b != nullptr) {
        MEM_freeN(loop_b);
      }
      BKE_nurb_free(fillet);
      return nullptr;
    }
  }
  else {
    closed_a = uva;
    closed_b = uvb;
    loop_a = closed_a.data();
    loop_b = closed_b.data();
    na = int(closed_a.size() / 2);
    nb = int(closed_b.size() / 2);
    if (uv_poly_contains(loop_a, na, test_a)) {
      type_a = CU_TRIM_INTERIOR;
    }
    if (uv_poly_contains(loop_b, nb, test_b)) {
      type_b = CU_TRIM_INTERIOR;
    }
  }
  Curve *cu_a = id_cast<Curve *>(ob_a->data);
  Curve *cu_b = id_cast<Curve *>(ob_b->data);
  if (!ed_nurb_trim_commit_loop(CTX_data_main(C), cu_a, nu_a, loop_a, na, type_a,
                                type_a == CU_TRIM_EXTERIOR, false, 0, r_err) ||
      !ed_nurb_trim_commit_loop(CTX_data_main(C), cu_b, nu_b, loop_b, nb, type_b,
                                type_b == CU_TRIM_EXTERIOR, false, 0, r_err))
  {
    if (!ssi.closed && loop_a != nullptr) {
      MEM_freeN(loop_a);
    }
    if (!ssi.closed && loop_b != nullptr) {
      MEM_freeN(loop_b);
    }
    BKE_nurb_free(fillet);
    return nullptr;
  }
  if (!ssi.closed) {
    MEM_freeN(loop_a);
    MEM_freeN(loop_b);
  }
  DEG_id_tag_update(&ob_a->id, ID_RECALC_GEOMETRY);
  if (ob_b != ob_a) {
    DEG_id_tag_update(&ob_b->id, ID_RECALC_GEOMETRY);
  }
  return fillet;
}

/* Polynomial spans along one side of a surface. */
static bool collect_three(bContext *C, EdSurfPick out[3], const char **r_err)
{
  Vector<EdSurfPick> curves;
  Vector<EdSurfPick> surfs;
  ed_surface_collect(C, curves, surfs);
  if (!ed_surface_object_mode(C)) {
    Object *edit = CTX_data_edit_object(C);
    Scene *scene = CTX_data_scene(C);
    ViewLayer *view_layer = CTX_data_view_layer(C);
    BKE_view_layer_synced_ensure(*CTX_data_main(C), scene, view_layer);
        for (Base &base_ref : listbase_typed<Base>((*(BKE_view_layer_object_bases_get(view_layer))))) {
      Base * base = &base_ref;
      Object *ob = base->object;
      if (ob == nullptr || ob == edit || ob->type != OB_SURF || (base->flag & BASE_SELECTED) == 0 ||
          ob->data == nullptr)
      {
        continue;
      }
      Curve *cu = id_cast<Curve *>(ob->data);
      ListBase *nurbs = (cu->editnurb != nullptr) ? &cu->editnurb->nurbs : &cu->nurb;
            for (Nurb &nu_ref : listbase_typed<Nurb>((*(nurbs)))) {
        Nurb * nu = &nu_ref;
        if (is_surface(nu)) {
          surfs.append({ob, nu});
        }
      }
    }
  }
  if (surfs.size() < 3) {
    *r_err = "Select three NURBS surfaces, in selected_objects order";
    return false;
  }
  out[0] = surfs[0];
  out[1] = surfs[1];
  out[2] = surfs[2];
  return true;
}

static void finish_note(wmOperator *op, const char *note)
{
  if (note != nullptr) {
    BKE_report(op->reports, RPT_WARNING, note);
  }
}

static const EnumPropertyItem continuity_items[] = {
    {0, "G0", 0, "G0", "Position"},
    {1, "G1", 0, "G1", "Tangent plane"},
    {2, "G2", 0, "G2", "Curvature"},
    {3, "G3", 0, "G3",
     "Third derivative: exact between single segments (match) or edges sharing their control "
     "polygon (blend), else a best-effort fit at samples"},
    {0, nullptr, 0, nullptr, nullptr},
};

static const EnumPropertyItem edge_items[] = {
    {SIDE_AUTO, "AUTO", 0, "Auto", "Closest boundary"},
    {SIDE_U0, "U_START", 0, "U Start", "Edge at the start of U"},
    {SIDE_U1, "U_END", 0, "U End", "Edge at the end of U"},
    {SIDE_V0, "V_START", 0, "V Start", "Edge at the start of V"},
    {SIDE_V1, "V_END", 0, "V End", "Edge at the end of V"},
    {0, nullptr, 0, nullptr, nullptr},
};

static bool match_params_from_step(int &edge,
                                   int &target,
                                   int &cont,
                                   float &scale,
                                   bool &flip,
                                   float &range0,
                                   float &range1,
                                   bool &preserve,
                                   bool &geometric)
{
  const CurveHistStep *step = ed_curve_history_replay_step();
  if (step == nullptr || step->type != CU_HIST_MATCH) {
    return false;
  }
  edge = step->param_operation;
  target = step->param_reverse;
  cont = step->param_profile;
  scale = step->param_radius > 0.0f ? step->param_radius : 1.0f;
  range0 = step->param_angle;
  range1 = step->param_depth;
  flip = step->patch_uv_flow != 0;
  preserve = step->patch_quad_corners != 0;
  geometric = step->patch_energy != 0;
  return true;
}

static bool match_params_store(bContext *C,
                               Object *ob_a,
                               Nurb *nu_a,
                               Object *ob_b,
                               Nurb *nu_b,
                               int edge,
                               int target,
                               int cont,
                               float scale,
                               bool flip,
                               float range0,
                               float range1,
                               bool preserve,
                               bool geometric)
{
  EdCurveHistParams hp = {};
  hp.radius = scale;
  hp.angle = range0;
  hp.depth = range1;
  hp.profile = cont;
  hp.operation = edge;
  hp.reverse = target;
  hp.uv_flow = flip ? 1 : 0;
  hp.quad_corners = preserve ? 1 : 0;
  hp.energy = geometric ? 1 : 0;
  Vector<EdSurfPick> inputs;
  inputs.append({ob_a, nu_a});
  inputs.append({ob_b, nu_b});
  return ed_curve_history_append(C, CU_HIST_MATCH, inputs, hp);
}

/**
 * The result is the first surface with one edge moved: it lies over it. Hide the first surface
 * (as H does, Alt+H shows it), or both show and flicker; it stays the step's input.
 */
static void match_hide_source(bContext *C, Object *ob)
{
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  BKE_view_layer_synced_ensure(*CTX_data_main(C), scene, view_layer);
  if (Base *base = BKE_view_layer_base_find(view_layer, ob)) {
    base->flag |= BASE_HIDDEN;
    base->flag &= ~BASE_SELECTED;
    BKE_view_layer_need_resync_tag(view_layer);
    DEG_id_tag_update(&scene->id, ID_RECALC_BASE_FLAGS);
    WM_event_add_notifier(C, NC_SCENE | ND_OB_VISIBLE, scene);
  }
}

wmOperatorStatus ED_surface_match_exec(bContext *C, wmOperator *op)
{
  Object *ob_a = nullptr;
  Object *ob_b = nullptr;
  Nurb *nu_a = nullptr;
  Nurb *nu_b = nullptr;
  const char *err = "Match failed";
  if (!ed_surf_pair_find(C, &ob_a, &nu_a, &ob_b, &nu_b, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  int edge = SIDE_AUTO;
  int target = SIDE_AUTO;
  int cont = 1;
  float scale = 1.0f;
  float range0 = 0.0f;
  float range1 = 1.0f;
  bool flip = false;
  bool preserve = true;
  bool geometric = true;
  if (ed_curve_history_replaying()) {
    if (!match_params_from_step(edge, target, cont, scale, flip, range0, range1, preserve, geometric))
    {
      BKE_report(op->reports, RPT_ERROR, "History step is missing its match settings");
      return OPERATOR_CANCELLED;
    }
  }
  else {
    edge = RNA_enum_get(op->ptr, "edge");
    target = RNA_enum_get(op->ptr, "target_edge");
    cont = RNA_enum_get(op->ptr, "continuity");
    scale = RNA_float_get(op->ptr, "tangent_scale");
    flip = RNA_boolean_get(op->ptr, "flip");
    range0 = RNA_float_get(op->ptr, "range_start");
    range1 = RNA_float_get(op->ptr, "range_end");
    preserve = RNA_boolean_get(op->ptr, "preserve_opposite");
    geometric = RNA_boolean_get(op->ptr, "geometric");
    if (match_params_store(C, ob_a, nu_a, ob_b, nu_b, edge, target, cont, scale, flip, range0,
                           range1, preserve, geometric))
    {
      const wmOperatorStatus st = ed_curve_history_replay(C, op);
      if (st == OPERATOR_FINISHED) {
        match_hide_source(C, ob_a);
        return st;
      }
      ed_curve_history_pop_appended();
    }
  }
  const char *note = nullptr;
  Nurb *nu = build_match(ob_a, nu_a, edge, ob_b, nu_b, target, cont, scale, flip, range0, range1,
                         preserve, geometric, &note, &err);
  if (nu == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (!attach_domain_trim(nu, &err)) {
    BKE_nurb_free(nu);
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (ed_curve_history_finish_surface(C, ob_a, nu, "Match") == nullptr) {
    BKE_nurb_free(nu);
    BKE_report(op->reports, RPT_ERROR, "Could not create the match object");
    return OPERATOR_CANCELLED;
  }
  if (!ed_curve_history_replaying()) {
    match_hide_source(C, ob_a);
  }
  finish_note(op, note);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_match(wmOperatorType *ot)
{
  ot->name = "Match Surface";
  ot->idname = "SURFACE_OT_match";
  ot->description =
      "Bake a new NURBS surface from the first surface, with one edge matched to an edge of the "
      "second at G0, G1, or G2. G1 and G2 follow the tangent plane and normal curvature along "
      "the edge. A partial range keeps the rest of the edge, and the opposite edge can be held. "
      "Auto follows an exterior trim when the surface is trimmed, and a parameter edge otherwise. "
      "G3 is best-effort: third derivatives come from a separate evaluator and are matched at "
      "samples. Edit mode uses the active surface and another surface. "
      "Object mode uses selected_objects order (view layer base order)";
  ot->exec = ED_surface_match_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna, "edge", edge_items, SIDE_AUTO, "Edge", "Edge of the first surface");
  RNA_def_enum(ot->srna, "target_edge", edge_items, SIDE_AUTO, "Target Edge", "Edge to match");
  RNA_def_enum(ot->srna, "continuity", continuity_items, 1, "Continuity", "Continuity along the matched edge");
  RNA_def_float(ot->srna, "tangent_scale", 1.0f, 0.01f, 10.0f, "Tangent Scale",
                "Scales the cross-boundary tangent relative to the source row spacing", 0.1f, 4.0f);
  RNA_def_float(ot->srna, "range_start", 0.0f, 0.0f, 1.0f, "Range Start",
                "Start of the partial match along the edge", 0.0f, 1.0f);
  RNA_def_float(ot->srna, "range_end", 1.0f, 0.0f, 1.0f, "Range End",
                "End of the partial match along the edge", 0.0f, 1.0f);
  RNA_def_boolean(ot->srna, "preserve_opposite", true, "Preserve Opposite",
                  "Keep the opposite boundary row when the surface has room for it");
  RNA_def_boolean(ot->srna, "geometric", true, "Geometric",
                  "Match the tangent plane and normal curvature instead of the raw parameter derivative");
  RNA_def_boolean(ot->srna, "flip", false, "Flip", "Reverse the target edge after the closer pairing");
}

static bool blend_params_from_step(int &edge_a,
                                   int &edge_b,
                                   int &cont_a,
                                   int &cont_b,
                                   int &resolution,
                                   int &spans,
                                   float &scale,
                                   float &bulge,
                                   float &bias,
                                   bool &flip)
{
  const CurveHistStep *step = ed_curve_history_replay_step();
  if (step == nullptr || step->type != CU_HIST_BLEND) {
    return false;
  }
  edge_a = step->param_operation;
  edge_b = step->edge_id;
  cont_a = step->param_profile;
  cont_b = step->param_reverse;
  resolution = step->param_count > 0 ? step->param_count : 16;
  spans = step->patch_points_u > 0 ? int(step->patch_points_u) : 1;
  scale = step->param_radius > 0.0f ? step->param_radius : 1.0f;
  bulge = step->param_angle;
  bias = step->param_depth;
  flip = step->patch_uv_flow != 0;
  return true;
}

wmOperatorStatus ED_surface_blend_exec(bContext *C, wmOperator *op)
{
  Object *ob_a = nullptr;
  Object *ob_b = nullptr;
  Nurb *nu_a = nullptr;
  Nurb *nu_b = nullptr;
  const char *err = "Blend failed";
  if (!ed_surf_pair_find(C, &ob_a, &nu_a, &ob_b, &nu_b, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  int edge_a = SIDE_AUTO;
  int edge_b = SIDE_AUTO;
  int cont_a = 1;
  int cont_b = 1;
  int resolution = 16;
  int spans = 1;
  float scale = 1.0f;
  float bulge = 0.0f;
  float bias = 0.0f;
  bool flip = false;
  bool trim_walls = false;
  bool use_guides = false;
  if (ed_curve_history_replaying()) {
    if (!blend_params_from_step(edge_a, edge_b, cont_a, cont_b, resolution, spans, scale, bulge,
                                bias, flip))
    {
      BKE_report(op->reports, RPT_ERROR, "History step is missing its blend settings");
      return OPERATOR_CANCELLED;
    }
    const CurveHistStep *step = ed_curve_history_replay_step();
    if (step != nullptr) {
      trim_walls = step->patch_energy != 0;
      use_guides = step->patch_quad_corners != 0;
    }
  }
  else {
    edge_a = RNA_enum_get(op->ptr, "edge_a");
    edge_b = RNA_enum_get(op->ptr, "edge_b");
    cont_a = RNA_enum_get(op->ptr, "continuity_a");
    cont_b = RNA_enum_get(op->ptr, "continuity_b");
    resolution = RNA_int_get(op->ptr, "resolution");
    spans = RNA_int_get(op->ptr, "spans");
    scale = RNA_float_get(op->ptr, "tangent_scale");
    bulge = RNA_float_get(op->ptr, "bulge");
    bias = RNA_float_get(op->ptr, "bias");
    flip = RNA_boolean_get(op->ptr, "flip");
    EdCurveHistParams hp = {};
    hp.radius = scale;
    hp.angle = bulge;
    hp.depth = bias;
    hp.count = resolution;
    hp.profile = cont_a;
    hp.reverse = cont_b;
    hp.operation = edge_a;
    hp.edge_id = edge_b;
    hp.points_u = spans;
    hp.uv_flow = flip ? 1 : 0;
    trim_walls = RNA_boolean_get(op->ptr, "trim_walls");
    use_guides = RNA_boolean_get(op->ptr, "use_guides");
    hp.energy = trim_walls ? 1 : 0;
    hp.quad_corners = use_guides ? 1 : 0;
    Vector<EdSurfPick> inputs;
    inputs.append({ob_a, nu_a});
    inputs.append({ob_b, nu_b});
    if (use_guides) {
      Vector<EdSurfPick> curves, surfs;
      ed_surface_collect(C, curves, surfs);
      for (const EdSurfPick &pick : curves) {
        if (pick.nu != nu_a && pick.nu != nu_b) {
          inputs.append(pick);
        }
      }
    }
    if (ed_curve_history_append(C, CU_HIST_BLEND, inputs, hp)) {
      const wmOperatorStatus st = ed_curve_history_replay(C, op);
      if (st == OPERATOR_FINISHED) {
        return st;
      }
      ed_curve_history_pop_appended();
    }
  }
  const char *note = nullptr;
  Nurb *nu = build_blend(ob_a,
                         nu_a,
                         edge_a,
                         ob_b,
                         nu_b,
                         edge_b,
                         cont_a,
                         cont_b,
                         resolution,
                         scale,
                         flip,
                         &note,
                         &err,
                         spans,
                         bulge,
                         bias);
  if (nu == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (!attach_domain_trim(nu, &err)) {
    BKE_nurb_free(nu);
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (use_guides) {
    Vector<Nurb *> guides;
    Vector<EdSurfPick> picks;
    if (ed_curve_history_replaying()) {
      ed_curve_history_replay_picks(picks);
      if (picks.size() > 2) {
        picks.remove(0, 2);
      }
      else {
        picks.clear();
      }
    }
    else {
      Vector<EdSurfPick> curves, surfs;
      ed_surface_collect(C, curves, surfs);
      for (const EdSurfPick &pick : curves) {
        if (pick.nu != nu_a && pick.nu != nu_b) {
          picks.append(pick);
        }
      }
    }
    for (const EdSurfPick &pick : picks) {
      Nurb *guide = ed_surface_working_curve(pick, true);
      if (guide != nullptr) {
        guides.append(guide);
      }
    }
    const char *gerr = "A guide curve must meet the first and last profiles";
    if (!ed_surf_apply_guides(nu, guides, 0.0f, &gerr)) {
      for (Nurb *guide : guides) {
        BKE_nurb_free(guide);
      }
      BKE_nurb_free(nu);
      BKE_report(op->reports, RPT_ERROR, gerr);
      return OPERATOR_CANCELLED;
    }
    for (Nurb *guide : guides) {
      BKE_nurb_free(guide);
    }
  }
  if (trim_walls) {
    const char *terr = nullptr;
    if (!ed_blend_trim_walls(ob_a, nu_a, ob_b, nu_b, nu, &terr) && terr != nullptr) {
      BKE_report(op->reports, RPT_WARNING, terr);
    }
  }
  if (ed_curve_history_finish_surface(C, ob_a, nu, "Blend") == nullptr) {
    BKE_nurb_free(nu);
    BKE_report(op->reports, RPT_ERROR, "Could not create the blend object");
    return OPERATOR_CANCELLED;
  }
  finish_note(op, note);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus center_fill_exec(bContext *C, wmOperator *op)
{
  if (!ed_surface_object_mode(C)) {
    BKE_report(op->reports, RPT_ERROR, "Fill the center from object mode");
    return OPERATOR_CANCELLED;
  }
  Vector<EdSurfPick> curves, surfs;
  ed_surface_collect(C, curves, surfs);
  if (surfs.size() != 4 && surfs.size() != 6 && surfs.size() != 8) {
    BKE_report(op->reports, RPT_ERROR, "Select four, six, or eight boundary surfaces");
    return OPERATOR_CANCELLED;
  }
  EdCurveHistParams p = {};
  p.radius = RNA_float_get(op->ptr, "tangent_scale");
  p.profile = RNA_enum_get(op->ptr, "continuity");
  p.keep_original = 1;
  return ed_surface_construct(C, op, CU_HIST_CENTER_FILL, surfs, p, "Center") ?
             OPERATOR_FINISHED : OPERATOR_CANCELLED;
}

void SURFACE_OT_center_fill(wmOperatorType *ot)
{
  ot->name = "Center Fill";
  ot->idname = "SURFACE_OT_center_fill";
  ot->description =
      "Fill the opening inside four or six blend surfaces from the inner V ends. "
      "Six blends become two quads. G1 and G2 copy the blend cross tangent and curvature. "
      "The center keeps the cubic knots of the blend edges, or is fitted as a cubic when "
      "the edges are single higher-order spans";
  ot->exec = center_fill_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna, "continuity", continuity_items, 1, "Continuity", "Continuity along the inner edges");
  RNA_def_float(ot->srna, "tangent_scale", 0.6f, 0.01f, 10.0f, "Tangent Scale",
                "Scales the center handles by the opening between opposite edges", 0.1f, 2.0f);
}

void SURFACE_OT_blend(wmOperatorType *ot)
{
  ot->name = "Blend Surfaces";
  ot->idname = "SURFACE_OT_blend";
  ot->description =
      "Bake a new NURBS blend between two surface edges. Each edge has its own G0 to G2 "
      "continuity. Spans add interior rows, and bulge and bias shape that interior. "
      "Auto follows an exterior trim when the surface is trimmed, and a parameter "
      "edge otherwise. G3 is best-effort from a separate third-derivative evaluator. "
      "Edit mode uses the active surface and another surface. "
      "Object mode uses selected_objects order (view layer base order)";
  ot->exec = ED_surface_blend_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna, "edge_a", edge_items, SIDE_AUTO, "Edge A", "Edge on the first surface");
  RNA_def_enum(ot->srna, "edge_b", edge_items, SIDE_AUTO, "Edge B", "Edge on the second surface");
  RNA_def_enum(ot->srna, "continuity_a", continuity_items, 1, "Continuity A", "Continuity at the first edge");
  RNA_def_enum(ot->srna, "continuity_b", continuity_items, 1, "Continuity B", "Continuity at the second edge");
  RNA_def_int(ot->srna, "resolution", 16, 4, 64, "Resolution", "Samples along the edges", 4, 32);
  RNA_def_int(ot->srna, "spans", 1, 1, 8, "Spans", "Spans across the blend. Extra spans leave room for the bulge", 1, 4);
  RNA_def_float(ot->srna, "tangent_scale", 1.0f, 0.01f, 10.0f, "Tangent Scale",
                "Scales the cross-boundary tangent by the gap between the edges", 0.1f, 4.0f);
  RNA_def_float(ot->srna, "bulge", 0.0f, -2.0f, 2.0f, "Bulge",
                "Offset of the interior as a fraction of the gap", -1.0f, 1.0f);
  RNA_def_float(ot->srna, "bias", 0.0f, -1.0f, 1.0f, "Bias",
                "Moves the bulge toward the first or the second edge", -1.0f, 1.0f);
  RNA_def_boolean(ot->srna, "flip", false, "Flip", "Reverse the second edge after the closer pairing");
  RNA_def_boolean(ot->srna, "use_guides", false, "Use Guides",
                  "Selected curves pull the blend. Each guide must meet both blended edges");
  RNA_def_boolean(ot->srna, "trim_walls", false, "Trim Walls",
                  "Cut a strip out of each face along the edge the bridge attaches to");
}

static wmOperatorStatus fillet_variable_exec(bContext *C, wmOperator *op)
{
  Object *ob_a = nullptr;
  Object *ob_b = nullptr;
  Nurb *nu_a = nullptr;
  Nurb *nu_b = nullptr;
  const char *err = "Variable fillet failed";
  if (!ed_surf_pair_find(C, &ob_a, &nu_a, &ob_b, &nu_b, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  EdSSIResult ssi = {nullptr, 0, false};
  if (!ed_surf_ssi_trace(ob_a, nu_a, ob_b, nu_b, &ssi, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  const float radius0 = RNA_float_get(op->ptr, "radius_start");
  const float radius1 = RNA_float_get(op->ptr, "radius_end");
  const bool chamfer = RNA_enum_get(op->ptr, "profile") == 1;
  const bool reverse = RNA_boolean_get(op->ptr, "reverse");
  Nurb *nu = build_variable_fillet(C, ob_a, nu_a, ob_b, nu_b, ssi, radius0, radius1, chamfer,
                                   reverse, &err);
  const int traced = ssi.count;
  ed_ssi_result_free(&ssi);
  if (nu == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Object *ob = publish_surface(C, nu, chamfer ? "Variable Chamfer" : "Variable Fillet", &err);
  if (ob == nullptr) {
    BKE_nurb_free(nu);
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  /* An order 2 strip shows every sample with resolv 1; a fitted spine keeps its own. */
  if (nu->orderv <= 2) {
    nu->resolv = 1;
  }
  cu->resolu = 8;
  cu->resolv = nu->resolv;
  nu->resolu = 8;
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  BKE_reportf(op->reports,
              RPT_INFO,
              "Variable-radius section: %d samples fitted as %d rows",
              traced,
              nu->pntsv);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_fillet_variable(wmOperatorType *ot)
{
  ot->name = "Variable Radius Fillet";
  ot->idname = "SURFACE_OT_fillet_variable";
  ot->description =
      "Bake a fillet or chamfer along one transversal intersection. The radius changes linearly "
      "from the start of the curve to the end. Does not replace Fillet. "
      "Writes the transition surface, an exterior trim on it, and contact trims on both surfaces. "
      "Edit mode uses the active surface and another surface. "
      "Object mode uses selected_objects order (view layer base order)";
  ot->exec = fillet_variable_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float(ot->srna, "radius_start", 0.2f, 1.0e-5f, 1000.0f, "Radius Start",
                "Radius at the start of the intersection", 1.0e-4f, 10.0f);
  RNA_def_float(ot->srna, "radius_end", 0.5f, 1.0e-5f, 1000.0f, "Radius End",
                "Radius at the end of the intersection", 1.0e-4f, 10.0f);
  static const EnumPropertyItem profile_items[] = {
      {0, "FILLET", 0, "Fillet", "Rational arc section"},
      {1, "CHAMFER", 0, "Chamfer", "Straight section"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "profile", profile_items, 0, "Profile", "Section between the two surfaces");
  RNA_def_boolean(ot->srna, "reverse", false, "Reverse", "Keep the other side of each surface");
}

static wmOperatorStatus corner_exec(bContext *C, wmOperator *op)
{
  EdSurfPick picks[3];
  const char *err = "Corner patch failed";
  if (!collect_three(C, picks, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  const int sides[3] = {
      RNA_enum_get(op->ptr, "edge_a"),
      RNA_enum_get(op->ptr, "edge_b"),
      RNA_enum_get(op->ptr, "edge_c"),
  };
  if (ed_surface_object_mode(C)) {
    EdCurveHistParams p = {};
    p.radius = RNA_float_get(op->ptr, "tangent_scale");
    p.profile = RNA_enum_get(op->ptr, "continuity");
    p.operation = sides[0];
    p.reverse = sides[1];
    p.edge_id = sides[2];
    p.keep_original = 1;
    Vector<EdSurfPick> inputs;
    for (const EdSurfPick &pick : picks) {
      inputs.append(pick);
    }
    return ed_surface_construct(C, op, CU_HIST_CORNER_PATCH, inputs, p, "Corner Patch") ?
               OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  const char *note = nullptr;
  Object *obs[3] = {picks[0].ob, picks[1].ob, picks[2].ob};
  Nurb *nus[3] = {picks[0].nu, picks[1].nu, picks[2].nu};
  Nurb *nu = build_corner(obs, nus, sides, RNA_enum_get(op->ptr, "continuity"),
                          RNA_float_get(op->ptr, "tangent_scale"), &note, &err);
  if (nu == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  /* Publishing resets the resolution; keep the one that follows the fit. */
  const short resolu = nu->resolu;
  const short resolv = nu->resolv;
  Object *ob = publish_surface(C, nu, "Corner Patch", &err);
  if (ob == nullptr) {
    BKE_nurb_free(nu);
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  nu->resolu = resolu;
  nu->resolv = resolv;
  cu->resolu = resolu;
  cu->resolv = resolv;
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  finish_note(op, note);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_corner_patch(wmOperatorType *ot)
{
  ot->name = "Corner Patch";
  ot->idname = "SURFACE_OT_corner_patch";
  ot->description =
      "Bake a NURBS patch across three surface edges that meet at a corner. "
      "G0 follows the edges. Higher continuity blends the source cross derivatives in "
      "along each edge, fading out at the corners, and is best-effort above G1. The patch "
      "is sampled densely and fitted as a cubic. Writes an exterior trim. "
      "Object mode uses the first three surfaces in selected_objects order "
      "(view layer base order)";
  ot->exec = corner_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna, "edge_a", edge_items, SIDE_AUTO, "Edge A", "Edge on the first surface");
  RNA_def_enum(ot->srna, "edge_b", edge_items, SIDE_AUTO, "Edge B", "Edge on the second surface");
  RNA_def_enum(ot->srna, "edge_c", edge_items, SIDE_AUTO, "Edge C", "Edge on the third surface");
  RNA_def_enum(ot->srna, "continuity", continuity_items, 1, "Continuity", "Continuity along the three edges");
  /* Kept so scripts that pass it still run. The edges are now sampled from their spans. */
  PropertyRNA *prop = RNA_def_int(ot->srna, "resolution", 16, 4, 64, "Resolution",
                                  "Unused. The patch is sampled densely from the edge spans", 4, 32);
  RNA_def_property_flag(prop, PROP_HIDDEN);
  RNA_def_float(ot->srna, "tangent_scale", 1.0f, 0.01f, 10.0f, "Tangent Scale",
                "Scales the cross-boundary offset by the edge length", 0.1f, 4.0f);
}

bool ED_surface_edge_jet_exact(
    Object *ob, const Nurb *nu, const int side, const float t, float p[3], float d1[3], float d2[3], float d3[3])
{
  EdgeSample s;
  if (!exact_edge_jet(ob, nu, side, t, s)) {
    return false;
  }
  copy_v3_v3(p, s.p);
  copy_v3_v3(d1, s.d1);
  copy_v3_v3(d2, s.d2);
  copy_v3_v3(d3, s.d3);
  return true;
}

bool ED_surface_exact_rows(const Nurb *nu)
{
  return exact_rows_surface(nu);
}

static bool closest_boundary(Object *ob_a,
                             Nurb *nu_a,
                             Object *ob_b,
                             Nurb *nu_b,
                             int &side_a,
                             int &side_b)
{
  int sides_a[8];
  int sides_b[8];
  const int na = ED_patch_list_sides(nu_a, sides_a, 8);
  const int nb = ED_patch_list_sides(nu_b, sides_b, 8);
  float best = 1.0e30f;
  bool found = false;
  for (int ia = 0; ia < na; ia++) {
    for (int ib = 0; ib < nb; ib++) {
      float a0[3], a1[3], b0[3], b1[3], d1[3], d2[3];
      if (!ED_patch_sample_side(ob_a, nu_a, sides_a[ia], 0.0f, a0, d1, d2) ||
          !ED_patch_sample_side(ob_a, nu_a, sides_a[ia], 1.0f, a1, d1, d2) ||
          !ED_patch_sample_side(ob_b, nu_b, sides_b[ib], 0.0f, b0, d1, d2) ||
          !ED_patch_sample_side(ob_b, nu_b, sides_b[ib], 1.0f, b1, d1, d2))
      {
        continue;
      }
      const float score = min_ff(len_v3v3(a0, b0) + len_v3v3(a1, b1),
                                 len_v3v3(a0, b1) + len_v3v3(a1, b0));
      if (score < best) {
        best = score;
        side_a = sides_a[ia];
        side_b = sides_b[ib];
        found = true;
      }
    }
  }
  return found;
}

static wmOperatorStatus continuity_check_exec(bContext *C, wmOperator *op)
{
  Object *ob_a = nullptr;
  Object *ob_b = nullptr;
  Nurb *nu_a = nullptr;
  Nurb *nu_b = nullptr;
  const char *err = "Continuity check failed";
  if (!ed_surf_pair_find(C, &ob_a, &nu_a, &ob_b, &nu_b, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  int side_a = RNA_enum_get(op->ptr, "edge");
  int side_b = RNA_enum_get(op->ptr, "target_edge");
  if (side_a == SIDE_AUTO || side_b == SIDE_AUTO) {
    if (!closest_boundary(ob_a, nu_a, ob_b, nu_b, side_a, side_b)) {
      BKE_report(op->reports, RPT_ERROR, "Could not find a pair of edges");
      return OPERATOR_CANCELLED;
    }
  }
  /* Points along the first edge: the measure projects them onto both surfaces. */
  constexpr int samples = 65;
  Vector<float3> pts;
  for (int i = 0; i < samples; i++) {
    float3 p;
    if (ED_patch_sample_side(ob_a, nu_a, side_a, float(i) / float(samples - 1), &p.x, nullptr, nullptr)) {
      pts.append(p);
    }
  }
  EdSeamDeviation dev;
  if (!ED_surface_seam_deviation(pts, ob_a, nu_a, ob_b, nu_b, dev)) {
    BKE_report(op->reports, RPT_ERROR, "Could not measure the two edges");
    return OPERATOR_CANCELLED;
  }
  char line[512];
  ED_seam_deviation_describe(dev, line, sizeof(line));
  BKE_report(op->reports, RPT_INFO, line);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_continuity_check(wmOperatorType *ot)
{
  ot->name = "Continuity Check";
  ot->idname = "SURFACE_OT_continuity_check";
  ot->description =
      "Measure how two edges meet, in double precision: distance, normal angle, curvature and "
      "curvature-rate difference, each with where it peaks and its tolerance, and the level met";
  ot->exec = continuity_check_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER;
  RNA_def_enum(ot->srna, "edge", edge_items, SIDE_AUTO, "Edge", "Edge on the first surface");
  RNA_def_enum(ot->srna, "target_edge", edge_items, SIDE_AUTO, "Target Edge", "Edge on the second surface");
}

double ED_seam_unit_scale()
{
  Main *bmain = G_MAIN;
  const Scene *scene = nullptr;
  if (bmain != nullptr) {
    if (wmWindowManager *wm = bmain->wm.first()) {
      for (wmWindow &win : wm->windows) {
        if ((scene = WM_window_get_active_scene(&win)) != nullptr) {
          break;
        }
      }
    }
    if (scene == nullptr) {
      scene = bmain->scenes.first();
    }
  }
  if (scene == nullptr || scene->unit.system == USER_UNIT_NONE || !(scene->unit.scale_length > 0.0f)) {
    return 1.0;
  }
  return scene->unit.scale_length;
}

/** The role of surface \a nu of \a ob, unset for a curve. */
static int seam_role(const Object *ob, const Nurb *nu)
{
  if (ob == nullptr || nu == nullptr || ob->data == nullptr || !ELEM(ob->type, OB_SURF, OB_CURVES_LEGACY)) {
    return CU_SURF_ROLE_UNSET;
  }
  const int index = BLI_findindex(&id_cast<const Curve *>(ob->data)->nurb, nu);
  return index < 0 ? CU_SURF_ROLE_UNSET : bke::nurbs_quality::role_get(G_MAIN, ob, index);
}

static const Curve *seam_curve(const Object *ob)
{
  return (ob != nullptr && ob->data != nullptr && ELEM(ob->type, OB_SURF, OB_CURVES_LEGACY)) ?
             id_cast<const Curve *>(ob->data) :
             nullptr;
}

static bke::nurbs_seam::Side seam_side(const Object *ob, const Nurb *nu)
{
  return {nu, double4x4(ob->object_to_world())};
}

static void seam_fill(const bke::nurbs_seam::Measure &m,
                      const Object *ob_a,
                      const Nurb *nu_a,
                      const Object *ob_b,
                      const Nurb *nu_b,
                      EdSeamDeviation &r)
{
  namespace ns = bke::nurbs_seam;
  const ns::Tolerance tol = ns::seam_tolerance(
      seam_curve(ob_a), seam_curve(ob_b), seam_role(ob_a, nu_a), seam_role(ob_b, nu_b), ED_seam_unit_scale());
  r.g0 = float(m.g[0].value);
  r.g1 = float(m.g[1].value);
  r.g2 = float(m.g[2].value);
  r.g3 = float(m.g[3].value);
  for (int k = 0; k < 4; k++) {
    r.at[k] = float(m.g[k].at);
    r.co[k] = float3(m.g[k].co);
    r.tol[k] = float(tol.of(k, m.floor));
  }
  r.corner = float(m.corner);
  r.length = float(m.length);
  r.floor = float(m.floor);
  r.samples = m.samples;
  r.level = ns::level(m, tol);
}

bool ED_surface_seam_deviation(
    Span<float3> pts, Object *ob_a, const Nurb *nu_a, Object *ob_b, const Nurb *nu_b, EdSeamDeviation &r)
{
  namespace ns = bke::nurbs_seam;
  r = EdSeamDeviation();
  if (ob_b == nullptr || nu_b == nullptr || nu_b->pntsv < 2 || pts.size() < 2) {
    return false;
  }
  const bool have_a = ob_a != nullptr && nu_a != nullptr && nu_a->pntsv >= 2 && nu_a->bp != nullptr;
  const ns::Side a = have_a ? seam_side(ob_a, nu_a) : ns::Side();
  const ns::Side b = seam_side(ob_b, nu_b);
  Vector<double3> world(pts.size());
  for (const int i : pts.index_range()) {
    world[i] = double3(pts[i]);
  }
  ns::Measure m;
  if (!ns::measure_points(have_a ? &a : nullptr, b, world, ns::Options(), m)) {
    return false;
  }
  seam_fill(m, have_a ? ob_a : nullptr, have_a ? nu_a : nullptr, ob_b, nu_b, r);
  return true;
}

bool ED_surface_seam_deviation_uv(Span<float4> uv,
                                  Object *ob_a,
                                  const Nurb *nu_a,
                                  Object *ob_b,
                                  const Nurb *nu_b,
                                  EdSeamDeviation &r)
{
  namespace ns = bke::nurbs_seam;
  r = EdSeamDeviation();
  if (ob_a == nullptr || nu_a == nullptr || ob_b == nullptr || nu_b == nullptr || uv.size() < 2) {
    return false;
  }
  Vector<ns::UVPair> path(uv.size());
  for (const int i : uv.index_range()) {
    path[i] = {double2(uv[i].x, uv[i].y), double2(uv[i].z, uv[i].w)};
  }
  ns::Measure m;
  if (!ns::measure_uv(seam_side(ob_a, nu_a), seam_side(ob_b, nu_b), path, ns::Options(), m)) {
    return false;
  }
  seam_fill(m, ob_a, nu_a, ob_b, nu_b, r);
  return true;
}

void ED_seam_deviation_describe(const EdSeamDeviation &dev, char *dst, const size_t dst_maxncpy)
{
  std::string out;
  char buf[128];
  static const char *names[4] = {"G0", "G1", "G2", "G3"};
  for (int k = 0; k < 4; k++) {
    const float v = dev.value(k);
    if (v < 0.0f) {
      continue;
    }
    if (!out.empty()) {
      out += ", ";
    }
    if (k == 1) {
      BLI_snprintf(buf, sizeof(buf), "%s %.4f deg at %.2f (tol %.3f)", names[k], RAD2DEGF(v), dev.at[k],
                   RAD2DEGF(dev.tol[k]));
    }
    else {
      BLI_snprintf(buf, sizeof(buf), "%s %.3g at %.2f (tol %.3g)", names[k], v, dev.at[k], dev.tol[k]);
    }
    out += buf;
  }
  if (dev.corner >= 0.0f) {
    BLI_snprintf(buf, sizeof(buf), "; corners %.2f deg, not judged", RAD2DEGF(dev.corner));
    out += buf;
  }
  if (dev.level >= 0) {
    BLI_snprintf(buf, sizeof(buf), "; float floor %.3g; met G%d; %d samples", dev.floor, dev.level, dev.samples);
  }
  else {
    BLI_snprintf(buf, sizeof(buf), "; float floor %.3g; met none, the sides are apart; %d samples", dev.floor,
                 dev.samples);
  }
  out += buf;
  BLI_strncpy(dst, out.c_str(), dst_maxncpy);
}

struct SurfTweak {
  CurveHistStep *step;
  float radius0;
  float angle0;
  int mval[2];
};

static CurveHistStep *find_tweak_step(Main *bmain, Object *active)
{
  CurveHistStep *any = nullptr;
  CurveHistStep *matched = nullptr;
  int best_any = -1;
  int best_matched = -1;
  if (bmain == nullptr) {
    return nullptr;
  }
  for (Curve &cu_ref : listbase_typed<Curve>(bmain->curves)) {
    Curve *cu = &cu_ref;
    for (CurveHistStep &step_ref : listbase_typed<CurveHistStep>(cu->hist_steps)) {
      CurveHistStep *step = &step_ref;
      if (step->type != CU_HIST_MATCH && step->type != CU_HIST_BLEND) {
        continue;
      }
      if (step->step_id >= best_any) {
        best_any = step->step_id;
        any = step;
      }
      if (active != nullptr && step->out_surf == active && step->step_id >= best_matched) {
        best_matched = step->step_id;
        matched = step;
      }
    }
  }
  return (matched != nullptr) ? matched : any;
}

static void tweak_apply_drag(SurfTweak *tw, const int mval[2])
{
  const float dx = float(mval[0] - tw->mval[0]) * 0.005f;
  const float dy = float(mval[1] - tw->mval[1]) * 0.005f;
  tw->step->param_radius = std::clamp(tw->radius0 + dx, 0.01f, 10.0f);
  if (tw->step->type == CU_HIST_BLEND) {
    tw->step->param_angle = std::clamp(tw->angle0 + dy, -2.0f, 2.0f);
  }
}

static wmOperatorStatus tweak_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  SurfTweak *tw = static_cast<SurfTweak *>(op->customdata);
  if (tw == nullptr || tw->step == nullptr) {
    return OPERATOR_CANCELLED;
  }
  if (event->type == MOUSEMOVE) {
    const float dx = float(event->mval[0] - tw->mval[0]) * 0.005f;
    const float dy = float(event->mval[1] - tw->mval[1]) * 0.005f;
    const float scale = std::clamp(tw->radius0 + dx, 0.01f, 10.0f);
    char msg[128];
    if (tw->step->type == CU_HIST_BLEND) {
      const float bulge = std::clamp(tw->angle0 + dy, -2.0f, 2.0f);
      SNPRINTF(msg, "Tangent scale %.3f   Bulge %.3f", scale, bulge);
    }
    else {
      SNPRINTF(msg, "Tangent scale %.3f", scale);
    }
    if (CTX_wm_area(C) != nullptr) {
      ED_area_status_text(CTX_wm_area(C), msg);
    }
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == LEFTMOUSE && event->val == KM_RELEASE) {
    tweak_apply_drag(tw, event->mval);
    if (CTX_wm_area(C) != nullptr) {
      ED_area_status_text(CTX_wm_area(C), nullptr);
    }
    MEM_freeN(tw);
    op->customdata = nullptr;
    return ed_curve_history_replay(C, op);
  }
  if (event->type == EVT_ESCKEY || (event->type == RIGHTMOUSE && event->val == KM_PRESS)) {
    if (CTX_wm_area(C) != nullptr) {
      ED_area_status_text(CTX_wm_area(C), nullptr);
    }
    MEM_freeN(tw);
    op->customdata = nullptr;
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus tweak_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  CurveHistStep *step = find_tweak_step(CTX_data_main(C), CTX_data_active_object(C));
  if (step == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "No Match or Blend history to edit");
    return OPERATOR_CANCELLED;
  }
  SurfTweak *tw = MEM_callocN<SurfTweak>("SurfTweak");
  tw->step = step;
  tw->radius0 = step->param_radius;
  tw->angle0 = step->param_angle;
  tw->mval[0] = event->mval[0];
  tw->mval[1] = event->mval[1];
  op->customdata = tw;
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

void SURFACE_OT_match_blend_tweak(wmOperatorType *ot)
{
  ot->name = "Match/Blend Handle";
  ot->idname = "SURFACE_OT_match_blend_tweak";
  ot->description =
      "Drag to change the tangent scale of the latest Match or Blend. "
      "Vertical drag changes the blend bulge. Release rebuilds the surface";
  ot->invoke = tweak_invoke;
  ot->modal = tweak_modal;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO | OPTYPE_BLOCKING;
}

}  // namespace blender
