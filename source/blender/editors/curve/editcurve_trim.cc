/* SPDX-FileCopyrightText: 2025 Blender Contributors
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 * Trim-curve creation operators for NURBS surfaces (square/circle in UV space).
 */

#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>

#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "MEM_guardedalloc.h"

#include "BLI_listbase.hh"
#include "BLI_math_base.hh"
#include "BLI_string.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_utildefines.hh"
#include "BLI_vector.hh"

#include "BLT_translation.hh"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_global.hh"
#include "BKE_main.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"

#include "DEG_depsgraph.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "ED_curve.hh"
#include "ED_view3d.hh"
#include "ED_screen.hh"

#include "curve_intern.hh"
#include "GEO_sheet_surface_trim.hh"

using blender::float3;
using blender::Vector;

/* -------------------------------------------------------------------- */
/** \name Utilities
 * \{ */

#include "BLI_math_base_c.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector_c.hh"

namespace blender {
using namespace surface_trim;
static Nurb *active_surface_nurb_from_context(bContext *C)
{
  Object *ob = CTX_data_active_object(C);
  if (ob == nullptr || ob->type != OB_SURF) {
    return nullptr;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  /* Ensure we operate on edit data. */
  if (cu->editnurb == nullptr) {
    return nullptr;
  }
  Nurb *nu = BKE_curve_nurb_active_get(cu);
  if (nu == nullptr || nu->type != CU_NURBS || nu->pntsv <= 1) {
    return nullptr; /* Must be a surface (U x V grid). */
  }
  return nu;
}

NurbTrim *ed_nurb_trim_begin(Nurb *parent_nu, int trim_type)
{
  NurbTrim *nt = MEM_callocN<NurbTrim>("NurbTrim");
  BLI_listbase_clear(&nt->nurb_list);
  nt->type = short(trim_type);
  nt->flag = 0;
  nt->parent_nurb = parent_nu;
  return nt;
}

void ed_nurb_trim_finish_and_tag(Main *bmain, Curve *cu, Nurb *parent_nu, NurbTrim *nt)
{
  (void)bmain;
  BLI_addtail(&parent_nu->trims, nt);
  /* Changing trims invalidates cached UV mesh/tessellation. */
  BKE_nurbs_cached_UV_mesh_clear(parent_nu, true);
  /* Tag depsgraph updates. */
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  WM_main_add_notifier(NC_GEOM | ND_DATA, cu);
}

/* Helper: allocate a 1D NURBS/poly curve of length n (points only, no bezier). */
static Nurb *alloc_curve_1d(int tot_points, int order, bool cyclic)
{
  Nurb *nu = MEM_callocN<Nurb>("TrimCurve");
  nu->type = CU_NURBS;
  nu->pntsu = tot_points;
  nu->pntsv = 1;
  nu->orderu = order;
  nu->orderv = 1;
  nu->flagu = cyclic ? (nu->flagu | CU_NURB_CYCLIC) : (nu->flagu & ~CU_NURB_CYCLIC);
  nu->flagv = eNurbKnotFlag(0);
  nu->flag = CU_SMOOTH;
  nu->resolu = 8;
  nu->resolv = 1;
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(tot_points), "TrimCurve.points");
  return nu;
}

/* Build a square polyline in UV-space centered at `center` with side length `size`. */
static Nurb *build_uv_square_curve(const float center[2], float size)
{
  const float h = 0.5f * fabsf(size);
  const float u0 = center[0] - h, v0 = center[1] - h;
  const float u1 = center[0] + h, v1 = center[1] + h;

  /* 4 points, cyclic poly (order=2). */
  Nurb *cnu = alloc_curve_1d(4, 2, true);
  BPoint *bp = cnu->bp;
  /* CCW square. */
  const float pts[4][2] = {{u0, v0}, {u1, v0}, {u1, v1}, {u0, v1}};
  for (int i = 0; i < 4; i++, bp++) {
    bp->vec[0] = pts[i][0];
    bp->vec[1] = pts[i][1];
    bp->vec[2] = 0.0f;
    bp->vec[3] = 1.0f; /* weight */
    bp->f1 = SELECT;
    bp->radius = 1.0f;
    bp->tilt = 0.0f;
  }
  /* Generate knots for evaluation. */
  BKE_nurb_knot_calc_u(cnu);
  return cnu;
}

/* Build a rational NURBS circle in UV-space centered at `center` with `radius`.
 * Four quadratic segments, same layout as Add > Curve > NURBS Circle:
 * - pntsu=8, orderu=3, flagu = CYCLIC | BEZIER
 * - axis points lie on the circle with weight 1
 * - the in-between points are the tangent intersections (square corners),
 *   at distance radius*sqrt(2), with weight 1/sqrt(2)
 * Putting those points on the circle instead makes four shallow arcs.
 */
static Nurb *build_uv_circle_curve(const float center[2], float radius)
{
  const int n = 8;
  Nurb *cnu = MEM_callocN<Nurb>("TrimCircle");
  cnu->type = CU_NURBS;
  cnu->pntsu = n;
  cnu->pntsv = 1;
  cnu->orderu = 3;
  cnu->orderv = 1;
  cnu->flagu = eNurbKnotFlag(CU_NURB_CYCLIC | CU_NURB_BEZIER);
  cnu->flagv = eNurbKnotFlag(0);
  /* Use a reasonable resolution; Add-primitive uses scene defaults, but this doesn't affect shape. */
  cnu->resolu = 16;
  cnu->resolv = 1;
  cnu->bp = MEM_calloc_arrayN<BPoint>(size_t(n), "TrimCircle.points");

  BPoint *bp = cnu->bp;
  for (int i = 0; i < n; i++, bp++) {
    const float ang = float(i) * float(M_PI_4); /* 45 degrees per step */
    const bool diag = (i & 1) != 0;
    /* Diagonal CVs sit on the corner of the bounding square, not on the circle. */
    const float arm = diag ? (radius * float(M_SQRT2)) : radius;
    bp->vec[0] = center[0] + arm * cosf(ang);
    bp->vec[1] = center[1] + arm * sinf(ang);
    bp->vec[2] = 0.0f;
    bp->vec[3] = diag ? (0.5f * float(M_SQRT2)) : 1.0f;
    bp->f1 = SELECT;
    bp->radius = 1.0f;
    bp->weight = 1.0f;
    bp->tilt = 0.0f;
  }
  /* Generate knots for evaluation (must be called after flags/points set). */
  BKE_nurb_knot_calc_u(cnu);
  return cnu;
}

/* Map enum string to DNA trim constant. */
static int trim_type_from_identifier(const char *id)
{
  if (STREQ(id, "AND")) {
    return CU_TRIM_EXTERIOR;
  }
  if (STREQ(id, "ADD")) {
    return CU_TRIM_ISLAND;
  }
  /* Default to SUB. */
  return CU_TRIM_INTERIOR;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Operators: trim_add_square / trim_add_circle
 * \{ */

static const EnumPropertyItem prop_trim_type_items[] = {
    {0, "SUB", 0, "Subtract (Hole)", "Subtract area from surface (hole)"},
    {1, "AND", 0, "Intersect (Boundary)", "Keep area inside the curve (exterior)"},
    {2, "ADD", 0, "Add (Island)", "Add isolated island area"},
    {0, nullptr, 0, nullptr, nullptr},
};

static wmOperatorStatus trim_add_square_exec(bContext *C, wmOperator *op)
{
  float center[2];
  const float size = RNA_float_get(op->ptr, "size");
  char trim_id[8];
  RNA_float_get_array(op->ptr, "center", center);
  RNA_string_get(op->ptr, "trim_type", trim_id);

  Nurb *parent_nu = active_surface_nurb_from_context(C);
  if (parent_nu == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Active object must be a NURBS surface with an active spline");
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(CTX_data_active_object(C)->data);

  NurbTrim *nt = ed_nurb_trim_begin(parent_nu, trim_type_from_identifier(trim_id));
  Nurb *cnu = build_uv_square_curve(center, size);
  BLI_addtail(&nt->nurb_list, cnu);
  ed_nurb_trim_finish_and_tag(CTX_data_main(C), cu, parent_nu, nt);

  return OPERATOR_FINISHED;
}

void SURFACE_OT_trim_add_square(wmOperatorType *ot)
{
  ot->name = "Add Square Trim";
  ot->idname = "SURFACE_OT_trim_add_square";
  ot->description = "Add a square trim curve in the surface's UV domain";

  ot->exec = trim_add_square_exec;
  ot->poll = ED_operator_editsurfcurve; /* Edit mode on surface. */
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  RNA_def_float_vector(ot->srna, "center", 2, nullptr, 0.0f, 1.0f, "Center", "UV center", 0.0f, 1.0f);
  RNA_def_float(ot->srna, "size", 0.25f, 1e-4f, 10.0f, "Size", "Square side length in UV", 1e-4f, 10.0f);
  RNA_def_string(ot->srna, "trim_type", "SUB", 7, "Trim Type", "AND (keep), SUB (hole), ADD (island)");
}

static wmOperatorStatus trim_add_circle_exec(bContext *C, wmOperator *op)
{
  float center[2];
  const float radius = RNA_float_get(op->ptr, "radius");
  char trim_id[8];
  RNA_float_get_array(op->ptr, "center", center);
  RNA_string_get(op->ptr, "trim_type", trim_id);

  Nurb *parent_nu = active_surface_nurb_from_context(C);
  if (parent_nu == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Active object must be a NURBS surface with an active spline");
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(CTX_data_active_object(C)->data);

  NurbTrim *nt = ed_nurb_trim_begin(parent_nu, trim_type_from_identifier(trim_id));
  Nurb *cnu = build_uv_circle_curve(center, radius);
  BLI_addtail(&nt->nurb_list, cnu);
  ed_nurb_trim_finish_and_tag(CTX_data_main(C), cu, parent_nu, nt);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_trim_add_circle(wmOperatorType *ot)
{
  ot->name = "Add Circle Trim";
  ot->idname = "SURFACE_OT_trim_add_circle";
  ot->description = "Add a circular trim curve in the surface's UV domain";

  ot->exec = trim_add_circle_exec;
  ot->poll = ED_operator_editsurfcurve; /* Edit mode on surface. */
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  RNA_def_float_vector(ot->srna, "center", 2, nullptr, 0.0f, 1.0f, "Center", "UV center", 0.0f, 1.0f);
  RNA_def_float(ot->srna, "radius", 0.25f, 1e-4f, 10.0f, "Radius", "Circle radius in UV", 1e-4f, 10.0f);
  RNA_def_string(ot->srna, "trim_type", "SUB", 7, "Trim Type", "AND (keep), SUB (hole), ADD (island)");
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Trim loops shared by curve trim, surface trim, split, and fillet
 * \{ */

static bool uv_convex(const Vector<UV2> &p)
{
  const int n = int(p.size());
  if (n < 3) {
    return false;
  }
  float sign = 0.0f;
  for (int i = 0; i < n; i++) {
    const UV2 &a = p[i];
    const UV2 &b = p[(i + 1) % n];
    const UV2 &c = p[(i + 2) % n];
    const float cr = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
    if (fabsf(cr) < 1.0e-8f) {
      continue;
    }
    if (sign == 0.0f) {
      sign = cr;
    }
    else if (cr * sign < 0.0f) {
      return false;
    }
  }
  return true;
}

static void sh_clip(const Vector<UV2> &in, const UV2 &a, const UV2 &b, Vector<UV2> &out)
{
  out.clear();
  const int n = int(in.size());
  if (n == 0) {
    return;
  }
  auto inside = [&](const UV2 &p) {
    return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x) >= -1.0e-7f;
  };
  auto intersect = [&](const UV2 &s, const UV2 &e) {
    const float dx = e.x - s.x;
    const float dy = e.y - s.y;
    const float ex = b.x - a.x;
    const float ey = b.y - a.y;
    const float den = dx * ey - dy * ex;
    float t = 0.0f;
    if (fabsf(den) > 1.0e-12f) {
      t = ((a.x - s.x) * ey - (a.y - s.y) * ex) / den;
    }
    t = clamp_f(t, 0.0f, 1.0f);
    UV2 p;
    p.x = s.x + dx * t;
    p.y = s.y + dy * t;
    return p;
  };
  for (int i = 0; i < n; i++) {
    const UV2 &s = in[i];
    const UV2 &e = in[(i + 1) % n];
    const bool sin = inside(s);
    const bool ein = inside(e);
    if (ein) {
      if (!sin) {
        out.append(intersect(s, e));
      }
      out.append(e);
    }
    else if (sin) {
      out.append(intersect(s, e));
    }
  }
}

static bool uv_intersect(const Vector<UV2> &subject_in, const Vector<UV2> &clip_in, Vector<UV2> &out)
{
  Vector<UV2> clip = clip_in;
  uv_orient_ccw(clip);
  if (!uv_convex(clip)) {
    return false;
  }
  Vector<UV2> cur = subject_in;
  const int n = int(clip.size());
  for (int i = 0; i < n; i++) {
    Vector<UV2> next;
    sh_clip(cur, clip[i], clip[(i + 1) % n], next);
    cur = std::move(next);
    if (cur.size() < 3) {
      return false;
    }
  }
  out = std::move(cur);
  uv_orient_ccw(out);
  return out.size() >= 3;
}

static void trim_curves_clear(NurbTrim *nt)
{
  while (Nurb *nu = static_cast<Nurb *>(BLI_pophead(&nt->nurb_list))) {
    BKE_nurb_free(nu);
  }
}

static void trims_clear(Nurb *nu)
{
  while (NurbTrim *nt = static_cast<NurbTrim *>(BLI_pophead(&nu->trims))) {
    BKE_nurbTrim_free(nt);
  }
}

static bool trim_owned_by_other(const NurbTrim *nt, int owner_id)
{
  return nt->owner_id != 0 && nt->owner_id != owner_id;
}

static void trims_remove_owner(Nurb *nu, int owner_id, NurbTrim *keep)
{
  if (owner_id == 0) {
    return;
  }
    for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(nu->trims).items_mutable()) {
    NurbTrim * nt = &nt_ref;
    if (nt != keep && nt->owner_id == owner_id) {
      BLI_remlink(&nu->trims, nt);
      BKE_nurbTrim_free(nt);
    }
  }
}

/* Prefer this owner's exterior. Otherwise the unowned exterior. Never another owner's. */
static NurbTrim *exterior_trim_for_replace(Nurb *nu, int owner_id)
{
  NurbTrim *unowned = nullptr;
    for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(nu->trims)) {
    NurbTrim * nt = &nt_ref;
    if (nt->type != CU_TRIM_EXTERIOR || trim_owned_by_other(nt, owner_id)) {
      continue;
    }
    if (owner_id != 0 && nt->owner_id == owner_id) {
      return nt;
    }
    if (unowned == nullptr && nt->owner_id == 0) {
      unowned = nt;
    }
  }
  return unowned;
}

static void tag_trim_change(Main *bmain, Curve *cu, Nurb *nu)
{
  (void)bmain;
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  WM_main_add_notifier(NC_GEOM | ND_DATA, cu);
}

bool ed_nurb_trim_commit_loop(Main *bmain,
                              Curve *cu,
                              Nurb *parent_nu,
                              const float *uv_xy,
                              int count,
                              int trim_type,
                              bool replace_exterior,
                              bool merge_existing,
                              int owner_id,
                              const char **r_err)
{
  if (trim_type != CU_TRIM_EXTERIOR && trim_type != CU_TRIM_INTERIOR) {
    *r_err = "Trim type must be exterior or interior";
    return false;
  }
  Vector<UV2> pts = uv_from_xy(uv_xy, count);
  if (pts.size() < 3) {
    *r_err = "Trim loop needs at least three points";
    return false;
  }
  uv_orient_ccw(pts);
  /* owner_id 0 keeps the legacy unowned write. A nonzero id replaces only that
   * owner's loops. Exterior replacement may adopt an unowned exterior, and
   * does not delete a trim owned by a different id. */
  NurbTrim *old_and = (replace_exterior && trim_type == CU_TRIM_EXTERIOR) ?
                          exterior_trim_for_replace(parent_nu, owner_id) :
                          nullptr;
  if (old_and != nullptr && merge_existing) {
    Vector<UV2> old_pts;
    if (sample_trim_uv(old_and, old_pts)) {
      uv_orient_ccw(old_pts);
      Vector<UV2> merged;
      if (!uv_intersect(pts, old_pts, merged)) {
        *r_err = "Could not merge the new loop with the existing exterior trim";
        return false;
      }
      pts = std::move(merged);
    }
  }
  Nurb *loop = uv_loop_nurb(pts, parent_nu->resolu);
  if (loop == nullptr) {
    *r_err = "Could not build the trim curve";
    return false;
  }
  if (old_and != nullptr) {
    trim_curves_clear(old_and);
    BLI_addtail(&old_and->nurb_list, loop);
    old_and->owner_id = owner_id;
    trims_remove_owner(parent_nu, owner_id, old_and);
    /* A fillet replaces only its own loops, above. Legacy unowned writes still
     * drop holes that fall outside the new exterior, and extra unowned exteriors.
     * Trims owned by someone else stay in either case. */
    if (owner_id != 0) {
      tag_trim_change(bmain, cu, parent_nu);
      return true;
    }
        for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(parent_nu->trims).items_mutable()) {
      NurbTrim * nt = &nt_ref;
      if (nt->type != CU_TRIM_INTERIOR || trim_owned_by_other(nt, owner_id)) {
        continue;
      }
      Vector<UV2> hole;
      if (!sample_trim_uv(nt, hole)) {
        continue;
      }
      float cx = 0.0f, cy = 0.0f;
      for (const UV2 &p : hole) {
        cx += p.x;
        cy += p.y;
      }
      cx /= float(hole.size());
      cy /= float(hole.size());
      if (!uv_inside(pts, cx, cy)) {
        BLI_remlink(&parent_nu->trims, nt);
        BKE_nurbTrim_free(nt);
      }
    }
        for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(parent_nu->trims).items_mutable()) {
      NurbTrim * nt = &nt_ref;
      if (nt == old_and || nt->type != CU_TRIM_EXTERIOR || trim_owned_by_other(nt, owner_id)) {
        continue;
      }
      BLI_remlink(&parent_nu->trims, nt);
      BKE_nurbTrim_free(nt);
    }
    tag_trim_change(bmain, cu, parent_nu);
    return true;
  }
  trims_remove_owner(parent_nu, owner_id, nullptr);
  NurbTrim *nt = ed_nurb_trim_begin(parent_nu, trim_type);
  nt->owner_id = owner_id;
  BLI_addtail(&nt->nurb_list, loop);
  ed_nurb_trim_finish_and_tag(bmain, cu, parent_nu, nt);
  return true;
}

static int curve_on_surf_next_id(Main *bmain)
{
  int max_id = 0;
  if (bmain == nullptr) {
    return 1;
  }
    for (Curve &cu_ref : listbase_typed<Curve>(bmain->curves)) {
    Curve * cu = &cu_ref;
        for (CurveOnSurf &cos_ref : listbase_typed<CurveOnSurf>(cu->curves_on_surf)) {
      CurveOnSurf * cos = &cos_ref;
      if (cos->curve_id > max_id) {
        max_id = cos->curve_id;
      }
    }
  }
  return (max_id >= 0x7fffffff) ? 1 : max_id + 1;
}

static CurveOnSurf *curve_on_surf_match(Curve *cu,
                                        Object *host,
                                        int host_nu_index,
                                        int trim_type,
                                        int owner_id,
                                        const char *name)
{
    for (CurveOnSurf &cos_ref : listbase_typed<CurveOnSurf>(cu->curves_on_surf)) {
    CurveOnSurf * cos = &cos_ref;
    if (cos->host != host || cos->host_nu_index != host_nu_index || cos->trim_type != trim_type) {
      continue;
    }
    if (owner_id != 0) {
      if (cos->owner_id == owner_id) {
        return cos;
      }
      continue;
    }
    if (cos->owner_id == 0 && name != nullptr && STREQ(cos->name, name)) {
      return cos;
    }
  }
  return nullptr;
}

/** #uv_curve_samples of every curve of `cos`, as UV pairs. */
static void cos_sample_uv(const CurveOnSurf *cos, Vector<float> &xy)
{
  xy.clear();
  for (const Nurb &nu : listbase_typed<const Nurb>(cos->nurb_list)) {
    Vector<float3> pts;
    uv_curve_samples(&nu, pts);
    for (const float3 &p : pts) {
      xy.append(p.x);
      xy.append(p.y);
    }
  }
}

bool ed_curve_on_surf_cache_trim(Object *host,
                                 Curve *cu,
                                 Nurb *host_nu,
                                 const float *uv,
                                 int count,
                                 bool cyclic,
                                 int trim_type,
                                 int owner_id,
                                 const char *name,
                                 float **r_xy,
                                 int *r_count,
                                 int *r_curve_id)
{
  if (r_xy != nullptr) {
    *r_xy = nullptr;
  }
  if (r_count != nullptr) {
    *r_count = 0;
  }
  if (r_curve_id != nullptr) {
    *r_curve_id = 0;
  }
  if (host == nullptr || cu == nullptr || host_nu == nullptr || uv == nullptr || count < 2) {
    return false;
  }
  if (cyclic && count < 3) {
    cyclic = false;
  }
  bool from_edit = false;
  const int host_index = ed_curve_nurb_index(host, host_nu, &from_edit);
  const char *cos_name = (name != nullptr && name[0] != '\0') ? name : "CurveOnSurf";
  CurveOnSurf *cos = curve_on_surf_match(cu, host, host_index, trim_type, owner_id, cos_name);
  const bool created = (cos == nullptr);
  if (created) {
    cos = MEM_callocN<CurveOnSurf>("CurveOnSurf");
    cos->curve_id = curve_on_surf_next_id(G_MAIN);
    BLI_addtail(&cu->curves_on_surf, cos);
  }
  cos->host = host;
  cos->host_nu_index = host_index;
  cos->owner_id = owner_id;
  cos->trim_type = short(trim_type);
  if (from_edit) {
    cos->flag = short(cos->flag | CU_SURF_CURVE_FROM_EDIT);
  }
  else {
    cos->flag = short(cos->flag & ~CU_SURF_CURVE_FROM_EDIT);
  }
  if (name != nullptr && name[0] != '\0') {
    BLI_strncpy(cos->name, name, sizeof(cos->name));
  }
  else if (cos->name[0] == '\0') {
    BLI_strncpy(cos->name, "CurveOnSurf", sizeof(cos->name));
  }
  if (!BKE_curve_on_surf_set_points(cos, uv, count, cyclic, host_nu->resolu)) {
    if (created) {
      BLI_remlink(&cu->curves_on_surf, cos);
      BKE_curve_on_surf_free(cos);
    }
    return false;
  }
  /* Replace the order 2 polyline stored above with the cubic fit of the same samples. */
  {
    Vector<float3> pts;
    for (int i = 0; i < count; i++) {
      const float3 p(uv[i * 2 + 0], uv[i * 2 + 1], 0.0f);
      /* Samples clamped onto the domain edge repeat. The last sample stays the end. */
      if (pts.is_empty() || len_v2v2(pts.last(), p) >= 1.0e-5f) {
        pts.append(p);
      }
      else if (i == count - 1 && pts.size() > 1) {
        pts.last() = p;
      }
    }
    if (cyclic && pts.size() > 3 && len_v2v2(pts.first(), pts.last()) < 1.0e-5f) {
      pts.remove_last();
    }
    if (Nurb *fitted = fit_uv_curve(pts, cyclic)) {
      BKE_nurbList_free(&cos->nurb_list);
      BLI_addtail(&cos->nurb_list, fitted);
    }
  }
  Vector<float> samples;
  cos_sample_uv(cos, samples);
  int sampled_n = int(samples.size() / 2);
  float *sampled = nullptr;
  if (sampled_n < 3) {
    sampled = MEM_malloc_arrayN<float>(size_t(count) * 2, "CurveOnSurfCache");
    memcpy(sampled, uv, sizeof(float) * size_t(count) * 2);
    sampled_n = count;
  }
  else {
    sampled = MEM_malloc_arrayN<float>(samples.size(), "CurveOnSurfCache");
    memcpy(sampled, samples.data(), sizeof(float) * samples.size());
  }
  BKE_curve_on_surf_eval_display(host_nu, cos);
  if (r_xy != nullptr) {
    *r_xy = sampled;
  }
  else if (sampled != nullptr) {
    MEM_freeN(sampled);
  }
  if (r_count != nullptr) {
    *r_count = sampled_n;
  }
  if (r_curve_id != nullptr) {
    *r_curve_id = cos->curve_id;
  }
  return true;
}

void ed_trim_stamp_surf_curve(Nurb *nu, int owner_id, int trim_type, int curve_id)
{
  if (nu == nullptr || curve_id == 0) {
    return;
  }
    for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(nu->trims)) {
    NurbTrim * nt = &nt_ref;
    if (nt->type != trim_type) {
      continue;
    }
    if (owner_id != 0 && nt->owner_id != owner_id) {
      continue;
    }
    nt->surf_curve_id = curve_id;
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Project a curve onto a surface
 * \{ */

struct SurfProj {
  Object *ob;
  const Nurb *nu;
  float mat[4][4];
  float imat[4][4];
  float umin, umax, vmin, vmax;
  float tol;
};

static bool proj_eval(const SurfProj &s, float u, float v, float co[3], float Su[3], float Sv[3])
{
  const bool uc = (s.nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool vc = (s.nu->flagv & CU_NURB_CYCLIC) != 0;
  BPoint out[3];
  memset(out, 0, sizeof(out));
  BKE_nurbs_surf_eval(u,
                      v,
                      s.nu->pntsu,
                      s.nu->orderu,
                      s.nu->knotsu,
                      s.nu->pntsv,
                      s.nu->orderv,
                      s.nu->knotsv,
                      const_cast<BPoint *>(s.nu->bp),
                      1,
                      out,
                      nullptr,
                      uc,
                      vc);
  copy_v3_v3(co, out[0].vec);
  copy_v3_v3(Su, out[1].vec);
  copy_v3_v3(Sv, out[2].vec);
  mul_m4_v3(s.mat, co);
  mul_mat3_m4_v3(s.mat, Su);
  mul_mat3_m4_v3(s.mat, Sv);
  return std::isfinite(co[0]) && std::isfinite(co[1]) && std::isfinite(co[2]);
}

static float proj_dist(const SurfProj &s, float u, float v, const float p[3], float co[3])
{
  float Su[3], Sv[3];
  if (!proj_eval(s, u, v, co, Su, Sv)) {
    return 1.0e20f;
  }
  return len_v3v3(co, p);
}

static bool project_newton(SurfProj &s, const float p[3], float &u, float &v)
{
  u = clamp_f(u, s.umin, s.umax);
  v = clamp_f(v, s.vmin, s.vmax);
  float best_u = u, best_v = v, best_d = 1.0e20f;
  const int grid = 5;
  for (int j = 0; j < grid; j++) {
    for (int i = 0; i < grid; i++) {
      const float uu = s.umin + (s.umax - s.umin) * (float(i) / float(grid - 1));
      const float vv = s.vmin + (s.vmax - s.vmin) * (float(j) / float(grid - 1));
      float co[3];
      const float d = proj_dist(s, uu, vv, p, co);
      if (d < best_d) {
        best_d = d;
        best_u = uu;
        best_v = vv;
      }
    }
  }
  u = best_u;
  v = best_v;
  for (int iter = 0; iter < 25; iter++) {
    float co[3], Su[3], Sv[3];
    if (!proj_eval(s, u, v, co, Su, Sv)) {
      break;
    }
    float r[3];
    sub_v3_v3v3(r, co, p);
    const float a = dot_v3v3(Su, Su);
    const float b = dot_v3v3(Su, Sv);
    const float c = dot_v3v3(Sv, Sv);
    const float d = -dot_v3v3(Su, r);
    const float e = -dot_v3v3(Sv, r);
    const float det = a * c - b * b;
    if (fabsf(det) < 1.0e-14f) {
      break;
    }
    const float du = (d * c - e * b) / det;
    const float dv = (a * e - b * d) / det;
    u = clamp_f(u + du, s.umin, s.umax);
    v = clamp_f(v + dv, s.vmin, s.vmax);
    if (du * du + dv * dv < 1.0e-14f) {
      break;
    }
  }
  float co[3];
  const float dist = proj_dist(s, u, v, p, co);
  return dist <= s.tol * 20.0f;
}

static bool project_curve_uv(Object *curve_ob,
                             const Nurb *curve,
                             Object *surf_ob,
                             const Nurb *surf,
                             Vector<float> &uv_xy,
                             bool &closed,
                             const char **r_err)
{
  if (curve->bp == nullptr || curve->knotsu == nullptr || surf->knotsu == nullptr ||
      surf->knotsv == nullptr || surf->pntsv < 2)
  {
    *r_err = "Curve and surface must be NURBS";
    return false;
  }
  SurfProj s;
  s.ob = surf_ob;
  s.nu = surf;
  BKE_object_to_mat4(surf_ob, s.mat);
  if (!invert_m4_m4(s.imat, s.mat)) {
    unit_m4(s.imat);
  }
  BKE_nurbs_domain(const_cast<Nurb *>(surf), &s.umin, &s.umax, &s.vmin, &s.vmax);
  float mn[3] = {1.0e30f, 1.0e30f, 1.0e30f};
  float mx[3] = {-1.0e30f, -1.0e30f, -1.0e30f};
  const int ncv = surf->pntsu * surf->pntsv;
  for (int i = 0; i < ncv; i++) {
    float co[3];
    copy_v3_v3(co, surf->bp[i].vec);
    mul_m4_v3(s.mat, co);
    minmax_v3v3_v3(mn, mx, co);
  }
  float diag[3];
  sub_v3_v3v3(diag, mx, mn);
  s.tol = max_ff(1.0e-6f, 1.0e-4f * len_v3(diag));
  float cmat[4][4];
  BKE_object_to_mat4(curve_ob, cmat);
  const bool cyclic = (curve->flagu & CU_NURB_CYCLIC) != 0;
  /* Dense exact samples of the source curve for the cubic fit of the UV loop. Every
   * knot is a sample, so the vertices of a polyline source stay corners. */
  const Vector<float3> curve_pts = curve_eval_points(curve, curve_sample_params(curve, 0));
  const int count = int(curve_pts.size());
  uv_xy.clear();
  float u = 0.5f * (s.umin + s.umax);
  float v = 0.5f * (s.vmin + s.vmax);
  int misses = 0;
  for (int i = 0; i < count; i++) {
    float pw[3];
    copy_v3_v3(pw, curve_pts[i]);
    mul_m4_v3(cmat, pw);
    if (!project_newton(s, pw, u, v)) {
      misses++;
      continue;
    }
    const float un = (s.umax == s.umin) ? 0.0f : (u - s.umin) / (s.umax - s.umin);
    const float vn = (s.vmax == s.vmin) ? 0.0f : (v - s.vmin) / (s.vmax - s.vmin);
    uv_xy.append(clamp_f(un, 0.0f, 1.0f));
    uv_xy.append(clamp_f(vn, 0.0f, 1.0f));
  }
  if (int(uv_xy.size() / 2) < 3 || misses > count / 2) {
    *r_err = "The curve does not project onto the surface";
    return false;
  }
  const float *a = &uv_xy[0];
  const float *b = &uv_xy[uv_xy.size() - 2];
  const float du = a[0] - b[0];
  const float dv = a[1] - b[1];
  closed = cyclic || (du * du + dv * dv) < 0.02f * 0.02f;
  return true;
}

static Nurb *selected_curve(Object *ob, const Nurb *surf)
{
  ListBase *nurbs = object_editcurve_get(ob);
  if (nurbs == nullptr) {
    return nullptr;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  Nurb *act = BKE_curve_nurb_active_get(cu);
  if (act != nullptr && act != surf && act->pntsv <= 1 && act->bp != nullptr && act->type == CU_NURBS) {
    return act;
  }
    for (Nurb &nu_ref : listbase_typed<Nurb>((*(nurbs)))) {
    Nurb * nu = &nu_ref;
    if (nu == surf || nu->pntsv > 1 || nu->bp == nullptr || nu->type != CU_NURBS) {
      continue;
    }
    bool sel = false;
    for (int i = 0; i < nu->pntsu; i++) {
      if (nu->bp[i].f1 & SELECT) {
        sel = true;
      }
    }
    if (sel || act == nullptr) {
      return nu;
    }
  }
  return nullptr;
}

static Nurb *selected_surface(Object *ob)
{
  const char *err = nullptr;
  (void)err;
  Curve *cu = id_cast<Curve *>(ob->data);
  Nurb *act = BKE_curve_nurb_active_get(cu);
  if (act != nullptr && act->type == CU_NURBS && act->pntsv > 1 && act->bp != nullptr &&
      act->knotsu != nullptr && act->knotsv != nullptr)
  {
    return act;
  }
  ListBase *nurbs = object_editcurve_get(ob);
  if (nurbs == nullptr) {
    return nullptr;
  }
    for (Nurb &nu_ref : listbase_typed<Nurb>((*(nurbs)))) {
    Nurb * nu = &nu_ref;
    if (nu->type == CU_NURBS && nu->pntsv > 1 && nu->bp != nullptr && nu->knotsu != nullptr &&
        nu->knotsv != nullptr)
    {
      return nu;
    }
  }
  return nullptr;
}

static int trim_type_and_sub(const char *id)
{
  if (STREQ(id, "AND")) {
    return CU_TRIM_EXTERIOR;
  }
  return CU_TRIM_INTERIOR;
}

static const EnumPropertyItem prop_and_sub_items[] = {
    {CU_TRIM_INTERIOR, "SUB", 0, "Subtract", "Cut a hole"},
    {CU_TRIM_EXTERIOR, "AND", 0, "Intersect", "Keep the inside as the exterior boundary"},
    {0, nullptr, 0, nullptr, nullptr},
};

/** \} */

/* -------------------------------------------------------------------- */
/** \name Untrim, trim by curve, trim by surface, split
 * \{ */

static wmOperatorStatus untrim_exec(bContext *C, wmOperator *op)
{
  const char *err = "Untrim failed";
  Object *ob = nullptr;
  Nurb *nu = nullptr;
  if (!ed_surface_active(C, &ob, &nu, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (BLI_listbase_is_empty(&nu->trims)) {
    return OPERATOR_FINISHED;
  }
  trims_clear(nu);
  tag_trim_change(CTX_data_main(C), id_cast<Curve *>(ob->data), nu);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_untrim(wmOperatorType *ot)
{
  ot->name = "Untrim";
  ot->idname = "SURFACE_OT_untrim";
  ot->description =
      "Remove all trim loops from a surface. "
      "Edit mode uses the active surface. "
      "Object mode uses the active surface object, or the first selected surface in "
      "selected_objects order (view layer base order)";
  ot->exec = untrim_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

static wmOperatorStatus trim_by_curve_exec(bContext *C, wmOperator *op)
{
  Object *ob = nullptr;
  Nurb *surf = nullptr;
  Nurb *curve = nullptr;
  Object *curve_ob = nullptr;
  if (ed_surface_object_mode(C)) {
    EdSurfPick surf_pick, curve_pick;
    const char *pick_err = "Trim by curve failed";
    if (!ed_surface_curve_and_surface(C, &surf_pick, &curve_pick, &pick_err)) {
      BKE_report(op->reports, RPT_ERROR, pick_err);
      return OPERATOR_CANCELLED;
    }
    ob = surf_pick.ob;
    surf = surf_pick.nu;
    curve_ob = curve_pick.ob;
    curve = curve_pick.nu;
  }
  else {
    ob = CTX_data_edit_object(C);
    surf = selected_surface(ob);
    curve = selected_curve(ob, surf);
    curve_ob = ob;
  }
  if (surf == nullptr || curve == nullptr || ob == nullptr || curve_ob == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Select a NURBS surface and a NURBS curve");
    return OPERATOR_CANCELLED;
  }
  const char *err = "Trim by curve failed";
  Vector<float> uv;
  bool closed = false;
  if (!project_curve_uv(curve_ob, curve, ob, surf, uv, closed, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (!closed) {
    uv.append(uv[0]);
    uv.append(uv[1]);
  }
  const int trim_type = RNA_enum_get(op->ptr, "trim_type");
  const bool replace = trim_type == CU_TRIM_EXTERIOR;
  if (!ed_nurb_trim_commit_loop(CTX_data_main(C),
                                id_cast<Curve *>(ob->data),
                                surf,
                                uv.data(),
                                int(uv.size() / 2),
                                trim_type,
                                replace,
                                true,
                                0,
                                &err))
  {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}

void SURFACE_OT_trim_by_curve(wmOperatorType *ot)
{
  ot->name = "Trim by Curve";
  ot->idname = "SURFACE_OT_trim_by_curve";
  ot->description =
      "Project a curve onto a surface and write an AND or SUB trim. "
      "Edit mode uses the active surface and a selected curve on it. "
      "Object mode uses the first surface and the first curve in selected_objects order "
      "(view layer base order, the same order as bpy.context.selected_objects)";
  ot->exec = trim_by_curve_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna, "trim_type", prop_and_sub_items, CU_TRIM_INTERIOR, "Trim Type", "Exterior boundary or hole");
}

static bool splice_open_loop(const Vector<UV2> &boundary,
                             const Vector<UV2> &open_curve,
                             bool keep_larger,
                             Vector<UV2> &kept)
{
  if (open_curve.size() < 2 || boundary.size() < 3) {
    return false;
  }
  int ea = 0, eb = 0;
  float ta = 0.0f, tb = 0.0f;
  UV2 ha, hb;
  nearest_boundary(boundary, open_curve.first().x, open_curve.first().y, ea, ta, ha);
  nearest_boundary(boundary, open_curve.last().x, open_curve.last().y, eb, tb, hb);
  Vector<UV2> curve = open_curve;
  curve.first() = ha;
  curve.last() = hb;
  Vector<UV2> fwd;
  fwd.append(ha);
  for (int i = 1; i < curve.size() - 1; i++) {
    fwd.append(curve[i]);
  }
  walk_boundary(boundary, eb, tb, ea, ta, true, fwd);
  Vector<UV2> back;
  back.append(ha);
  for (int i = 1; i < curve.size() - 1; i++) {
    back.append(curve[i]);
  }
  walk_boundary(boundary, eb, tb, ea, ta, false, back);
  uv_orient_ccw(fwd);
  uv_orient_ccw(back);
  const float af = fabsf(uv_area(fwd));
  const float ab = fabsf(uv_area(back));
  kept = ((af >= ab) == keep_larger) ? fwd : back;
  return kept.size() >= 3;
}

bool ed_uv_kept_loop(Nurb *nu,
                     const float *open_xy,
                     int count,
                     const float test_uv[2],
                     bool keep_containing,
                     bool domain_boundary,
                     float **r_xy,
                     int *r_count,
                     const char **r_err)
{
  return surface_trim::kept_loop(nu, open_xy, count, test_uv, keep_containing,
                                 domain_boundary, r_xy, r_count, r_err);
}

/* A closed cut that stays on one parameter (a plane slicing a cylinder) has no
 * area, so it cannot be a disk or a hole. The two sides are the bands on
 * either side of that parameter. */
static bool uv_is_parameter_cut(const float *xy, int n, bool &const_u, float &cut)
{
  if (xy == nullptr || n < 8) {
    return false;
  }
  float umin = 1.0e9f, umax = -1.0e9f, vmin = 1.0e9f, vmax = -1.0e9f;
  double us = 0.0, vs = 0.0;
  for (int i = 0; i < n; i++) {
    const float x = xy[i * 2 + 0];
    const float y = xy[i * 2 + 1];
    umin = min_ff(umin, x);
    umax = max_ff(umax, x);
    vmin = min_ff(vmin, y);
    vmax = max_ff(vmax, y);
    us += double(x);
    vs += double(y);
  }
  const float uc = float(us / double(n));
  const float vc = float(vs / double(n));
  double du = 0.0, dv = 0.0;
  for (int i = 0; i < n; i++) {
    du += fabs(double(xy[i * 2 + 0]) - double(uc));
    dv += fabs(double(xy[i * 2 + 1]) - double(vc));
  }
  du /= double(n);
  dv /= double(n);
  const bool u_flat = du < 0.02 && (vmax - vmin) > 0.75f;
  const bool v_flat = dv < 0.02 && (umax - umin) > 0.75f;
  if (u_flat == v_flat) {
    return false;
  }
  const_u = u_flat;
  cut = clamp_f(u_flat ? uc : vc, 0.02f, 0.98f);
  return true;
}

static void rect_loop(Vector<float> &xy, float u0, float u1, float v0, float v1)
{
  xy.clear();
  xy.append(u0);
  xy.append(v0);
  xy.append(u1);
  xy.append(v0);
  xy.append(u1);
  xy.append(v1);
  xy.append(u0);
  xy.append(v1);
}

static void parameter_bands(bool const_u, float cut, Vector<float> &low, Vector<float> &high)
{
  if (const_u) {
    rect_loop(low, 0.0f, cut, 0.0f, 1.0f);
    rect_loop(high, cut, 1.0f, 0.0f, 1.0f);
  }
  else {
    rect_loop(low, 0.0f, 1.0f, 0.0f, cut);
    rect_loop(high, 0.0f, 1.0f, cut, 1.0f);
  }
}

static wmOperatorStatus commit_trim_copies(bContext *C,
                                           wmOperator *op,
                                           Object *ob,
                                           Nurb *src,
                                           const Vector<float> &xy_a,
                                           int type_a,
                                           const Vector<float> &xy_b,
                                           int type_b,
                                           const char *name_a,
                                           const char *name_b)
{
  const char *err = "Split by intersection failed";
  Nurb *copy_a = BKE_nurb_duplicate(src);
  Nurb *copy_b = BKE_nurb_duplicate(src);
  if (copy_a == nullptr || copy_b == nullptr) {
    if (copy_a != nullptr) {
      BKE_nurb_free(copy_a);
    }
    if (copy_b != nullptr) {
      BKE_nurb_free(copy_b);
    }
    BKE_report(op->reports, RPT_ERROR, "Could not duplicate the surface");
    return OPERATOR_CANCELLED;
  }
  trims_clear(copy_a);
  trims_clear(copy_b);
  Curve *cu = id_cast<Curve *>(ob->data);
  if (!ed_nurb_trim_commit_loop(CTX_data_main(C),
                                cu,
                                copy_a,
                                xy_a.data(),
                                int(xy_a.size() / 2),
                                type_a,
                                false,
                                false,
                                0,
                                &err) ||
      !ed_nurb_trim_commit_loop(CTX_data_main(C),
                                cu,
                                copy_b,
                                xy_b.data(),
                                int(xy_b.size() / 2),
                                type_b,
                                false,
                                false,
                                0,
                                &err))
  {
    BKE_nurb_free(copy_a);
    BKE_nurb_free(copy_b);
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  ed_nurb_new_surface_object(C, ob, copy_a, name_a);
  ed_nurb_new_surface_object(C, ob, copy_b, name_b);
  if (!ed_surface_keep_original(op)) {
    Vector<Object *> drop_objects;
    Vector<Nurb *> drop_splines;
    if (ed_surface_object_mode(C)) {
      drop_objects.append(ob);
    }
    else {
      drop_splines.append(src);
    }
    ed_surface_drop_sources(C, drop_objects, drop_splines);
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus trim_by_surface_exec(bContext *C, wmOperator *op)
{
  Object *ob_a = nullptr;
  Object *ob_b = nullptr;
  Nurb *nu_a = nullptr;
  Nurb *nu_b = nullptr;
  const char *err = "Trim by surface failed";
  if (!ed_surf_pair_find(C, &ob_a, &nu_a, &ob_b, &nu_b, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  EdSSIResult ssi = {nullptr, 0, false};
  if (!ed_surf_ssi_trace(ob_a, nu_a, ob_b, nu_b, &ssi, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Vector<float> xy;
  for (int i = 0; i < ssi.count; i++) {
    xy.append(ssi.points[i].uv_a[0]);
    xy.append(ssi.points[i].uv_a[1]);
  }
  const bool closed = ssi.closed;
  ed_ssi_result_free(&ssi);
  const int trim_type = RNA_enum_get(op->ptr, "trim_type");
  bool const_u = false;
  float cut = 0.5f;
  if (closed && uv_is_parameter_cut(xy.data(), int(xy.size() / 2), const_u, cut)) {
    Vector<float> low, high;
    parameter_bands(const_u, cut, low, high);
    const Vector<float> &band = (trim_type == CU_TRIM_EXTERIOR) ? low : high;
    if (!ed_nurb_trim_commit_loop(CTX_data_main(C),
                                  id_cast<Curve *>(ob_a->data),
                                  nu_a,
                                  band.data(),
                                  int(band.size() / 2),
                                  CU_TRIM_EXTERIOR,
                                  true,
                                  true,
                                  0,
                                  &err))
    {
      BKE_report(op->reports, RPT_ERROR, err);
      return OPERATOR_CANCELLED;
    }
    return OPERATOR_FINISHED;
  }
  if (!closed) {
    Vector<UV2> open_curve = uv_from_xy(xy.data(), int(xy.size() / 2));
    Vector<UV2> boundary;
    boundary_of(nu_a, boundary);
    Vector<UV2> kept;
    if (!splice_open_loop(boundary, open_curve, true, kept)) {
      BKE_report(op->reports, RPT_ERROR, "The intersection does not meet the surface boundary");
      return OPERATOR_CANCELLED;
    }
    xy.clear();
    for (const UV2 &p : kept) {
      xy.append(p.x);
      xy.append(p.y);
    }
  }
  if (!ed_nurb_trim_commit_loop(CTX_data_main(C),
                                id_cast<Curve *>(ob_a->data),
                                nu_a,
                                xy.data(),
                                int(xy.size() / 2),
                                trim_type,
                                trim_type == CU_TRIM_EXTERIOR,
                                true,
                                0,
                                &err))
  {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}

void SURFACE_OT_trim_by_surface(wmOperatorType *ot)
{
  ot->name = "Trim by Surface";
  ot->idname = "SURFACE_OT_trim_by_surface";
  ot->description =
      "Trim the first surface with its intersection against the second. "
      "Intersect keeps the enclosed region (a disk). Subtract keeps the surface with a hole. "
      "A closed cut that runs around a periodic surface, such as a plane through a cylinder, "
      "has no enclosed disk: Intersect keeps the lower parameter side and Subtract keeps the higher side. "
      "Edit mode uses the active surface and another surface in the same object, or a second surface object. "
      "Object mode uses selected_objects order (view layer base order, "
      "the same order as bpy.context.selected_objects): the first surface, then the second";
  ot->exec = trim_by_surface_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna,
               "trim_type",
               prop_and_sub_items,
               CU_TRIM_EXTERIOR,
               "Trim Type",
               "Inside the intersection, or the surface with a hole");
}

static void pack_uv(const Vector<UV2> &pts, Vector<float> &xy)
{
  xy.clear();
  for (const UV2 &p : pts) {
    xy.append(p.x);
    xy.append(p.y);
  }
}

static wmOperatorStatus split_by_intersection_exec(bContext *C, wmOperator *op)
{
  Object *ob_a = nullptr;
  Object *ob_b = nullptr;
  Nurb *nu_a = nullptr;
  Nurb *nu_b = nullptr;
  const char *err = "Split by intersection failed";
  if (!ed_surf_pair_find(C, &ob_a, &nu_a, &ob_b, &nu_b, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  EdSSIResult ssi = {nullptr, 0, false};
  if (!ed_surf_ssi_trace(ob_a, nu_a, ob_b, nu_b, &ssi, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Vector<float> xy;
  for (int i = 0; i < ssi.count; i++) {
    xy.append(ssi.points[i].uv_a[0]);
    xy.append(ssi.points[i].uv_a[1]);
  }
  const bool closed = ssi.closed;
  ed_ssi_result_free(&ssi);
  bool const_u = false;
  float cut = 0.5f;
  if (closed && uv_is_parameter_cut(xy.data(), int(xy.size() / 2), const_u, cut)) {
    Vector<float> low, high;
    parameter_bands(const_u, cut, low, high);
    return commit_trim_copies(C,
                              op,
                              ob_a,
                              nu_a,
                              low,
                              CU_TRIM_EXTERIOR,
                              high,
                              CU_TRIM_EXTERIOR,
                              "Cut Low",
                              "Cut High");
  }
  if (!closed) {
    Vector<UV2> open_curve = uv_from_xy(xy.data(), int(xy.size() / 2));
    Vector<UV2> boundary;
    boundary_of(nu_a, boundary);
    Vector<UV2> side_a, side_b;
    if (!splice_open_loop(boundary, open_curve, true, side_a) ||
        !splice_open_loop(boundary, open_curve, false, side_b))
    {
      BKE_report(op->reports, RPT_ERROR, "The intersection does not meet the surface boundary");
      return OPERATOR_CANCELLED;
    }
    Vector<float> xy_a, xy_b;
    pack_uv(side_a, xy_a);
    pack_uv(side_b, xy_b);
    return commit_trim_copies(
        C, op, ob_a, nu_a, xy_a, CU_TRIM_EXTERIOR, xy_b, CU_TRIM_EXTERIOR, "Split A", "Split B");
  }
  return commit_trim_copies(
      C, op, ob_a, nu_a, xy, CU_TRIM_EXTERIOR, xy, CU_TRIM_INTERIOR, "Inside", "Outside");
}

void SURFACE_OT_split_by_intersection(wmOperatorType *ot)
{
  ot->name = "Split by Intersection";
  ot->idname = "SURFACE_OT_split_by_intersection";
  ot->description =
      "Cut the first surface along its intersection with the second and keep both pieces. "
      "A closed region becomes the enclosed part and the surface with a hole. "
      "A cut that runs around a periodic surface, such as a cylinder sliced by a plane, "
      "becomes the two segments on either side of the intersection. "
      "Run it again with the other surface first to trim that one too. "
      "Object mode uses selected_objects order (view layer base order)";
  ot->exec = split_by_intersection_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  ed_surface_define_keep_original(ot, nullptr);
}

static wmOperatorStatus split_exec(bContext *C, wmOperator *op)
{
  Object *ob = nullptr;
  Nurb *surf = nullptr;
  Nurb *curve = nullptr;
  Object *curve_ob = nullptr;
  if (ed_surface_object_mode(C)) {
    EdSurfPick surf_pick, curve_pick;
    const char *pick_err = "Split failed";
    if (!ed_surface_curve_and_surface(C, &surf_pick, &curve_pick, &pick_err)) {
      BKE_report(op->reports, RPT_ERROR, pick_err);
      return OPERATOR_CANCELLED;
    }
    ob = surf_pick.ob;
    surf = surf_pick.nu;
    curve_ob = curve_pick.ob;
    curve = curve_pick.nu;
  }
  else {
    ob = CTX_data_edit_object(C);
    surf = selected_surface(ob);
    curve = selected_curve(ob, surf);
    curve_ob = ob;
  }
  if (surf == nullptr || curve == nullptr || ob == nullptr || curve_ob == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Select a NURBS surface and a curve to split along");
    return OPERATOR_CANCELLED;
  }
  const char *err = "Split failed";
  Vector<float> uv;
  bool closed = false;
  if (!project_curve_uv(curve_ob, curve, ob, surf, uv, closed, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Vector<UV2> curve_uv = uv_from_xy(uv.data(), int(uv.size() / 2));
  Vector<UV2> side_a, side_b;
  if (closed) {
    side_a = curve_uv;
    uv_orient_ccw(side_a);
    side_b = side_a;
    for (int i = 0, j = int(side_b.size()) - 1; i < j; i++, j--) {
      std::swap(side_b[i], side_b[j]);
    }
    uv_orient_ccw(side_b);
  }
  else {
    Vector<UV2> boundary;
    boundary_of(surf, boundary);
    if (!splice_open_loop(boundary, curve_uv, true, side_a) ||
        !splice_open_loop(boundary, curve_uv, false, side_b))
    {
      BKE_report(op->reports, RPT_ERROR, "The split curve does not meet the surface boundary");
      return OPERATOR_CANCELLED;
    }
  }
  auto pack = [](const Vector<UV2> &pts, Vector<float> &xy) {
    xy.clear();
    for (const UV2 &p : pts) {
      xy.append(p.x);
      xy.append(p.y);
    }
  };
  Vector<float> xy_a, xy_b;
  pack(side_a, xy_a);
  pack(side_b, xy_b);
  Nurb *copy_a = BKE_nurb_duplicate(surf);
  Nurb *copy_b = BKE_nurb_duplicate(surf);
  trims_clear(copy_a);
  trims_clear(copy_b);
  Curve *cu = id_cast<Curve *>(ob->data);
  /* A closed curve splits the surface into its inside and the rest, so the second
   * copy keeps the outside of the same loop. */
  const int type_b = closed ? CU_TRIM_INTERIOR : CU_TRIM_EXTERIOR;
  if (!ed_nurb_trim_commit_loop(
          CTX_data_main(C), cu, copy_a, xy_a.data(), int(xy_a.size() / 2), CU_TRIM_EXTERIOR, false, false, 0, &err) ||
      !ed_nurb_trim_commit_loop(
          CTX_data_main(C), cu, copy_b, xy_b.data(), int(xy_b.size() / 2), type_b, false, false, 0, &err))
  {
    BKE_nurb_free(copy_a);
    BKE_nurb_free(copy_b);
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
    for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(surf->trims)) {
    NurbTrim * nt = &nt_ref;
    if (nt->type != CU_TRIM_INTERIOR) {
      continue;
    }
    Vector<UV2> hole;
    if (!sample_trim_uv(nt, hole)) {
      continue;
    }
    float cx = 0.0f, cy = 0.0f;
    for (const UV2 &p : hole) {
      cx += p.x;
      cy += p.y;
    }
    cx /= float(hole.size());
    cy /= float(hole.size());
    Nurb *dest = uv_inside(side_a, cx, cy) ? copy_a :
                 (closed || uv_inside(side_b, cx, cy)) ? copy_b :
                                                         nullptr;
    if (dest == nullptr) {
      continue;
    }
    NurbTrim *dup = BKE_nurbTrim_duplicate(const_cast<NurbTrim *>(nt));
    dup->parent_nurb = dest;
    dup->type = CU_TRIM_INTERIOR;
    BLI_addtail(&dest->trims, dup);
  }
  ed_nurb_new_surface_object(C, ob, copy_a, "Split");
  ed_nurb_new_surface_object(C, ob, copy_b, "Split");
  const bool keep = ed_surface_keep_original(op);
  const bool legacy_delete = RNA_boolean_get(op->ptr, "delete_original");
  Vector<Object *> drop_objects;
  Vector<Nurb *> drop_splines;
  if (!keep || legacy_delete) {
    if (ed_surface_object_mode(C)) {
      drop_objects.append(ob);
    }
    else {
      drop_splines.append(surf);
    }
  }
  if (!keep && curve != surf) {
    if (ed_surface_object_mode(C)) {
      if (curve_ob != ob) {
        drop_objects.append(curve_ob);
      }
    }
    else {
      drop_splines.append(curve);
    }
  }
  if (!drop_objects.is_empty() || !drop_splines.is_empty()) {
    ed_surface_drop_sources(C, drop_objects, drop_splines);
  }
  return OPERATOR_FINISHED;
}

void SURFACE_OT_split(wmOperatorType *ot)
{
  ot->name = "Split Surface";
  ot->idname = "SURFACE_OT_split";
  ot->description =
      "Split a surface along a curve into two copies, each with its own exterior trim. "
      "Edit mode uses the active surface and a selected curve. "
      "Object mode uses the first surface and the first curve in selected_objects order "
      "(view layer base order, the same order as bpy.context.selected_objects)";
  ot->exec = split_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  ed_surface_define_keep_original(ot, nullptr);
  RNA_def_boolean(ot->srna, "delete_original", false, "Delete Original", "Remove the surface that was split");
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Curve on surface: project, pull, offset, blend
 * \{ */

static bool cos_pick_curve_and_surface(bContext *C,
                                       Object **r_surf_ob,
                                       Nurb **r_surf,
                                       Object **r_curve_ob,
                                       Nurb **r_curve,
                                       const char **r_err)
{
  if (ed_surface_object_mode(C)) {
    EdSurfPick surf_pick, curve_pick;
    if (!ed_surface_curve_and_surface(C, &surf_pick, &curve_pick, r_err)) {
      return false;
    }
    *r_surf_ob = surf_pick.ob;
    *r_surf = surf_pick.nu;
    *r_curve_ob = curve_pick.ob;
    *r_curve = curve_pick.nu;
    return true;
  }
  Object *ob = CTX_data_edit_object(C);
  Nurb *surf = selected_surface(ob);
  Nurb *curve = selected_curve(ob, surf);
  if (surf == nullptr || curve == nullptr || ob == nullptr) {
    *r_err = "Select a NURBS surface and a NURBS curve";
    return false;
  }
  *r_surf_ob = ob;
  *r_surf = surf;
  *r_curve_ob = ob;
  *r_curve = curve;
  return true;
}

static void cos_select_only(Curve *cu, CurveOnSurf *chosen)
{
    for (CurveOnSurf &cos_ref : listbase_typed<CurveOnSurf>(cu->curves_on_surf)) {
    CurveOnSurf * cos = &cos_ref;
    if (cos == chosen) {
      cos->flag = short(cos->flag | CU_SURF_CURVE_SELECT);
    }
    else {
      cos->flag = short(cos->flag & ~CU_SURF_CURVE_SELECT);
    }
  }
}

static CurveOnSurf *cos_selected_or_last(Curve *cu, Object *host)
{
  CurveOnSurf *last = nullptr;
    for (CurveOnSurf &cos_ref : listbase_typed<CurveOnSurf>(cu->curves_on_surf)) {
    CurveOnSurf * cos = &cos_ref;
    if (host != nullptr && cos->host != nullptr && cos->host != host) {
      continue;
    }
    last = cos;
    if (cos->flag & CU_SURF_CURVE_SELECT) {
      return cos;
    }
  }
  return last;
}

static void cos_refresh_trim(bContext *C, Object *host, Curve *cu, Nurb *host_nu, CurveOnSurf *cos)
{
  BKE_curve_on_surf_eval_display(host_nu, cos);
  if (cos->trim_type != CU_TRIM_EXTERIOR && cos->trim_type != CU_TRIM_INTERIOR) {
    DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
    return;
  }
  Vector<float> xy;
  cos_sample_uv(cos, xy);
  const int n = int(xy.size() / 2);
  if (n < 3) {
    return;
  }
  const char *err = nullptr;
  if (ed_nurb_trim_commit_loop(CTX_data_main(C),
                               cu,
                               host_nu,
                               xy.data(),
                               n,
                               cos->trim_type,
                               cos->trim_type == CU_TRIM_EXTERIOR,
                               false,
                               cos->owner_id,
                               &err))
  {
    ed_trim_stamp_surf_curve(host_nu, cos->owner_id, cos->trim_type, cos->curve_id);
  }
  (void)host;
}

static wmOperatorStatus curve_on_surf_project_exec(bContext *C, wmOperator *op)
{
  const char *err = "Project curve failed";
  Object *surf_ob = nullptr;
  Object *curve_ob = nullptr;
  Nurb *surf = nullptr;
  Nurb *curve = nullptr;
  if (!cos_pick_curve_and_surface(C, &surf_ob, &surf, &curve_ob, &curve, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Vector<float> uv;
  bool closed = false;
  if (!project_curve_uv(curve_ob, curve, surf_ob, surf, uv, closed, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(surf_ob->data);
  float *cache = nullptr;
  int cache_n = 0;
  int curve_id = 0;
  /* One record per source curve: projecting it again updates its record, and a
   * second curve adds its own instead of replacing the first. */
  char name[sizeof(CurveOnSurf::name)];
  SNPRINTF(name, "Project %s", curve_ob->id.name + 2);
  if (!ed_curve_on_surf_cache_trim(surf_ob,
                                   cu,
                                   surf,
                                   uv.data(),
                                   int(uv.size() / 2),
                                   closed,
                                   0,
                                   0,
                                   name,
                                   &cache,
                                   &cache_n,
                                   &curve_id))
  {
    BKE_report(op->reports, RPT_ERROR, "Could not store the curve on the surface");
    return OPERATOR_CANCELLED;
  }
  if (cache != nullptr) {
    MEM_freeN(cache);
  }
    for (CurveOnSurf &cos_ref : listbase_typed<CurveOnSurf>(cu->curves_on_surf)) {
    CurveOnSurf * cos = &cos_ref;
    if (cos->curve_id == curve_id) {
      cos_select_only(cu, cos);
      break;
    }
  }
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  return OPERATOR_FINISHED;
}

/**
 * Move the source curve onto the surface: a cubic fit of exact surface points along the
 * stored UV curve (knot aligned samples, so corners stay exact), or the polyline of
 * those points when the fit gives up.
 */
static void pull_curve_points(
    Object *curve_ob, Nurb *curve, Object *surf_ob, const Nurb *host_nu, const CurveOnSurf *cos)
{
  if (curve == nullptr || curve->type != CU_NURBS || curve->bp == nullptr || host_nu == nullptr ||
      host_nu->bp == nullptr || host_nu->knotsu == nullptr || host_nu->knotsv == nullptr)
  {
    return;
  }
  Vector<float> uv;
  cos_sample_uv(cos, uv);
  const int n = int(uv.size() / 2);
  const bool cyclic = (curve->flagu & CU_NURB_CYCLIC) != 0;
  if (n < (cyclic ? 3 : 2)) {
    return;
  }
  float smat[4][4], cmat[4][4], cinv[4][4];
  BKE_object_to_mat4(surf_ob, smat);
  BKE_object_to_mat4(curve_ob, cmat);
  if (!invert_m4_m4(cinv, cmat)) {
    unit_m4(cinv);
  }
  float umin, umax, vmin, vmax;
  BKE_nurbs_domain(const_cast<Nurb *>(host_nu), &umin, &umax, &vmin, &vmax);
  Vector<float3> pts(n);
  for (int i = 0; i < n; i++) {
    const float u = umin + uv[i * 2 + 0] * (umax - umin);
    const float v = vmin + uv[i * 2 + 1] * (vmax - vmin);
    float co[3];
    BKE_nurb_eval_surface(host_nu, u, v, co, nullptr, nullptr, nullptr, nullptr, nullptr);
    mul_m4_v3(smat, co);
    mul_m4_v3(cinv, co);
    pts[i] = float3(co);
  }
  Nurb *fit = bke::nurbs_fit::fit_curve_or_polyline(pts, cyclic);
  if (fit == nullptr) {
    return;
  }
  /* Take the fitted points and knots. Custom knots must not be recomputed. */
  MEM_freeN(curve->bp);
  if (curve->knotsu != nullptr) {
    MEM_freeN(curve->knotsu);
  }
  curve->bp = fit->bp;
  curve->knotsu = fit->knotsu;
  curve->pntsu = fit->pntsu;
  curve->pntsv = 1;
  curve->orderu = fit->orderu;
  curve->orderv = 1;
  curve->flagu = fit->flagu;
  if (fit->orderu > 2) {
    curve->resolu = fit->resolu;
  }
  fit->bp = nullptr;
  fit->knotsu = nullptr;
  BKE_nurb_free(fit);
}

static wmOperatorStatus curve_on_surf_pull_exec(bContext *C, wmOperator *op)
{
  const char *err = "Pull curve failed";
  Object *surf_ob = nullptr;
  Object *curve_ob = nullptr;
  Nurb *surf = nullptr;
  Nurb *curve = nullptr;
  if (!cos_pick_curve_and_surface(C, &surf_ob, &surf, &curve_ob, &curve, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Vector<float> uv;
  bool closed = false;
  if (!project_curve_uv(curve_ob, curve, surf_ob, surf, uv, closed, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(surf_ob->data);
  float *cache = nullptr;
  int cache_n = 0;
  int curve_id = 0;
  if (!ed_curve_on_surf_cache_trim(surf_ob,
                                   cu,
                                   surf,
                                   uv.data(),
                                   int(uv.size() / 2),
                                   closed,
                                   0,
                                   0,
                                   "Pull",
                                   &cache,
                                   &cache_n,
                                   &curve_id))
  {
    BKE_report(op->reports, RPT_ERROR, "Could not store the pulled curve");
    return OPERATOR_CANCELLED;
  }
  if (cache != nullptr) {
    MEM_freeN(cache);
  }
    for (CurveOnSurf &cos_ref : listbase_typed<CurveOnSurf>(cu->curves_on_surf)) {
    CurveOnSurf * cos = &cos_ref;
    if (cos->curve_id == curve_id) {
      pull_curve_points(curve_ob, curve, surf_ob, surf, cos);
      cos_select_only(cu, cos);
      break;
    }
  }
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  if (curve_ob != surf_ob) {
    DEG_id_tag_update(&curve_ob->id, ID_RECALC_GEOMETRY);
    DEG_id_tag_update(static_cast<ID *>(curve_ob->data), ID_RECALC_GEOMETRY);
  }
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus curve_on_surf_offset_exec(bContext *C, wmOperator *op)
{
  const char *err = "Offset curve failed";
  Object *ob = nullptr;
  Nurb *surf = nullptr;
  if (!ed_surface_active(C, &ob, &surf, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  CurveOnSurf *cos = cos_selected_or_last(cu, ob);
  if (cos == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "The surface has no curve to offset");
    return OPERATOR_CANCELLED;
  }
  Nurb *host_nu = ed_curve_nurb_at(ob, cos->host_nu_index, (cos->flag & CU_SURF_CURVE_FROM_EDIT) != 0);
  if (host_nu == nullptr) {
    host_nu = surf;
  }
  const float distance = RNA_float_get(op->ptr, "distance");
  /* Offset dense samples of each UV curve, not its control points (they are off the
   * curve once it is cubic), then store the curve again through #uv_curve_nurb. */
  ListBaseT<Nurb> offset_list = {nullptr, nullptr};
  while (Nurb *nu = static_cast<Nurb *>(BLI_pophead(&cos->nurb_list))) {
    Vector<float3> pts;
    uv_curve_samples(nu, pts);
    const int n = int(pts.size());
    const bool cyclic = (nu->flagu & CU_NURB_CYCLIC) != 0;
    if (n < 2) {
      BLI_addtail(&offset_list, nu);
      continue;
    }
    Vector<float3> moved(n);
    for (int i = 0; i < n; i++) {
      const int prev = cyclic ? (i + n - 1) % n : ((i > 0) ? i - 1 : i);
      const int next = cyclic ? (i + 1) % n : ((i + 1 < n) ? i + 1 : i);
      float tx = pts[next].x - pts[prev].x;
      float ty = pts[next].y - pts[prev].y;
      const float len = sqrtf(tx * tx + ty * ty);
      moved[i] = pts[i];
      if (len < 1.0e-8f) {
        continue;
      }
      tx /= len;
      ty /= len;
      moved[i].x = clamp_f(pts[i].x - ty * distance, 0.0f, 1.0f);
      moved[i].y = clamp_f(pts[i].y + tx * distance, 0.0f, 1.0f);
    }
    Nurb *offset_nu = uv_curve_nurb(moved, cyclic, nu->resolu);
    if (offset_nu == nullptr) {
      BLI_addtail(&offset_list, nu);
      continue;
    }
    BKE_nurb_free(nu);
    BLI_addtail(&offset_list, offset_nu);
  }
  cos->nurb_list = offset_list;
  cos_refresh_trim(C, ob, cu, host_nu, cos);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  return OPERATOR_FINISHED;
}

/** Samples of the first UV curve of `cos` (#uv_curve_samples, on the curve when cubic). */
static void cos_uv_points(const CurveOnSurf *cos, Vector<float> &xy)
{
  xy.clear();
    for (const Nurb &nu_ref : listbase_typed<const Nurb>(cos->nurb_list)) {
    const Nurb * nu = &nu_ref;
    if (nu->bp == nullptr) {
      continue;
    }
    Vector<float3> pts;
    uv_curve_samples(nu, pts);
    for (const float3 &p : pts) {
      xy.append(p.x);
      xy.append(p.y);
    }
    return;
  }
}

static wmOperatorStatus curve_on_surf_blend_exec(bContext *C, wmOperator *op)
{
  const char *err = "Blend curves failed";
  Object *ob = nullptr;
  Nurb *surf = nullptr;
  if (!ed_surface_active(C, &ob, &surf, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  CurveOnSurf *a = nullptr;
  CurveOnSurf *b = nullptr;
    for (CurveOnSurf &cos_ref : listbase_typed<CurveOnSurf>(cu->curves_on_surf)) {
    CurveOnSurf * cos = &cos_ref;
    if (cos->host != nullptr && cos->host != ob) {
      continue;
    }
    if (cos->flag & CU_SURF_CURVE_SELECT) {
      if (a == nullptr) {
        a = cos;
      }
      else if (b == nullptr) {
        b = cos;
      }
    }
  }
  if (a == nullptr || b == nullptr) {
    CurveOnSurf *prev = nullptr;
        for (CurveOnSurf &cos_ref : listbase_typed<CurveOnSurf>(cu->curves_on_surf)) {
      CurveOnSurf * cos = &cos_ref;
      if (cos->host != nullptr && cos->host != ob) {
        continue;
      }
      if (prev != nullptr) {
        a = prev;
        b = cos;
      }
      prev = cos;
    }
  }
  if (a == nullptr || b == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Need two curves on the surface");
    return OPERATOR_CANCELLED;
  }
  Vector<float> ua, ub;
  cos_uv_points(a, ua);
  cos_uv_points(b, ub);
  const int na = int(ua.size() / 2);
  const int nb = int(ub.size() / 2);
  if (na < 2 || nb < 2) {
    BKE_report(op->reports, RPT_ERROR, "The curves are too short to blend");
    return OPERATOR_CANCELLED;
  }
  const int n = std::max(na, nb);
  const float factor = RNA_float_get(op->ptr, "factor");
  Vector<float> mixed(size_t(n) * 2);
  /* Point of a sampled curve at fraction `t` of its samples, between two samples. */
  auto at = [](const Vector<float> &xy, const int count, const float t, const int axis) {
    const float f = t * float(count - 1);
    const int i0 = std::min(int(f), count - 1);
    const int i1 = std::min(i0 + 1, count - 1);
    const float w = f - float(i0);
    return (1.0f - w) * xy[size_t(i0) * 2 + axis] + w * xy[size_t(i1) * 2 + axis];
  };
  for (int i = 0; i < n; i++) {
    const float ta = (n == 1) ? 0.0f : float(i) / float(n - 1);
    for (int axis = 0; axis < 2; axis++) {
      mixed[size_t(i) * 2 + axis] = (1.0f - factor) * at(ua, na, ta, axis) +
                                    factor * at(ub, nb, ta, axis);
    }
  }
  const bool cyclic = ((a->nurb_list.first() != nullptr) &&
                       ((static_cast<Nurb *>(a->nurb_list.first())->flagu & CU_NURB_CYCLIC) != 0)) &&
                      ((b->nurb_list.first() != nullptr) &&
                       ((static_cast<Nurb *>(b->nurb_list.first())->flagu & CU_NURB_CYCLIC) != 0));
  float *cache = nullptr;
  int cache_n = 0;
  int curve_id = 0;
  if (!ed_curve_on_surf_cache_trim(ob,
                                   cu,
                                   surf,
                                   mixed.data(),
                                   n,
                                   cyclic,
                                   0,
                                   0,
                                   "Blend",
                                   &cache,
                                   &cache_n,
                                   &curve_id))
  {
    BKE_report(op->reports, RPT_ERROR, "Could not store the blended curve");
    return OPERATOR_CANCELLED;
  }
  if (cache != nullptr) {
    MEM_freeN(cache);
  }
    for (CurveOnSurf &cos_ref : listbase_typed<CurveOnSurf>(cu->curves_on_surf)) {
    CurveOnSurf * cos = &cos_ref;
    if (cos->curve_id == curve_id) {
      cos_select_only(cu, cos);
      break;
    }
  }
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_curve_on_surf_project(wmOperatorType *ot)
{
  ot->name = "Project Curve on Surface";
  ot->idname = "SURFACE_OT_curve_on_surf_project";
  ot->description =
      "Project a NURBS curve onto a NURBS surface and store the result as a UV-domain curve. "
      "3D display samples that curve through the surface";
  ot->exec = curve_on_surf_project_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

void SURFACE_OT_curve_on_surf_pull(wmOperatorType *ot)
{
  ot->name = "Pull Curve to Surface";
  ot->idname = "SURFACE_OT_curve_on_surf_pull";
  ot->description =
      "Pull a NURBS curve onto a surface by closest point, store the UV curve, "
      "and move the source curve onto the surface";
  ot->exec = curve_on_surf_pull_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

void SURFACE_OT_curve_on_surf_offset(wmOperatorType *ot)
{
  ot->name = "Offset Curve on Surface";
  ot->idname = "SURFACE_OT_curve_on_surf_offset";
  ot->description =
      "Offset the selected UV curve on the active surface. "
      "A trim that was sampled from that curve is regenerated";
  ot->exec = curve_on_surf_offset_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float(ot->srna, "distance", 0.02f, -1.0f, 1.0f, "Distance", "Offset in normalized UV", -0.5f, 0.5f);
}

void SURFACE_OT_curve_on_surf_blend(wmOperatorType *ot)
{
  ot->name = "Blend Curves on Surface";
  ot->idname = "SURFACE_OT_curve_on_surf_blend";
  ot->description =
      "Blend two UV curves on the active surface into a new curve. "
      "Uses the two selected curves, or the last two";
  ot->exec = curve_on_surf_blend_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float(ot->srna, "factor", 0.5f, 0.0f, 1.0f, "Factor", "Blend factor", 0.0f, 1.0f);
}

/** \} */

}  // namespace blender
