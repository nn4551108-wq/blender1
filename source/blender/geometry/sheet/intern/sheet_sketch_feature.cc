/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * A sketch feature: the regions of a sketch extruded into prisms (with draft, dome and ramp sections) and Booleaned into a body; and new NURBS surfaces from rows of points.
 * Split out of editcurve_skin.cc (GN3 of memo/geometry_nodes_port_plan.md); what
 * editcurve_skin.cc still uses of it is in GEO_sheet_sketch_feature.hh.
 */

#include "BKE_curve.hh"
#include "BKE_idprop.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_object.hh"
#include "BKE_object_types.hh"
#include "BKE_report.hh"
#include "BKE_sketch.hh"
#include "BLI_array.hh"
#include "BLI_expr_pylike_eval.hh"
#include "BLI_listbase.hh"
#include "BLI_math_base.hh"
#include "BLI_math_base_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_rotation.hh"
#include "BLI_math_rotation_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_string.hh"
#include "BLI_time.hh"
#include "BLI_utildefines.hh"
#include "BLI_vector.hh"
#include "DNA_curve_types.h"
#include "DNA_layer_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "MEM_guardedalloc.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>

#include "GEO_sheet.hh"
#include "GEO_sheet_sketch_feature.hh"

using blender::Vector;

namespace blender {

/* -------------------------------------------------------------------- */
/** \name Small helpers
 * \{ */

bool finite3(const float co[3])
{
  return std::isfinite(co[0]) && std::isfinite(co[1]) && std::isfinite(co[2]);
}

void bp_set(BPoint *bp, const float co[3], float w, float radius, float tilt)
{
  memset(bp, 0, sizeof(*bp));
  copy_v3_v3(bp->vec, co);
  bp->vec[3] = (fabsf(w) < 1.0e-8f) ? 1.0f : w;
  bp->f1 = SELECT;
  bp->radius = (radius > 1.0e-8f) ? radius : 1.0f;
  bp->weight = 1.0f;
  bp->tilt = tilt;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Surface allocation
 * \{ */

Nurb *ed_nurb_new_surface(
    int pntsu, int pntsv, short orderu, short orderv, short flagu, short flagv)
{
  if (pntsu < 2 || pntsv < 2 || orderu < 2 || orderv < 2 || orderu > pntsu || orderv > pntsv ||
      orderu > NURBS_MAX_ORDER || orderv > NURBS_MAX_ORDER)
  {
    return nullptr;
  }
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = pntsu;
  nu->pntsv = pntsv;
  nu->orderu = orderu;
  nu->orderv = orderv;
  nu->flagu = eNurbKnotFlag(int(flagu) & ~int(CU_NURB_CUSTOM));
  nu->flagv = eNurbKnotFlag(int(flagv) & ~int(CU_NURB_CUSTOM));
  nu->resolu = SKIN_RES;
  nu->resolv = SKIN_RES;
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(pntsu) * size_t(pntsv), __func__);
  for (int i = 0; i < pntsu * pntsv; i++) {
    nu->bp[i].vec[3] = 1.0f;
    nu->bp[i].radius = 1.0f;
    nu->bp[i].weight = 1.0f;
    nu->bp[i].f1 = SELECT;
  }
  BKE_nurb_knot_calc_u(nu);
  BKE_nurb_knot_calc_v(nu);
  if (nu->knotsu == nullptr || nu->knotsv == nullptr || !BKE_nurb_check_valid_uv(nu)) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

Object *ed_sheet_node_surface_new(Nurb *nu, const char *name)
{
  /* As #ed_nurb_new_surface_object_world makes it, without Main, a scene or a depsgraph. Nothing
   * counts its users, so freeing it does not follow its pointers. */
  Curve *cu = static_cast<Curve *>(BKE_libblock_alloc(
      nullptr, ID_CU_LEGACY, name, LIB_ID_CREATE_NO_MAIN | LIB_ID_CREATE_NO_USER_REFCOUNT));
  BKE_curve_init(cu, OB_SURF);
  cu->resolu = SKIN_RES;
  cu->resolv = SKIN_RES;
  cu->flag |= CU_3D;
  nu->resolu = std::max<short>(nu->resolu, 1);
  nu->resolv = (nu->pntsv > 1) ? std::max<short>(nu->resolv, 1) : 1;
  BLI_addtail(&cu->nurb, nu);
  Object *ob = BKE_object_add_only_object(nullptr, OB_SURF, name);
  ob->data = &cu->id;
  return ob;
}

bool is_rational_circle(const Nurb *nu)
{
  if (nu->type != CU_NURBS || nu->pntsu != 8 || nu->orderu != 3 || nu->pntsv > 1) {
    return false;
  }
  if ((nu->flagu & (CU_NURB_CYCLIC | CU_NURB_BEZIER)) != (CU_NURB_CYCLIC | CU_NURB_BEZIER)) {
    return false;
  }
  const float w = nu->bp[1].vec[3];
  return fabsf(w - 0.5f * float(M_SQRT2)) < 1.0e-3f;
}

bool install_knots(
    Nurb *nu, bool u_dir, bool custom, const float *src, int src_n)
{
  float **slot = u_dir ? &nu->knotsu : &nu->knotsv;
  eNurbKnotFlag *flag = u_dir ? &nu->flagu : &nu->flagv;
  const int expect = u_dir ? KNOTSU(nu) : KNOTSV(nu);
  if (custom && src != nullptr && src_n == expect) {
    *flag = eNurbKnotFlag(int(*flag) | int(CU_NURB_CUSTOM));
    *slot = MEM_malloc_arrayN<float>(size_t(src_n), __func__);
    memcpy(*slot, src, sizeof(float) * size_t(src_n));
    return true;
  }
  *flag = eNurbKnotFlag(int(*flag) & ~int(CU_NURB_CUSTOM));
  if (u_dir) {
    BKE_nurb_knot_calc_u(nu);
  }
  else {
    BKE_nurb_knot_calc_v(nu);
  }
  if (*slot == nullptr && (u_dir ? (nu->flagu & CU_NURB_BEZIER) : (nu->flagv & CU_NURB_BEZIER))) {
    *flag = eNurbKnotFlag((int(*flag) & ~int(CU_NURB_BEZIER)) | int(CU_NURB_ENDPOINT));
    if (u_dir) {
      BKE_nurb_knot_calc_u(nu);
    }
    else {
      BKE_nurb_knot_calc_v(nu);
    }
  }
  return *slot != nullptr;
}

Nurb *surface_from_rows(const Vector<SkinRow> &rows,
                               short vorder,
                               short vflag,
                               bool custom_v,
                               const float *vknots,
                               int vknot_n,
                               const char **r_err)
{
  if (rows.size() < 2) {
    *r_err = "A surface needs at least two rows";
    return nullptr;
  }
  const SkinRow &r0 = rows[0];
  for (const SkinRow &row : rows) {
    if (row.pnts != r0.pnts || row.order != r0.order || int(row.bp.size()) < row.pnts) {
      *r_err = "Skin rows do not match";
      return nullptr;
    }
  }
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = r0.pnts;
  nu->pntsv = int(rows.size());
  nu->orderu = r0.order;
  nu->orderv = vorder;
  if (nu->orderv > nu->pntsv) {
    nu->orderv = short(nu->pntsv);
  }
  if (nu->orderv < 2) {
    nu->orderv = 2;
  }
  nu->flagu = eNurbKnotFlag(r0.flag);
  nu->flagv = eNurbKnotFlag(vflag);
  nu->resolu = SKIN_RES;
  nu->resolv = SKIN_RES;
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(nu->pntsu) * size_t(nu->pntsv), __func__);
  for (int v = 0; v < nu->pntsv; v++) {
    for (int u = 0; u < nu->pntsu; u++) {
      nu->bp[v * nu->pntsu + u] = rows[v].bp[u];
      nu->bp[v * nu->pntsu + u].f1 = SELECT;
      if (!finite3(nu->bp[v * nu->pntsu + u].vec)) {
        BKE_nurb_free(nu);
        *r_err = "Skin produced a non-finite control point";
        return nullptr;
      }
    }
  }
  if (!install_knots(nu, true, r0.custom_knots, r0.knots.data(), int(r0.knots.size()))) {
    BKE_nurb_free(nu);
    *r_err = "Could not build U knots";
    return nullptr;
  }
  if (!install_knots(nu, false, custom_v, vknots, vknot_n)) {
    BKE_nurb_free(nu);
    *r_err = "Could not build V knots";
    return nullptr;
  }
  if (!BKE_nurb_check_valid_uv(nu)) {
    BKE_nurb_free(nu);
    *r_err = "Skinned surface is not a valid NURBS";
    return nullptr;
  }
  return nu;
}

void ed_surface_nurb_to_world(Nurb *nu, Object *ob)
{
  if (nu == nullptr || nu->bp == nullptr || ob == nullptr) {
    return;
  }
  float mat[4][4];
  BKE_object_to_mat4(ob, mat);
  const int npts = nu->pntsu * max_ii(nu->pntsv, 1);
  for (int i = 0; i < npts; i++) {
    mul_m4_v3(mat, nu->bp[i].vec);
  }
}

/** Bilinear quad. Row v0 is a→b, row v1 is d→c, so the sheet boundary is a→b→c→d. */
Nurb *quad_corners(const float a[3],
                          const float b[3],
                          const float c[3],
                          const float d[3],
                          const char **r_err)
{
  auto row_of = [](const float p0[3], const float p1[3]) {
    SkinRow row;
    row.pnts = 2;
    row.order = 2;
    row.flag = CU_NURB_ENDPOINT;
    row.bp.resize(2);
    bp_set(&row.bp[0], p0, 1.0f, 1.0f, 0.0f);
    bp_set(&row.bp[1], p1, 1.0f, 1.0f, 0.0f);
    return row;
  };
  Vector<SkinRow> rows;
  rows.append(row_of(a, b));
  rows.append(row_of(d, c));
  return surface_from_rows(rows, 2, CU_NURB_ENDPOINT, false, nullptr, 0, r_err);
}

void free_prism(Vector<Nurb *> &parts)
{
  for (Nurb *nu : parts) {
    if (nu != nullptr) {
      BKE_nurb_free(nu);
    }
  }
  parts.clear();
}

/** Ruled face. Row v0 is the profile, row v1 is the profile translated by `dir`. Weights stay. */
static Nurb *extrude_kept(const Nurb *src, const float dir[3])
{
  if (src == nullptr || src->bp == nullptr || src->pntsu < 2) {
    return nullptr;
  }
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = src->pntsu;
  nu->pntsv = 2;
  nu->orderu = src->orderu;
  nu->orderv = 2;
  nu->resolu = std::max<short>(src->resolu, short(SKIN_RES));
  nu->resolv = SKIN_RES;
  nu->flagu = src->flagu;
  nu->flagv = CU_NURB_ENDPOINT;
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(src->pntsu) * 2, __func__);
  for (int i = 0; i < src->pntsu; i++) {
    nu->bp[i] = src->bp[i];
    nu->bp[src->pntsu + i] = src->bp[i];
    add_v3_v3(nu->bp[src->pntsu + i].vec, dir);
  }
  BKE_nurb_knot_calc_u(nu);
  BKE_nurb_knot_calc_v(nu);
  if (nu->knotsu == nullptr || nu->knotsv == nullptr) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

/** Dome wall: the profile, the same profile halfway up, then every point on the peak. */
static Nurb *extrude_dome(const Nurb *src, const float dir[3], const float center[3], const float tip_scale)
{
  if (src == nullptr || src->bp == nullptr || src->pntsu < 2) {
    return nullptr;
  }
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = src->pntsu;
  nu->pntsv = 3;
  nu->orderu = src->orderu;
  nu->orderv = 3;
  nu->resolu = std::max<short>(src->resolu, short(SKIN_RES));
  nu->resolv = SKIN_RES;
  nu->flagu = src->flagu;
  nu->flagv = CU_NURB_ENDPOINT;
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(src->pntsu) * 3, __func__);
  for (int i = 0; i < src->pntsu; i++) {
    nu->bp[i] = src->bp[i];
    nu->bp[src->pntsu + i] = src->bp[i];
    madd_v3_v3fl(nu->bp[src->pntsu + i].vec, dir, 0.5f);
    nu->bp[2 * src->pntsu + i] = src->bp[i];
    float tip[3];
    sub_v3_v3v3(tip, src->bp[i].vec, center);
    madd_v3_v3v3fl(nu->bp[2 * src->pntsu + i].vec, center, tip, tip_scale);
    add_v3_v3(nu->bp[2 * src->pntsu + i].vec, dir);
  }
  BKE_nurb_knot_calc_u(nu);
  BKE_nurb_knot_calc_v(nu);
  if (nu->knotsu == nullptr || nu->knotsv == nullptr) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

static float section_ramp_factor(const float co[3], const float across[3], float lo, float span)
{
  if (span < 1.0e-8f) {
    return 1.0f;
  }
  const float t = (dot_v3v3(co, across) - lo) / span;
  /* A zero-height side does not sew to the caps, so the low edge keeps a hair of wall. */
  return std::max(std::clamp(t, 0.0f, 1.0f), 1.0e-4f);
}

/** Ramp wall: each point of the profile rises in proportion to `across`. */
static Nurb *extrude_ramp(const Nurb *src,
                          const float dir[3],
                          const float across[3],
                          float lo,
                          float span)
{
  if (src == nullptr || src->bp == nullptr || src->pntsu < 2) {
    return nullptr;
  }
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = src->pntsu;
  nu->pntsv = 2;
  nu->orderu = src->orderu;
  nu->orderv = 2;
  nu->resolu = std::max<short>(src->resolu, short(SKIN_RES));
  nu->resolv = SKIN_RES;
  nu->flagu = src->flagu;
  nu->flagv = CU_NURB_ENDPOINT;
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(src->pntsu) * 2, __func__);
  for (int i = 0; i < src->pntsu; i++) {
    nu->bp[i] = src->bp[i];
    nu->bp[src->pntsu + i] = src->bp[i];
    madd_v3_v3fl(nu->bp[src->pntsu + i].vec,
                 dir,
                 section_ramp_factor(src->bp[i].vec, across, lo, span));
  }
  BKE_nurb_knot_calc_u(nu);
  BKE_nurb_knot_calc_v(nu);
  if (nu->knotsu == nullptr || nu->knotsv == nullptr) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

/**
 * Exterior trim of a cap face: the closed profile, given as samples in the cap's
 * UV. The samples are points on the profile, so they are fitted as one closed
 * curve. As the control points of an open cubic they cut the corner between the
 * last and the first sample with a straight line, and the curve shrinks inside
 * the profile everywhere else.
 */
static void feature_write_trim(Nurb *nu, const Vector<float> &uv)
{
  if (nu == nullptr || uv.size() < 6) {
    return;
  }
  Vector<float3> pts;
  for (int i = 0; i + 1 < int(uv.size()); i += 2) {
    const float3 co(uv[i], uv[i + 1], 0.0f);
    if (pts.is_empty() || math::distance(pts.last(), co) > 1.0e-6f) {
      pts.append(co);
    }
  }
  if (pts.size() > 1 && math::distance(pts.first(), pts.last()) <= 1.0e-6f) {
    pts.remove_last();
  }
  Nurb *cnu = bke::nurbs_fit::fit_curve_or_polyline(
      pts, true, bke::nurbs_fit::tolerance_from_size(1.0f));
  if (cnu == nullptr) {
    return;
  }
  NurbTrim *nt = MEM_callocN<NurbTrim>(__func__);
  BLI_listbase_clear(&nt->nurb_list);
  nt->type = CU_TRIM_EXTERIOR;
  nt->parent_nurb = nu;
  BLI_addtail(&nt->nurb_list, cnu);
  BLI_addtail(&nu->trims, nt);
}

/**
 * Frame of the 8 point rational circle: even points on the circle, odd points on the corners
 * of its square. Anything else, a converted Bezier circle (12 points, h1 P h2 per knot), an
 * ellipse from a non-uniform scale or a free closed curve, is not a circle here and gets the
 * trimmed planar cap instead.
 */
static bool profile_circle_frame(const Nurb *nu,
                                 float center[3],
                                 float axis_x[3],
                                 float axis_y[3],
                                 float *radius)
{
  if (nu == nullptr || nu->bp == nullptr || !is_rational_circle(nu)) {
    return false;
  }
  zero_v3(center);
  for (int id = 0; id < 8; id += 2) {
    add_v3_v3(center, nu->bp[id].vec);
  }
  mul_v3_fl(center, 0.25f);
  sub_v3_v3v3(axis_x, nu->bp[6].vec, center);
  sub_v3_v3v3(axis_y, nu->bp[4].vec, center);
  *radius = len_v3v3(nu->bp[0].vec, center);
  if (*radius < 1.0e-6f || normalize_v3(axis_x) < 1.0e-6f || normalize_v3(axis_y) < 1.0e-6f) {
    return false;
  }
  const float tol = *radius * 1.0e-3f;
  if (fabsf(dot_v3v3(axis_x, axis_y)) > 1.0e-3f) {
    return false;
  }
  for (int id = 0; id < 8; id++) {
    const BPoint &bp = nu->bp[id];
    if ((id & 1) == 0) {
      if (fabsf(bp.vec[3] - 1.0f) > 1.0e-3f || fabsf(len_v3v3(bp.vec, center) - *radius) > tol) {
        return false;
      }
      continue;
    }
    /* Corner = previous + next on-circle point, minus the center. */
    float corner[3];
    add_v3_v3v3(corner, nu->bp[id - 1].vec, nu->bp[(id + 1) % 8].vec);
    sub_v3_v3(corner, center);
    if (fabsf(bp.vec[3] - 0.5f * float(M_SQRT2)) > 1.0e-3f || len_v3v3(bp.vec, corner) > tol) {
      return false;
    }
  }
  return true;
}

static void feature_uv_of(const float a[3],
                          const float b[3],
                          const float d[3],
                          const float p[3],
                          float &u,
                          float &v)
{
  float ab[3], ad[3], ap[3];
  sub_v3_v3v3(ab, b, a);
  sub_v3_v3v3(ad, d, a);
  sub_v3_v3v3(ap, p, a);
  const float ab2 = dot_v3v3(ab, ab);
  const float ad2 = dot_v3v3(ad, ad);
  u = (ab2 > 1.0e-12f) ? dot_v3v3(ap, ab) / ab2 : 0.0f;
  v = (ad2 > 1.0e-12f) ? dot_v3v3(ap, ad) / ad2 : 0.0f;
}

static Nurb *feature_disk(const float center[3],
                          const float axis_x[3],
                          const float axis_y[3],
                          float radius,
                          const float shift[3],
                          bool top,
                          const char **r_err)
{
  const float margin = radius * 1.02f;
  float x[3], y[3], origin[3];
  copy_v3_v3(x, axis_x);
  copy_v3_v3(y, axis_y);
  mul_v3_fl(x, margin);
  mul_v3_fl(y, margin);
  copy_v3_v3(origin, center);
  if (shift != nullptr) {
    add_v3_v3(origin, shift);
  }
  float p0[3], p1[3], p2[3], p3[3];
  sub_v3_v3v3(p0, origin, x);
  sub_v3_v3(p0, y);
  add_v3_v3v3(p1, origin, x);
  sub_v3_v3(p1, y);
  add_v3_v3v3(p2, origin, x);
  add_v3_v3(p2, y);
  sub_v3_v3v3(p3, origin, x);
  add_v3_v3(p3, y);
  float a[3], b[3], c[3], d[3];
  if (top) {
    copy_v3_v3(a, p0);
    copy_v3_v3(b, p1);
    copy_v3_v3(c, p2);
    copy_v3_v3(d, p3);
  }
  else {
    copy_v3_v3(a, p0);
    copy_v3_v3(b, p3);
    copy_v3_v3(c, p2);
    copy_v3_v3(d, p1);
  }
  Nurb *nu = quad_corners(a, b, c, d, r_err);
  if (nu == nullptr) {
    return nullptr;
  }
  Vector<float> uv;
  constexpr int N = 48;
  for (int i = 0; i < N; i++) {
    const float ang = float(2.0 * M_PI) * float(i) / float(N);
    float p[3];
    madd_v3_v3v3fl(p, origin, axis_x, std::cos(ang) * radius);
    madd_v3_v3fl(p, axis_y, std::sin(ang) * radius);
    float u, v;
    feature_uv_of(a, b, d, p, u, v);
    uv.append(u);
    uv.append(v);
  }
  feature_write_trim(nu, uv);
  return nu;
}

static Nurb *feature_trim_cap(const Vector<Nurb *> &profiles,
                              const float shift[3],
                              bool top,
                              const char **r_err)
{
  Vector<float> samples;
  auto push_bp = [&](const float co[3]) {
    float p[3];
    copy_v3_v3(p, co);
    if (shift != nullptr) {
      add_v3_v3(p, shift);
    }
    if (samples.size() >= 3 && len_v3v3(&samples[samples.size() - 3], p) <= 1.0e-5f) {
      return;
    }
    samples.append(p[0]);
    samples.append(p[1]);
    samples.append(p[2]);
  };
  for (Nurb *profile : profiles) {
    if (profile == nullptr || profile->bp == nullptr) {
      continue;
    }
    if (profile->orderu <= 2) {
      push_bp(profile->bp[0].vec);
      continue;
    }
    const int res = 8;
    const int len = res * std::max(SEGMENTSU(profile), 1);
    Vector<float> co(int64_t(len) * 3, 0.0f);
    BKE_nurb_makeCurve(profile, co.data(), nullptr, nullptr, nullptr, res, int(sizeof(float[3])), 0);
    /* Up to 64 samples per profile, 8 cut a closed circle into a visible octagon. */
    for (int i = 0; i < len; i += std::max(len / 64, 1)) {
      push_bp(&co[int64_t(i) * 3]);
    }
  }
  const int count = int(samples.size() / 3);
  if (count < 3) {
    if (r_err != nullptr) {
      *r_err = "Region cap needs a closed boundary";
    }
    return nullptr;
  }
  float n[3] = {0.0f, 0.0f, 0.0f};
  for (int i = 0; i < count; i++) {
    const float *p = &samples[int64_t(i) * 3];
    const float *q = &samples[int64_t((i + 1) % count) * 3];
    n[0] += (p[1] - q[1]) * (p[2] + q[2]);
    n[1] += (p[2] - q[2]) * (p[0] + q[0]);
    n[2] += (p[0] - q[0]) * (p[1] + q[1]);
  }
  if (normalize_v3(n) < 1.0e-8f) {
    n[0] = n[1] = 0.0f;
    n[2] = 1.0f;
  }
  float origin[3] = {0.0f, 0.0f, 0.0f};
  for (int i = 0; i < count; i++) {
    add_v3_v3(origin, &samples[int64_t(i) * 3]);
  }
  mul_v3_fl(origin, 1.0f / float(count));
  float axis_x[3], axis_y[3];
  sub_v3_v3v3(axis_x, &samples[3], &samples[0]);
  if (normalize_v3(axis_x) < 1.0e-8f) {
    axis_x[0] = 1.0f;
    axis_x[1] = axis_x[2] = 0.0f;
    if (std::fabs(dot_v3v3(axis_x, n)) > 0.9f) {
      axis_x[0] = 0.0f;
      axis_x[1] = 1.0f;
    }
    cross_v3_v3v3(axis_y, n, axis_x);
    normalize_v3(axis_y);
    cross_v3_v3v3(axis_x, axis_y, n);
    normalize_v3(axis_x);
  }
  else {
    cross_v3_v3v3(axis_y, n, axis_x);
    normalize_v3(axis_y);
  }
  float min_x = 1.0e30f, max_x = -1.0e30f, min_y = 1.0e30f, max_y = -1.0e30f;
  for (int i = 0; i < count; i++) {
    float d[3];
    sub_v3_v3v3(d, &samples[int64_t(i) * 3], origin);
    const float x = dot_v3v3(d, axis_x);
    const float y = dot_v3v3(d, axis_y);
    min_x = std::min(min_x, x);
    max_x = std::max(max_x, x);
    min_y = std::min(min_y, y);
    max_y = std::max(max_y, y);
  }
  const float pad_x = std::max((max_x - min_x) * 0.02f, 1.0e-4f);
  const float pad_y = std::max((max_y - min_y) * 0.02f, 1.0e-4f);
  min_x -= pad_x;
  max_x += pad_x;
  min_y -= pad_y;
  max_y += pad_y;
  auto corner = [&](float x, float y, float out[3]) {
    copy_v3_v3(out, origin);
    madd_v3_v3fl(out, axis_x, x);
    madd_v3_v3fl(out, axis_y, y);
  };
  float p0[3], p1[3], p2[3], p3[3];
  corner(min_x, min_y, p0);
  corner(max_x, min_y, p1);
  corner(max_x, max_y, p2);
  corner(min_x, max_y, p3);
  float a[3], b[3], c[3], d[3];
  if (top) {
    copy_v3_v3(a, p0);
    copy_v3_v3(b, p1);
    copy_v3_v3(c, p2);
    copy_v3_v3(d, p3);
  }
  else {
    copy_v3_v3(a, p0);
    copy_v3_v3(b, p3);
    copy_v3_v3(c, p2);
    copy_v3_v3(d, p1);
  }
  Nurb *nu = quad_corners(a, b, c, d, r_err);
  if (nu == nullptr) {
    return nullptr;
  }
  Vector<float> uv;
  for (int i = 0; i < count; i++) {
    float u, v;
    feature_uv_of(a, b, d, &samples[int64_t(i) * 3], u, v);
    uv.append(u);
    uv.append(v);
  }
  feature_write_trim(nu, uv);
  return nu;
}

/**
 * Interior trims on a cap made by #feature_trim_cap or #feature_disk, one per hole. The cap is
 * a bilinear quad: its first three control points are the corners the UV is measured from.
 */
static void feature_cap_holes(Nurb *cap, const Vector<Vector<Nurb *>> &holes, const float shift[3])
{
  if (cap == nullptr || cap->bp == nullptr || cap->pntsu != 2 || cap->pntsv != 2) {
    return;
  }
  const float *a = cap->bp[0].vec;
  const float *b = cap->bp[1].vec;
  const float *d = cap->bp[2].vec;
  for (const Vector<Nurb *> &hole : holes) {
    Vector<float> uv;
    for (const Nurb *profile : hole) {
      if (profile == nullptr || profile->bp == nullptr) {
        continue;
      }
      const int res = 8;
      const int len = (profile->orderu <= 2) ? profile->pntsu :
                                               res * std::max(SEGMENTSU(profile), 1);
      Vector<float> co(int64_t(len) * 3, 0.0f);
      if (profile->orderu <= 2) {
        for (int i = 0; i < len; i++) {
          copy_v3_v3(&co[int64_t(i) * 3], profile->bp[i].vec);
        }
      }
      else {
        BKE_nurb_makeCurve(
            const_cast<Nurb *>(profile), co.data(), nullptr, nullptr, nullptr, res, int(sizeof(float[3])), 0);
      }
      /* The last point of each piece is the first of the next. */
      const int last = (profile->orderu <= 2) ? len - 1 : len;
      for (int i = 0; i < last; i += std::max(len / 64, 1)) {
        float p[3];
        copy_v3_v3(p, &co[int64_t(i) * 3]);
        if (shift != nullptr) {
          add_v3_v3(p, shift);
        }
        float u, v;
        feature_uv_of(a, b, d, p, u, v);
        uv.append(u);
        uv.append(v);
      }
    }
    if (uv.size() < 6) {
      continue;
    }
    const int before = BLI_listbase_count(&cap->trims);
    feature_write_trim(cap, uv);
    if (BLI_listbase_count(&cap->trims) > before) {
      cap->trims.last()->type = CU_TRIM_INTERIOR;
    }
  }
}

/** Ruled surface from `bottom` to `top`, two profiles with the same knots and weights. */
static Nurb *ruled_between(const Nurb *bottom, const Nurb *top)
{
  if (bottom == nullptr || top == nullptr || bottom->pntsu != top->pntsu) {
    return nullptr;
  }
  float zero[3] = {0.0f, 0.0f, 0.0f};
  Nurb *nu = extrude_kept(bottom, zero);
  if (nu == nullptr) {
    return nullptr;
  }
  for (int i = 0; i < top->pntsu; i++) {
    nu->bp[top->pntsu + i] = top->bp[i];
  }
  return nu;
}

/** Center and radius of a profile that is a rational quadratic circular arc. */
static bool profile_arc_center(const Nurb *nu, float3 &r_center, float &r_radius)
{
  if (nu == nullptr || nu->bp == nullptr || nu->orderu != 3 || nu->pntsu < 3 ||
      (nu->pntsu % 2) == 0)
  {
    return false;
  }
  /* The first piece P0 P1 P2, P1 weighted cos(half angle): the center lies on the line from
   * P1 through the middle of P0 P2. */
  const float3 p0(nu->bp[0].vec), p1(nu->bp[1].vec), p2(nu->bp[2].vec);
  const float w = nu->bp[1].vec[3];
  if (!(w > 1.0e-4f && w < 1.0f - 1.0e-5f)) {
    return false;
  }
  const float3 m = (p0 + p2) * 0.5f;
  const float3 to_p1 = p1 - m;
  if (math::length_squared(to_p1) < 1.0e-20f) {
    return false;
  }
  const float sin_t = std::sqrt(std::max(1.0f - w * w, 0.0f));
  r_radius = math::distance(p0, m) / sin_t;
  r_center = m - math::normalize(to_p1) * (r_radius * w);
  for (int i = 0; i < nu->pntsu; i += 2) {
    if (std::fabs(math::distance(float3(nu->bp[i].vec), r_center) - r_radius) >
        1.0e-4f * std::max(r_radius, 1.0f))
    {
      return false;
    }
  }
  return true;
}

/**
 * Copies of the loops of a face, each curve moved `offset` across the extrude into the face
 * (negative is out of it): lines move sideways and meet again at their corners, arcs keep
 * their center. Arcs have to meet the curves next to them smoothly.
 */
static bool draft_profiles(const Vector<Nurb *> &profiles,
                           const Span<int> loop_sizes,
                           const float normal[3],
                           const float offset,
                           Vector<Nurb *> &r_out,
                           const char **r_err)
{
  const float3 n = math::normalize(float3(normal));
  const float3 ax = math::normalize(
      math::cross(n, std::fabs(n.x) < 0.9f ? float3(1.0f, 0.0f, 0.0f) : float3(0.0f, 1.0f, 0.0f)));
  const float3 ay = math::cross(n, ax);
  auto to2 = [&](const float3 &p) { return float2(math::dot(p, ax), math::dot(p, ay)); };
  /* The loops as polygons in the plane, for which side of a curve the face is on. */
  Vector<Vector<float2>> polys;
  float size = 0.0f;
  {
    int at = 0;
    const Vector<int> sizes = loop_sizes.is_empty() ? Vector<int>{int(profiles.size())} :
                                                      Vector<int>(loop_sizes);
    for (const int count : sizes) {
      Vector<float2> poly;
      for (int k = 0; k < count && at < profiles.size(); k++, at++) {
        const Nurb *p = profiles[at];
        const int res = 8;
        const int len = (p->orderu <= 2) ? p->pntsu : res * std::max(SEGMENTSU(p), 1);
        Vector<float> co(int64_t(len) * 3, 0.0f);
        if (p->orderu <= 2) {
          for (int i = 0; i < len; i++) {
            copy_v3_v3(&co[int64_t(i) * 3], p->bp[i].vec);
          }
        }
        else {
          BKE_nurb_makeCurve(const_cast<Nurb *>(p), co.data(), nullptr, nullptr, nullptr, res, int(sizeof(float[3])), 0);
        }
        for (int i = 0; i < len; i++) {
          poly.append(to2(float3(&co[int64_t(i) * 3])));
        }
      }
      polys.append(std::move(poly));
    }
    float2 mn(1.0e30f), mx(-1.0e30f);
    for (const Vector<float2> &poly : polys) {
      for (const float2 &p : poly) {
        mn = math::min(mn, p);
        mx = math::max(mx, p);
      }
    }
    size = math::distance(mn, mx);
  }
  auto inside = [&](const float2 &q) {
    bool in = false;
    for (const Vector<float2> &poly : polys) {
      for (int i = 0, j = int(poly.size()) - 1; i < poly.size(); j = i++) {
        if (((poly[i].y > q.y) != (poly[j].y > q.y)) &&
            (q.x < (poly[j].x - poly[i].x) * (q.y - poly[i].y) / (poly[j].y - poly[i].y) +
                       poly[i].x))
        {
          in = !in;
        }
      }
    }
    return in;
  };
  const float probe = std::max(size * 1.0e-3f, 1.0e-6f);
  const float tol = std::max(size * 1.0e-5f, 1.0e-7f);
  for (const Nurb *src : profiles) {
    Nurb *nu = BKE_nurb_duplicate(src);
    r_out.append(nu);
    float3 center;
    float radius = 0.0f;
    if (nu->orderu <= 2 && nu->pntsu == 2) {
      const float3 a(nu->bp[0].vec), b(nu->bp[1].vec);
      float3 left = math::cross(n, b - a);
      if (math::length_squared(left) < 1.0e-20f) {
        continue;
      }
      left = math::normalize(left);
      const float3 mid = (a + b) * 0.5f;
      const float s = inside(to2(mid + left * probe)) ? 1.0f : -1.0f;
      for (int i = 0; i < 2; i++) {
        madd_v3_v3fl(nu->bp[i].vec, left, s * offset);
      }
    }
    else if (float circle_x[3], circle_y[3];
             profile_arc_center(nu, center, radius) ||
             profile_circle_frame(nu, center, circle_x, circle_y, &radius))
    {
      /* An even index is on the curve, for an arc and for a whole circle. */
      const float3 on(nu->bp[nu->pntsu / 2 / 2 * 2].vec);
      const float3 to_c = math::normalize(center - on);
      const float r = inside(to2(on + to_c * probe)) ? radius - offset : radius + offset;
      if (r < tol) {
        *r_err = "The draft shrinks an arc away";
        return false;
      }
      const float scale = r / radius;
      for (int i = 0; i < nu->pntsu; i++) {
        float3 p(nu->bp[i].vec);
        p = center + (p - center) * scale;
        copy_v3_v3(nu->bp[i].vec, p);
      }
    }
    else if (std::fabs(offset) > tol) {
      *r_err = "A draft works on lines and arcs";
      return false;
    }
  }
  /* Corners: where two lines met, their moved copies meet where they cross. */
  int at = 0;
  const Vector<int> sizes = loop_sizes.is_empty() ? Vector<int>{int(profiles.size())} :
                                                    Vector<int>(loop_sizes);
  for (const int count : sizes) {
    for (int k = 0; k < count && count > 1; k++) {
      Nurb *a = r_out[at + k];
      Nurb *b = r_out[at + (k + 1) % count];
      BPoint &end = a->bp[a->pntsu - 1];
      BPoint &start = b->bp[0];
      if (len_v3v3(end.vec, start.vec) <= tol) {
        continue;
      }
      const bool lines = a->orderu <= 2 && a->pntsu == 2 && b->orderu <= 2 && b->pntsu == 2;
      if (!lines) {
        *r_err = "With a draft, arcs have to meet the curves next to them smoothly";
        return false;
      }
      const float2 p = to2(float3(a->bp[0].vec)), u = to2(float3(end.vec)) - p;
      const float2 q = to2(float3(start.vec)), v = to2(float3(b->bp[1].vec)) - q;
      const float den = u.x * v.y - u.y * v.x;
      if (std::fabs(den) < 1.0e-12f) {
        continue;
      }
      const float2 w = q - p;
      const float t = (w.x * v.y - w.y * v.x) / den;
      const float3 hit = float3(a->bp[0].vec) + (float3(end.vec) - float3(a->bp[0].vec)) * t;
      copy_v3_v3(end.vec, hit);
      copy_v3_v3(start.vec, hit);
    }
    at += count;
  }
  return true;
}

/**
 * Walls of every loop and the two caps. `loop_sizes` splits `profiles` into the outer loop
 * and then the holes; empty means one outer loop. The walls come in the order of `profiles`.
 * With `top_profiles` (the same curves at the far end, for a draft) the walls rule from each
 * profile to its copy there and `dir` is not used.
 */
/**
 * Dome or ramp instead of a flat prism. A dome meets the outline and is full height at the
 * middle. A ramp is full height on one side of the outline and meets the outline on the other.
 * An outline with a hole is left to the flat prism.
 */
static bool build_section_parts(const Vector<Nurb *> &all_profiles,
                                const float dir[3],
                                const int section,
                                Vector<Nurb *> &parts,
                                const char **r_err,
                                Span<int> loop_sizes = {})
{
  Vector<Nurb *> profiles;
  {
    int at = 0;
    int holes = 0;
    for (int l = 0; l < int(loop_sizes.size()); l++) {
      Vector<Nurb *> loop;
      for (int k = 0; k < loop_sizes[l] && at < int(all_profiles.size()); k++) {
        loop.append(all_profiles[at++]);
      }
      if (l == 0) {
        profiles = std::move(loop);
      }
      else if (!loop.is_empty()) {
        holes++;
      }
    }
    if (loop_sizes.is_empty()) {
      profiles = all_profiles;
    }
    if (holes != 0) {
      if (r_err != nullptr) {
        *r_err = "A section works on an outline without a hole so far";
      }
      return false;
    }
  }
  if (profiles.is_empty()) {
    if (r_err != nullptr) {
      *r_err = "Extrude needs a boundary";
    }
    return false;
  }
  float center[3] = {0.0f, 0.0f, 0.0f};
  int count = 0;
  float lo = 1.0e30f, hi = -1.0e30f;
  float across[3];
  float dir_n[3];
  copy_v3_v3(dir_n, dir);
  if (normalize_v3(dir_n) < 1.0e-8f) {
    dir_n[2] = 1.0f;
  }
  float seed[3] = {1.0f, 0.0f, 0.0f};
  if (std::fabs(dot_v3v3(seed, dir_n)) > 0.9f) {
    seed[0] = 0.0f;
    seed[1] = 1.0f;
  }
  cross_v3_v3v3(across, dir_n, seed);
  if (normalize_v3(across) < 1.0e-8f) {
    across[0] = 1.0f;
  }
  for (Nurb *profile : profiles) {
    if (profile == nullptr || profile->bp == nullptr) {
      continue;
    }
    for (int i = 0; i < profile->pntsu; i++) {
      add_v3_v3(center, profile->bp[i].vec);
      count++;
      const float d = dot_v3v3(profile->bp[i].vec, across);
      lo = std::min(lo, d);
      hi = std::max(hi, d);
    }
  }
  if (count < 3) {
    if (r_err != nullptr) {
      *r_err = "A section needs a closed outline";
    }
    return false;
  }
  mul_v3_fl(center, 1.0f / float(count));
  const float span = hi - lo;
  float axis_x[3], axis_y[3], radius = 0.0f;
  const bool one_circle = profiles.size() == 1 &&
                          profile_circle_frame(profiles[0], center, axis_x, axis_y, &radius);
  for (Nurb *profile : profiles) {
    Nurb *wall = (section == 1) ? extrude_dome(profile, dir, center, 0.002f) :
                                  extrude_ramp(profile, dir, across, lo, span);
    if (wall != nullptr) {
      parts.append(wall);
    }
  }
  if (parts.is_empty()) {
    if (r_err != nullptr) {
      *r_err = "Could not build the section";
    }
    return false;
  }
  bool all_lines = profiles.size() == 4;
  for (Nurb *profile : profiles) {
    if (profile == nullptr || profile->orderu > 2 || profile->pntsu != 2) {
      all_lines = false;
    }
  }
  Nurb *bottom = nullptr;
  Nurb *top = nullptr;
  if (one_circle && section == 1) {
    bottom = feature_disk(center, axis_x, axis_y, radius, nullptr, false, r_err);
    top = feature_disk(center, axis_x, axis_y, radius * 0.002f, dir, true, r_err);
  }
  else if (all_lines) {
    float p[4][3], q[4][3];
    for (int i = 0; i < 4; i++) {
      copy_v3_v3(p[i], profiles[i]->bp[0].vec);
      copy_v3_v3(q[i], p[i]);
      if (section == 2) {
        madd_v3_v3fl(q[i], dir, section_ramp_factor(p[i], across, lo, span));
      }
    }
    bottom = quad_corners(p[0], p[3], p[2], p[1], r_err);
    if (section == 2) {
      top = quad_corners(q[0], q[1], q[2], q[3], r_err);
    }
  }
  else if (section == 2) {
    Vector<Nurb *> lifted;
    for (Nurb *profile : profiles) {
      Nurb *copy = BKE_nurb_duplicate(profile);
      if (copy == nullptr) {
        continue;
      }
      for (int i = 0; i < copy->pntsu; i++) {
        madd_v3_v3fl(copy->bp[i].vec, dir, section_ramp_factor(profile->bp[i].vec, across, lo, span));
      }
      lifted.append(copy);
    }
    bottom = one_circle ? feature_disk(center, axis_x, axis_y, radius, nullptr, false, r_err) :
                          feature_trim_cap(profiles, nullptr, false, r_err);
    top = feature_trim_cap(lifted, nullptr, true, r_err);
    for (Nurb *nu : lifted) {
      BKE_nurb_free(nu);
    }
  }
  else {
    bottom = feature_trim_cap(profiles, nullptr, false, r_err);
  }
  const bool need_top = section == 2 || (section == 1 && one_circle);
  if (bottom == nullptr || (need_top && top == nullptr)) {
    if (bottom != nullptr) {
      BKE_nurb_free(bottom);
    }
    if (top != nullptr) {
      BKE_nurb_free(top);
    }
    if (r_err != nullptr && (*r_err == nullptr || (*r_err)[0] == '\0')) {
      *r_err = "Could not cap the section";
    }
    return false;
  }
  parts.append(bottom);
  if (top != nullptr) {
    parts.append(top);
  }
  return true;
}

bool build_feature_parts(const Vector<Nurb *> &all_profiles,
                                const float dir[3],
                                Vector<Nurb *> &parts,
                                const char **r_err,
                                Span<int> loop_sizes,
                                const Vector<Nurb *> *top_profiles)
{
  Vector<Nurb *> profiles;
  Vector<Vector<Nurb *>> holes;
  {
    int at = 0;
    for (int l = 0; l < int(loop_sizes.size()); l++) {
      Vector<Nurb *> loop;
      for (int k = 0; k < loop_sizes[l] && at < int(all_profiles.size()); k++) {
        loop.append(all_profiles[at++]);
      }
      if (l == 0) {
        profiles = std::move(loop);
      }
      else if (!loop.is_empty()) {
        holes.append(std::move(loop));
      }
    }
    if (loop_sizes.is_empty()) {
      profiles = all_profiles;
    }
  }
  for (Nurb *profile : all_profiles) {
    if (profile == nullptr) {
      continue;
    }
    if (std::find(profiles.begin(), profiles.end(), profile) != profiles.end()) {
      continue;
    }
    bool in_hole = false;
    for (const Vector<Nurb *> &hole : holes) {
      in_hole |= std::find(hole.begin(), hole.end(), profile) != hole.end();
    }
    if (!in_hole) {
      profiles.append(profile);
    }
  }
  if (profiles.is_empty()) {
    if (r_err != nullptr) {
      *r_err = "Extrude needs a boundary";
    }
    return false;
  }
  /* The far end of a profile and of the lists made from them. */
  auto far = [&](const Nurb *profile) -> Nurb * {
    if (top_profiles == nullptr) {
      return nullptr;
    }
    const int64_t i = all_profiles.first_index_of_try(const_cast<Nurb *>(profile));
    return (i >= 0) ? (*top_profiles)[i] : nullptr;
  };
  auto far_list = [&](const Vector<Nurb *> &list) {
    Vector<Nurb *> out;
    for (Nurb *profile : list) {
      out.append(far(profile));
    }
    return out;
  };
  for (Nurb *profile : all_profiles) {
    Nurb *side = (top_profiles != nullptr) ? ruled_between(profile, far(profile)) :
                                             extrude_kept(profile, dir);
    if (side == nullptr) {
      if (r_err != nullptr) {
        *r_err = "Could not extrude a boundary curve";
      }
      return false;
    }
    parts.append(side);
  }
  if (top_profiles != nullptr) {
    /* A draft cap is trimmed to its own loop; the circle and rectangle shortcuts below keep
     * the size of the bottom. */
    Nurb *bottom = feature_trim_cap(profiles, nullptr, false, r_err);
    Nurb *top = feature_trim_cap(far_list(profiles), nullptr, true, r_err);
    if (bottom == nullptr || top == nullptr) {
      if (bottom != nullptr) {
        BKE_nurb_free(bottom);
      }
      if (top != nullptr) {
        BKE_nurb_free(top);
      }
      return false;
    }
    Vector<Vector<Nurb *>> far_holes;
    for (const Vector<Nurb *> &hole : holes) {
      far_holes.append(far_list(hole));
    }
    feature_cap_holes(bottom, holes, nullptr);
    feature_cap_holes(top, far_holes, nullptr);
    parts.append(bottom);
    parts.append(top);
    return true;
  }
  float center[3], axis_x[3], axis_y[3], radius = 0.0f;
  const bool one_circle = profiles.size() == 1 &&
                          profile_circle_frame(profiles[0], center, axis_x, axis_y, &radius);
  /* A cap with holes is always trimmed, so the plain quad is only for a lone rectangle. */
  bool all_lines = profiles.size() == 4 && holes.is_empty();
  for (Nurb *profile : profiles) {
    if (profile == nullptr || profile->orderu > 2 || profile->pntsu != 2) {
      all_lines = false;
    }
  }
  Nurb *bottom = nullptr;
  Nurb *top = nullptr;
  if (one_circle) {
    bottom = feature_disk(center, axis_x, axis_y, radius, nullptr, false, r_err);
    top = feature_disk(center, axis_x, axis_y, radius, dir, true, r_err);
  }
  else if (all_lines) {
    float p[4][3], q[4][3];
    for (int i = 0; i < 4; i++) {
      copy_v3_v3(p[i], profiles[i]->bp[0].vec);
      add_v3_v3v3(q[i], p[i], dir);
    }
    bottom = quad_corners(p[0], p[3], p[2], p[1], r_err);
    top = quad_corners(q[0], q[1], q[2], q[3], r_err);
  }
  else {
    bottom = feature_trim_cap(profiles, nullptr, false, r_err);
    top = feature_trim_cap(profiles, dir, true, r_err);
  }
  if (bottom == nullptr || top == nullptr) {
    if (bottom != nullptr) {
      BKE_nurb_free(bottom);
    }
    if (top != nullptr) {
      BKE_nurb_free(top);
    }
    return false;
  }
  feature_cap_holes(bottom, holes, nullptr);
  feature_cap_holes(top, holes, dir);
  parts.append(bottom);
  parts.append(top);
  return true;
}

void feature_note_region_count(Curve *cu, int count)
{
  if (cu == nullptr) {
    return;
  }
  IDProperty *props = IDP_EnsureProperties(&cu->id);
  if (props == nullptr) {
    return;
  }
  IDProperty *existing = IDP_GetPropertyTypeFromGroup(props, "sketch_regions", IDP_INT);
  if (existing != nullptr) {
    IDP_int_set(existing, count);
    return;
  }
  IDPropertyTemplate val{};
  val.i = count;
  IDProperty *prop = IDP_New(IDP_INT, &val, "sketch_regions");
  if (prop != nullptr) {
    IDP_AddToGroup(props, prop);
  }
}

/**
 * Name `region` the way a construction step keeps it: the curves of its loops, each negated where
 * the loop runs against it, and a point inside it in sketch coordinates.
 */
void ed_sketch_region_key(const Sketch *sk,
                              const SketchRegions *regions,
                              const int region,
                              CurveHistRegion &r_key)
{
  memset(&r_key, 0, sizeof(r_key));
  for (int loop = regions->region_loops[region]; loop < regions->region_loops[region + 1]; loop++)
  {
    for (int i = regions->loop_spans[loop]; i < regions->loop_spans[loop + 1]; i++) {
      const SketchRegionSpan &span = regions->spans[i];
      if (span.entity < 0 || span.entity >= sk->entities_num || sk->entities == nullptr) {
        continue;
      }
      const int uid = sk->entities[span.entity].uid;
      if (uid == 0) {
        continue;
      }
      const int key = (span.t1 < span.t0) ? -uid : uid;
      bool seen = false;
      for (int k = 0; k < r_key.keys_num; k++) {
        seen |= r_key.keys[k] == key;
      }
      if (!seen && r_key.keys_num < int(ARRAY_SIZE(r_key.keys))) {
        r_key.keys[r_key.keys_num++] = key;
      }
    }
  }
  float xy[2] = {0.0f, 0.0f};
  BKE_sketch_region_inside_point(sk, regions, region, xy);
  float plane[4][4];
  BKE_sketch_region_basis(regions, region, plane);
  const float local[3] = {xy[0], xy[1], 0.0f};
  mul_v3_m4v3(r_key.inside, plane, local);
}

/**
 * The region of `regions` that `key` names: the one with the most curves in common, the one that
 * holds its inside point among those. With no curve in common, the region that holds the point.
 * -1 when there is none: the region is gone.
 */
int ed_sketch_region_find(const Sketch *sk,
                              const SketchRegions *regions,
                              const CurveHistRegion &key)
{
  const int holder = BKE_sketch_region_at_3d(
      sk, regions, key.inside[0], key.inside[1], key.inside[2]);
  int best = -1;
  float best_score = 0.0f;
  for (int r = 0; r < regions->region_num; r++) {
    CurveHistRegion have;
    ed_sketch_region_key(sk, regions, r, have);
    int common = 0;
    for (int i = 0; i < key.keys_num; i++) {
      for (int j = 0; j < have.keys_num; j++) {
        common += key.keys[i] == have.keys[j];
      }
    }
    const int either = key.keys_num + have.keys_num - common;
    const float score = (either > 0) ? float(common) / float(either) : 0.0f;
    if (score > best_score + 1.0e-6f ||
        (best >= 0 && score > best_score - 1.0e-6f && r == holder && best != holder))
    {
      best = r;
      best_score = std::max(best_score, score);
    }
  }
  return (best >= 0 && best_score > 0.0f) ? best : holder;
}

/**
 * The faces to extrude from the regions of the sketch on `ob`: the picked regions merged, so
 * curves between two picked regions make no wall. Without picks, the region an older file
 * stored by index, else the first. With `use_regions` (a replay), the regions a step recorded
 * instead of the picks; false with `r_lost` set when one of them is gone. Each face is its outer
 * loop and then its holes, as exact curves in `ob` space, or in world space with `to_world`, and
 * keeps the picked regions it was merged from in #SketchFace::sources. The largest face comes
 * first.
 */
bool sketch_region_faces(Object *ob,
                                bool to_world,
                                Vector<SketchFace> &r_faces,
                                int &r_count,
                                const Span<CurveHistRegion> use_regions,
                                bool *r_lost,
                                bool note_count)
{
  if (ob == nullptr || ob->data == nullptr || !BKE_sketch_id_has(static_cast<const ID *>(ob->data))) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const char *err = nullptr;
  Sketch *sk = BKE_sketch_read_id(&cu->id, &err);
  if (sk == nullptr) {
    return false;
  }
  SketchRegions *regions = BKE_sketch_regions_planar(sk);
  if (regions == nullptr || regions->region_num < 1) {
    BKE_sketch_regions_free(regions);
    BKE_sketch_free(sk);
    return false;
  }
  r_count = regions->region_num;
  /* A node reads the sketch of another object, being evaluated: it writes nothing to it. Nor does
   * a sheet operation: the replay that runs it notes the count (#ed_sketch_note_region_count). */
  if (note_count && !ed_sheet_in_node()) {
    feature_note_region_count(cu, r_count);
  }
  Vector<int> picked(regions->region_num);
  int picked_num = 0;
  if (!use_regions.is_empty()) {
    for (const CurveHistRegion &key : use_regions) {
      const int region = ed_sketch_region_find(sk, regions, key);
      if (region < 0) {
        if (r_lost != nullptr) {
          *r_lost = true;
        }
        BKE_sketch_regions_free(regions);
        BKE_sketch_free(sk);
        return false;
      }
      if (!picked.as_span().take_front(picked_num).contains(region)) {
        picked[picked_num++] = region;
      }
    }
  }
  else {
    picked_num = BKE_sketch_region_picked(sk, regions, picked.data(), regions->region_num);
  }
  if (picked_num == 0) {
    int index = -1;
    for (int i = 0; i < regions->region_num; i++) {
      if (BKE_sketch_region_on_sketch_plane(regions, i)) {
        index = i;
        break;
      }
    }
    if (index < 0) {
      BKE_sketch_regions_free(regions);
      BKE_sketch_free(sk);
      return false;
    }
    picked[0] = index;
    picked_num = 1;
  }
  else {
    const int anchor = picked[0];
    int kept = 0;
    for (int i = 0; i < picked_num; i++) {
      if (BKE_sketch_region_same_plane(regions, anchor, picked[i])) {
        picked[kept++] = picked[i];
      }
    }
    picked_num = kept;
  }
  const int anchor = picked[0];
  float anchor_basis[4][4];
  BKE_sketch_region_basis(regions, anchor, anchor_basis);
  /* The picked regions as a step keeps them, before they are merged. */
  Vector<CurveHistRegion> picked_keys(picked_num);
  for (int i = 0; i < picked_num; i++) {
    ed_sketch_region_key(sk, regions, picked[i], picked_keys[i]);
  }
  SketchRegions *merged = BKE_sketch_regions_merge(sk, regions, picked.data(), picked_num);
  if (merged != nullptr && merged->region_basis != nullptr) {
    for (int r = 0; r < merged->region_num; r++) {
      copy_m4_m4(merged->region_basis[r], anchor_basis);
    }
  }
  const SketchRegions *use = (merged != nullptr) ? merged : regions;
  /* Which face each picked region went into: the one that holds its inside point, else the one
   * with the most curves in common. */
  Vector<int> picked_face(picked_num, -1);
  for (int i = 0; i < picked_num; i++) {
    if (merged == nullptr) {
      picked_face[i] = picked[i];
      continue;
    }
    const float *p = picked_keys[i].inside;
    picked_face[i] = BKE_sketch_region_at_3d(sk, merged, p[0], p[1], p[2]);
    if (picked_face[i] < 0) {
      picked_face[i] = ed_sketch_region_find(sk, merged, picked_keys[i]);
    }
  }
  for (int r = 0; r < use->region_num; r++) {
    SketchFace face;
    for (int i = 0; i < picked_num; i++) {
      if (picked_face[i] == r) {
        face.sources.append(picked_keys[i]);
      }
    }
    for (int loop = use->region_loops[r]; loop < use->region_loops[r + 1]; loop++) {
      int made = 0;
      for (int i = use->loop_spans[loop]; i < use->loop_spans[loop + 1]; i++) {
        Nurb *nu = BKE_sketch_region_span_nurb(sk, &use->spans[i], SKIN_RES);
        if (nu == nullptr) {
          continue;
        }
        if (to_world) {
          ed_surface_nurb_to_world(nu, ob);
        }
        face.profiles.append(nu);
        const int entity = use->spans[i].entity;
        const int uid = (entity >= 0 && entity < sk->entities_num && sk->entities != nullptr) ?
                            sk->entities[entity].uid :
                            0;
        face.wall_uids.append(uid);
        made++;
      }
      if (made > 0) {
        face.loop_sizes.append(made);
      }
      else if (loop == use->region_loops[r]) {
        break;
      }
    }
    if (face.loop_sizes.is_empty()) {
      face.free();
      continue;
    }
    face.area = std::fabs(BKE_sketch_region_area(sk, use, r));
    {
      float ob_mat[4][4], basis[4][4], plane[4][4], placed[4][4], to_world[4][4];
      BKE_object_to_mat4(ob, ob_mat);
      copy_m4_m4(basis, sk->basis);
      BKE_sketch_region_basis(use, r, plane);
      mul_m4_m4m4(placed, basis, plane);
      mul_m4_m4m4(to_world, ob_mat, placed);
      float xy[2] = {0.0f, 0.0f};
      BKE_sketch_region_inside_point(sk, use, r, xy);
      const float local[3] = {xy[0], xy[1], 0.0f};
      mul_v3_m4v3(face.inside, to_world, local);
      copy_v3_v3(face.normal, to_world[2]);
      if (normalize_v3(face.normal) < 1.0e-8f) {
        face.normal[0] = face.normal[1] = 0.0f;
        face.normal[2] = 1.0f;
      }
    }
    r_faces.append(std::move(face));
  }
  BKE_sketch_regions_free(merged);
  BKE_sketch_regions_free(regions);
  BKE_sketch_free(sk);
  std::stable_sort(r_faces.begin(), r_faces.end(), [](const SketchFace &x, const SketchFace &y) {
    return x.area > y.area;
  });
  return !r_faces.is_empty();
}

void SketchFace::free()
{
  for (Nurb *nu : this->profiles) {
    if (nu != nullptr) {
      BKE_nurb_free(nu);
    }
  }
  this->profiles.clear();
  this->loop_sizes.clear();
}

/**
 * How far an end of a tool body is kept from a face of `target` it would otherwise touch.
 * Well over the sewing tolerance of the sheet, or the end is sewn to the face it clears.
 */
static float feature_clearance(const Object *target, const float size)
{
  const Curve *cu = (target != nullptr && target->data != nullptr) ?
                        id_cast<const Curve *>(target->data) :
                        nullptr;
  const float tol = (cu != nullptr && cu->sheet_tol > 0.0f) ? cu->sheet_tol : 1.0e-4f;
  return std::max(size * 0.02f, tol * 5.0f);
}

/** Lowest and highest reach of `ob` along the unit vector `unit`, from its control points. */
static bool object_extent_along(Object *ob, const float unit[3], float &r_lo, float &r_hi)
{
  if (ob == nullptr || ob->data == nullptr || !ELEM(ob->type, OB_SURF, OB_CURVES_LEGACY)) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  float mat[4][4];
  BKE_object_to_mat4(ob, mat);
  r_lo = 1.0e30f;
  r_hi = -1.0e30f;
  for (const Nurb &nu : cu->nurb) {
    if (nu.bp == nullptr) {
      continue;
    }
    for (int i = 0; i < nu.pntsu * std::max<int>(nu.pntsv, 1); i++) {
      float co[3];
      mul_v3_m4v3(co, mat, nu.bp[i].vec);
      const float d = dot_v3v3(co, unit);
      r_lo = std::min(r_lo, d);
      r_hi = std::max(r_hi, d);
    }
  }
  return r_hi >= r_lo;
}

/**
 * Where an end cap of the tool would lie on a face of `target`, move it a little past that
 * face, to the side where the extra bit of tool changes nothing: into the material for a
 * union, out into the air for a difference. The two sides of the cap are probed at a point
 * inside the sketch region. A cap that does not touch a face, or an intersection, stays.
 */
static void feature_clear_coplanar(Object *target,
                                   const int operation,
                                   const float inside[3],
                                   const float unit[3],
                                   float &start,
                                   float &depth)
{
  if (target == nullptr || !ELEM(operation, 1, 2)) {
    return;
  }
  float lo = 0.0f, hi = 0.0f;
  if (!object_extent_along(target, unit, lo, hi)) {
    return;
  }
  const float size = std::max(hi - lo, std::fabs(depth));
  const float probe = std::max(size * 2.0e-3f, 1.0e-4f);
  const float margin = feature_clearance(target, size);
  auto inside_at = [&](float along) {
    float co[3];
    madd_v3_v3v3fl(co, inside, unit, along);
    return ed_sheet_contains_world(target, co);
  };
  /* Union absorbs the extra tool into the material, a difference into the air. */
  auto absorbs = [&](bool in_material) { return (operation == 1) ? in_material : !in_material; };
  const float near_at = std::min(start, start + depth);
  const float far_at = std::max(start, start + depth);
  const bool near_in = inside_at(near_at - probe);
  const bool far_in = inside_at(far_at + probe);
  float grow_near = 0.0f;
  float grow_far = 0.0f;
  if (near_in != inside_at(near_at + probe) && absorbs(near_in)) {
    grow_near = margin;
  }
  if (far_in != inside_at(far_at - probe) && absorbs(far_in)) {
    grow_far = margin;
  }
  if (depth >= 0.0f) {
    start -= grow_near;
    depth += grow_near + grow_far;
  }
  else {
    start += grow_far;
    depth -= grow_near + grow_far;
  }
}

SketchFeatureSpan ed_sketch_feature_through_span(Object *target,
                                                 const float plane_point[3],
                                                 const float unit[3],
                                                 const float start_in,
                                                 const bool both)
{
  SketchFeatureSpan span;
  if (target == nullptr || plane_point == nullptr || unit == nullptr || len_v3(unit) < 1.0e-8f) {
    return span;
  }
  float lo = 0.0f, hi = 0.0f;
  if (!object_extent_along(target, unit, lo, hi)) {
    return span;
  }
  span.measured = true;
  const float plane_at = dot_v3v3(plane_point, unit);
  lo -= plane_at;
  hi -= plane_at;
  span.reach = hi - lo;
  const float margin = feature_clearance(target, span.reach);
  if (both) {
    span.start = lo - margin;
    span.depth = span.reach + 2.0f * margin;
  }
  else {
    span.start = std::max(start_in, std::min(lo - margin, 0.0f));
    span.depth = hi + margin - span.start;
  }
  span.ok = span.depth > margin;
  return span;
}

/** Every pointer the bodies of the feature have to `gone`, an object it just freed, cleared. */
static void sketch_feature_unlink(Object *target,
                                  const SketchFeatureParams &params,
                                  const SketchFeatureMade &made,
                                  const Object *gone)
{
  for (Object *ob : {target, params.reuse}) {
    if (ob != nullptr && ob->data != nullptr) {
      ed_sheet_unlink_object(id_cast<Curve *>(ob->data), gone);
    }
  }
  for (const SketchFeatureMade::Body &body : made.bodies) {
    ed_sheet_unlink_object(id_cast<Curve *>(body.ob->data), gone);
  }
}

/**
 * The extrude of the regions of the sketch on `sketch_ob` and, for an operation, its Boolean with
 * `target`: no context, nothing tagged or recorded. The bodies it extrudes come and go through
 * `bodies`. \return How many regions were built, or -1 with `msg`.
 */
int sketch_feature_build(Object *sketch_ob,
                                Object *target,
                                const SketchFeatureParams &params,
                                const SketchFeatureBodies &bodies,
                                SketchFeatureMade &r_made,
                                const char **msg)
{
  const int operation = params.operation;
  if (operation != 0 && (target == nullptr || !ed_sheet_is_body(target) ||
                         ID_IS_LINKED(target) || ID_IS_LINKED(target->data)))
  {
    *msg = "Select a sheet body to join with, cut, or intersect";
    return -1;
  }
  /* In a node the bodies are outside of Main: no objects are made in it, nothing is tagged and
   * nothing recorded. A new body is handed back in `params.r_node_body`. */
  const bool in_node = ed_sheet_in_node();
  float4x4 reuse_inverse = float4x4::identity();
  const bool reuse_local = operation == 0 && !in_node && params.reuse != nullptr;
  if (reuse_local && !invert_m4_m4(reuse_inverse.ptr(), params.reuse->object_to_world().ptr())) {
    *msg = "The reused body's transform is singular";
    return -1;
  }
  Vector<SketchFace> faces;
  int region_count = 0;
  bool lost = false;
  const bool found = sketch_region_faces(
      sketch_ob, true, faces, region_count, params.regions, &lost, bodies.note_count);
  r_made.region_count = region_count;
  if (!found) {
    *msg = lost ? "A sketch region it was built from is gone" : "The sketch has no closed region";
    return -1;
  }
  for (const SketchFace &face : faces) {
    r_made.all_sources.extend(face.sources);
  }
  float unit[3];
  copy_v3_v3(unit, params.dir);
  float depth_in = normalize_v3(unit);
  if (depth_in < 1.0e-8f) {
    copy_v3_v3(unit, faces[0].normal);
    depth_in = params.through_all ? 0.0f : params.normal_depth;
  }
  bool node_bodies_apart = false;
  auto body_free = [&](Object *ob) {
    bodies.drop(ob);
    sketch_feature_unlink(target, params, r_made, ob);
  };
  int done = 0;
  int region = 0;
  const char *why = "Could not extrude the sketch region";
  /* Emboss: the layer over the face the sketch is on, which the prism is cut to. */
  Object *slab = nullptr;
  if (params.face_id != 0) {
    Vector<float3> pts;
    for (const SketchFace &face : faces) {
      for (const Nurb *nu : face.profiles) {
        for (int i = 0; i < nu->pntsu; i++) {
          pts.append(float3(nu->bp[i].vec));
        }
      }
    }
    slab = ed_sheet_face_slab(
        params.face_ob, params.face_id, pts, params.face_from, params.face_to, msg);
    if (slab == nullptr) {
      for (SketchFace &face : faces) {
        face.free();
      }
      return -1;
    }
  }
  const float tan_draft = std::tan(params.draft);
  for (SketchFace &face : faces) {
    const int face_region = region++;
    if (params.only_region >= 0 && face_region != params.only_region) {
      face.free();
      continue;
    }
    /* Along `unit`, measured from the sketch plane. */
    float start = params.start;
    float depth = depth_in;
    const float plane_at = dot_v3v3(face.inside, unit);
    if (slab != nullptr) {
      /* Through the layer, whichever way the face bends from the sketch plane. */
      float lo = 0.0f, hi = 0.0f;
      object_extent_along(slab, unit, lo, hi);
      const float margin = feature_clearance(slab, hi - lo);
      start = lo - plane_at - margin;
      depth = hi - lo + 2.0f * margin;
    }
    else if (params.through_all && target != nullptr) {
      const SketchFeatureSpan span = ed_sketch_feature_through_span(
          target, face.inside, unit, start, params.symmetric);
      if (!span.ok) {
        why = span.measured ? "The target body is not on the side the sketch extrudes to" :
                              "Could not measure the target body";
        face.free();
        continue;
      }
      start = span.start;
      depth = span.depth;
    }
    else if (params.symmetric) {
      start -= 0.5f * depth;
    }
    if (slab == nullptr) {
      feature_clear_coplanar(target, operation, face.inside, unit, start, depth);
    }
    float shift[3], dir[3];
    mul_v3_v3fl(shift, unit, start);
    mul_v3_v3fl(dir, unit, depth);
    const char *err = nullptr;
    /* A draft moves the walls into the face by height times its tangent, measured from the
     * sketch plane. */
    Vector<Nurb *> bottom, top;
    bool drafted = true;
    if (params.draft != 0.0f) {
      drafted = draft_profiles(
                    face.profiles, face.loop_sizes, unit, start * tan_draft, bottom, &err) &&
                draft_profiles(face.profiles,
                               face.loop_sizes,
                               unit,
                               (start + depth) * tan_draft,
                               top,
                               &err);
      for (Nurb *nu : top) {
        for (int i = 0; i < nu->pntsu; i++) {
          add_v3_v3(nu->bp[i].vec, dir);
        }
      }
      for (Nurb *nu : face.profiles) {
        BKE_nurb_free(nu);
      }
      face.profiles = bottom;
      bottom.clear();
    }
    for (Nurb *nu : face.profiles) {
      for (int i = 0; i < nu->pntsu * std::max<int>(nu->pntsv, 1); i++) {
        add_v3_v3(nu->bp[i].vec, shift);
      }
    }
    for (Nurb *nu : top) {
      for (int i = 0; i < nu->pntsu; i++) {
        add_v3_v3(nu->bp[i].vec, shift);
      }
    }
    Vector<Nurb *> parts;
    /* A pillow is a flat prism first; its far face is raised once the body is built. */
    const bool pillow = params.section == 3;
    const bool sectioned = params.section != 0 && !pillow && params.draft == 0.0f;
    const bool built = drafted &&
                       (sectioned ? build_section_parts(face.profiles,
                                                       dir,
                                                       params.section,
                                                       parts,
                                                       &err,
                                                       face.loop_sizes) :
                                    build_feature_parts(face.profiles,
                                                        dir,
                                                        parts,
                                                        &err,
                                                        face.loop_sizes,
                                                        top.is_empty() ? nullptr : &top));
    /* The caps are bounded by these loops after the profiles are freed: without them every
     * wall bounds the outside, and a hole is part of the outline. */
    const Vector<int> loop_sizes = face.loop_sizes;
    face.free();
    for (Nurb *nu : bottom) {
      BKE_nurb_free(nu);
    }
    for (Nurb *nu : top) {
      BKE_nurb_free(nu);
    }
    /* A dome is a wall and its base. A flat prism also has a top. */
    if (!built || parts.size() < (sectioned ? 2 : 3)) {
      free_prism(parts);
      why = (err != nullptr) ? err : why;
      continue;
    }
    Object *body = bodies.make(parts[0]);
    Curve *cu_body = id_cast<Curve *>(body->data);
    for (int i = 1; i < parts.size(); i++) {
      parts[i]->resolu = SKIN_RES;
      parts[i]->resolv = SKIN_RES;
      BLI_addtail(&cu_body->nurb, parts[i]);
    }
    if (reuse_local) {
      /* Profiles and the new prism are in world space. Replaying into an existing object
       * must build its topology in that object's local frame before the data is swapped. */
      BKE_curve_transform(cu_body, reuse_inverse.ptr(), false, false);
      const float4x4 &world = params.reuse->object_to_world();
      BKE_object_apply_mat4(body, world.ptr(), false, false);
      body->runtime->object_to_world = world;
      body->runtime->world_to_object = reuse_inverse;
    }
    const int walls = int(parts.size()) - 2;
    bodies.loops(body, walls, loop_sizes);
    if (params.draft == 0.0f && (params.section == 0 || pillow)) {
      /* Drafted walls are no profile moved along the extrude; their kinds are recognized. */
      /* The uids follow the region spans, which is the order the walls were built in. */
      ed_sheet_note_extrusion(body, 0, walls, 2, face.wall_uids);
    }
    const char *bool_msg = "Sheet boolean failed";
    if (slab != nullptr && ed_sheet_boolean_tool(body, slab, 2, &bool_msg) < 0) {
      body_free(body);
      why = bool_msg;
      continue;
    }
    if (pillow) {
      /* The far face of the prism, or of the layer it was cut to: the top of an emboss, the
       * floor of a deboss. It rises away from the body it bounds. */
      SheetReliefParams relief = params.pillow;
      if (relief.source == CU_RELIEF_SOURCE_IMAGE) {
        ed_sketch_axis_x(sketch_ob, relief.image_x);
      }
      const int far_face = ed_sheet_far_face(body, unit);
      const char *raise_msg = "Could not raise the pillow";
      SheetReliefReport report;
      if (far_face == 0 || ed_sheet_relief_raise(body, far_face, relief, &raise_msg, &report) < 0)
      {
        body_free(body);
        why = raise_msg;
        continue;
      }
      r_made.raised = true;
      r_made.report = report;
    }
    if (operation == 0) {
      if (in_node) {
        /* One body is what a node gives: the regions of a step merge into one face. */
        if (params.r_node_body == nullptr || *params.r_node_body != nullptr) {
          body_free(body);
          node_bodies_apart = true;
          continue;
        }
        *params.r_node_body = cu_body;
        body->data = nullptr;
        BKE_id_free(nullptr, body);
        done++;
        continue;
      }
      if (params.reuse != nullptr) {
        Curve *dst_cu = id_cast<Curve *>(params.reuse->data);
        BKE_curve_sheet_swap(dst_cu, cu_body);
        body_free(body);
        ed_sheet_delta_reset(dst_cu);
      }
      else {
        r_made.bodies.append({body, face_region, face.sources});
      }
      done++;
      continue;
    }
    const int status = ed_sheet_boolean_tool(target, body, operation - 1, &bool_msg);
    body_free(body);
    if (status < 0) {
      why = bool_msg;
      continue;
    }
    done++;
    why = bool_msg;
  }
  if (slab != nullptr) {
    ed_sheet_node_surface_free(slab);
    sketch_feature_unlink(target, params, r_made, slab);
  }
  if (in_node) {
    if (done == 0 || node_bodies_apart) {
      if (params.r_node_body != nullptr && *params.r_node_body != nullptr) {
        ed_sheet_node_curve_free(*params.r_node_body);
        *params.r_node_body = nullptr;
      }
      *msg = node_bodies_apart ? "The regions do not touch: one node builds one body" : why;
      return -1;
    }
    return done;
  }
  r_made.ran = true;
  if (done == 0) {
    *msg = why;
    return -1;
  }
  *msg = (operation == 0) ? "Extruded the picked sketch regions" : why;
  return done;
}

/** The bodies a feature makes outside of Main, as a node and a replay make them. */
Object *sketch_feature_body_outside(Nurb *nu)
{
  return ed_sheet_node_surface_new(nu, "Extrude");
}

int ed_sketch_feature_run(Object *sketch_ob,
                          Object *target,
                          const SketchFeatureParams &params,
                          const char **r_msg,
                          SketchFeatureRunInfo *r_info)
{
  const char *dummy = nullptr;
  const char **msg = (r_msg != nullptr) ? r_msg : &dummy;
  SketchFeatureBodies bodies;
  bodies.make = sketch_feature_body_outside;
  bodies.drop = ed_sheet_node_surface_free;
  bodies.loops = ed_sheet_feature_loops;
  bodies.note_count = false;
  SketchFeatureMade made;
  const int done = sketch_feature_build(sketch_ob, target, params, bodies, made, msg);
  if (r_info != nullptr) {
    r_info->ran = made.ran;
    r_info->raised = made.raised;
    r_info->relief = made.report;
    r_info->region_count = made.region_count;
  }
  return done;
}

}  // namespace blender
