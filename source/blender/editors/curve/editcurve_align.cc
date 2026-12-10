/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Sketch construction and editing, sheet solids, and placement tools.
 * Results are NURBS curves or sheet bodies.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <numeric>

#include "MEM_guardedalloc.h"

#include "DNA_curve_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BLI_listbase.hh"
#include "BLI_delaunay_2d.hh"
#include "BLI_map.hh"
#include "BLI_math_base_c.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_rotation_c.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_string.hh"
#include "BLI_utildefines.hh"
#include "BLI_string_utf8.hh"
#include "BLI_vector.hh"

#include "BKE_collection.hh"
#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_mesh.hh"
#include "BKE_nurbs_deriv.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"
#include "DEG_depsgraph_query.hh"

#include "ED_object.hh"
#include "ED_screen.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "GEO_sheet_surface_network.hh"
#include "GEO_sheet_query.hh"

#include "curve_intern.hh"

namespace blender {

static const float k_circle[8][2] = {
    {0.0f, -1.0f},
    {-1.0f, -1.0f},
    {-1.0f, 0.0f},
    {-1.0f, 1.0f},
    {0.0f, 1.0f},
    {1.0f, 1.0f},
    {1.0f, 0.0f},
    {1.0f, -1.0f},
};

struct CurveHold {
  Vector<Nurb *> owned;
  void add(Nurb *nu)
  {
    if (nu != nullptr) {
      owned.append(nu);
    }
  }
  void drop(Nurb *nu)
  {
    for (Nurb *&item : owned) {
      if (item == nu) {
        item = nullptr;
      }
    }
  }
  ~CurveHold()
  {
    for (Nurb *nu : owned) {
      if (nu != nullptr) {
        BKE_nurb_free(nu);
      }
    }
  }
};

struct PlaceClip {
  char names[32][64];
  int count = 0;
  float from_a[3];
  float from_b[3];
  float from_c[3];
  bool valid = false;
};

static PlaceClip g_place_clip;

static wmOperatorStatus fail(wmOperator *op, const char *message)
{
  BKE_report(op->reports, RPT_ERROR, message);
  return OPERATOR_CANCELLED;
}

static void tag_object(bContext *C, Object *ob)
{
  if (ob == nullptr || ob->data == nullptr) {
    return;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&ob->id, ID_RECALC_GEOMETRY | ID_RECALC_TRANSFORM);
  BKE_curve_batch_cache_dirty_tag(cu, BKE_CURVE_BATCH_DIRTY_ALL);
  if (C != nullptr) {
    WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
    WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, ob);
  }
}

static float (*alloc_xyz(int count))[3]
{
  return reinterpret_cast<float(*)[3]>(MEM_calloc_arrayN<float>(size_t(count) * 3, __func__));
}

static void set_cv(BPoint *bp, const float co[3], float weight)
{
  copy_v3_v3(bp->vec, co);
  bp->vec[3] = weight;
}

static Nurb *curve_new(int points, short order, short flag)
{
  if (points < 2 || order < 2 || order > points || order > NURBS_MAX_ORDER) {
    return nullptr;
  }
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = points;
  nu->pntsv = 1;
  nu->orderu = order;
  nu->orderv = 1;
  nu->resolu = 16;
  nu->resolv = 1;
  nu->flagu = eNurbKnotFlag(flag);
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(points), __func__);
  for (int i = 0; i < points; i++) {
    nu->bp[i].vec[3] = 1.0f;
    nu->bp[i].radius = 1.0f;
    nu->bp[i].weight = 1.0f;
    nu->bp[i].f1 = SELECT;
  }
  BKE_nurb_knot_calc_u(nu);
  if (nu->knotsu == nullptr) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

static Object *publish_curve(bContext *C, Nurb *nu, const char *name)
{
  float loc[3] = {0.0f, 0.0f, 0.0f};
  Object *ob = ed::object::add_type(C, OB_CURVES_LEGACY, name, loc, nullptr, false, 0);
  zero_v3(ob->loc);
  zero_v3(ob->rot);
  ob->scale[0] = ob->scale[1] = ob->scale[2] = 1.0f;
  Curve *cu = id_cast<Curve *>(ob->data);
  cu->flag |= CU_3D;
  cu->resolu = 16;
  BKE_nurbList_free(&cu->nurb);
  BLI_addtail(&cu->nurb, nu);
  tag_object(C, ob);
  return ob;
}

static void axes_from_normal(const float normal[3], float x_axis[3], float y_axis[3], float z_axis[3])
{
  if (normalize_v3_v3(z_axis, normal) < 1.0e-8f) {
    zero_v3(z_axis);
    z_axis[2] = 1.0f;
  }
  float up[3] = {0.0f, 1.0f, 0.0f};
  if (fabsf(dot_v3v3(up, z_axis)) > 0.9f) {
    up[0] = 0.0f;
    up[1] = 0.0f;
    up[2] = 1.0f;
  }
  cross_v3_v3v3(x_axis, up, z_axis);
  normalize_v3(x_axis);
  cross_v3_v3v3(y_axis, z_axis, x_axis);
  normalize_v3(y_axis);
}

static void read_normal(const wmOperator *op, float normal[3])
{
  RNA_float_get_array(op->ptr, "normal", normal);
}

static Nurb *make_circle(const float center[3], const float x_axis[3], const float y_axis[3], float radius_x, float radius_y)
{
  Nurb *nu = curve_new(8, 3, short(CU_NURB_CYCLIC | CU_NURB_BEZIER));
  if (nu == nullptr) {
    return nullptr;
  }
  for (int i = 0; i < 8; i++) {
    float co[3];
    copy_v3_v3(co, center);
    madd_v3_v3fl(co, x_axis, k_circle[i][0] * radius_x);
    madd_v3_v3fl(co, y_axis, k_circle[i][1] * radius_y);
    set_cv(&nu->bp[i], co, (i & 1) ? (0.5f * float(M_SQRT2)) : 1.0f);
  }
  return nu;
}

static Nurb *make_arc(const float center[3],
                      const float x_axis[3],
                      const float y_axis[3],
                      float radius,
                      float angle_start,
                      float sweep)
{
  if (fabsf(sweep) < 1.0e-4f || radius <= 1.0e-8f) {
    return nullptr;
  }
  const float span = float(M_PI) * 0.5f;
  const int spans = max_ii(1, int(ceilf(fabsf(sweep) / span - 1.0e-4f)));
  Nurb *nu = curve_new(2 * spans + 1, 3, short(CU_NURB_ENDPOINT | CU_NURB_BEZIER));
  if (nu == nullptr) {
    return nullptr;
  }
  auto place = [&](int index, float angle, float weight, float radial) {
    float co[3];
    copy_v3_v3(co, center);
    madd_v3_v3fl(co, x_axis, cosf(angle) * radial);
    madd_v3_v3fl(co, y_axis, sinf(angle) * radial);
    set_cv(&nu->bp[index], co, weight);
  };
  for (int span = 0; span < spans; span++) {
    const float t0 = angle_start + sweep * (float(span) / float(spans));
    const float t1 = angle_start + sweep * (float(span + 1) / float(spans));
    const float mid = 0.5f * (t0 + t1);
    const float alpha = 0.5f * (t1 - t0);
    const float cosine = cosf(alpha);
    place(span * 2, t0, 1.0f, radius);
    if (fabsf(cosine) < 1.0e-4f) {
      BKE_nurb_free(nu);
      return nullptr;
    }
    place(span * 2 + 1, mid, cosine, radius / cosine);
    if (span == spans - 1) {
      place(span * 2 + 2, t1, 1.0f, radius);
    }
  }
  return nu;
}

static Nurb *make_polyline(const float (*points)[3], int count, bool cyclic)
{
  Nurb *nu = curve_new(count, 2, cyclic ? short(CU_NURB_CYCLIC) : short(CU_NURB_ENDPOINT));
  if (nu == nullptr) {
    return nullptr;
  }
  for (int i = 0; i < count; i++) {
    set_cv(&nu->bp[i], points[i], 1.0f);
  }
  return nu;
}

static bool sample_curve(const Nurb *nu, int resolu, Vector<float> &points)
{
  points.clear();
  if (nu == nullptr || nu->bp == nullptr || nu->knotsu == nullptr || nu->pntsu < 2) {
    return false;
  }
  const int segments = (nu->flagu & CU_NURB_CYCLIC) ? nu->pntsu : max_ii(nu->pntsu - 1, 1);
  const int count = max_ii(segments * resolu, 2);
  float *raw = MEM_calloc_arrayN<float>(size_t(count) * 3, __func__);
  BKE_nurb_makeCurve(nu, raw, nullptr, nullptr, nullptr, resolu, int(sizeof(float[3])));
  points.reserve(size_t(count) * 3);
  for (int i = 0; i < count * 3; i++) {
    points.append(raw[i]);
  }
  MEM_freeN(raw);
  return points.size() >= 6;
}

static int sample_count(const Vector<float> &points)
{
  return int(points.size() / 3);
}

static void sample_at(const Vector<float> &points, int index, float out[3])
{
  const int count = sample_count(points);
  const int wrapped = (index % count + count) % count;
  copy_v3_v3(out, &points[size_t(wrapped) * 3]);
}

static Nurb *world_duplicate(Object *ob, const Nurb *src)
{
  if (src == nullptr || src->pntsv > 1) {
    return nullptr;
  }
  float mat[4][4];
  BKE_object_to_mat4(ob, mat);
  if (src->type == CU_BEZIER && src->bezt != nullptr && src->pntsu >= 2) {
    /* The same cubic as a NURBS curve: knots of multiplicity 3 at every key point. A cyclic
     * curve wraps, so its knots run one span past each end of the domain. */
    const bool cyclic = (src->flagu & CU_NURB_CYCLIC) != 0;
    const int segments = cyclic ? src->pntsu : src->pntsu - 1;
    const int count = segments * 3 + (cyclic ? 0 : 1);
    Nurb *nu = curve_new(count, 4, cyclic ? short(CU_NURB_CYCLIC) : short(CU_NURB_ENDPOINT));
    if (nu == nullptr) {
      return nullptr;
    }
    for (int key = 0; key < src->pntsu; key++) {
      const BezTriple *bezt = &src->bezt[key];
      const int first = key * 3;
      if (first < count) {
        set_cv(&nu->bp[first], bezt->vec[1], 1.0f);
      }
      if (first + 1 < count) {
        set_cv(&nu->bp[first + 1], bezt->vec[2], 1.0f);
      }
      if (key > 0 || cyclic) {
        set_cv(&nu->bp[(first + count - 1) % count], bezt->vec[0], 1.0f);
      }
    }
    for (int i = 0; i < count; i++) {
      mul_m4_v3(mat, nu->bp[i].vec);
    }
    const int knot_count = KNOTSU(nu);
    for (int i = 0; i < knot_count; i++) {
      nu->knotsu[i] = cyclic ? float((i + 2) / 3 - 1) : float(min_ii(max_ii(i - 1, 0) / 3, segments));
    }
    nu->flagu = eNurbKnotFlag(int(nu->flagu) | int(CU_NURB_CUSTOM));
    return nu;
  }
  if (src->bp == nullptr || src->pntsu < 2) {
    return nullptr;
  }
  Nurb *nu = BKE_nurb_duplicate(src);
  if (nu == nullptr) {
    return nullptr;
  }
  for (int i = 0; i < nu->pntsu; i++) {
    mul_m4_v3(mat, nu->bp[i].vec);
  }
  return nu;
}

static void collect_curves(bContext *C, CurveHold &hold)
{
  if (!ed_surface_object_mode(C)) {
    Object *ob = CTX_data_edit_object(C);
    if (ob == nullptr || ob->data == nullptr) {
      return;
    }
    Curve *cu = id_cast<Curve *>(ob->data);
    ListBase *nurbs = (cu->editnurb != nullptr) ? &cu->editnurb->nurbs : &cu->nurb;
    for (Nurb &nu : listbase_typed<Nurb>(*nurbs)) {
      if (nu.pntsv <= 1) {
        hold.add(world_duplicate(ob, &nu));
      }
    }
    return;
  }
  Vector<PointerRNA> selected;
  CTX_data_selected_objects(C, &selected);
  for (const PointerRNA &ptr : selected) {
    Object *ob = static_cast<Object *>(ptr.data);
    if (ob == nullptr || !ELEM(ob->type, OB_CURVES_LEGACY, OB_SURF) || ob->data == nullptr) {
      continue;
    }
    Curve *cu = id_cast<Curve *>(ob->data);
    for (Nurb &nu : cu->nurb) {
      if (nu.pntsv <= 1 && nu.pntsu >= 2) {
        hold.add(world_duplicate(ob, &nu));
      }
    }
  }
}

static Nurb *active_local_curve(bContext *C, Object **r_ob, const char **r_err)
{
  Object *ob = CTX_data_active_object(C);
  if (ob == nullptr || ob->data == nullptr || !ELEM(ob->type, OB_CURVES_LEGACY, OB_SURF)) {
    *r_err = "Active object must be a curve";
    return nullptr;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  ListBase *nurbs = (cu->editnurb != nullptr) ? &cu->editnurb->nurbs : &cu->nurb;
  for (Nurb &nu : listbase_typed<Nurb>(*nurbs)) {
    if (nu.pntsv <= 1 && nu.pntsu >= 2 && nu.bp != nullptr) {
      *r_ob = ob;
      return &nu;
    }
  }
  *r_err = "The active object has no NURBS curve";
  return nullptr;
}

static bool circumcircle(const float a[3], const float b[3], const float c[3], float center[3], float normal[3], float *radius)
{
  float ab[3], ac[3], n[3];
  sub_v3_v3v3(ab, b, a);
  sub_v3_v3v3(ac, c, a);
  cross_v3_v3v3(n, ab, ac);
  const float n2 = dot_v3v3(n, n);
  if (n2 < 1.0e-12f) {
    return false;
  }
  const float ab2 = dot_v3v3(ab, ab);
  const float ac2 = dot_v3v3(ac, ac);
  float nab[3], acn[3];
  cross_v3_v3v3(nab, n, ab);
  cross_v3_v3v3(acn, ac, n);
  copy_v3_v3(center, a);
  madd_v3_v3fl(center, nab, ac2 / (2.0f * n2));
  madd_v3_v3fl(center, acn, ab2 / (2.0f * n2));
  normalize_v3_v3(normal, n);
  *radius = len_v3v3(center, a);
  return *radius > 1.0e-8f;
}

static float angle_of(const float center[3], const float x_axis[3], const float y_axis[3], const float point[3])
{
  float delta[3];
  sub_v3_v3v3(delta, point, center);
  return atan2f(dot_v3v3(delta, y_axis), dot_v3v3(delta, x_axis));
}

static float forward_delta(float from, float to)
{
  float delta = to - from;
  while (delta <= 0.0f) {
    delta += float(M_PI) * 2.0f;
  }
  while (delta > float(M_PI) * 2.0f) {
    delta -= float(M_PI) * 2.0f;
  }
  return delta;
}

static bool plane_of_points(const Vector<float> &points, float center[3], float normal[3])
{
  zero_v3(center);
  zero_v3(normal);
  const int count = sample_count(points);
  if (count < 2) {
    return false;
  }
  for (int i = 0; i < count; i++) {
    float p[3];
    sample_at(points, i, p);
    add_v3_v3(center, p);
  }
  mul_v3_fl(center, 1.0f / float(count));
  for (int i = 0; i < count; i++) {
    float p[3], q[3];
    sample_at(points, i, p);
    sample_at(points, i + 1, q);
    normal[0] += (p[1] - q[1]) * (p[2] + q[2]);
    normal[1] += (p[2] - q[2]) * (p[0] + q[0]);
    normal[2] += (p[0] - q[0]) * (p[1] + q[1]);
  }
  if (normalize_v3(normal) < 1.0e-8f) {
    normal[2] = 1.0f;
  }
  return true;
}

static Nurb *offset_samples(const Vector<float> &points, float distance, bool cyclic)
{
  const int count = sample_count(points);
  if (count < 2) {
    return nullptr;
  }
  float center[3], normal[3];
  plane_of_points(points, center, normal);
  float(*xyz)[3] = alloc_xyz(count);
  for (int i = 0; i < count; i++) {
    float prev[3], here[3], next[3], tangent[3], side[3];
    sample_at(points, i - (cyclic ? 1 : (i == 0 ? 0 : 1)), prev);
    sample_at(points, i, here);
    sample_at(points, i + (cyclic ? 1 : (i == count - 1 ? 0 : 1)), next);
    sub_v3_v3v3(tangent, next, prev);
    if (normalize_v3(tangent) < 1.0e-8f) {
      tangent[0] = 1.0f;
    }
    cross_v3_v3v3(side, normal, tangent);
    if (normalize_v3(side) < 1.0e-8f) {
      side[1] = 1.0f;
    }
    copy_v3_v3(xyz[i], here);
    madd_v3_v3fl(xyz[i], side, distance);
  }
  Nurb *nu = make_polyline(xyz, count, cyclic);
  MEM_freeN(xyz);
  return nu;
}

static bool segment_hit(const float a0[3],
                        const float a1[3],
                        const float b0[3],
                        const float b1[3],
                        float tolerance,
                        float hit[3],
                        float *ta)
{
  float u[3], v[3], w[3];
  sub_v3_v3v3(u, a1, a0);
  sub_v3_v3v3(v, b1, b0);
  sub_v3_v3v3(w, a0, b0);
  const float aa = dot_v3v3(u, u);
  const float bb = dot_v3v3(v, v);
  const float ab = dot_v3v3(u, v);
  const float wa = dot_v3v3(w, u);
  const float wb = dot_v3v3(w, v);
  const float denom = aa * bb - ab * ab;
  float s = 0.0f;
  float t = 0.0f;
  if (fabsf(denom) > 1.0e-12f) {
    s = (ab * wb - bb * wa) / denom;
    t = (aa * wb - ab * wa) / denom;
  }
  if (s < -0.02f || s > 1.02f || t < -0.02f || t > 1.02f) {
    return false;
  }
  s = clamp_f(s, 0.0f, 1.0f);
  t = clamp_f(t, 0.0f, 1.0f);
  float pa[3], pb[3];
  madd_v3_v3v3fl(pa, a0, u, s);
  madd_v3_v3v3fl(pb, b0, v, t);
  if (len_v3v3(pa, pb) > tolerance) {
    return false;
  }
  interp_v3_v3v3(hit, pa, pb, 0.5f);
  *ta = s;
  return true;
}

/* -------------------------------------------------------------------- */
/** \name Exact Samples
 *
 * Tools sample their inputs densely at exact parameters and hand the samples to
 * #bke::nurbs_fit, so smooth inputs give cubic output. Degree-1 inputs keep their corners.
 * \{ */

static bool is_polyline(const Nurb *nu)
{
  return nu->orderu <= 2;
}

static bool is_cyclic(const Nurb *nu)
{
  return (nu->flagu & CU_NURB_CYCLIC) != 0;
}

/**
 * Non-zero basis functions of `order` at `u` and their first derivatives (The NURBS Book,
 * A2.2). `count` is the number of control points the knots span. Returns the first index.
 */
static int knot_basis(const float *knots, const int order, const int count, const float u, float *N, float *dN)
{
  const int p = order - 1;
  int span = p;
  while (span < count - 1 && u >= knots[span + 1]) {
    span++;
  }
  float left[NURBS_MAX_ORDER + 1], right[NURBS_MAX_ORDER + 1], lower[NURBS_MAX_ORDER + 1];
  N[0] = 1.0f;
  lower[0] = 1.0f;
  for (int j = 1; j <= p; j++) {
    if (j == p) {
      for (int r = 0; r < p; r++) {
        lower[r] = N[r];
      }
    }
    left[j] = u - knots[span + 1 - j];
    right[j] = knots[span + j] - u;
    float saved = 0.0f;
    for (int r = 0; r < j; r++) {
      const float denom = right[r + 1] + left[j - r];
      const float temp = (denom != 0.0f) ? N[r] / denom : 0.0f;
      N[r] = saved + right[r + 1] * temp;
      saved = left[j - r] * temp;
    }
    N[j] = saved;
  }
  for (int r = 0; r <= p; r++) {
    const int k = span - p + r;
    const float d0 = (r >= 1) ? knots[k + p] - knots[k] : 0.0f;
    const float d1 = (r < p) ? knots[k + p + 1] - knots[k + 1] : 0.0f;
    const float a = (r >= 1 && d0 > 0.0f) ? lower[r - 1] / d0 : 0.0f;
    const float b = (r < p && d1 > 0.0f) ? lower[r] / d1 : 0.0f;
    dN[r] = float(p) * (a - b);
  }
  return span - p;
}

/**
 * Exact point and derivative of a NURBS curve at `s` in [0, 1] of its knot domain, with
 * Blender's cyclic wrap. The derivative is with respect to `s`.
 */
static bool curve_eval(const Nurb *nu, const float s, float co[3], float tangent[3])
{
  if (nu == nullptr || nu->type != CU_NURBS || nu->bp == nullptr || nu->knotsu == nullptr ||
      nu->orderu < 2 || nu->orderu > NURBS_MAX_ORDER || nu->pntsu < nu->orderu)
  {
    return false;
  }
  const int p = nu->orderu - 1;
  const int count = nu->pntsu + (is_cyclic(nu) ? p : 0);
  const float u0 = nu->knotsu[p];
  const float u1 = nu->knotsu[count];
  if (!(u1 > u0)) {
    return false;
  }
  const float u = u0 + clamp_f(s, 0.0f, 1.0f) * (u1 - u0);
  float N[NURBS_MAX_ORDER + 1], dN[NURBS_MAX_ORDER + 1];
  const int first = knot_basis(nu->knotsu, nu->orderu, count, u, N, dN);
  float sum[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  float dsum[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  for (int r = 0; r <= p; r++) {
    const BPoint *bp = &nu->bp[(first + r) % nu->pntsu];
    const float w = bp->vec[3];
    for (int axis = 0; axis < 3; axis++) {
      sum[axis] += N[r] * w * bp->vec[axis];
      dsum[axis] += dN[r] * w * bp->vec[axis];
    }
    sum[3] += N[r] * w;
    dsum[3] += dN[r] * w;
  }
  if (fabsf(sum[3]) < 1.0e-12f) {
    return false;
  }
  for (int axis = 0; axis < 3; axis++) {
    co[axis] = sum[axis] / sum[3];
  }
  if (tangent != nullptr) {
    for (int axis = 0; axis < 3; axis++) {
      tangent[axis] = (dsum[axis] - dsum[3] * co[axis]) / sum[3] * (u1 - u0);
    }
  }
  return true;
}

/** Exact point of an open NURBS surface at `su, sv` in [0, 1] of its knot domain. */
static void surface_point(const Nurb *nu, const float su, const float sv, float co[3])
{
  zero_v3(co);
  const int pu = nu->orderu - 1;
  const int pv = nu->orderv - 1;
  const float u = interpf(nu->knotsu[nu->pntsu], nu->knotsu[pu], clamp_f(su, 0.0f, 1.0f));
  const float v = interpf(nu->knotsv[nu->pntsv], nu->knotsv[pv], clamp_f(sv, 0.0f, 1.0f));
  float Nu[NURBS_MAX_ORDER + 1], dNu[NURBS_MAX_ORDER + 1];
  float Nv[NURBS_MAX_ORDER + 1], dNv[NURBS_MAX_ORDER + 1];
  const int fu = knot_basis(nu->knotsu, nu->orderu, nu->pntsu, u, Nu, dNu);
  const int fv = knot_basis(nu->knotsv, nu->orderv, nu->pntsv, v, Nv, dNv);
  float weight = 0.0f;
  for (int l = 0; l <= pv; l++) {
    for (int k = 0; k <= pu; k++) {
      const BPoint *bp = &nu->bp[(fv + l) * nu->pntsu + fu + k];
      const float basis = Nu[k] * Nv[l] * bp->vec[3];
      madd_v3_v3fl(co, bp->vec, basis);
      weight += basis;
    }
  }
  if (fabsf(weight) > 1.0e-12f) {
    mul_v3_fl(co, 1.0f / weight);
  }
}

static int curve_spans(const Nurb *nu)
{
  return is_cyclic(nu) ? nu->pntsu : max_ii(nu->pntsu - nu->orderu + 1, 1);
}

/**
 * Samples for one period of `nu`: #bke::nurbs_fit::dense_sample_count of its spans. A polyline
 * gets a multiple of its segments, so every corner is a sample.
 */
static int dense_curve_count(const Nurb *nu)
{
  const int count = bke::nurbs_fit::dense_sample_count(curve_spans(nu));
  if (!is_polyline(nu)) {
    return count;
  }
  const int segments = max_ii(is_cyclic(nu) ? nu->pntsu : nu->pntsu - 1, 1);
  const int steps = max_ii((count - 1 + segments - 1) / segments, 1);
  return segments * steps + (is_cyclic(nu) ? 0 : 1);
}

/**
 * Exact points of `nu` at uniform parameters of its knot domain, `params` in [0, 1]. An open
 * curve gets `count` samples from end to end. A cyclic curve gets `count` samples in [0, 1)
 * and, with `close`, the start again at 1. A polyline is sampled evenly within each segment
 * instead, so its corners are samples.
 */
static bool dense_curve(const Nurb *nu,
                        const int count,
                        const bool close,
                        Vector<float3> &points,
                        Vector<float> &params,
                        Vector<float3> *tangents)
{
  points.clear();
  params.clear();
  if (tangents != nullptr) {
    tangents->clear();
  }
  const bool cyclic = is_cyclic(nu);
  const int total = (cyclic && close) ? count + 1 : count;
  const int div = cyclic ? count : count - 1;
  if (total < 2 || div < 1) {
    return false;
  }
  Vector<float> samples;
  if (nu->orderu == 2 && nu->knotsu != nullptr && nu->pntsu >= 2) {
    /* A polyline's corners sit on its knots, evenly spaced or not. */
    const int segments = cyclic ? nu->pntsu : nu->pntsu - 1;
    const float *knots = nu->knotsu;
    const float u0 = knots[1];
    const float u1 = knots[segments + 1];
    const int steps = max_ii((div + segments - 1) / segments, 1);
    if (u1 > u0) {
      for (int k = 0; k < segments; k++) {
        for (int j = 0; j < steps; j++) {
          samples.append((interpf(knots[k + 2], knots[k + 1], float(j) / float(steps)) - u0) / (u1 - u0));
        }
      }
      if (!cyclic || close) {
        samples.append(1.0f);
      }
    }
  }
  if (samples.is_empty()) {
    for (int i = 0; i < total; i++) {
      samples.append(float(i) / float(div));
    }
  }
  for (const float s : samples) {
    float3 co, tangent;
    if (!curve_eval(nu, s, co, tangent)) {
      return false;
    }
    points.append(co);
    params.append(s);
    if (tangents != nullptr) {
      tangents->append(tangent);
    }
  }
  return true;
}

static Vector<float> to_flat(Span<float3> points)
{
  Vector<float> flat;
  flat.reserve(points.size() * 3);
  for (const float3 &p : points) {
    flat.append(p.x);
    flat.append(p.y);
    flat.append(p.z);
  }
  return flat;
}

/** Parameter of the point of the sample polyline nearest to `target`. */
static float nearest_param(Span<float3> points, Span<float> params, const float3 &target)
{
  float best_s = params.is_empty() ? 0.0f : params[0];
  float best_d = 1.0e30f;
  for (int i = 0; i + 1 < points.size(); i++) {
    const float f = clamp_f(line_point_factor_v3(target, points[i], points[i + 1]), 0.0f, 1.0f);
    float on[3];
    interp_v3_v3v3(on, points[i], points[i + 1], f);
    const float distance = len_v3v3(on, target);
    if (distance < best_d) {
      best_d = distance;
      best_s = interpf(params[i + 1], params[i], f);
    }
  }
  return best_s;
}

/** Cubic fit of exact samples, or their polyline when no fit is within tolerance. */
static Nurb *fit_samples(Span<float3> points, const bool cyclic, Span<float> params)
{
  bke::nurbs_fit::FitStats stats;
  Nurb *nu = bke::nurbs_fit::fit_curve(points,
                                       cyclic,
                                       params,
                                       bke::nurbs_fit::default_order,
                                       bke::nurbs_fit::tolerance_from_points(points),
                                       bke::nurbs_fit::max_fit_rows,
                                       &stats);
  return nu ? nu : bke::nurbs_fit::polyline_curve(points, cyclic);
}

/** Polyline through the corners and ends of samples taken along a polyline. */
static Nurb *corner_polyline(Span<float3> points, const bool cyclic)
{
  const float tol = bke::nurbs_fit::tolerance_from_points(points);
  const int count = int(points.size());
  Vector<float3> kept;
  for (int i = 0; i < count; i++) {
    const bool end = !cyclic && (i == 0 || i == count - 1);
    if (!end && !kept.is_empty() && (cyclic || i + 1 < count)) {
      const float3 &next = points[(i + 1) % count];
      if (dist_to_line_segment_v3(points[i], kept.last(), next) < tol) {
        continue;
      }
    }
    kept.append(points[i]);
  }
  return bke::nurbs_fit::polyline_curve(kept, cyclic);
}

/** Curve through samples of `src`: a cubic fit for a smooth source, the corners of a polyline. */
static Nurb *curve_from_samples(const Nurb *src, Span<float3> points, const bool cyclic, Span<float> params)
{
  if (is_polyline(src)) {
    return corner_polyline(points, cyclic);
  }
  return fit_samples(points, cyclic, params);
}

static bool insert_knot_open(Nurb *nu, float t);

static bool can_split(const Nurb *nu)
{
  return nu->type == CU_NURBS && nu->bp != nullptr && nu->knotsu != nullptr && nu->pntsv <= 1 &&
         !is_cyclic(nu) && nu->orderu >= 2 && nu->pntsu >= nu->orderu;
}

/** A copy of `src` with control points `first ..` and new knots. */
static Nurb *curve_with_points(const Nurb *src, const int first, const int count, Span<float> knots)
{
  Nurb *nu = BKE_nurb_duplicate(src);
  if (nu == nullptr) {
    return nullptr;
  }
  MEM_freeN(nu->bp);
  MEM_freeN(nu->knotsu);
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(count), __func__);
  for (int i = 0; i < count; i++) {
    nu->bp[i] = src->bp[first + i];
  }
  nu->knotsu = MEM_calloc_arrayN<float>(size_t(knots.size()) + 1, __func__);
  for (int i = 0; i < knots.size(); i++) {
    nu->knotsu[i] = knots[i];
  }
  nu->pntsu = count;
  nu->flagu = eNurbKnotFlag((int(nu->flagu) | int(CU_NURB_CUSTOM)) & ~int(CU_NURB_BEZIER));
  return nu;
}

/**
 * Split an open curve at knot value `u` by inserting `u` up to the degree. Both halves keep the
 * degree, the weights and the shape exactly, with custom knots.
 */
static bool split_curve(const Nurb *nu, float u, Nurb **r_left, Nurb **r_right)
{
  *r_left = nullptr;
  *r_right = nullptr;
  const int p = nu->orderu - 1;
  const float umin = nu->knotsu[p];
  const float umax = nu->knotsu[nu->pntsu];
  if (!(u > umin && u < umax)) {
    return false;
  }
  Nurb *work = BKE_nurb_duplicate(nu);
  if (work == nullptr) {
    return false;
  }
  const float snap = 1.0e-6f * (umax - umin);
  for (int i = p + 1; i < work->pntsu; i++) {
    if (fabsf(work->knotsu[i] - u) < snap) {
      u = work->knotsu[i];
      break;
    }
  }
  int multiplicity = 0;
  for (int i = 0; i < KNOTSU(work); i++) {
    multiplicity += (work->knotsu[i] == u) ? 1 : 0;
  }
  for (; multiplicity < p; multiplicity++) {
    insert_knot_open(work, u);
  }
  int a = 0;
  while (a < KNOTSU(work) && work->knotsu[a] < u) {
    a++;
  }
  const int count = work->pntsu;
  const int order = work->orderu;
  const int left_count = a;
  const int right_count = count - a + 1;
  if (left_count >= order && right_count >= order) {
    Vector<float> knots;
    for (int i = 0; i < a + p; i++) {
      knots.append(work->knotsu[i]);
    }
    knots.append(u);
    *r_left = curve_with_points(work, 0, left_count, knots);
    knots.clear();
    knots.append(u);
    for (int i = a; i < count + order; i++) {
      knots.append(work->knotsu[i]);
    }
    *r_right = curve_with_points(work, a - 1, right_count, knots);
  }
  BKE_nurb_free(work);
  if (*r_left == nullptr || *r_right == nullptr) {
    if (*r_left != nullptr) {
      BKE_nurb_free(*r_left);
    }
    if (*r_right != nullptr) {
      BKE_nurb_free(*r_right);
    }
    *r_left = *r_right = nullptr;
    return false;
  }
  return true;
}

/** Exact piece of an open NURBS curve between `s0 < s1` in [0, 1], by knot insertion. */
static Nurb *curve_piece(const Nurb *nu, const float s0, const float s1)
{
  const float eps = 1.0e-5f;
  if (!can_split(nu) || s1 <= s0 + eps) {
    return nullptr;
  }
  const int p = nu->orderu - 1;
  const float umin = nu->knotsu[p];
  const float umax = nu->knotsu[nu->pntsu];
  Nurb *piece = BKE_nurb_duplicate(nu);
  if (piece != nullptr && s0 > eps) {
    Nurb *left, *right;
    const bool ok = split_curve(piece, interpf(umax, umin, s0), &left, &right);
    BKE_nurb_free(piece);
    piece = nullptr;
    if (ok) {
      BKE_nurb_free(left);
      piece = right;
    }
  }
  if (piece != nullptr && s1 < 1.0f - eps) {
    Nurb *left, *right;
    const bool ok = split_curve(piece, interpf(umax, umin, s1), &left, &right);
    BKE_nurb_free(piece);
    piece = nullptr;
    if (ok) {
      BKE_nurb_free(right);
      piece = left;
    }
  }
  return piece;
}

/**
 * The part of `src` between `s0 < s1`. Open NURBS curves are split exactly. Other curves are cut
 * from their dense `samples` and refitted. On a cyclic curve `s1` may pass 1 to cross the seam.
 */
static Nurb *curve_range(const Nurb *src, Span<float3> samples, Span<float> params, const float s0, const float s1)
{
  if (s1 <= 1.0f) {
    if (Nurb *nu = curve_piece(src, s0, s1)) {
      return nu;
    }
  }
  if (s1 <= s0) {
    return nullptr;
  }
  const float eps = 1.0e-6f;
  auto wrap = [](float s) { return s > 1.0f ? s - 1.0f : s; };
  Vector<float3> points;
  Vector<float> local;
  float3 co;
  if (!curve_eval(src, wrap(s0), co, nullptr)) {
    return nullptr;
  }
  points.append(co);
  local.append(0.0f);
  float last = s0;
  for (int lap = 0; lap < 2; lap++) {
    for (int i = 0; i < samples.size(); i++) {
      const float t = params[i] + float(lap);
      if (t > last + eps && t < s1 - eps) {
        points.append(samples[i]);
        local.append((t - s0) / (s1 - s0));
        last = t;
      }
    }
  }
  if (!curve_eval(src, wrap(s1), co, nullptr)) {
    return nullptr;
  }
  points.append(co);
  local.append(1.0f);
  return curve_from_samples(src, points, false, local);
}

/** Display resolution of a fitted direction, or `fallback` when that direction kept its rows. */
static short fitted_resolution(const bke::nurbs_fit::FitStats &stats, const short fallback)
{
  return stats.order > 2 ? short(bke::nurbs_fit::display_resolution(stats)) : fallback;
}

/** \} */

static void publish_owned(bContext *C, CurveHold &hold, Nurb *nu, const char *name)
{
  if (nu == nullptr) {
    return;
  }
  hold.drop(nu);
  publish_curve(C, nu, name);
}

static wmOperatorStatus publish_ok(bContext *C, wmOperator *op, Nurb *nu, const char *name, const char *what)
{
  if (nu == nullptr) {
    return fail(op, what);
  }
  publish_curve(C, nu, name);
  return OPERATOR_FINISHED;
}

static void read3(const wmOperator *op, const char *name, float out[3])
{
  RNA_float_get_array(op->ptr, name, out);
}

static wmOperatorStatus circle_two_point_exec(bContext *C, wmOperator *op)
{
  float a[3], b[3], normal[3];
  read3(op, "point_a", a);
  read3(op, "point_b", b);
  read_normal(op, normal);
  float axis[3];
  sub_v3_v3v3(axis, b, a);
  const float diameter = len_v3(axis);
  if (diameter < 1.0e-8f) {
    return fail(op, "The two points must be distinct");
  }
  float center[3];
  mid_v3_v3v3(center, a, b);
  float z_axis[3], x_axis[3], y_axis[3];
  if (normalize_v3_v3(z_axis, normal) < 1.0e-8f) {
    z_axis[0] = z_axis[1] = 0.0f;
    z_axis[2] = 1.0f;
  }
  normalize_v3_v3(x_axis, axis);
  if (fabsf(dot_v3v3(x_axis, z_axis)) > 0.99f) {
    z_axis[0] = 1.0f;
    z_axis[1] = z_axis[2] = 0.0f;
  }
  cross_v3_v3v3(y_axis, z_axis, x_axis);
  normalize_v3(y_axis);
  cross_v3_v3v3(z_axis, x_axis, y_axis);
  Nurb *nu = make_circle(center, x_axis, y_axis, diameter * 0.5f, diameter * 0.5f);
  return publish_ok(C, op, nu, "Two Point Circle", "Could not build the circle");
}

static wmOperatorStatus circle_three_point_exec(bContext *C, wmOperator *op)
{
  float a[3], b[3], c[3], center[3], normal[3];
  read3(op, "point_a", a);
  read3(op, "point_b", b);
  read3(op, "point_c", c);
  float radius = 0.0f;
  if (!circumcircle(a, b, c, center, normal, &radius)) {
    return fail(op, "The three points do not define a circle");
  }
  float x_axis[3], y_axis[3];
  axes_from_normal(normal, x_axis, y_axis, normal);
  Nurb *nu = make_circle(center, x_axis, y_axis, radius, radius);
  return publish_ok(C, op, nu, "Three Point Circle", "Could not build the circle");
}

static wmOperatorStatus circle_tangent_exec(bContext *C, wmOperator *op)
{
  CurveHold hold;
  collect_curves(C, hold);
  if (hold.owned.size() < 2) {
    return fail(op, "Select two curves");
  }
  const float radius = RNA_float_get(op->ptr, "radius");
  if (radius <= 1.0e-8f) {
    return fail(op, "Radius must be positive");
  }
  float side[3];
  read3(op, "side_point", side);
  if (hold.owned[0]->orderu <= 2 && hold.owned[0]->pntsu == 2 && hold.owned[1]->orderu <= 2 &&
      hold.owned[1]->pntsu == 2)
  {
    float da[3], db[3], na[3], nb[3], z[3] = {0.0f, 0.0f, 1.0f};
    sub_v3_v3v3(da, hold.owned[0]->bp[1].vec, hold.owned[0]->bp[0].vec);
    sub_v3_v3v3(db, hold.owned[1]->bp[1].vec, hold.owned[1]->bp[0].vec);
    cross_v3_v3v3(na, da, z);
    cross_v3_v3v3(nb, db, z);
    if (normalize_v3(na) > 1.0e-8f && normalize_v3(nb) > 1.0e-8f) {
      if (dot_v3v3(na, side) < dot_v3v3(hold.owned[0]->bp[0].vec, side)) {
        negate_v3(na);
      }
      Nurb *nu = make_circle(side, na, nb, radius, radius);
      if (nu != nullptr) {
        float hit[3], unused[3];
        float a0[3], a1[3], b0[3], b1[3];
        copy_v3_v3(a0, hold.owned[0]->bp[0].vec);
        copy_v3_v3(a1, hold.owned[0]->bp[1].vec);
        madd_v3_v3fl(a0, na, radius);
        madd_v3_v3fl(a1, na, radius);
        copy_v3_v3(b0, hold.owned[1]->bp[0].vec);
        copy_v3_v3(b1, hold.owned[1]->bp[1].vec);
        madd_v3_v3fl(b0, nb, radius);
        madd_v3_v3fl(b1, nb, radius);
        if (isect_line_line_v3(a0, a1, b0, b1, hit, unused)) {
          BKE_nurb_free(nu);
          float x_axis[3] = {1.0f, 0.0f, 0.0f};
          float y_axis[3] = {0.0f, 1.0f, 0.0f};
          nu = make_circle(hit, x_axis, y_axis, radius, radius);
          return publish_ok(C, op, nu, "Tangent Circle", "Could not build the tangent circle");
        }
        BKE_nurb_free(nu);
      }
    }
  }
  Vector<float> samples_a;
  Vector<float> samples_b;
  if (!sample_curve(hold.owned[0], 4, samples_a) || !sample_curve(hold.owned[1], 4, samples_b)) {
    return fail(op, "Could not sample the curves");
  }
  Nurb *off_a[2] = {offset_samples(samples_a, radius, (hold.owned[0]->flagu & CU_NURB_CYCLIC) != 0),
                    offset_samples(samples_a, -radius, (hold.owned[0]->flagu & CU_NURB_CYCLIC) != 0)};
  Nurb *off_b[2] = {offset_samples(samples_b, radius, (hold.owned[1]->flagu & CU_NURB_CYCLIC) != 0),
                    offset_samples(samples_b, -radius, (hold.owned[1]->flagu & CU_NURB_CYCLIC) != 0)};
  Vector<float> poly[4];
  Nurb *offsets[4] = {off_a[0], off_a[1], off_b[0], off_b[1]};
  bool ok = true;
  for (int i = 0; i < 4; i++) {
    if (offsets[i] == nullptr || !sample_curve(offsets[i], 1, poly[i])) {
      ok = false;
    }
    if (offsets[i] != nullptr) {
      BKE_nurb_free(offsets[i]);
    }
  }
  if (!ok) {
    return fail(op, "Could not offset the curves");
  }
  float best[3];
  float best_d = 1.0e30f;
  bool found = false;
  const float tolerance = max_ff(radius * 0.08f, 1.0e-3f);
  for (int side_a = 0; side_a < 2; side_a++) {
    for (int side_b = 0; side_b < 2; side_b++) {
      const Vector<float> &pa = poly[side_a];
      const Vector<float> &pb = poly[2 + side_b];
      const int na = sample_count(pa);
      const int nb = sample_count(pb);
      for (int i = 0; i < na; i++) {
        float p[3];
        sample_at(pa, i, p);
        for (int j = 0; j < nb; j++) {
          float q[3];
          sample_at(pb, j, q);
          if (len_v3v3(p, q) > tolerance) {
            continue;
          }
          float mid[3];
          mid_v3_v3v3(mid, p, q);
          const float score = len_v3v3(mid, side);
          if (score < best_d) {
            best_d = score;
            copy_v3_v3(best, mid);
            found = true;
          }
        }
      }
    }
  }
  if (!found) {
    return fail(op, "No tangent circle of that radius meets both curves");
  }
  float normal[3] = {0.0f, 0.0f, 1.0f};
  float center_plane[3];
  plane_of_points(samples_a, center_plane, normal);
  float x_axis[3], y_axis[3];
  axes_from_normal(normal, x_axis, y_axis, normal);
  Nurb *nu = make_circle(best, x_axis, y_axis, radius, radius);
  return publish_ok(C, op, nu, "Tangent Circle", "Could not build the tangent circle");
}

static wmOperatorStatus arc_center_exec(bContext *C, wmOperator *op)
{
  float center[3], start[3], end[3], normal[3];
  read3(op, "center", center);
  read3(op, "start", start);
  read3(op, "end", end);
  read_normal(op, normal);
  float x_axis[3], y_axis[3], z_axis[3];
  axes_from_normal(normal, x_axis, y_axis, z_axis);
  const float radius = len_v3v3(start, center);
  if (radius < 1.0e-8f) {
    return fail(op, "Start must not be the center");
  }
  const float a0 = angle_of(center, x_axis, y_axis, start);
  const float a1 = angle_of(center, x_axis, y_axis, end);
  float sweep = forward_delta(a0, a1);
  if (!RNA_boolean_get(op->ptr, "long_arc") && sweep > float(M_PI)) {
    sweep -= float(M_PI) * 2.0f;
  }
  if (RNA_boolean_get(op->ptr, "long_arc") && sweep < float(M_PI)) {
    sweep = sweep - float(M_PI) * 2.0f;
  }
  Nurb *nu = make_arc(center, x_axis, y_axis, radius, a0, sweep);
  return publish_ok(C, op, nu, "Center Arc", "Could not build the arc");
}

static wmOperatorStatus arc_three_point_exec(bContext *C, wmOperator *op)
{
  float a[3], b[3], c[3], center[3], normal[3];
  read3(op, "point_a", a);
  read3(op, "point_b", b);
  read3(op, "point_c", c);
  float radius = 0.0f;
  if (!circumcircle(a, b, c, center, normal, &radius)) {
    return fail(op, "The three points do not define an arc");
  }
  float x_axis[3], y_axis[3];
  axes_from_normal(normal, x_axis, y_axis, normal);
  const float a0 = angle_of(center, x_axis, y_axis, a);
  const float ab = angle_of(center, x_axis, y_axis, b);
  const float ac = angle_of(center, x_axis, y_axis, c);
  const float short_sweep = forward_delta(a0, ac);
  const float via = forward_delta(a0, ab);
  const float sweep = (via < short_sweep) ? short_sweep : short_sweep - float(M_PI) * 2.0f;
  Nurb *nu = make_arc(center, x_axis, y_axis, radius, a0, sweep);
  return publish_ok(C, op, nu, "Three Point Arc", "Could not build the arc");
}

static wmOperatorStatus arc_tangent_exec(bContext *C, wmOperator *op)
{
  CurveHold hold;
  collect_curves(C, hold);
  if (hold.owned.is_empty()) {
    return fail(op, "Select the curve the arc leaves");
  }
  Vector<float> samples;
  if (!sample_curve(hold.owned[0], 4, samples)) {
    return fail(op, "Could not sample the curve");
  }
  float end_point[3];
  read3(op, "point", end_point);
  const int count = sample_count(samples);
  float start_pt[3], second[3];
  const bool use_end = len_v3v3(&samples[0], end_point) > len_v3v3(&samples[size_t(count - 1) * 3], end_point);
  if (use_end) {
    sample_at(samples, count - 1, start_pt);
    sample_at(samples, count - 2, second);
  }
  else {
    sample_at(samples, 0, start_pt);
    sample_at(samples, 1, second);
  }
  float tangent[3];
  sub_v3_v3v3(tangent, start_pt, second);
  if (normalize_v3(tangent) < 1.0e-8f) {
    return fail(op, "The curve end has no tangent");
  }
  float chord[3], plane[3], side[3];
  sub_v3_v3v3(chord, end_point, start_pt);
  cross_v3_v3v3(plane, tangent, chord);
  if (normalize_v3(plane) < 1.0e-8f) {
    return fail(op, "The end point is on the tangent line");
  }
  cross_v3_v3v3(side, plane, tangent);
  normalize_v3(side);
  const float denom = 2.0f * dot_v3v3(side, chord);
  if (fabsf(denom) < 1.0e-8f) {
    return fail(op, "The end point is on the tangent line");
  }
  const float height = dot_v3v3(chord, chord) / denom;
  float center[3];
  copy_v3_v3(center, start_pt);
  madd_v3_v3fl(center, side, height);
  const float radius = fabsf(height);
  float x_axis[3], y_axis[3], z_axis[3];
  axes_from_normal(plane, x_axis, y_axis, z_axis);
  const float a0 = angle_of(center, x_axis, y_axis, start_pt);
  const float a1 = angle_of(center, x_axis, y_axis, end_point);
  float sweep = a1 - a0;
  while (sweep > float(M_PI)) {
    sweep -= float(M_PI) * 2.0f;
  }
  while (sweep < -float(M_PI)) {
    sweep += float(M_PI) * 2.0f;
  }
  Nurb *nu = make_arc(center, x_axis, y_axis, radius, a0, sweep);
  return publish_ok(C, op, nu, "Tangent Arc", "Could not build the tangent arc");
}

static wmOperatorStatus polygon_regular_exec(bContext *C, wmOperator *op)
{
  const int sides = RNA_int_get(op->ptr, "sides");
  const float radius = RNA_float_get(op->ptr, "radius");
  float center[3], normal[3], x_axis[3], y_axis[3];
  read3(op, "center", center);
  read_normal(op, normal);
  axes_from_normal(normal, x_axis, y_axis, normal);
  const float rotation = RNA_float_get(op->ptr, "rotation");
  float(*xyz)[3] = alloc_xyz(sides);
  for (int i = 0; i < sides; i++) {
    const float angle = rotation + float(i) * float(M_PI) * 2.0f / float(sides);
    copy_v3_v3(xyz[i], center);
    madd_v3_v3fl(xyz[i], x_axis, cosf(angle) * radius);
    madd_v3_v3fl(xyz[i], y_axis, sinf(angle) * radius);
  }
  Nurb *nu = make_polyline(xyz, sides, true);
  MEM_freeN(xyz);
  return publish_ok(C, op, nu, "Regular Polygon", "Could not build the polygon");
}

static wmOperatorStatus ellipse_exec(bContext *C, wmOperator *op)
{
  float center[3], normal[3], x_axis[3], y_axis[3];
  read3(op, "center", center);
  read_normal(op, normal);
  axes_from_normal(normal, x_axis, y_axis, normal);
  const float rotation = RNA_float_get(op->ptr, "rotation");
  float rotated_x[3], rotated_y[3];
  copy_v3_v3(rotated_x, x_axis);
  copy_v3_v3(rotated_y, y_axis);
  rotate_v3_v3v3fl(rotated_x, x_axis, normal, rotation);
  rotate_v3_v3v3fl(rotated_y, y_axis, normal, rotation);
  Nurb *nu = make_circle(center, rotated_x, rotated_y, RNA_float_get(op->ptr, "radius_x"), RNA_float_get(op->ptr, "radius_y"));
  return publish_ok(C, op, nu, "Ellipse", "Could not build the ellipse");
}

static wmOperatorStatus spiral_exec(bContext *C, wmOperator *op)
{
  float center[3], normal[3], x_axis[3], y_axis[3];
  read3(op, "center", center);
  read_normal(op, normal);
  axes_from_normal(normal, x_axis, y_axis, normal);
  const float turns = RNA_float_get(op->ptr, "turns");
  const float radius0 = RNA_float_get(op->ptr, "radius_start");
  const float radius1 = RNA_float_get(op->ptr, "radius_end");
  const float height = RNA_float_get(op->ptr, "height");
  const int count = clamp_i(int(ceilf(fabsf(turns) * 24.0f)), 8, 512);
  float(*xyz)[3] = alloc_xyz(count);
  for (int i = 0; i < count; i++) {
    const float t = float(i) / float(count - 1);
    const float angle = t * turns * float(M_PI) * 2.0f;
    const float radius = interpf(radius1, radius0, t);
    copy_v3_v3(xyz[i], center);
    madd_v3_v3fl(xyz[i], x_axis, cosf(angle) * radius);
    madd_v3_v3fl(xyz[i], y_axis, sinf(angle) * radius);
    madd_v3_v3fl(xyz[i], normal, t * height);
  }
  Nurb *nu = make_polyline(xyz, count, false);
  MEM_freeN(xyz);
  return publish_ok(C, op, nu, "Spiral", "Could not build the spiral");
}

static wmOperatorStatus rectangle_publish(bContext *C, wmOperator *op, const float p0[3], const float p1[3], const float p2[3], const float p3[3])
{
  float points[4][3];
  copy_v3_v3(points[0], p0);
  copy_v3_v3(points[1], p1);
  copy_v3_v3(points[2], p2);
  copy_v3_v3(points[3], p3);
  Nurb *nu = make_polyline(points, 4, true);
  return publish_ok(C, op, nu, "Rectangle", "Could not build the rectangle");
}

static wmOperatorStatus rectangle_corner_exec(bContext *C, wmOperator *op)
{
  float a[3], b[3], normal[3], x_axis[3], y_axis[3];
  read3(op, "corner_a", a);
  read3(op, "corner_b", b);
  read_normal(op, normal);
  axes_from_normal(normal, x_axis, y_axis, normal);
  float delta[3];
  sub_v3_v3v3(delta, b, a);
  float c1[3], c3[3];
  copy_v3_v3(c1, a);
  madd_v3_v3fl(c1, x_axis, dot_v3v3(delta, x_axis));
  copy_v3_v3(c3, a);
  madd_v3_v3fl(c3, y_axis, dot_v3v3(delta, y_axis));
  return rectangle_publish(C, op, a, c1, b, c3);
}

static wmOperatorStatus rectangle_center_exec(bContext *C, wmOperator *op)
{
  float center[3], corner[3], normal[3], x_axis[3], y_axis[3];
  read3(op, "center", center);
  read3(op, "corner", corner);
  read_normal(op, normal);
  axes_from_normal(normal, x_axis, y_axis, normal);
  float delta[3];
  sub_v3_v3v3(delta, corner, center);
  const float dx = dot_v3v3(delta, x_axis);
  const float dy = dot_v3v3(delta, y_axis);
  float p0[3], p1[3], p2[3], p3[3];
  copy_v3_v3(p0, center);
  madd_v3_v3fl(p0, x_axis, -dx);
  madd_v3_v3fl(p0, y_axis, -dy);
  copy_v3_v3(p1, center);
  madd_v3_v3fl(p1, x_axis, dx);
  madd_v3_v3fl(p1, y_axis, -dy);
  copy_v3_v3(p2, center);
  madd_v3_v3fl(p2, x_axis, dx);
  madd_v3_v3fl(p2, y_axis, dy);
  copy_v3_v3(p3, center);
  madd_v3_v3fl(p3, x_axis, -dx);
  madd_v3_v3fl(p3, y_axis, dy);
  return rectangle_publish(C, op, p0, p1, p2, p3);
}

static wmOperatorStatus rectangle_three_point_exec(bContext *C, wmOperator *op)
{
  float p0[3], p1[3], p2[3], p3[3];
  read3(op, "origin", p0);
  read3(op, "width_point", p1);
  read3(op, "height_point", p2);
  copy_v3_v3(p3, p1);
  add_v3_v3(p3, p2);
  sub_v3_v3(p3, p0);
  return rectangle_publish(C, op, p0, p1, p3, p2);
}

static bool curve_end(const Nurb *nu, bool last, float point[3], float outward[3])
{
  /* The exact end tangent, so the cubic bridge leaves the curve tangent to it. */
  if (!curve_eval(nu, last ? 1.0f : 0.0f, point, outward)) {
    return false;
  }
  if (!last) {
    negate_v3(outward);
  }
  return normalize_v3(outward) > 1.0e-8f;
}

static Nurb *bridge_between(const Nurb *a, const Nurb *b)
{
  float ends_a[2][3], tangents_a[2][3], ends_b[2][3], tangents_b[2][3];
  if (!curve_end(a, false, ends_a[0], tangents_a[0]) || !curve_end(a, true, ends_a[1], tangents_a[1]) ||
      !curve_end(b, false, ends_b[0], tangents_b[0]) || !curve_end(b, true, ends_b[1], tangents_b[1]))
  {
    return nullptr;
  }
  int best_a = 0;
  int best_b = 0;
  float best = 1.0e30f;
  for (int i = 0; i < 2; i++) {
    for (int j = 0; j < 2; j++) {
      const float distance = len_v3v3(ends_a[i], ends_b[j]);
      if (distance < best) {
        best = distance;
        best_a = i;
        best_b = j;
      }
    }
  }
  const float scale = max_ff(best, 1.0e-4f) / 3.0f;
  float points[4][3];
  copy_v3_v3(points[0], ends_a[best_a]);
  copy_v3_v3(points[1], ends_a[best_a]);
  madd_v3_v3fl(points[1], tangents_a[best_a], scale);
  copy_v3_v3(points[2], ends_b[best_b]);
  madd_v3_v3fl(points[2], tangents_b[best_b], scale);
  copy_v3_v3(points[3], ends_b[best_b]);
  Nurb *nu = curve_new(4, 4, CU_NURB_ENDPOINT);
  if (nu == nullptr) {
    return nullptr;
  }
  for (int i = 0; i < 4; i++) {
    set_cv(&nu->bp[i], points[i], 1.0f);
  }
  return nu;
}

static wmOperatorStatus bridge_curve_exec(bContext *C, wmOperator *op)
{
  CurveHold hold;
  collect_curves(C, hold);
  if (hold.owned.size() < 2) {
    return fail(op, "Select two curves");
  }
  Nurb *nu = bridge_between(hold.owned[0], hold.owned[1]);
  return publish_ok(C, op, nu, "Bridge Curve", "Could not bridge the curves");
}

/** Curve length between `s0 < s1` of a dense sample polyline. `s1` may pass 1 on a cyclic curve. */
static float range_length(Span<float3> points, Span<float> params, const float s0, const float s1)
{
  float length = 0.0f;
  for (int i = 0; i + 1 < points.size(); i++) {
    const float mid = 0.5f * (params[i] + params[i + 1]);
    if ((mid >= s0 && mid <= s1) || (mid + 1.0f >= s0 && mid + 1.0f <= s1)) {
      length += len_v3v3(points[i], points[i + 1]);
    }
  }
  return length;
}

static wmOperatorStatus cut_or_trim_exec(bContext *C, wmOperator *op, bool trim)
{
  CurveHold hold;
  collect_curves(C, hold);
  if (hold.owned.is_empty()) {
    return fail(op, "Select one or more curves");
  }
  const float tolerance = max_ff(RNA_float_get(op->ptr, "tolerance"), 1.0e-6f);
  const char *name = trim ? "Trimmed Curve" : "Cut Curve";
  int made = 0;
  /* Pieces are exact: open NURBS curves are split by knot insertion and keep their degree. Cyclic
   * curves are cut from dense exact samples and refitted as cubics, or kept as polylines. */
  if (hold.owned.size() == 1) {
    float point[3];
    read3(op, "point", point);
    const Nurb *src = hold.owned[0];
    Vector<float3> samples;
    Vector<float> params;
    if (!dense_curve(src, dense_curve_count(src), true, samples, params, nullptr)) {
      return fail(op, "Could not sample the curve");
    }
    const float s = nearest_param(samples, params, float3(point));
    const float step = 1.0f / float(samples.size() - 1);
    if (s <= 0.5f * step || s >= 1.0f - 0.5f * step) {
      return fail(op, "The point is at an end of the curve");
    }
    Nurb *left = curve_range(src, samples, params, 0.0f, s);
    Nurb *right = curve_range(src, samples, params, s, 1.0f);
    if (left != nullptr) {
      publish_curve(C, left, name);
      made++;
    }
    if (!trim && right != nullptr) {
      publish_curve(C, right, name);
      made++;
    }
    else if (right != nullptr) {
      BKE_nurb_free(right);
    }
    if (made == 0) {
      return fail(op, "Could not split the curve");
    }
    BKE_reportf(op->reports, RPT_INFO, "Wrote %d curve%s", made, made == 1 ? "" : "s");
    return OPERATOR_FINISHED;
  }
  Vector<Vector<float3>> all_samples(hold.owned.size());
  Vector<Vector<float>> all_params(hold.owned.size());
  for (int i = 0; i < hold.owned.size(); i++) {
    dense_curve(hold.owned[i], dense_curve_count(hold.owned[i]), true, all_samples[i], all_params[i], nullptr);
  }
  for (int curve_index = 0; curve_index < hold.owned.size(); curve_index++) {
    const Nurb *src = hold.owned[curve_index];
    const Vector<float3> &samples = all_samples[curve_index];
    const Vector<float> &params = all_params[curve_index];
    const int count = int(samples.size());
    if (count < 2) {
      continue;
    }
    const bool cyclic = is_cyclic(src);
    Vector<float> cuts;
    for (int other = 0; other < hold.owned.size(); other++) {
      if (other == curve_index) {
        continue;
      }
      const Vector<float3> &other_samples = all_samples[other];
      for (int i = 0; i < count - 1; i++) {
        for (int j = 0; j + 1 < other_samples.size(); j++) {
          float hit[3];
          float t = 0.0f;
          if (!segment_hit(samples[i], samples[i + 1], other_samples[j], other_samples[j + 1], tolerance, hit, &t)) {
            continue;
          }
          cuts.append(interpf(params[i + 1], params[i], t));
        }
      }
    }
    /* A crossing near a sample is found on both of its segments: keep one cut per step. */
    const float step = 1.0f / float(count - 1);
    std::sort(cuts.begin(), cuts.end());
    Vector<float> unique;
    for (const float cut : cuts) {
      if (!cyclic && (cut < step || cut > 1.0f - step)) {
        continue;
      }
      if (!unique.is_empty() && cut - unique.last() < step) {
        continue;
      }
      unique.append(cut);
    }
    if (cyclic && unique.size() > 1 && unique.first() + 1.0f - unique.last() < step) {
      unique.remove_last();
    }
    if (unique.is_empty()) {
      continue;
    }
    Vector<float2> ranges;
    if (cyclic) {
      for (int i = 0; i < unique.size(); i++) {
        const float next = (i + 1 < unique.size()) ? unique[i + 1] : unique[0] + 1.0f;
        ranges.append(float2(unique[i], next));
      }
    }
    else {
      float from = 0.0f;
      for (const float cut : unique) {
        ranges.append(float2(from, cut));
        from = cut;
      }
      ranges.append(float2(from, 1.0f));
    }
    int longest = -1;
    float longest_len = -1.0f;
    for (int piece = 0; piece < ranges.size(); piece++) {
      const float length = range_length(samples, params, ranges[piece].x, ranges[piece].y);
      if (length > longest_len) {
        longest_len = length;
        longest = piece;
      }
    }
    for (int piece = 0; piece < ranges.size(); piece++) {
      if (trim && piece != longest) {
        continue;
      }
      /* Drop short overhangs past the outer crossings. */
      if (!trim && !cyclic && (piece == 0 || piece == ranges.size() - 1) && ranges.size() > 2 &&
          ranges[piece].y - ranges[piece].x < 2.0f * step)
      {
        continue;
      }
      Nurb *nu = curve_range(src, samples, params, ranges[piece].x, ranges[piece].y);
      if (nu != nullptr) {
        publish_curve(C, nu, name);
        made++;
      }
    }
  }
  if (made == 0) {
    return fail(op, "The curves do not intersect within the tolerance");
  }
  BKE_reportf(op->reports, RPT_INFO, "Wrote %d curve%s", made, made == 1 ? "" : "s");
  return OPERATOR_FINISHED;
}

static wmOperatorStatus curve_trim_exec(bContext *C, wmOperator *op)
{
  return cut_or_trim_exec(C, op, true);
}

static wmOperatorStatus cut_curve_exec(bContext *C, wmOperator *op)
{
  return cut_or_trim_exec(C, op, false);
}

static bool insert_knot_open(Nurb *nu, float t)
{
  const int degree = nu->orderu - 1;
  const int count = nu->pntsu;
  const int knot_count = KNOTSU(nu);
  const float *knots = nu->knotsu;
  int span = degree;
  for (int i = degree; i < count - 1; i++) {
    if (t < knots[i + 1]) {
      span = i;
      break;
    }
    span = i + 1;
  }
  BPoint *next = MEM_calloc_arrayN<BPoint>(size_t(count + 1), __func__);
  for (int i = 0; i <= span - degree; i++) {
    next[i] = nu->bp[i];
  }
  for (int i = span - degree + 1; i <= span; i++) {
    const float denom = knots[i + degree] - knots[i];
    const float alpha = (denom > 1.0e-8f) ? (t - knots[i]) / denom : 0.0f;
    const BPoint *p0 = &nu->bp[i - 1];
    const BPoint *p1 = &nu->bp[i];
    float homo0[4], homo1[4], mixed[4];
    for (int axis = 0; axis < 3; axis++) {
      homo0[axis] = p0->vec[axis] * p0->vec[3];
      homo1[axis] = p1->vec[axis] * p1->vec[3];
    }
    homo0[3] = p0->vec[3];
    homo1[3] = p1->vec[3];
    for (int axis = 0; axis < 4; axis++) {
      mixed[axis] = (1.0f - alpha) * homo0[axis] + alpha * homo1[axis];
    }
    next[i] = *p1;
    const float weight = fabsf(mixed[3]) < 1.0e-8f ? 1.0f : mixed[3];
    for (int axis = 0; axis < 3; axis++) {
      next[i].vec[axis] = mixed[axis] / weight;
    }
    next[i].vec[3] = weight;
  }
  for (int i = span + 1; i <= count; i++) {
    next[i] = nu->bp[i - 1];
  }
  float *new_knots = MEM_calloc_arrayN<float>(size_t(knot_count + 1), __func__);
  bool placed = false;
  int written = 0;
  for (int i = 0; i < knot_count; i++) {
    if (!placed && knots[i] > t) {
      new_knots[written++] = t;
      placed = true;
    }
    new_knots[written++] = knots[i];
  }
  if (!placed) {
    new_knots[written++] = t;
  }
  MEM_freeN(nu->bp);
  MEM_freeN(nu->knotsu);
  nu->bp = next;
  nu->knotsu = new_knots;
  nu->pntsu = count + 1;
  nu->flagu = eNurbKnotFlag(int(nu->flagu) | int(CU_NURB_CUSTOM));
  return true;
}

static wmOperatorStatus insert_cv_exec(bContext *C, wmOperator *op)
{
  const char *err = nullptr;
  Object *ob = nullptr;
  Nurb *nu = active_local_curve(C, &ob, &err);
  if (nu == nullptr) {
    return fail(op, err);
  }
  float point[3], mat[4][4], inv[4][4], local[3];
  read3(op, "point", point);
  BKE_object_to_mat4(ob, mat);
  if (!invert_m4_m4(inv, mat)) {
    unit_m4(inv);
  }
  copy_v3_v3(local, point);
  mul_m4_v3(inv, local);
  Nurb *world = world_duplicate(ob, nu);
  Vector<float> samples;
  if (world == nullptr || !sample_curve(world, 8, samples)) {
    if (world != nullptr) {
      BKE_nurb_free(world);
    }
    return fail(op, "Could not sample the curve");
  }
  int best = 0;
  float best_d = 1.0e30f;
  const int count = sample_count(samples);
  for (int i = 0; i < count; i++) {
    float p[3];
    sample_at(samples, i, p);
    const float distance = len_v3v3(p, point);
    if (distance < best_d) {
      best_d = distance;
      best = i;
    }
  }
  BKE_nurb_free(world);
  if (nu->flagu & CU_NURB_CYCLIC) {
    const int index = clamp_i(int(roundf(float(best) / float(max_ii(count - 1, 1)) * float(nu->pntsu))), 0, nu->pntsu - 1);
    BPoint *next = MEM_calloc_arrayN<BPoint>(size_t(nu->pntsu + 1), __func__);
    for (int i = 0; i <= index; i++) {
      next[i] = nu->bp[i];
    }
    next[index + 1] = nu->bp[index];
    set_cv(&next[index + 1], local, 1.0f);
    for (int i = index + 1; i < nu->pntsu; i++) {
      next[i + 1] = nu->bp[i];
    }
    MEM_freeN(nu->bp);
    if (nu->knotsu != nullptr) {
      MEM_freeN(nu->knotsu);
      nu->knotsu = nullptr;
    }
    nu->bp = next;
    nu->pntsu += 1;
    nu->flagu = eNurbKnotFlag(int(nu->flagu) & ~int(CU_NURB_CUSTOM));
    BKE_nurb_knot_calc_u(nu);
  }
  else {
    float umin, umax, vmin, vmax;
    BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
    const float t = umin + (float(best) / float(max_ii(count - 1, 1))) * (umax - umin);
    if (!insert_knot_open(nu, clamp_f(t, umin + 1.0e-4f * (umax - umin), umax - 1.0e-4f * (umax - umin)))) {
      return fail(op, "Could not insert a CV");
    }
  }
  tag_object(C, ob);
  BKE_report(op->reports, RPT_INFO, "Inserted a CV");
  return OPERATOR_FINISHED;
}

static bool closest_boundary(const Nurb *nu, const float target[3], int *side, float *distance)
{
  if (nu->pntsv < 2 || nu->bp == nullptr) {
    return false;
  }
  const int sides[4][2] = {{0, 0}, {1, 0}, {0, 1}, {1, 1}};
  *distance = 1.0e30f;
  for (int candidate = 0; candidate < 4; candidate++) {
    const bool u_edge = candidate < 2;
    const int fixed = sides[candidate][1];
    const int count = u_edge ? nu->pntsu : nu->pntsv;
    float accum = 0.0f;
    for (int i = 0; i < count; i++) {
      const int u = u_edge ? i : (fixed ? nu->pntsu - 1 : 0);
      const int v = u_edge ? (fixed ? nu->pntsv - 1 : 0) : i;
      float p[3];
      copy_v3_v3(p, nu->bp[v * nu->pntsu + u].vec);
      accum += len_v3v3(p, target);
    }
    accum /= float(max_ii(count, 1));
    if (accum < *distance) {
      *distance = accum;
      *side = candidate;
    }
  }
  return true;
}

static void boundary_row(const Nurb *nu, int side, Vector<float> &points, Vector<float> &inward)
{
  points.clear();
  inward.clear();
  const bool u_edge = side < 2;
  const int fixed = (side % 2);
  const int count = u_edge ? nu->pntsu : nu->pntsv;
  for (int i = 0; i < count; i++) {
    const int u = u_edge ? i : (fixed ? nu->pntsu - 1 : 0);
    const int v = u_edge ? (fixed ? nu->pntsv - 1 : 0) : i;
    const int iu = u_edge ? u : clamp_i(u + (fixed ? -1 : 1), 0, nu->pntsu - 1);
    const int iv = u_edge ? clamp_i(v + (fixed ? -1 : 1), 0, nu->pntsv - 1) : v;
    const float *p = nu->bp[v * nu->pntsu + u].vec;
    const float *q = nu->bp[iv * nu->pntsu + iu].vec;
    for (int axis = 0; axis < 3; axis++) {
      points.append(p[axis]);
      inward.append(q[axis] - p[axis]);
    }
  }
}

static wmOperatorStatus bridge_edge_exec(bContext *C, wmOperator *op)
{
  Vector<EdSurfPick> curves, surfs;
  ed_surface_collect(C, curves, surfs);
  (void)curves;
  if (surfs.size() < 2) {
    return fail(op, "Select two surfaces");
  }
  Nurb *world_a = BKE_nurb_duplicate(surfs[0].nu);
  Nurb *world_b = BKE_nurb_duplicate(surfs[1].nu);
  if (world_a == nullptr || world_b == nullptr) {
    if (world_a != nullptr) {
      BKE_nurb_free(world_a);
    }
    if (world_b != nullptr) {
      BKE_nurb_free(world_b);
    }
    return fail(op, "Could not read the surfaces");
  }
  ed_surface_nurb_to_world(world_a, surfs[0].ob);
  ed_surface_nurb_to_world(world_b, surfs[1].ob);
  float probe[3];
  copy_v3_v3(probe, world_b->bp[0].vec);
  int side_a = 0;
  int side_b = 0;
  float unused = 0.0f;
  closest_boundary(world_a, probe, &side_a, &unused);
  copy_v3_v3(probe, world_a->bp[(side_a % 2) * (side_a < 2 ? world_a->pntsu : 0)].vec);
  closest_boundary(world_b, world_a->bp[0].vec, &side_b, &unused);
  Vector<float> row_a, in_a, row_b, in_b;
  boundary_row(world_a, side_a, row_a, in_a);
  boundary_row(world_b, side_b, row_b, in_b);
  BKE_nurb_free(world_a);
  BKE_nurb_free(world_b);
  const int count = min_ii(sample_count(row_a), sample_count(row_b));
  if (count < 2) {
    return fail(op, "The edges are too short");
  }
  const float scale = RNA_float_get(op->ptr, "tangent_scale");
  Nurb *nu = ed_nurb_new_surface(count, 4, min_ii(4, count), 4, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (nu == nullptr) {
    return fail(op, "Could not allocate the bridge");
  }
  for (int i = 0; i < count; i++) {
    float a[3], b[3], ta[3], tb[3];
    sample_at(row_a, i, a);
    sample_at(row_b, i, b);
    sample_at(in_a, i, ta);
    sample_at(in_b, i, tb);
    set_cv(&nu->bp[i], a, 1.0f);
    float row1[3], row2[3];
    copy_v3_v3(row1, a);
    madd_v3_v3fl(row1, ta, scale);
    copy_v3_v3(row2, b);
    madd_v3_v3fl(row2, tb, scale);
    set_cv(&nu->bp[count + i], row1, 1.0f);
    set_cv(&nu->bp[2 * count + i], row2, 1.0f);
    set_cv(&nu->bp[3 * count + i], b, 1.0f);
  }
  ed_nurb_new_surface_object_world(C, nu, "Bridge Edge");
  return OPERATOR_FINISHED;
}

static wmOperatorStatus bridge_vertex_exec(bContext *C, wmOperator *op)
{
  float a[3], b[3];
  read3(op, "point_a", a);
  read3(op, "point_b", b);
  if (len_v3v3(a, b) < 1.0e-8f) {
    CurveHold hold;
    collect_curves(C, hold);
    if (hold.owned.size() < 2) {
      return fail(op, "Give two points, or select two curves");
    }
    float unused[3];
    if (!curve_end(hold.owned[0], true, a, unused) || !curve_end(hold.owned[1], false, b, unused)) {
      return fail(op, "Could not read the curve ends");
    }
  }
  float points[2][3];
  copy_v3_v3(points[0], a);
  copy_v3_v3(points[1], b);
  Nurb *nu = make_polyline(points, 2, false);
  return publish_ok(C, op, nu, "Bridge Vertex", "Could not bridge the points");
}

static wmOperatorStatus bridge_exec(bContext *C, wmOperator *op)
{
  Vector<EdSurfPick> curves, surfs;
  ed_surface_collect(C, curves, surfs);
  if (surfs.size() >= 2 && curves.size() < 2) {
    return bridge_edge_exec(C, op);
  }
  return bridge_curve_exec(C, op);
}

/**
 * The part of `src` before the point nearest `end` (`keep_start`) or after it, with that end
 * moved onto `end` where the fillet arc starts. Open NURBS curves are split exactly.
 */
static Nurb *fillet_leg(const Nurb *src, const float end[3], const bool keep_start)
{
  Vector<float3> samples;
  Vector<float> params;
  if (!dense_curve(src, dense_curve_count(src), true, samples, params, nullptr)) {
    return nullptr;
  }
  const float eps = 1.0e-5f;
  const float s = nearest_param(samples, params, float3(end));
  if (keep_start ? (s <= eps) : (s >= 1.0f - eps)) {
    return nullptr;
  }
  Nurb *nu = nullptr;
  if (keep_start ? (s >= 1.0f - eps) : (s <= eps)) {
    nu = can_split(src) ? BKE_nurb_duplicate(src) : curve_range(src, samples, params, 0.0f, 1.0f);
  }
  else {
    nu = keep_start ? curve_range(src, samples, params, 0.0f, s) : curve_range(src, samples, params, s, 1.0f);
  }
  if (nu == nullptr || nu->bp == nullptr) {
    return nu;
  }
  /* Split ends are clamped, so the end control point is the curve end. */
  copy_v3_v3(nu->bp[keep_start ? nu->pntsu - 1 : 0].vec, end);
  return nu;
}

static wmOperatorStatus fillet_curve_exec(bContext *C, wmOperator *op)
{
  CurveHold hold;
  collect_curves(C, hold);
  if (hold.owned.size() < 2) {
    return fail(op, "Select two curves");
  }
  const float radius = RNA_float_get(op->ptr, "radius");
  /* The exact end tangents of the first curve's end and the second curve's start. */
  float a1[3], b0[3], tan_a[3], tan_b[3];
  if (!curve_eval(hold.owned[0], 1.0f, a1, tan_a) || !curve_eval(hold.owned[1], 0.0f, b0, tan_b)) {
    return fail(op, "Could not sample the curves");
  }
  if (normalize_v3(tan_a) < 1.0e-8f || normalize_v3(tan_b) < 1.0e-8f) {
    return fail(op, "The fillet corner is degenerate");
  }
  float a0[3], b1[3];
  sub_v3_v3v3(a0, a1, tan_a);
  add_v3_v3v3(b1, b0, tan_b);
  float dir_a[3], dir_b[3], hit_a[3], hit_b[3];
  isect_line_line_v3(a0, a1, b0, b1, hit_a, hit_b);
  if (len_v3v3(hit_a, hit_b) > max_ff(radius * 0.25f, 1.0e-3f)) {
    return fail(op, "The end tangents do not meet");
  }
  float corner[3];
  mid_v3_v3v3(corner, hit_a, hit_b);
  negate_v3_v3(dir_a, tan_a);
  copy_v3_v3(dir_b, tan_b);
  float cosine = clamp_f(dot_v3v3(dir_a, dir_b), -1.0f, 1.0f);
  const float theta = acosf(cosine);
  if (theta < 1.0e-3f || theta > float(M_PI) - 1.0e-3f) {
    return fail(op, "The curves are parallel at the corner");
  }
  const float tangent_len = radius / tanf(theta * 0.5f);
  float t0[3], t1[3], bisector[3];
  copy_v3_v3(t0, corner);
  madd_v3_v3fl(t0, dir_a, tangent_len);
  copy_v3_v3(t1, corner);
  madd_v3_v3fl(t1, dir_b, tangent_len);
  add_v3_v3v3(bisector, dir_a, dir_b);
  normalize_v3(bisector);
  float center[3];
  copy_v3_v3(center, corner);
  madd_v3_v3fl(center, bisector, radius / sinf(theta * 0.5f));
  float normal[3], x_axis[3], y_axis[3];
  cross_v3_v3v3(normal, dir_a, dir_b);
  axes_from_normal(normal, x_axis, y_axis, normal);
  const float a0_ang = angle_of(center, x_axis, y_axis, t0);
  const float a1_ang = angle_of(center, x_axis, y_axis, t1);
  float sweep = a1_ang - a0_ang;
  while (sweep > float(M_PI)) {
    sweep -= float(M_PI) * 2.0f;
  }
  while (sweep < -float(M_PI)) {
    sweep += float(M_PI) * 2.0f;
  }
  Nurb *arc = make_arc(center, x_axis, y_axis, radius, a0_ang, sweep);
  if (arc == nullptr) {
    return fail(op, "Could not build the fillet arc");
  }
  Nurb *a_nu = fillet_leg(hold.owned[0], t0, true);
  Nurb *b_nu = fillet_leg(hold.owned[1], t1, false);
  if (a_nu == nullptr || b_nu == nullptr) {
    BKE_nurb_free(arc);
    if (a_nu != nullptr) {
      BKE_nurb_free(a_nu);
    }
    if (b_nu != nullptr) {
      BKE_nurb_free(b_nu);
    }
    return fail(op, "Could not build the fillet");
  }
  a_nu->charidx = b_nu->charidx = arc->charidx = 1;
  Object *ob = publish_curve(C, a_nu, "Fillet Curve");
  Curve *cu = id_cast<Curve *>(ob->data);
  BLI_addtail(&cu->nurb, arc);
  BLI_addtail(&cu->nurb, b_nu);
  EdCurveHistParams params = {};
  params.radius = radius;
  params.dim_flag = CU_HIST_DIM_RADIUS;
  Vector<EdSurfPick> inputs;
  inputs.append({ob, a_nu});
  ed_curve_history_append(C, CU_HIST_CURVE_FILLET, inputs, params);
  tag_object(C, ob);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus extend_curve_exec(bContext *C, wmOperator *op)
{
  const char *err = nullptr;
  Object *ob = nullptr;
  Nurb *nu = active_local_curve(C, &ob, &err);
  if (nu == nullptr) {
    return fail(op, err);
  }
  const bool at_start = RNA_enum_get(op->ptr, "end") == 0;
  const float distance = RNA_float_get(op->ptr, "distance");
  const int index = at_start ? 0 : nu->pntsu - 1;
  const int other = at_start ? 1 : nu->pntsu - 2;
  float dir[3];
  sub_v3_v3v3(dir, nu->bp[index].vec, nu->bp[other].vec);
  if (normalize_v3(dir) < 1.0e-8f) {
    return fail(op, "The curve end has no direction");
  }
  madd_v3_v3fl(nu->bp[index].vec, dir, distance);
  tag_object(C, ob);
  return OPERATOR_FINISHED;
}

/** Offset of exact samples by `distance` in the plane with `normal`, along exact tangents. */
static Vector<float3> offset_points(Span<float3> points, Span<float3> tangents, const float normal[3], const float distance)
{
  Vector<float3> out;
  for (int i = 0; i < points.size(); i++) {
    float tangent[3], side[3];
    copy_v3_v3(tangent, tangents[i]);
    if (normalize_v3(tangent) < 1.0e-8f) {
      tangent[0] = 1.0f;
    }
    cross_v3_v3v3(side, normal, tangent);
    if (normalize_v3(side) < 1.0e-8f) {
      side[1] = 1.0f;
    }
    float3 co;
    madd_v3_v3v3fl(co, points[i], side, distance);
    out.append(co);
  }
  return out;
}

/**
 * Offset Curve, Offset Region and Slot for a smooth curve: dense exact offset samples at the
 * source parameters, fitted as one cubic. Slot ends are exact half circles.
 */
static wmOperatorStatus offset_smooth(
    bContext *C, wmOperator *op, const Nurb *src, const float distance, const bool region, const bool slot)
{
  const bool cyclic = is_cyclic(src);
  Vector<float3> points, tangents;
  Vector<float> params;
  if (!dense_curve(src, dense_curve_count(src), false, points, params, &tangents)) {
    return fail(op, "Could not sample the curve");
  }
  float center[3], normal[3];
  plane_of_points(to_flat(points), center, normal);
  if (!slot) {
    const Vector<float3> offset = offset_points(points, tangents, normal, distance);
    Nurb *nu = fit_samples(offset, region || cyclic, params);
    return publish_ok(C, op, nu, region ? "Offset Region" : "Offset Curve", "Could not offset the curve");
  }
  const Vector<float3> left = offset_points(points, tangents, normal, distance);
  const Vector<float3> right = offset_points(points, tangents, normal, -distance);
  const int count = int(points.size());
  /* Half circle around a curve end, from `center + radial` to `center - radial` through
   * `center + out`, without its two ends. */
  auto add_cap = [](Vector<float3> &dst, const float3 &center, const float3 &radial, const float3 &out) {
    const int steps = bke::nurbs_fit::dense_sample_count(2) - 1;
    for (int i = 1; i < steps; i++) {
      const float angle = float(M_PI) * float(i) / float(steps);
      dst.append(center + radial * cosf(angle) + out * sinf(angle));
    }
  };
  auto end_axes = [&](const int index, float3 &radial, float3 &out) {
    out = tangents[index];
    if (normalize_v3(out) < 1.0e-8f) {
      out = float3(1.0f, 0.0f, 0.0f);
    }
    radial = (left[index] - points[index]);
    out *= fabsf(distance);
  };
  /* The caps meet the sides with the tangent only, so their ends are fit breaks. */
  Vector<float3> outline;
  Vector<int> joints;
  outline.extend(left);
  joints.append(int(outline.size()) - 1);
  float3 radial, out;
  end_axes(count - 1, radial, out);
  add_cap(outline, points[count - 1], radial, out);
  joints.append(int(outline.size()));
  for (int i = count - 1; i >= 0; i--) {
    outline.append(right[i]);
  }
  joints.append(int(outline.size()) - 1);
  end_axes(0, radial, out);
  add_cap(outline, points[0], -radial, -out);
  joints.append(0);
  bke::nurbs_fit::FitStats stats;
  Nurb *nu = bke::nurbs_fit::fit_curve(outline,
                                       true,
                                       {},
                                       bke::nurbs_fit::default_order,
                                       bke::nurbs_fit::tolerance_from_points(outline),
                                       bke::nurbs_fit::max_fit_rows,
                                       &stats,
                                       bke::nurbs_fit::default_corner_angle,
                                       joints);
  if (nu == nullptr) {
    nu = bke::nurbs_fit::polyline_curve(outline, true);
  }
  return publish_ok(C, op, nu, "Slot", "Could not build the slot");
}

static wmOperatorStatus offset_like_exec(bContext *C, wmOperator *op, bool region, bool slot)
{
  CurveHold hold;
  collect_curves(C, hold);
  if (hold.owned.is_empty()) {
    return fail(op, "Select a curve");
  }
  const bool cyclic = (hold.owned[0]->flagu & CU_NURB_CYCLIC) != 0;
  if (region && !cyclic) {
    return fail(op, "Offset Region needs a closed curve");
  }
  if (slot && cyclic) {
    return fail(op, "Slot needs an open curve");
  }
  const float distance = RNA_float_get(op->ptr, "distance");
  Nurb *src = hold.owned[0];
  if (!region && !slot && src->type == CU_NURBS && src->bp != nullptr && src->orderu <= 2 &&
      src->pntsu == 2)
  {
    float dir[3], nrm[3], z[3] = {0.0f, 0.0f, 1.0f};
    sub_v3_v3v3(dir, src->bp[1].vec, src->bp[0].vec);
    cross_v3_v3v3(nrm, dir, z);
    if (normalize_v3(nrm) < 1.0e-8f) {
      return fail(op, "The line offset is degenerate");
    }
    float pts[2][3];
    copy_v3_v3(pts[0], src->bp[0].vec);
    copy_v3_v3(pts[1], src->bp[1].vec);
    madd_v3_v3fl(pts[0], nrm, distance);
    madd_v3_v3fl(pts[1], nrm, distance);
    Nurb *nu = make_polyline(pts, 2, false);
    Object *ob = publish_curve(C, nu, "Offset Curve");
    EdCurveHistParams params = {};
    params.depth = distance;
    params.dim_flag = CU_HIST_DIM_DEPTH;
    Vector<EdSurfPick> inputs;
    inputs.append({ob, nu});
    ed_curve_history_append(C, CU_HIST_CURVE_OFFSET, inputs, params);
    return OPERATOR_FINISHED;
  }
  if (!region && !slot && src->type == CU_NURBS && src->orderu == 3 && src->pntsu >= 3 &&
      (src->flagu & CU_NURB_BEZIER) != 0)
  {
    /* A rational quadratic circle or arc stays exact: scale its control points about the center.
     * The key points are the even control points, and the first span's midpoint is on the arc. */
    const BPoint *p0 = &src->bp[0];
    const BPoint *p1 = &src->bp[1];
    const BPoint *p2 = &src->bp[2];
    float mid[3];
    const float mid_w = p0->vec[3] + 2.0f * p1->vec[3] + p2->vec[3];
    for (int axis = 0; axis < 3; axis++) {
      mid[axis] = (p0->vec[3] * p0->vec[axis] + 2.0f * p1->vec[3] * p1->vec[axis] +
                   p2->vec[3] * p2->vec[axis]) /
                  max_ff(mid_w, 1.0e-8f);
    }
    float center[3], normal[3];
    float radius_fit = 0.0f;
    if (circumcircle(p0->vec, mid, p2->vec, center, normal, &radius_fit)) {
      bool circular = true;
      for (int i = 0; i < src->pntsu; i += 2) {
        circular &= fabsf(len_v3v3(src->bp[i].vec, center) - radius_fit) < 1.0e-4f * radius_fit;
      }
      const float scale = (radius_fit + distance) / radius_fit;
      if (circular && scale > 1.0e-6f) {
        Nurb *nu = BKE_nurb_duplicate(src);
        if (nu == nullptr) {
          return fail(op, "Could not offset the arc");
        }
        for (int i = 0; i < nu->pntsu; i++) {
          float radial[3];
          sub_v3_v3v3(radial, nu->bp[i].vec, center);
          madd_v3_v3v3fl(nu->bp[i].vec, center, radial, scale);
        }
        return publish_ok(C, op, nu, "Offset Curve", "Could not offset the arc");
      }
    }
  }
  if (!is_polyline(src)) {
    return offset_smooth(C, op, src, distance, region, slot);
  }
  /* A polyline source keeps the polyline offset. */
  Vector<float> samples;
  if (!sample_curve(hold.owned[0], 6, samples)) {
    return fail(op, "Could not sample the curve");
  }
  if (!slot) {
    Nurb *nu = offset_samples(samples, distance, region || cyclic);
    return publish_ok(C, op, nu, region ? "Offset Region" : "Offset Curve", "Could not offset the curve");
  }
  Nurb *left_nu = offset_samples(samples, distance, false);
  Nurb *right_nu = offset_samples(samples, -distance, false);
  Vector<float> left, right;
  if (left_nu == nullptr || right_nu == nullptr || !sample_curve(left_nu, 1, left) || !sample_curve(right_nu, 1, right)) {
    if (left_nu != nullptr) {
      BKE_nurb_free(left_nu);
    }
    if (right_nu != nullptr) {
      BKE_nurb_free(right_nu);
    }
    return fail(op, "Could not build the slot");
  }
  BKE_nurb_free(left_nu);
  BKE_nurb_free(right_nu);
  const int count = min_ii(sample_count(left), sample_count(right));
  const int cap = 8;
  float(*xyz)[3] = alloc_xyz(count * 2 + cap * 2);
  int written = 0;
  for (int i = 0; i < count; i++) {
    sample_at(left, i, xyz[written++]);
  }
  float end_l[3], end_r[3], start_l[3], start_r[3];
  sample_at(left, count - 1, end_l);
  sample_at(right, count - 1, end_r);
  sample_at(left, 0, start_l);
  sample_at(right, 0, start_r);
  for (int i = 1; i <= cap; i++) {
    const float t = float(i) / float(cap);
    interp_v3_v3v3(xyz[written], end_l, end_r, t);
    float center[3], delta[3];
    mid_v3_v3v3(center, end_l, end_r);
    sub_v3_v3v3(delta, xyz[written], center);
    const float bulge = sinf(t * float(M_PI)) * distance;
    float normal[3] = {0.0f, 0.0f, 1.0f};
    float side[3];
    sub_v3_v3v3(side, end_r, end_l);
    float plane_n[3];
    cross_v3_v3v3(plane_n, side, normal);
    if (normalize_v3(plane_n) > 1.0e-8f) {
      madd_v3_v3fl(xyz[written], plane_n, bulge);
    }
    written++;
  }
  for (int i = count - 1; i >= 0; i--) {
    sample_at(right, i, xyz[written++]);
  }
  for (int i = 1; i < cap; i++) {
    const float t = float(i) / float(cap);
    interp_v3_v3v3(xyz[written], start_r, start_l, t);
    float center[3];
    mid_v3_v3v3(center, start_r, start_l);
    float side[3], plane_n[3];
    sub_v3_v3v3(side, start_l, start_r);
    float up[3] = {0.0f, 0.0f, 1.0f};
    cross_v3_v3v3(plane_n, side, up);
    if (normalize_v3(plane_n) > 1.0e-8f) {
      madd_v3_v3fl(xyz[written], plane_n, sinf(t * float(M_PI)) * distance);
    }
    written++;
  }
  Nurb *nu = make_polyline(xyz, written, true);
  MEM_freeN(xyz);
  return publish_ok(C, op, nu, "Slot", "Could not build the slot");
}

static wmOperatorStatus offset_curve_exec(bContext *C, wmOperator *op)
{
  return offset_like_exec(C, op, false, false);
}

static wmOperatorStatus offset_region_exec(bContext *C, wmOperator *op)
{
  return offset_like_exec(C, op, true, false);
}

static wmOperatorStatus slot_exec(bContext *C, wmOperator *op)
{
  return offset_like_exec(C, op, false, true);
}

static wmOperatorStatus slide_cv_exec(bContext *C, wmOperator *op)
{
  const char *err = nullptr;
  Object *ob = nullptr;
  Nurb *nu = active_local_curve(C, &ob, &err);
  if (nu == nullptr) {
    return fail(op, err);
  }
  const float factor = RNA_float_get(op->ptr, "factor");
  if (nu->pntsu < 3) {
    return fail(op, "The curve needs an interior CV");
  }
  Vector<float> original;
  original.resize(int64_t(nu->pntsu) * 3);
  for (int i = 0; i < nu->pntsu; i++) {
    original[size_t(i) * 3 + 0] = nu->bp[i].vec[0];
    original[size_t(i) * 3 + 1] = nu->bp[i].vec[1];
    original[size_t(i) * 3 + 2] = nu->bp[i].vec[2];
  }
  for (int i = 1; i < nu->pntsu - 1; i++) {
    float prev[3], next[3], dir[3];
    copy_v3_v3(prev, &original[size_t(i - 1) * 3]);
    copy_v3_v3(next, &original[size_t(i + 1) * 3]);
    sub_v3_v3v3(dir, next, prev);
    madd_v3_v3fl(nu->bp[i].vec, dir, factor * 0.25f);
  }
  tag_object(C, ob);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus align_vertex_exec(bContext *C, wmOperator *op)
{
  const char *err = nullptr;
  Object *ob = nullptr;
  Nurb *nu = active_local_curve(C, &ob, &err);
  if (nu == nullptr) {
    return fail(op, err);
  }
  float mat[4][4], inv[4][4];
  BKE_object_to_mat4(ob, mat);
  if (!invert_m4_m4(inv, mat)) {
    unit_m4(inv);
  }
  const bool to_curve = RNA_enum_get(op->ptr, "mode") == 1;
  if (!to_curve) {
    float point[3];
    read3(op, "point", point);
    mul_m4_v3(inv, point);
    int best = 0;
    float best_d = 1.0e30f;
    for (int i = 0; i < nu->pntsu; i++) {
      const float distance = len_v3v3(nu->bp[i].vec, point);
      if (distance < best_d) {
        best_d = distance;
        best = i;
      }
    }
    copy_v3_v3(nu->bp[best].vec, point);
    tag_object(C, ob);
    return OPERATOR_FINISHED;
  }
  CurveHold hold;
  collect_curves(C, hold);
  Nurb *target = nullptr;
  for (Nurb *candidate : hold.owned) {
    if (candidate != nullptr) {
      target = candidate;
      break;
    }
  }
  if (target == nullptr) {
    return fail(op, "Select a second curve to align to");
  }
  Vector<float> samples;
  if (!sample_curve(target, 4, samples)) {
    return fail(op, "Could not sample the target curve");
  }
  for (int i = 0; i < nu->pntsu; i++) {
    float world[3];
    copy_v3_v3(world, nu->bp[i].vec);
    mul_m4_v3(mat, world);
    int best = 0;
    float best_d = 1.0e30f;
    for (int s = 0; s < sample_count(samples); s++) {
      float p[3];
      sample_at(samples, s, p);
      const float distance = len_v3v3(world, p);
      if (distance < best_d) {
        best_d = distance;
        best = s;
      }
    }
    float local[3];
    sample_at(samples, best, local);
    mul_m4_v3(inv, local);
    copy_v3_v3(nu->bp[i].vec, local);
  }
  tag_object(C, ob);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus deform_curve_exec(bContext *C, wmOperator *op)
{
  const char *err = nullptr;
  Object *ob = nullptr;
  Nurb *nu = active_local_curve(C, &ob, &err);
  if (nu == nullptr) {
    return fail(op, err);
  }
  float origin[3], axis[3];
  read3(op, "origin", origin);
  read3(op, "axis", axis);
  if (normalize_v3(axis) < 1.0e-8f) {
    axis[2] = 1.0f;
  }
  const float angle = RNA_float_get(op->ptr, "angle");
  const float factor = RNA_float_get(op->ptr, "factor");
  const bool bend = RNA_enum_get(op->ptr, "mode") == 0;
  float min_t = 1.0e30f;
  float max_t = -1.0e30f;
  for (int i = 0; i < nu->pntsu; i++) {
    float delta[3];
    sub_v3_v3v3(delta, nu->bp[i].vec, origin);
    const float t = dot_v3v3(delta, axis);
    min_t = min_ff(min_t, t);
    max_t = max_ff(max_t, t);
  }
  const float span = max_ff(max_t - min_t, 1.0e-6f);
  for (int i = 0; i < nu->pntsu; i++) {
    float delta[3];
    sub_v3_v3v3(delta, nu->bp[i].vec, origin);
    const float t = (dot_v3v3(delta, axis) - min_t) / span;
    if (bend) {
      float relative[3], rotated[3];
      sub_v3_v3v3(relative, nu->bp[i].vec, origin);
      rotate_v3_v3v3fl(rotated, relative, axis, angle * t);
      add_v3_v3v3(nu->bp[i].vec, origin, rotated);
    }
    else {
      float along[3], perp[3];
      copy_v3_v3(along, axis);
      mul_v3_fl(along, dot_v3v3(delta, axis));
      sub_v3_v3v3(perp, delta, along);
      mul_v3_fl(perp, interpf(factor, 1.0f, t));
      copy_v3_v3(nu->bp[i].vec, origin);
      add_v3_v3(nu->bp[i].vec, along);
      add_v3_v3(nu->bp[i].vec, perp);
    }
  }
  tag_object(C, ob);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus project_outline_exec(bContext *C, wmOperator *op)
{
  Vector<EdSurfPick> curves, surfs;
  ed_surface_collect(C, curves, surfs);
  float normal[3], origin[3];
  read_normal(op, normal);
  read3(op, "origin", origin);
  if (normalize_v3(normal) < 1.0e-8f) {
    normal[2] = 1.0f;
  }
  float x_axis[3], y_axis[3];
  axes_from_normal(normal, x_axis, y_axis, normal);
  Vector<double2> vertices;
  Vector<int> face_offsets = {0};
  Vector<int> face_indices;
  auto add_face = [&](const Span<float3> points) {
    if (points.size() < 3) {
      return;
    }
    Vector<double2> projected;
    projected.reserve(points.size());
    for (const float3 &point : points) {
      const float3 delta = point - float3(origin);
      projected.append(double2(dot_v3v3(delta, x_axis), dot_v3v3(delta, y_axis)));
    }
    double area = 0.0;
    for (const int i : projected.index_range()) {
      const double2 &a = projected[i];
      const double2 &b = projected[(i + 1) % projected.size()];
      area += a.x * b.y - a.y * b.x;
    }
    if (std::fabs(area) < 1.0e-14) {
      return;
    }
    const int start = int(vertices.size());
    vertices.extend(projected);
    if (area < 0.0) {
      for (int i = int(projected.size()) - 1; i >= 0; i--) {
        face_indices.append(start + i);
      }
    }
    else {
      for (int i = 0; i < projected.size(); i++) {
        face_indices.append(start + i);
      }
    }
    face_offsets.append(int(face_indices.size()));
  };
  Vector<const Object *> projected_objects;
  for (const EdSurfPick &surf : surfs) {
    /* Each pick is a NURBS patch, but the evaluated mesh already contains the whole object. */
    if (projected_objects.contains(surf.ob)) {
      continue;
    }
    projected_objects.append(surf.ob);
    const Object *eval = DEG_get_evaluated(CTX_data_ensure_evaluated_depsgraph(C), surf.ob);
    const Mesh *mesh = (eval != nullptr) ? BKE_object_get_evaluated_mesh(eval) : nullptr;
    if (mesh != nullptr && mesh->faces_num > 0) {
      const Span<float3> positions = mesh->vert_positions();
      const Span<int> corner_verts = mesh->corner_verts();
      const OffsetIndices faces = mesh->faces();
      const float4x4 world = surf.ob->object_to_world();
      Vector<float3> face_points;
      for (const int face_i : faces.index_range()) {
        face_points.clear();
        for (const int corner : faces[face_i]) {
          face_points.append(math::transform_point(world, positions[corner_verts[corner]]));
        }
        add_face(face_points);
      }
      continue;
    }
  }
  for (const EdSurfPick &curve : curves) {
    Nurb *world = world_duplicate(curve.ob, curve.nu);
    Vector<float3> samples;
    Vector<float> params;
    if (world != nullptr && dense_curve(world, dense_curve_count(world), false, samples, params, nullptr)) {
      if (is_cyclic(world)) {
        add_face(samples);
      }
    }
    if (world != nullptr) {
      BKE_nurb_free(world);
    }
  }
  if (vertices.is_empty() || face_offsets.size() < 2) {
    return fail(op, "Select a surface or a closed curve with area");
  }
  meshintersect::CDT_input<double> input;
  input.vert = vertices;
  input.face_offsets = OffsetIndices<int>(face_offsets);
  input.face_vert_indices = face_indices;
  double2 projected_lo = vertices[0], projected_hi = vertices[0];
  for (const double2 &point : vertices) {
    projected_lo.x = std::min(projected_lo.x, point.x);
    projected_lo.y = std::min(projected_lo.y, point.y);
    projected_hi.x = std::max(projected_hi.x, point.x);
    projected_hi.y = std::max(projected_hi.y, point.y);
  }
  /* Input positions come from a float display mesh. Resolving coincidences below that precision
   * creates tiny spurious holes where tessellated caps meet a silhouette, especially when tilted.
   * Scale the merge tolerance with the projection, independently of the fitting tolerance. */
  input.epsilon = std::max(1.0e-6 * math::distance(projected_lo, projected_hi), 1.0e-10);
  const meshintersect::CDT_result<double> result = meshintersect::delaunay_2d_calc(
      input, CDT_INSIDE_WITH_HOLES_NONZERO);
  if (result.face.is_empty()) {
    return fail(op, "The projected outline is degenerate");
  }

  Map<int64_t, int> edge_of;
  Vector<int2> boundary_edges;
  Vector<int> edge_uses;
  for (const Vector<int> &face : result.face) {
    for (int i = 0; i < face.size(); i++) {
      const int a = face[i], b = face[(i + 1) % face.size()];
      const int lo = std::min(a, b), hi = std::max(a, b);
      const int64_t key = (int64_t(lo) << 32) | uint32_t(hi);
      if (const int *found = edge_of.lookup_ptr(key)) {
        edge_uses[*found]++;
      }
      else {
        edge_of.add(key, int(boundary_edges.size()));
        boundary_edges.append(int2(a, b));
        edge_uses.append(1);
      }
    }
  }
  Vector<Vector<int>> at_vertex(result.vert.size());
  for (const int i : boundary_edges.index_range()) {
    if (edge_uses[i] == 1) {
      at_vertex[boundary_edges[i][0]].append(i);
      at_vertex[boundary_edges[i][1]].append(i);
    }
  }
  Vector<bool> used(boundary_edges.size(), false);
  Vector<Nurb *> outlines;
  for (const int start_edge : boundary_edges.index_range()) {
    if (edge_uses[start_edge] != 1 || used[start_edge]) {
      continue;
    }
    Vector<int> loop = {boundary_edges[start_edge][0], boundary_edges[start_edge][1]};
    used[start_edge] = true;
    int current = loop.last();
    while (current != loop.first()) {
      int next_edge = -1;
      for (const int edge : at_vertex[current]) {
        if (!used[edge]) {
          next_edge = edge;
          break;
        }
      }
      if (next_edge < 0) {
        break;
      }
      used[next_edge] = true;
      current = (boundary_edges[next_edge][0] == current) ? boundary_edges[next_edge][1] :
                                                            boundary_edges[next_edge][0];
      loop.append(current);
    }
    if (loop.size() < 4 || loop.last() != loop.first()) {
      continue;
    }
    double2 loop_lo = result.vert[loop[0]], loop_hi = loop_lo;
    double twice_area = 0.0, perimeter = 0.0;
    const double2 loop_origin = result.vert[loop[0]];
    for (int i = 0; i < loop.size() - 1; i++) {
      const int vertex = loop[i];
      const double2 &point = result.vert[vertex];
      const double2 &next = result.vert[loop[i + 1]];
      const double2 a = point - loop_origin, b = next - loop_origin;
      twice_area += a.x * b.y - a.y * b.x;
      perimeter += math::distance(point, next);
      loop_lo.x = std::min(loop_lo.x, point.x);
      loop_lo.y = std::min(loop_lo.y, point.y);
      loop_hi.x = std::max(loop_hi.x, point.x);
      loop_hi.y = std::max(loop_hi.y, point.y);
    }
    /* Caps and walls can also leave long sliver loops. Reject only loops whose average width is
     * below the mesh precision; a fixed area threshold would also remove genuine small holes. */
    if (math::distance(loop_lo, loop_hi) <= input.epsilon ||
        std::fabs(twice_area) <= 2.0 * input.epsilon * perimeter)
    {
      continue;
    }
    Vector<float3> samples;
    for (int i = 0; i < loop.size() - 1; i++) {
      const double2 &flat = result.vert[loop[i]];
      float3 point(origin);
      madd_v3_v3fl(point, x_axis, float(flat.x));
      madd_v3_v3fl(point, y_axis, float(flat.y));
      samples.append(point);
    }
    Nurb *nu = bke::nurbs_fit::fit_curve(samples,
                                         true,
                                         {},
                                         bke::nurbs_fit::default_order,
                                         bke::nurbs_fit::tolerance_from_points(samples),
                                         bke::nurbs_fit::max_fit_rows,
                                         nullptr);
    if (nu == nullptr) {
      nu = bke::nurbs_fit::polyline_curve(samples, true);
    }
    if (nu != nullptr) {
      outlines.append(nu);
    }
  }
  if (outlines.is_empty()) {
    return fail(op, "Could not trace the projected boundary");
  }
  float loc[3] = {0.0f, 0.0f, 0.0f};
  Object *out = ed::object::add_type(C, OB_CURVES_LEGACY, "Project Outline", loc, nullptr, false, 0);
  zero_v3(out->loc);
  zero_v3(out->rot);
  out->scale[0] = out->scale[1] = out->scale[2] = 1.0f;
  Curve *cu = id_cast<Curve *>(out->data);
  cu->flag |= CU_3D;
  cu->resolu = 16;
  BKE_nurbList_free(&cu->nurb);
  for (Nurb *nu : outlines) {
    BLI_addtail(&cu->nurb, nu);
  }
  tag_object(C, out);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus project_curve_exec(bContext *C, wmOperator *op)
{
  CurveHold hold;
  collect_curves(C, hold);
  if (hold.owned.size() < 2) {
    return fail(op, "Select the curve to project, then the target curve");
  }
  float direction[3];
  RNA_float_get_array(op->ptr, "direction", direction);
  if (normalize_v3(direction) < 1.0e-8f) {
    direction[2] = 1.0f;
  }
  /* Dense exact samples of both curves. The projection lies on the target, so it is fitted as a
   * cubic unless the target is a polyline. */
  const Nurb *from = hold.owned[0];
  const Nurb *to = hold.owned[1];
  const bool cyclic = is_cyclic(from);
  Vector<float3> from_s, to_s;
  Vector<float> from_params, to_params;
  if (!dense_curve(from, dense_curve_count(from), false, from_s, from_params, nullptr) ||
      !dense_curve(to, dense_curve_count(to), true, to_s, to_params, nullptr))
  {
    return fail(op, "Could not sample the curves");
  }
  const int target_count = int(to_s.size());
  Vector<float3> xyz;
  for (int i = 0; i < from_s.size(); i++) {
    const float3 &origin = from_s[i];
    float best[3];
    float best_d = 1.0e30f;
    copy_v3_v3(best, origin);
    for (int j = 0; j < target_count - 1; j++) {
      float ab[3];
      const float3 &a = to_s[j];
      const float3 &b = to_s[j + 1];
      sub_v3_v3v3(ab, b, a);
      const float ab2 = dot_v3v3(ab, ab);
      if (ab2 < 1.0e-12f) {
        continue;
      }
      float ao[3];
      sub_v3_v3v3(ao, origin, a);
      const float denom = dot_v3v3(direction, direction) * ab2 - pow2f(dot_v3v3(direction, ab));
      float s = 0.0f;
      if (fabsf(denom) > 1.0e-12f) {
        s = (dot_v3v3(direction, direction) * dot_v3v3(ao, ab) - dot_v3v3(direction, ab) * dot_v3v3(ao, direction)) /
            denom;
      }
      s = clamp_f(s, 0.0f, 1.0f);
      float on_target[3], on_ray[3], diff[3];
      madd_v3_v3v3fl(on_target, a, ab, s);
      sub_v3_v3v3(diff, on_target, origin);
      const float ray = dot_v3v3(diff, direction);
      madd_v3_v3v3fl(on_ray, origin, direction, ray);
      const float distance = len_v3v3(on_ray, on_target);
      if (distance < best_d) {
        best_d = distance;
        copy_v3_v3(best, on_target);
      }
    }
    xyz.append(float3(best));
  }
  Nurb *nu = is_polyline(to) ? bke::nurbs_fit::polyline_curve(xyz, cyclic) :
                               fit_samples(xyz, cyclic, from_params);
  return publish_ok(C, op, nu, "Projected Curve", "Could not project the curve");
}

static void face_corners(const float c0[3], const float c1[3], const float c2[3], const float c3[3], Nurb *nu)
{
  set_cv(&nu->bp[0], c0, 1.0f);
  set_cv(&nu->bp[1], c1, 1.0f);
  set_cv(&nu->bp[2], c3, 1.0f);
  set_cv(&nu->bp[3], c2, 1.0f);
}

static Object *publish_box(bContext *C, const float c0[3], const float c1[3], const float c2[3], const float c3[3], const float height[3])
{
  float t0[3], t1[3], t2[3], t3[3];
  add_v3_v3v3(t0, c0, height);
  add_v3_v3v3(t1, c1, height);
  add_v3_v3v3(t2, c2, height);
  add_v3_v3v3(t3, c3, height);
  const float *corners[6][4] = {
      {c0, c1, c2, c3},
      {t0, t3, t2, t1},
      {c0, c3, t3, t0},
      {c1, t1, t2, c2},
      {c0, t0, t1, c1},
      {c3, c2, t2, t3},
  };
  Object *ob = nullptr;
  for (int face = 0; face < 6; face++) {
    Nurb *nu = ed_nurb_new_surface(2, 2, 2, 2, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
    if (nu == nullptr) {
      continue;
    }
    face_corners(corners[face][0], corners[face][1], corners[face][2], corners[face][3], nu);
    if (ob == nullptr) {
      ob = ed_nurb_new_surface_object_world(C, nu, "Box");
    }
    else {
      BLI_addtail(&id_cast<Curve *>(ob->data)->nurb, nu);
    }
  }
  if (ob != nullptr) {
    ed_sheet_note_new_object(C, ob);
    id_cast<Curve *>(ob->data)->sheet_kind = CU_SHEET_KIND_SOLID;
    tag_object(C, ob);
  }
  return ob;
}

static wmOperatorStatus box_corner_exec(bContext *C, wmOperator *op)
{
  float a[3], b[3], normal[3], x_axis[3], y_axis[3];
  read3(op, "corner_a", a);
  read3(op, "corner_b", b);
  read_normal(op, normal);
  axes_from_normal(normal, x_axis, y_axis, normal);
  float delta[3], c1[3], c3[3], height[3];
  sub_v3_v3v3(delta, b, a);
  copy_v3_v3(c1, a);
  madd_v3_v3fl(c1, x_axis, dot_v3v3(delta, x_axis));
  copy_v3_v3(c3, a);
  madd_v3_v3fl(c3, y_axis, dot_v3v3(delta, y_axis));
  copy_v3_v3(height, normal);
  mul_v3_fl(height, RNA_float_get(op->ptr, "height"));
  if (publish_box(C, a, c1, b, c3, height) == nullptr) {
    return fail(op, "Could not build the box");
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus box_center_exec(bContext *C, wmOperator *op)
{
  float center[3], corner[3], normal[3], x_axis[3], y_axis[3];
  read3(op, "center", center);
  read3(op, "corner", corner);
  read_normal(op, normal);
  axes_from_normal(normal, x_axis, y_axis, normal);
  float delta[3];
  sub_v3_v3v3(delta, corner, center);
  const float dx = dot_v3v3(delta, x_axis);
  const float dy = dot_v3v3(delta, y_axis);
  float p0[3], p1[3], p2[3], p3[3], height[3];
  copy_v3_v3(p0, center);
  madd_v3_v3fl(p0, x_axis, -dx);
  madd_v3_v3fl(p0, y_axis, -dy);
  copy_v3_v3(p1, center);
  madd_v3_v3fl(p1, x_axis, dx);
  madd_v3_v3fl(p1, y_axis, -dy);
  copy_v3_v3(p2, center);
  madd_v3_v3fl(p2, x_axis, dx);
  madd_v3_v3fl(p2, y_axis, dy);
  copy_v3_v3(p3, center);
  madd_v3_v3fl(p3, x_axis, -dx);
  madd_v3_v3fl(p3, y_axis, dy);
  copy_v3_v3(height, normal);
  mul_v3_fl(height, RNA_float_get(op->ptr, "height"));
  if (publish_box(C, p0, p1, p2, p3, height) == nullptr) {
    return fail(op, "Could not build the box");
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus box_three_point_exec(bContext *C, wmOperator *op)
{
  float p0[3], p1[3], p2[3], p3[3], normal[3], height[3];
  read3(op, "origin", p0);
  read3(op, "width_point", p1);
  read3(op, "depth_point", p2);
  float u[3], v[3];
  sub_v3_v3v3(u, p1, p0);
  sub_v3_v3v3(v, p2, p0);
  cross_v3_v3v3(normal, u, v);
  if (normalize_v3(normal) < 1.0e-8f) {
    return fail(op, "The three points are colinear");
  }
  add_v3_v3v3(p3, p1, v);
  copy_v3_v3(height, normal);
  mul_v3_fl(height, RNA_float_get(op->ptr, "height"));
  if (publish_box(C, p0, p1, p3, p2, height) == nullptr) {
    return fail(op, "Could not build the box");
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus pipe_exec(bContext *C, wmOperator *op)
{
  if (ed_surface_object_mode(C)) {
    Vector<EdSurfPick> curves, surfaces;
    ed_surface_collect(C, curves, surfaces);
    if (curves.is_empty()) {
      return fail(op, "Select a rail curve");
    }
    curves.resize(1);
    EdCurveHistParams p = {};
    p.radius = RNA_float_get(op->ptr, "radius");
    p.keep_original = 1;
    return ed_surface_construct(C, op, CU_HIST_PIPE, curves, p, "Pipe") ?
               OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  CurveHold hold;
  collect_curves(C, hold);
  if (hold.owned.is_empty()) {
    return fail(op, "Select a rail curve");
  }
  const char *why = nullptr;
  Nurb *nu = surface_network::build_pipe(hold.owned[0], RNA_float_get(op->ptr, "radius"), &why);
  if (nu == nullptr) {
    return fail(op, why);
  }
  Nurb *extra = nu->next;
  nu->next = nullptr;
  Object *ob = ed_nurb_new_surface_object_world(C, nu, "Pipe");
  while (extra != nullptr) {
    Nurb *next = extra->next;
    extra->next = extra->prev = nullptr;
    BLI_addtail(&id_cast<Curve *>(ob->data)->nurb, extra);
    extra = next;
  }
  ed_sheet_note_new_object(C, ob);
  id_cast<Curve *>(ob->data)->sheet_kind = CU_SHEET_KIND_SOLID;
  tag_object(C, ob);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus surface_from_curves(bContext *C, wmOperator *op, int mode, const char *name)
{
  if (ed_surface_object_mode(C)) {
    Vector<EdSurfPick> curves, surfaces;
    ed_surface_collect(C, curves, surfaces);
    EdCurveHistParams p = {};
    p.points_u = RNA_int_get(op->ptr, "points");
    p.keep_original = 1;
    return ed_surface_construct(C, op, mode == 0 ? CU_HIST_SQUARE : CU_HIST_CONSTRAINED,
                                 curves, p, name) ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  CurveHold hold;
  collect_curves(C, hold);
  const char *err = "Could not build the surface";
  bke::nurbs_fit::FitStats stats_u, stats_v;
  Nurb *nu = surface_network::build_coons(
      hold.owned, RNA_int_get(op->ptr, "points"), mode != 0, mode == 2, &stats_u, &stats_v, &err);
  if (nu == nullptr) {
    return fail(op, err);
  }
  Object *made = ed_nurb_new_surface_object_world(C, nu, name);
  nu->resolu = fitted_resolution(stats_u, nu->resolu);
  nu->resolv = fitted_resolution(stats_v, nu->resolv);
  if (made != nullptr) {
    ed_sheet_note_new_object(C, made);
    ed_sheet_set_boundary_continuity(made, mode == 0 ? 0 : (mode == 1 ? 1 : 2));
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus square_exec(bContext *C, wmOperator *op)
{
  return surface_from_curves(C, op, 0, "Square");
}

static wmOperatorStatus constrained_exec(bContext *C, wmOperator *op)
{
  return surface_from_curves(C, op, 2, "Constrained Surface");
}

static wmOperatorStatus draft_face_exec(bContext *C, wmOperator *op)
{
  const char *err = nullptr;
  Object *ob = nullptr;
  Nurb *nu = nullptr;
  if (!ed_surface_active(C, &ob, &nu, &err)) {
    return fail(op, err);
  }
  nu = ed_sheet_edit_carrier(ob, nu);
  float pull[3];
  RNA_float_get_array(op->ptr, "pull", pull);
  if (normalize_v3(pull) < 1.0e-8f) {
    pull[2] = 1.0f;
  }
  const float angle = RNA_float_get(op->ptr, "angle");
  float center[3] = {0.0f, 0.0f, 0.0f};
  const int count = nu->pntsu * nu->pntsv;
  for (int i = 0; i < count; i++) {
    add_v3_v3(center, nu->bp[i].vec);
  }
  mul_v3_fl(center, 1.0f / float(count));
  float min_h = 1.0e30f;
  for (int i = 0; i < count; i++) {
    float delta[3];
    sub_v3_v3v3(delta, nu->bp[i].vec, center);
    min_h = min_ff(min_h, dot_v3v3(delta, pull));
  }
  for (int i = 0; i < count; i++) {
    float delta[3], radial[3];
    sub_v3_v3v3(delta, nu->bp[i].vec, center);
    const float height = dot_v3v3(delta, pull) - min_h;
    copy_v3_v3(radial, delta);
    madd_v3_v3fl(radial, pull, -dot_v3v3(delta, pull));
    if (normalize_v3(radial) < 1.0e-8f) {
      continue;
    }
    madd_v3_v3fl(nu->bp[i].vec, radial, -tanf(angle) * height);
  }
  ed_sheet_note_new_object(C, ob);
  tag_object(C, ob);
  return OPERATOR_FINISHED;
}

static void side_uv(const Nurb *nu, int side, int index, int *u, int *v)
{
  switch (side) {
    case CU_SHEET_SIDE_V0:
      *u = index;
      *v = 0;
      break;
    case CU_SHEET_SIDE_U1:
      *u = nu->pntsu - 1;
      *v = index;
      break;
    case CU_SHEET_SIDE_V1:
      *u = nu->pntsu - 1 - index;
      *v = nu->pntsv - 1;
      break;
    default:
      *u = 0;
      *v = nu->pntsv - 1 - index;
      break;
  }
}

static wmOperatorStatus thicken_face_exec(bContext *C, wmOperator *op)
{
  const char *err = nullptr;
  Object *ob = nullptr;
  Nurb *nu = nullptr;
  if (!ed_surface_active(C, &ob, &nu, &err)) {
    return fail(op, err);
  }
  nu = ed_sheet_edit_carrier(ob, nu);
  const float thickness = RNA_float_get(op->ptr, "thickness");
  Nurb *offset = BKE_nurb_duplicate(nu);
  if (offset == nullptr) {
    return fail(op, "Could not copy the face");
  }
  for (int v = 0; v < offset->pntsv; v++) {
    for (int u = 0; u < offset->pntsu; u++) {
      float c[3], cu[3], cv[3], du[3], dv[3], normal[3];
      const int u1 = min_ii(u + 1, offset->pntsu - 1);
      const int v1 = min_ii(v + 1, offset->pntsv - 1);
      const int u0 = max_ii(u - 1, 0);
      const int v0 = max_ii(v - 1, 0);
      copy_v3_v3(c, offset->bp[v * offset->pntsu + u].vec);
      copy_v3_v3(cu, offset->bp[v * offset->pntsu + (u1 == u ? u0 : u1)].vec);
      copy_v3_v3(cv, offset->bp[(v1 == v ? v0 : v1) * offset->pntsu + u].vec);
      sub_v3_v3v3(du, cu, c);
      sub_v3_v3v3(dv, cv, c);
      cross_v3_v3v3(normal, du, dv);
      if (normalize_v3(normal) < 1.0e-8f) {
        continue;
      }
      madd_v3_v3fl(offset->bp[v * offset->pntsu + u].vec, normal, thickness);
    }
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  BLI_addtail(&cu->nurb, offset);
  for (int side = 0; side < 4; side++) {
    const bool along_u = (side == CU_SHEET_SIDE_V0 || side == CU_SHEET_SIDE_V1);
    const int count = along_u ? nu->pntsu : nu->pntsv;
    /* Across the thickness the wall is ruled. Along the side it takes the face's order and
     * knots, so it shares the face edge exactly instead of the control polygon. Sides V1 and U0
     * run backwards: reversed knots, and a cyclic side reverses about its first point. */
    const bool reversed = (side == CU_SHEET_SIDE_V1 || side == CU_SHEET_SIDE_U0);
    const short order = along_u ? nu->orderu : nu->orderv;
    const int flag = along_u ? int(nu->flagu) : int(nu->flagv);
    const float *knots = along_u ? nu->knotsu : nu->knotsv;
    const bool cyclic = (flag & CU_NURB_CYCLIC) != 0;
    const bool custom = (flag & CU_NURB_CUSTOM) != 0 && knots != nullptr;
    const bool exact = !(cyclic && reversed &&
                         (custom || ((flag & CU_NURB_BEZIER) != 0 && !(order == 3 && count == 8))));
    Nurb *wall = exact ? ed_nurb_new_surface(count, 2, order, 2, short(flag & ~CU_NURB_CUSTOM), CU_NURB_ENDPOINT) :
                         nullptr;
    if (wall != nullptr && custom) {
      const int knot_count = KNOTSU(wall);
      for (int i = 0; i < knot_count; i++) {
        wall->knotsu[i] = reversed ? knots[0] + knots[knot_count - 1] - knots[knot_count - 1 - i] : knots[i];
      }
      wall->flagu = eNurbKnotFlag(int(wall->flagu) | int(CU_NURB_CUSTOM));
    }
    if (wall == nullptr) {
      wall = ed_nurb_new_surface(count, 2, 2, 2, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
    }
    if (wall == nullptr) {
      continue;
    }
    const bool rotate = cyclic && reversed && wall->orderu > 2;
    for (int i = 0; i < count; i++) {
      int u, v;
      side_uv(nu, side, rotate ? count - 1 - (count - i) % count : i, &u, &v);
      wall->bp[i] = nu->bp[v * nu->pntsu + u];
      wall->bp[count + i] = offset->bp[v * nu->pntsu + u];
    }
    BLI_addtail(&cu->nurb, wall);
  }
  ed_sheet_note_new_object(C, ob);
  cu->sheet_kind = CU_SHEET_KIND_SOLID;
  tag_object(C, ob);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus delete_face_exec(bContext *C, wmOperator *op)
{
  const char *err = "Select a surface";
  Object *ob = nullptr;
  Nurb *ignored = nullptr;
  if (!ed_surface_active(C, &ob, &ignored, &err) || ob == nullptr || ob->type != OB_SURF) {
    return fail(op, err);
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const int which = RNA_int_get(op->ptr, "face_index");
  int seen = 0;
  Nurb *remove = nullptr;
  for (Nurb &nu : cu->nurb) {
    if (nu.pntsv < 2) {
      continue;
    }
    seen++;
    if (which <= 0 || seen == which) {
      remove = &nu;
      if (which > 0) {
        break;
      }
    }
  }
  if (remove == nullptr) {
    return fail(op, "The object has no face");
  }
  int remove_index = 0;
  for (Nurb &nu : cu->nurb) {
    if (&nu == remove) {
      break;
    }
    remove_index++;
  }
  ed_sheet_drop_nurb(ob, remove_index);
  if (BLI_listbase_is_empty(&cu->nurb)) {
    ed::object::base_free_and_unlink(CTX_data_main(C), CTX_data_scene(C), ob);
    return OPERATOR_FINISHED;
  }
  ed_sheet_note_new_object(C, ob);
  tag_object(C, ob);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus remove_fillets_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  const float max_width = RNA_float_get(op->ptr, "max_width");
  Vector<Object *> selected;
  Vector<PointerRNA> ptrs;
  CTX_data_selected_objects(C, &ptrs);
  for (const PointerRNA &ptr : ptrs) {
    Object *ob = static_cast<Object *>(ptr.data);
    if (ob != nullptr) {
      selected.append(ob);
    }
  }
  int removed = 0;
  for (Object *ob : selected) {
    const char *name = ob->id.name + 2;
    if (BLI_strcasestr(name, "Fillet") != nullptr || BLI_strcasestr(name, "Chamfer") != nullptr) {
      ed::object::base_free_and_unlink(bmain, scene, ob);
      removed++;
    }
  }
  Object *active = CTX_data_active_object(C);
  if (active != nullptr && active->type == OB_SURF && active->data != nullptr) {
    Curve *cu = id_cast<Curve *>(active->data);
    for (Nurb &nu : cu->nurb) {
      while (NurbTrim *trim = static_cast<NurbTrim *>(BLI_pophead(&nu.trims))) {
        BKE_nurbTrim_free(trim);
      }
    }
    Vector<Nurb *> narrow;
    for (Nurb &nu : cu->nurb) {
      if (nu.pntsv < 2 || nu.bp == nullptr) {
        continue;
      }
      float min_c[3], max_c[3];
      INIT_MINMAX(min_c, max_c);
      for (int i = 0; i < nu.pntsu * nu.pntsv; i++) {
        minmax_v3v3_v3(min_c, max_c, nu.bp[i].vec);
      }
      float size[3];
      sub_v3_v3v3(size, max_c, min_c);
      const float width = min_ff(size[0], min_ff(size[1], size[2]));
      if (width < max_width && BLI_listbase_count(&cu->nurb) > 1) {
        narrow.append(&nu);
      }
    }
    Vector<int> drop;
    int index = 0;
    for (Nurb &nu : cu->nurb) {
      for (Nurb *narrow_nu : narrow) {
        if (narrow_nu == &nu) {
          drop.append(index);
        }
      }
      index++;
    }
    /* High indices first: each drop shifts the ones above it, and rewrites the sheet indices. */
    for (int i = int(drop.size()) - 1; i >= 0; i--) {
      ed_sheet_drop_nurb(active, drop[i]);
      removed++;
    }
    if (!BLI_listbase_is_empty(&cu->nurb)) {
      ed_sheet_note_new_object(C, active);
      tag_object(C, active);
    }
  }
  BKE_reportf(op->reports, RPT_INFO, "Removed %d fillet piece%s", removed, removed == 1 ? "" : "s");
  return OPERATOR_FINISHED;
}

static wmOperatorStatus unjoin_faces_exec(bContext *C, wmOperator *op)
{
  const char *err = nullptr;
  Object *ob = nullptr;
  Nurb *ignored = nullptr;
  if (!ed_surface_active(C, &ob, &ignored, &err)) {
    return fail(op, err);
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  /* Selected faces leave together as one sheet; without a face selection
   * every surface after the first leaves on its own, as before. */
  const int moved = ed_sheet_unjoin_selected_faces(C, ob, &err);
  if (moved < 0) {
    return fail(op, err);
  }
  if (moved > 0) {
    BKE_reportf(op->reports, RPT_INFO, "Unjoined %d face%s into a new sheet", moved, moved == 1 ? "" : "s");
    return OPERATOR_FINISHED;
  }
  if (RNA_boolean_get(op->ptr, "selected_only")) {
    return fail(op, "Select sheet faces to unjoin (Alt+3, then click)");
  }
  Vector<Nurb *> faces;
  for (Nurb &nu : cu->nurb) {
    if (nu.pntsv >= 2 && nu.bp != nullptr) {
      faces.append(&nu);
    }
  }
  if (faces.size() < 2) {
    return fail(op, "The sheet needs at least two faces");
  }
  const float4x4 to_world = ob->object_to_world();
  Vector<int> drop;
  int index = 0;
  for (Nurb &nu : cu->nurb) {
    for (int i = 1; i < faces.size(); i++) {
      if (faces[i] == &nu) {
        drop.append(index);
      }
    }
    index++;
  }
  int made = 0;
  for (int i = int(drop.size()) - 1; i >= 0; i--) {
    Nurb *src = static_cast<Nurb *>(BLI_findlink(&cu->nurb, drop[i]));
    Nurb *copy = (src != nullptr) ? BKE_nurb_duplicate(src) : nullptr;
    if (copy == nullptr) {
      continue;
    }
    for (int p = 0; p < copy->pntsu * copy->pntsv; p++) {
      mul_m4_v3(to_world.ptr(), copy->bp[p].vec);
    }
    ed_nurb_new_surface_object_world(C, copy, "Unjoined Face");
    ed_sheet_drop_nurb(ob, drop[i]);
    made++;
  }
  ed_sheet_note_new_object(C, ob);
  tag_object(C, ob);
  BKE_reportf(op->reports, RPT_INFO, "Unjoined %d face%s", made, made == 1 ? "" : "s");
  return OPERATOR_FINISHED;
}

static wmOperatorStatus isoparam_exec(bContext *C, wmOperator *op)
{
  const char *err = nullptr;
  Object *ob = nullptr;
  Nurb *nu = nullptr;
  if (!ed_surface_active(C, &ob, &nu, &err)) {
    return fail(op, err);
  }
  Nurb *world = BKE_nurb_duplicate(nu);
  if (world == nullptr) {
    return fail(op, "Could not read the surface");
  }
  ed_surface_nurb_to_world(world, ob);
  float umin, umax, vmin, vmax;
  BKE_nurbs_domain(world, &umin, &umax, &vmin, &vmax);
  const bool along_u = RNA_enum_get(op->ptr, "direction") == 0;
  const float t = RNA_float_get(op->ptr, "parameter");
  const int count = 48;
  float(*xyz)[3] = alloc_xyz(count);
  for (int i = 0; i < count; i++) {
    const float s = float(i) / float(count - 1);
    const float u = along_u ? (umin + s * (umax - umin)) : (umin + t * (umax - umin));
    const float v = along_u ? (vmin + t * (vmax - vmin)) : (vmin + s * (vmax - vmin));
    float du[3], dv[3], duu[3], duv[3], dvv[3];
    BKE_nurb_eval_surface(world, u, v, xyz[i], du, dv, duu, duv, dvv);
  }
  BKE_nurb_free(world);
  Nurb *curve = make_polyline(xyz, count, false);
  MEM_freeN(xyz);
  return publish_ok(C, op, curve, "Isoparam", "Could not build the isoparameter curve");
}

/** Parameter breaks of one open NURBS direction, normalized to [0, 1]. */
static Vector<double> unwrap_face_breaks(const Nurb &nu, const int axis)
{
  const float *knots = axis == 0 ? nu.knotsu : nu.knotsv;
  const int point_count = axis == 0 ? nu.pntsu : nu.pntsv;
  const int order = axis == 0 ? nu.orderu : nu.orderv;
  float umin, umax, vmin, vmax;
  BKE_nurbs_domain(const_cast<Nurb *>(&nu), &umin, &umax, &vmin, &vmax);
  const double lo = axis == 0 ? umin : vmin;
  const double hi = axis == 0 ? umax : vmax;
  Vector<double> breaks = {0.0, 1.0};
  if (knots == nullptr || !(hi > lo)) {
    return {};
  }
  for (int i = 0; i < point_count + order; i++) {
    const double t = (double(knots[i]) - lo) / (hi - lo);
    if (t > 1.0e-10 && t < 1.0 - 1.0e-10) {
      breaks.append(t);
    }
  }
  std::sort(breaks.begin(), breaks.end());
  Vector<double> unique;
  for (const double value : breaks) {
    if (unique.is_empty() || std::abs(unique.last() - value) >= 1.0e-10) {
      unique.append(value);
    }
  }
  return unique;
}

static double3 unwrap_face_world_direction(const float4x4 &matrix, const double3 &v)
{
  return double3(double(matrix[0][0]) * v.x + double(matrix[1][0]) * v.y +
                     double(matrix[2][0]) * v.z,
                 double(matrix[0][1]) * v.x + double(matrix[1][1]) * v.y +
                     double(matrix[2][1]) * v.z,
                 double(matrix[0][2]) * v.x + double(matrix[1][2]) * v.y +
                     double(matrix[2][2]) * v.z);
}

/** Average world-space parameter speeds over the normalized support domain. */
static bool unwrap_face_average_speeds(const Nurb &nu,
                                       const float4x4 &to_world,
                                       double &r_u,
                                       double &r_v)
{
  static constexpr double x[5] = {-0.9061798459386640,
                                  -0.5384693101056831,
                                  0.0,
                                  0.5384693101056831,
                                  0.9061798459386640};
  static constexpr double w[5] = {0.2369268850561891,
                                  0.4786286704993665,
                                  0.5688888888888889,
                                  0.4786286704993665,
                                  0.2369268850561891};
  const Vector<double> u_breaks = unwrap_face_breaks(nu, 0);
  const Vector<double> v_breaks = unwrap_face_breaks(nu, 1);
  if (u_breaks.size() < 2 || v_breaks.size() < 2) {
    return false;
  }
  float umin_f, umax_f, vmin_f, vmax_f;
  BKE_nurbs_domain(const_cast<Nurb *>(&nu), &umin_f, &umax_f, &vmin_f, &vmax_f);
  const double umin = umin_f, umax = umax_f;
  const double vmin = vmin_f, vmax = vmax_f;
  const double ku = umax - umin, kv = vmax - vmin;
  r_u = r_v = 0.0;
  for (int j = 0; j + 1 < v_breaks.size(); j++) {
    const double v0 = v_breaks[j], vh = 0.5 * (v_breaks[j + 1] - v0);
    const double vm = v0 + vh;
    for (int i = 0; i + 1 < u_breaks.size(); i++) {
      const double u0 = u_breaks[i], uh = 0.5 * (u_breaks[i + 1] - u0);
      const double um = u0 + uh;
      for (int qv = 0; qv < 5; qv++) {
        const double v = vm + vh * x[qv];
        for (int qu = 0; qu < 5; qu++) {
          const double u = um + uh * x[qu];
          bke::nurbs_deriv::Deriv3<double> jet;
          if (!bke::nurbs_deriv::eval_surface<double>(
                  &nu, umin + ku * u, vmin + kv * v, jet))
          {
            return false;
          }
          const double3 du = unwrap_face_world_direction(to_world, jet.du * ku);
          const double3 dv = unwrap_face_world_direction(to_world, jet.dv * kv);
          const double weight = uh * vh * w[qu] * w[qv];
          r_u += weight * math::length(du);
          r_v += weight * math::length(dv);
        }
      }
    }
  }
  return std::isfinite(r_u) && std::isfinite(r_v) && r_u > 1.0e-12 && r_v > 1.0e-12;
}

/** Greville abscissae reproduce the identity map in a non-rational spline space. */
static bool unwrap_face_set_greville_axis(Nurb *nu,
                                          const int axis,
                                          const double scale)
{
  const float *knots = axis == 0 ? nu->knotsu : nu->knotsv;
  const int count = axis == 0 ? nu->pntsu : nu->pntsv;
  const int order = axis == 0 ? nu->orderu : nu->orderv;
  float umin_f, umax_f, vmin_f, vmax_f;
  BKE_nurbs_domain(nu, &umin_f, &umax_f, &vmin_f, &vmax_f);
  const double lo = axis == 0 ? umin_f : vmin_f;
  const double hi = axis == 0 ? umax_f : vmax_f;
  if (knots == nullptr || order < 2 || !(hi > lo)) {
    return false;
  }
  const int degree = order - 1;
  for (int i = 0; i < count; i++) {
    double greville = 0.0;
    for (int j = 1; j <= degree; j++) {
      greville += knots[i + j];
    }
    greville = (greville / degree - lo) / (hi - lo);
    const double coordinate = (greville - 0.5) * scale;
    for (int cross = 0; cross < (axis == 0 ? nu->pntsv : nu->pntsu); cross++) {
      BPoint *bp = axis == 0 ? &nu->bp[cross * nu->pntsu + i] : &nu->bp[i * nu->pntsu + cross];
      bp->vec[axis] = float(coordinate);
      bp->vec[2] = 0.0f;
      bp->vec[3] = 1.0f;
      bp->f1 = 0;
    }
  }
  return true;
}

static wmOperatorStatus unwrap_face_exec(bContext *C, wmOperator *op)
{
  const char *err = nullptr;
  Object *ob = nullptr;
  Nurb *source_nu = nullptr;
  Curve *extracted = nullptr;
  int face_id = 0;

  Object *active = CTX_data_active_object(C);
  if (active != nullptr && active->type == OB_SURF && active->data != nullptr) {
    Curve *cu = id_cast<Curve *>(active->data);
    for (const CurveSheetFace &face : cu->sheet_faces) {
      if ((face.flag & CU_SHEET_FACE_SELECT) == 0) {
        continue;
      }
      if (face_id != 0) {
        return fail(op, "Select exactly one sheet face to unwrap");
      }
      face_id = face.face_id;
    }
    if (!BLI_listbase_is_empty(&cu->sheet_faces)) {
      if (face_id == 0) {
        return fail(op, "Select one sheet face to unwrap");
      }
      std::string error;
      extracted = sheet_query::extract_faces(*cu, Span<int>(&face_id, 1), error);
      if (extracted == nullptr) {
        return fail(op, error.empty() ? "Could not copy the selected face" : error.c_str());
      }
      for (const CurveSheetFace &face : extracted->sheet_faces) {
        if (face.face_id == face_id) {
          source_nu = static_cast<Nurb *>(BLI_findlink(&extracted->nurb, face.nu_index));
          break;
        }
      }
      ob = active;
      if (source_nu == nullptr) {
        BKE_id_free(nullptr, &extracted->id);
        return fail(op, "The selected face has no surface");
      }
    }
  }
  if (source_nu == nullptr && !ed_surface_active(C, &ob, &source_nu, &err)) {
    return fail(op, err);
  }
  if (source_nu == nullptr || source_nu->type != CU_NURBS || source_nu->bp == nullptr ||
      source_nu->pntsu < 2 || source_nu->pntsv < 2 || source_nu->knotsu == nullptr ||
      source_nu->knotsv == nullptr || source_nu->orderu < 2 || source_nu->orderv < 2)
  {
    if (extracted != nullptr) {
      BKE_id_free(nullptr, &extracted->id);
    }
    return fail(op, "Unwrap needs one valid NURBS face");
  }
  if ((source_nu->flagu & CU_NURB_CYCLIC) != 0 || (source_nu->flagv & CU_NURB_CYCLIC) != 0) {
    if (extracted != nullptr) {
      BKE_id_free(nullptr, &extracted->id);
    }
    return fail(op, "Split periodic or closed faces before unwrapping them");
  }

  double avg_u = 0.0, avg_v = 0.0;
  if (!unwrap_face_average_speeds(*source_nu, ob->object_to_world(), avg_u, avg_v)) {
    if (extracted != nullptr) {
      BKE_id_free(nullptr, &extracted->id);
    }
    return fail(op, "Could not measure the face parameter speeds");
  }
  Nurb *flat = BKE_nurb_duplicate(source_nu);
  if (extracted != nullptr) {
    BKE_id_free(nullptr, &extracted->id);
  }
  if (flat == nullptr) {
    return fail(op, "Could not copy the face");
  }
  /* The original knots and trim UVs stay in place. The Greville net evaluates to a linear map
   * of normalized UV, centered at the world origin and scaled by the two average speeds. */
  if (!unwrap_face_set_greville_axis(flat, 0, avg_u) ||
      !unwrap_face_set_greville_axis(flat, 1, avg_v))
  {
    BKE_nurb_free(flat);
    return fail(op, "Could not construct the parameter plane");
  }
  ed_nurb_new_surface_object_world(C, flat, "Unwrapped Face");
  BKE_reportf(op->reports,
              RPT_INFO,
              "Unwrapped the face parameter domain (mean speeds %.6g by %.6g)",
              avg_u,
              avg_v);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus find_boundary_exec(bContext *C, wmOperator *op)
{
  const char *err = nullptr;
  Object *ob = nullptr;
  Nurb *ignored = nullptr;
  if (!ed_surface_active(C, &ob, &ignored, &err)) {
    return fail(op, err);
  }
  /* Selects them; Shift+D then copies them as exact curves. */
  const int found = ed_sheet_select_open_edges(C, ob);
  if (found == 0) {
    return fail(op, "This body has no open boundary");
  }
  tag_object(C, ob);
  BKE_reportf(op->reports, RPT_INFO, "Selected %d open edge%s", found, found == 1 ? "" : "s");
  return OPERATOR_FINISHED;
}

static wmOperatorStatus complete_edge_exec(bContext *C, wmOperator *op)
{
  const char *err = nullptr;
  Object *ob = nullptr;
  Nurb *ignored = nullptr;
  if (!ed_surface_active(C, &ob, &ignored, &err)) {
    return fail(op, err);
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (BLI_listbase_is_empty(&cu->sheet_edges)) {
    ed_sheet_note_new_object(C, ob);
  }
  CurveSheetEdge *edge = nullptr;
  for (CurveSheetEdge &candidate : cu->sheet_edges) {
    if (candidate.partner_edge_id == 0 && candidate.side >= 0) {
      edge = &candidate;
      break;
    }
  }
  if (edge == nullptr) {
    return fail(op, "This body has no open edge to complete");
  }
  Nurb *nu = nullptr;
  int index = 0;
  for (Nurb &candidate : cu->nurb) {
    if (index == edge->nu_index) {
      nu = &candidate;
      break;
    }
    index++;
  }
  if (nu == nullptr || nu->bp == nullptr) {
    return fail(op, "The boundary face is missing");
  }
  const float distance = RNA_float_get(op->ptr, "distance");
  const int count = (edge->side == CU_SHEET_SIDE_V0 || edge->side == CU_SHEET_SIDE_V1) ? nu->pntsu : nu->pntsv;
  for (int i = 0; i < count; i++) {
    int u, v;
    side_uv(nu, edge->side, i, &u, &v);
    int iu = u;
    int iv = v;
    if (edge->side == CU_SHEET_SIDE_V0) {
      iv = min_ii(v + 1, nu->pntsv - 1);
    }
    else if (edge->side == CU_SHEET_SIDE_V1) {
      iv = max_ii(v - 1, 0);
    }
    else if (edge->side == CU_SHEET_SIDE_U1) {
      iu = max_ii(u - 1, 0);
    }
    else {
      iu = min_ii(u + 1, nu->pntsu - 1);
    }
    float dir[3];
    sub_v3_v3v3(dir, nu->bp[v * nu->pntsu + u].vec, nu->bp[iv * nu->pntsu + iu].vec);
    if (normalize_v3(dir) < 1.0e-8f) {
      continue;
    }
    madd_v3_v3fl(nu->bp[v * nu->pntsu + u].vec, dir, distance);
  }
  ed_sheet_note_new_object(C, ob);
  tag_object(C, ob);
  return OPERATOR_FINISHED;
}

static bool frame_matrix(const float a[3], const float b[3], const float c[3], float mat[4][4])
{
  float x_axis[3], y_axis[3], z_axis[3], ac[3];
  sub_v3_v3v3(x_axis, b, a);
  if (normalize_v3(x_axis) < 1.0e-8f) {
    return false;
  }
  sub_v3_v3v3(ac, c, a);
  cross_v3_v3v3(z_axis, x_axis, ac);
  if (normalize_v3(z_axis) < 1.0e-8f) {
    return false;
  }
  cross_v3_v3v3(y_axis, z_axis, x_axis);
  normalize_v3(y_axis);
  unit_m4(mat);
  copy_v3_v3(mat[0], x_axis);
  copy_v3_v3(mat[1], y_axis);
  copy_v3_v3(mat[2], z_axis);
  copy_v3_v3(mat[3], a);
  return true;
}

static bool place_object(Object *ob, const float from_a[3], const float from_b[3], const float from_c[3], const float to_a[3], const float to_b[3], const float to_c[3])
{
  float src[4][4], dst[4][4], inv[4][4], xform[4][4], world[4][4];
  if (!frame_matrix(from_a, from_b, from_c, src) || !frame_matrix(to_a, to_b, to_c, dst)) {
    return false;
  }
  if (!invert_m4_m4(inv, src)) {
    return false;
  }
  mul_m4_m4m4(xform, dst, inv);
  BKE_object_to_mat4(ob, world);
  mul_m4_m4m4(world, xform, world);
  BKE_object_apply_mat4(ob, world, false, false);
  return true;
}

static Object *duplicate_object(bContext *C, Object *src)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  Object *copy = BKE_object_duplicate(bmain, src, USER_DUP_OBDATA, 0);
  BKE_collection_object_add_from(bmain, scene, src, copy);
  DEG_id_tag_update(&copy->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
  DEG_relations_tag_update(bmain);
  return copy;
}

static Object *find_object(Main *bmain, const char *name)
{
  for (Object &ob : bmain->objects) {
    if (STREQ(ob.id.name + 2, name)) {
      return &ob;
    }
  }
  return nullptr;
}

static wmOperatorStatus copy_with_placement_exec(bContext *C, wmOperator *op)
{
  float from_a[3], from_b[3], from_c[3], to_a[3], to_b[3], to_c[3];
  read3(op, "from_a", from_a);
  read3(op, "from_b", from_b);
  read3(op, "from_c", from_c);
  read3(op, "to_a", to_a);
  read3(op, "to_b", to_b);
  read3(op, "to_c", to_c);
  Vector<PointerRNA> ptrs;
  CTX_data_selected_objects(C, &ptrs);
  if (ptrs.is_empty()) {
    return fail(op, "Select an object to copy");
  }
  g_place_clip.count = 0;
  copy_v3_v3(g_place_clip.from_a, from_a);
  copy_v3_v3(g_place_clip.from_b, from_b);
  copy_v3_v3(g_place_clip.from_c, from_c);
  int made = 0;
  for (const PointerRNA &ptr : ptrs) {
    Object *ob = static_cast<Object *>(ptr.data);
    if (ob == nullptr || g_place_clip.count >= 32) {
      continue;
    }
    SNPRINTF(g_place_clip.names[g_place_clip.count], "%s", ob->id.name + 2);
    g_place_clip.count++;
    Object *copy = duplicate_object(C, ob);
    if (!place_object(copy, from_a, from_b, from_c, to_a, to_b, to_c)) {
      return fail(op, "The placement frames need three non-colinear points");
    }
    made++;
  }
  g_place_clip.valid = g_place_clip.count > 0;
  BKE_reportf(op->reports, RPT_INFO, "Placed %d cop%s", made, made == 1 ? "y" : "ies");
  return OPERATOR_FINISHED;
}

static wmOperatorStatus paste_with_placement_exec(bContext *C, wmOperator *op)
{
  if (!g_place_clip.valid || g_place_clip.count == 0) {
    return fail(op, "Copy with Placement first");
  }
  float to_a[3], to_b[3], to_c[3];
  read3(op, "to_a", to_a);
  read3(op, "to_b", to_b);
  read3(op, "to_c", to_c);
  Main *bmain = CTX_data_main(C);
  int made = 0;
  for (int i = 0; i < g_place_clip.count; i++) {
    Object *src = find_object(bmain, g_place_clip.names[i]);
    if (src == nullptr) {
      continue;
    }
    Object *copy = duplicate_object(C, src);
    if (!place_object(copy, g_place_clip.from_a, g_place_clip.from_b, g_place_clip.from_c, to_a, to_b, to_c)) {
      return fail(op, "The placement frame is degenerate");
    }
    made++;
  }
  if (made == 0) {
    return fail(op, "The copied objects are no longer in the file");
  }
  BKE_reportf(op->reports, RPT_INFO, "Pasted %d object%s", made, made == 1 ? "" : "s");
  return OPERATOR_FINISHED;
}

static wmOperatorStatus place_exec(bContext *C, wmOperator *op)
{
  Object *ob = CTX_data_active_object(C);
  if (ob == nullptr) {
    return fail(op, "Select an object");
  }
  float point[3];
  read3(op, "point", point);
  Object *copy = duplicate_object(C, ob);
  copy_v3_v3(copy->loc, point);
  DEG_id_tag_update(&copy->id, ID_RECALC_TRANSFORM);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, copy);
  return OPERATOR_FINISHED;
}

static void set_font_body(Curve *cu, const char *body)
{
  size_t len_bytes = 0;
  const size_t len_chars = BLI_strlen_utf8_ex(body, &len_bytes);
  cu->len_char32 = int(len_chars);
  cu->len = int(len_bytes);
  cu->pos = int(len_chars);
  if (cu->str != nullptr) {
    MEM_delete(cu->str);
  }
  if (cu->strinfo != nullptr) {
    MEM_delete(cu->strinfo);
  }
  cu->str = MEM_new_array_uninitialized<char>(len_bytes + 1, "dimension str");
  memcpy(cu->str, body, len_bytes + 1);
  cu->strinfo = MEM_new_array<CharInfo>(len_chars + 4, "dimension strinfo");
}

static wmOperatorStatus dimension_exec(bContext *C, wmOperator *op)
{
  float a[3], b[3];
  read3(op, "point_a", a);
  read3(op, "point_b", b);
  float points[2][3];
  copy_v3_v3(points[0], a);
  copy_v3_v3(points[1], b);
  Nurb *nu = make_polyline(points, 2, false);
  if (nu == nullptr) {
    return fail(op, "Could not build the dimension");
  }
  publish_curve(C, nu, "Dimension");
  float mid[3];
  mid_v3_v3v3(mid, a, b);
  Object *text = ed::object::add_type(C, OB_FONT, "Dimension", mid, nullptr, false, 0);
  Curve *font = id_cast<Curve *>(text->data);
  font->fsize = 0.2f;
  char body[64];
  SNPRINTF(body, "%.3f", len_v3v3(a, b));
  set_font_body(font, body);
  tag_object(C, text);
  BKE_reportf(op->reports, RPT_INFO, "Dimension %s", body);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus measure_radius_exec(bContext *C, wmOperator *op)
{
  CurveHold hold;
  collect_curves(C, hold);
  if (hold.owned.is_empty()) {
    return fail(op, "Select a circle, arc, or closed curve");
  }
  Vector<float> samples;
  if (!sample_curve(hold.owned[0], 6, samples)) {
    return fail(op, "Could not sample the curve");
  }
  float center[3] = {0.0f, 0.0f, 0.0f};
  const int count = sample_count(samples);
  for (int i = 0; i < count; i++) {
    float p[3];
    sample_at(samples, i, p);
    add_v3_v3(center, p);
  }
  mul_v3_fl(center, 1.0f / float(count));
  float radius = 0.0f;
  for (int i = 0; i < count; i++) {
    float p[3];
    sample_at(samples, i, p);
    radius += len_v3v3(center, p);
  }
  radius /= float(count);
  if (hold.owned[0]->pntsu == 8 && hold.owned[0]->orderu == 3 &&
      (hold.owned[0]->flagu & CU_NURB_CYCLIC) && (hold.owned[0]->flagu & CU_NURB_BEZIER))
  {
    float even[3];
    copy_v3_v3(even, hold.owned[0]->bp[0].vec);
    radius = len_v3v3(center, even);
  }
  float spoke[2][3];
  copy_v3_v3(spoke[0], center);
  sample_at(samples, 0, spoke[1]);
  Nurb *nu = make_polyline(spoke, 2, false);
  if (nu != nullptr) {
    publish_curve(C, nu, "Radius");
  }
  Object *text = ed::object::add_type(C, OB_FONT, "Radius", center, nullptr, false, 0);
  Curve *font = id_cast<Curve *>(text->data);
  font->fsize = 0.2f;
  char body[64];
  SNPRINTF(body, "R %.3f", radius);
  set_font_body(font, body);
  tag_object(C, text);
  BKE_reportf(op->reports, RPT_INFO, "Radius %.6f", radius);
  (void)op;
  return OPERATOR_FINISHED;
}

static void vec_prop(wmOperatorType *ot, const char *name, const char *label, const float *fallback)
{
  RNA_def_float_vector(ot->srna, name, 3, fallback, -1.0e6f, 1.0e6f, label, "", -100.0f, 100.0f);
}

static void begin_op(wmOperatorType *ot,
                     const char *name,
                     const char *id,
                     const char *description,
                     wmOperatorStatus (*exec)(bContext *, wmOperator *),
                     bool needs_selection)
{
  ot->name = name;
  ot->idname = id;
  ot->description = description;
  ot->exec = exec;
  ot->poll = needs_selection ? ED_surface_tool_poll : ED_operator_scene_editable;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

static const float k_zero[3] = {0.0f, 0.0f, 0.0f};
static const float k_x[3] = {1.0f, 0.0f, 0.0f};
static const float k_y[3] = {0.0f, 1.0f, 0.0f};
static const float k_z[3] = {0.0f, 0.0f, 1.0f};
static const float k_xy[3] = {1.0f, 1.0f, 0.0f};

void CURVE_OT_circle_two_point(wmOperatorType *ot)
{
  begin_op(ot, "Two Point Circle", "CURVE_OT_circle_two_point", "Circle through the ends of a diameter", circle_two_point_exec, false);
  vec_prop(ot, "point_a", "Point A", k_zero);
  vec_prop(ot, "point_b", "Point B", k_x);
  vec_prop(ot, "normal", "Normal", k_z);
}

void CURVE_OT_circle_three_point(wmOperatorType *ot)
{
  begin_op(ot, "Three Point Circle", "CURVE_OT_circle_three_point", "Circle through three points", circle_three_point_exec, false);
  vec_prop(ot, "point_a", "Point A", k_x);
  vec_prop(ot, "point_b", "Point B", k_y);
  static const float neg[3] = {-1.0f, 0.0f, 0.0f};
  vec_prop(ot, "point_c", "Point C", neg);
}

void CURVE_OT_circle_tangent(wmOperatorType *ot)
{
  begin_op(ot, "Tangent Circle", "CURVE_OT_circle_tangent", "Circle of a given radius tangent to two curves", circle_tangent_exec, true);
  RNA_def_float(ot->srna, "radius", 0.5f, 1.0e-5f, 1.0e6f, "Radius", "", 0.01f, 10.0f);
  vec_prop(ot, "side_point", "Side Point", k_z);
}

void CURVE_OT_arc_center(wmOperatorType *ot)
{
  begin_op(ot, "Center Arc", "CURVE_OT_arc_center", "Arc from a center, a start point, and an end point", arc_center_exec, false);
  vec_prop(ot, "center", "Center", k_zero);
  vec_prop(ot, "start", "Start", k_x);
  vec_prop(ot, "end", "End", k_y);
  vec_prop(ot, "normal", "Normal", k_z);
  RNA_def_boolean(ot->srna, "long_arc", false, "Long Arc", "Use the sweep longer than half a turn");
}

void CURVE_OT_arc_three_point(wmOperatorType *ot)
{
  begin_op(ot, "Three Point Arc", "CURVE_OT_arc_three_point", "Arc through three points, from the first to the third", arc_three_point_exec, false);
  vec_prop(ot, "point_a", "Start", k_x);
  vec_prop(ot, "point_b", "Through", k_y);
  static const float neg[3] = {-1.0f, 0.0f, 0.0f};
  vec_prop(ot, "point_c", "End", neg);
}

void CURVE_OT_arc_tangent(wmOperatorType *ot)
{
  begin_op(ot, "Tangent Arc", "CURVE_OT_arc_tangent", "Arc leaving a curve end, tangent to it, and ending at a point", arc_tangent_exec, true);
  static const float pt[3] = {1.0f, 1.0f, 0.0f};
  vec_prop(ot, "point", "End", pt);
}

void CURVE_OT_polygon_regular(wmOperatorType *ot)
{
  begin_op(ot, "Regular Polygon", "CURVE_OT_polygon_regular", "Closed regular polygon", polygon_regular_exec, false);
  vec_prop(ot, "center", "Center", k_zero);
  vec_prop(ot, "normal", "Normal", k_z);
  RNA_def_int(ot->srna, "sides", 6, 3, 256, "Sides", "", 3, 32);
  RNA_def_float(ot->srna, "radius", 1.0f, 1.0e-5f, 1.0e6f, "Radius", "", 0.01f, 10.0f);
  RNA_def_float(ot->srna, "rotation", 0.0f, -100.0f, 100.0f, "Rotation", "Radians", -float(M_PI), float(M_PI));
}

void CURVE_OT_ellipse(wmOperatorType *ot)
{
  begin_op(ot, "Ellipse", "CURVE_OT_ellipse", "Ellipse from two radii", ellipse_exec, false);
  vec_prop(ot, "center", "Center", k_zero);
  vec_prop(ot, "normal", "Normal", k_z);
  RNA_def_float(ot->srna, "radius_x", 1.0f, 1.0e-5f, 1.0e6f, "Radius X", "", 0.01f, 10.0f);
  RNA_def_float(ot->srna, "radius_y", 0.5f, 1.0e-5f, 1.0e6f, "Radius Y", "", 0.01f, 10.0f);
  RNA_def_float(ot->srna, "rotation", 0.0f, -100.0f, 100.0f, "Rotation", "Radians", -float(M_PI), float(M_PI));
}

void CURVE_OT_spiral(wmOperatorType *ot)
{
  begin_op(ot, "Spiral", "CURVE_OT_spiral", "Archimedean spiral", spiral_exec, false);
  vec_prop(ot, "center", "Center", k_zero);
  vec_prop(ot, "normal", "Normal", k_z);
  RNA_def_float(ot->srna, "radius_start", 0.2f, 0.0f, 1.0e6f, "Start Radius", "", 0.0f, 10.0f);
  RNA_def_float(ot->srna, "radius_end", 1.0f, 0.0f, 1.0e6f, "End Radius", "", 0.01f, 10.0f);
  RNA_def_float(ot->srna, "turns", 3.0f, -64.0f, 64.0f, "Turns", "", 0.25f, 12.0f);
  RNA_def_float(ot->srna, "height", 0.0f, -1.0e6f, 1.0e6f, "Height", "", -10.0f, 10.0f);
}

void CURVE_OT_rectangle_corner(wmOperatorType *ot)
{
  begin_op(ot, "Corner Rectangle", "CURVE_OT_rectangle_corner", "Rectangle from two diagonal corners", rectangle_corner_exec, false);
  vec_prop(ot, "corner_a", "Corner A", k_zero);
  vec_prop(ot, "corner_b", "Corner B", k_xy);
  vec_prop(ot, "normal", "Normal", k_z);
}

void CURVE_OT_rectangle_center(wmOperatorType *ot)
{
  begin_op(ot, "Center Rectangle", "CURVE_OT_rectangle_center", "Rectangle from its center and one corner", rectangle_center_exec, false);
  vec_prop(ot, "center", "Center", k_zero);
  vec_prop(ot, "corner", "Corner", k_xy);
  vec_prop(ot, "normal", "Normal", k_z);
}

void CURVE_OT_rectangle_three_point(wmOperatorType *ot)
{
  begin_op(ot, "Three Point Rectangle", "CURVE_OT_rectangle_three_point", "Rectangle from an origin, a width point, and a height point", rectangle_three_point_exec, false);
  vec_prop(ot, "origin", "Origin", k_zero);
  vec_prop(ot, "width_point", "Width", k_x);
  vec_prop(ot, "height_point", "Height", k_y);
}

void CURVE_OT_bridge_curve(wmOperatorType *ot)
{
  begin_op(ot, "Bridge Curve", "CURVE_OT_bridge_curve", "Cubic bridge between the nearest ends of two curves", bridge_curve_exec, true);
}

void CURVE_OT_curve_trim(wmOperatorType *ot)
{
  begin_op(ot, "Trim Curve", "CURVE_OT_curve_trim", "Trim curves at their intersections, keeping the longest piece", curve_trim_exec, true);
  RNA_def_float(ot->srna, "tolerance", 1.0e-3f, 0.0f, 10.0f, "Tolerance", "", 1.0e-5f, 0.1f);
  vec_prop(ot, "point", "Point", k_zero);
}

void CURVE_OT_insert_cv(wmOperatorType *ot)
{
  begin_op(ot, "Insert CV At Point", "CURVE_OT_insert_cv", "Insert a CV at the curve parameter nearest to a point", insert_cv_exec, true);
  vec_prop(ot, "point", "Point", k_zero);
}

void CURVE_OT_bridge(wmOperatorType *ot)
{
  begin_op(ot, "Bridge", "CURVE_OT_bridge", "Bridge two curves, or two surface edges when two surfaces are selected", bridge_exec, true);
  RNA_def_float(ot->srna, "tangent_scale", 0.35f, 0.0f, 10.0f, "Tangent Scale", "", 0.0f, 2.0f);
}

void CURVE_OT_bridge_edge(wmOperatorType *ot)
{
  begin_op(ot, "Bridge Edge", "CURVE_OT_bridge_edge", "G1 bridge between the nearest boundary rows of two surfaces", bridge_edge_exec, true);
  RNA_def_float(ot->srna, "tangent_scale", 0.35f, 0.0f, 10.0f, "Tangent Scale", "", 0.0f, 2.0f);
}

void CURVE_OT_bridge_vertex(wmOperatorType *ot)
{
  begin_op(ot, "Bridge Vertex", "CURVE_OT_bridge_vertex", "Straight curve between two points, or between two curve ends", bridge_vertex_exec, false);
  vec_prop(ot, "point_a", "Point A", k_zero);
  vec_prop(ot, "point_b", "Point B", k_zero);
}

void CURVE_OT_cut_curve(wmOperatorType *ot)
{
  begin_op(ot, "Cut Curve", "CURVE_OT_cut_curve", "Split curves at a point or at their intersections", cut_curve_exec, true);
  RNA_def_float(ot->srna, "tolerance", 1.0e-3f, 0.0f, 10.0f, "Tolerance", "", 1.0e-5f, 0.1f);
  vec_prop(ot, "point", "Point", k_zero);
}

void CURVE_OT_fillet_curve(wmOperatorType *ot)
{
  begin_op(ot, "Fillet Curve", "CURVE_OT_fillet_curve", "Fillet the meeting ends of two curves", fillet_curve_exec, true);
  RNA_def_float(ot->srna, "radius", 0.2f, 1.0e-5f, 1.0e6f, "Radius", "", 0.01f, 10.0f);
}

void CURVE_OT_extend_curve(wmOperatorType *ot)
{
  begin_op(ot, "Extend Curve", "CURVE_OT_extend_curve", "Move a curve end out along its tangent", extend_curve_exec, true);
  static const EnumPropertyItem items[] = {
      {0, "START", 0, "Start", "Extend the first CV"},
      {1, "END", 0, "End", "Extend the last CV"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "end", items, 1, "End", "Which end to extend");
  RNA_def_float(ot->srna, "distance", 0.5f, -1.0e6f, 1.0e6f, "Distance", "", -10.0f, 10.0f);
}

void CURVE_OT_offset_curve(wmOperatorType *ot)
{
  begin_op(ot, "Offset Curve", "CURVE_OT_offset_curve", "Offset a curve in its best-fit plane", offset_curve_exec, true);
  RNA_def_float(ot->srna, "distance", 0.2f, -1.0e6f, 1.0e6f, "Distance", "", -10.0f, 10.0f);
}

void CURVE_OT_offset_region(wmOperatorType *ot)
{
  begin_op(ot, "Offset Region", "CURVE_OT_offset_region", "Offset a closed curve", offset_region_exec, true);
  RNA_def_float(ot->srna, "distance", 0.2f, -1.0e6f, 1.0e6f, "Distance", "", -10.0f, 10.0f);
}

void CURVE_OT_slot(wmOperatorType *ot)
{
  begin_op(ot, "Slot", "CURVE_OT_slot", "Offset an open curve to both sides and close the ends", slot_exec, true);
  RNA_def_float(ot->srna, "distance", 0.2f, 1.0e-5f, 1.0e6f, "Distance", "", 0.01f, 10.0f);
}

void CURVE_OT_slide_cv(wmOperatorType *ot)
{
  begin_op(ot, "Slide Curve CV", "CURVE_OT_slide_cv", "Slide interior CVs along the control polygon", slide_cv_exec, true);
  RNA_def_float(ot->srna, "factor", 0.25f, -1.0f, 1.0f, "Factor", "", -1.0f, 1.0f);
}

void CURVE_OT_align_vertex(wmOperatorType *ot)
{
  begin_op(ot, "Align Vertex", "CURVE_OT_align_vertex", "Move a CV to a point, or project every CV onto another curve", align_vertex_exec, true);
  static const EnumPropertyItem items[] = {
      {0, "POINT", 0, "Point", "Move the nearest CV to a point"},
      {1, "CURVE", 0, "Curve", "Project every CV onto the other selected curve"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "mode", items, 0, "Mode", "Alignment target");
  vec_prop(ot, "point", "Point", k_zero);
}

void CURVE_OT_deform_curve(wmOperatorType *ot)
{
  begin_op(ot, "Deform Curve", "CURVE_OT_deform_curve", "Bend a curve around an axis, or taper it along that axis", deform_curve_exec, true);
  static const EnumPropertyItem items[] = {
      {0, "BEND", 0, "Bend", "Rotate each CV by an angle that grows along the axis"},
      {1, "TAPER", 0, "Taper", "Scale the section from 1 to Factor along the axis"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "mode", items, 0, "Mode", "Deform");
  vec_prop(ot, "origin", "Origin", k_zero);
  vec_prop(ot, "axis", "Axis", k_z);
  RNA_def_float(ot->srna, "angle", DEG2RADF(45.0f), -100.0f, 100.0f, "Angle", "Bend at the far end", -float(M_PI), float(M_PI));
  RNA_def_float(ot->srna, "factor", 0.5f, 0.0f, 10.0f, "Factor", "Taper scale at the far end", 0.0f, 2.0f);
}

void CURVE_OT_project_outline(wmOperatorType *ot)
{
  begin_op(ot,
           "Project Outline",
           "CURVE_OT_project_outline",
           "Project the union boundary of selected surfaces and closed curves onto a plane",
           project_outline_exec,
           true);
  vec_prop(ot, "origin", "Origin", k_zero);
  vec_prop(ot, "normal", "Normal", k_z);
}

void CURVE_OT_project_curve(wmOperatorType *ot)
{
  begin_op(ot, "Project Curve on Curve", "CURVE_OT_project_curve", "Project the first selected curve onto the second along a direction", project_curve_exec, true);
  vec_prop(ot, "direction", "Direction", k_z);
}

void SURFACE_OT_box_corner(wmOperatorType *ot)
{
  begin_op(ot, "Corner Box", "SURFACE_OT_box_corner", "Closed sheet box from two base corners and a height", box_corner_exec, false);
  vec_prop(ot, "corner_a", "Corner A", k_zero);
  vec_prop(ot, "corner_b", "Corner B", k_xy);
  vec_prop(ot, "normal", "Normal", k_z);
  RNA_def_float(ot->srna, "height", 1.0f, -1.0e6f, 1.0e6f, "Height", "", -10.0f, 10.0f);
}

void SURFACE_OT_box_center(wmOperatorType *ot)
{
  begin_op(ot, "Center Box", "SURFACE_OT_box_center", "Closed sheet box from a center, one corner, and a height", box_center_exec, false);
  vec_prop(ot, "center", "Center", k_zero);
  vec_prop(ot, "corner", "Corner", k_xy);
  vec_prop(ot, "normal", "Normal", k_z);
  RNA_def_float(ot->srna, "height", 1.0f, -1.0e6f, 1.0e6f, "Height", "", -10.0f, 10.0f);
}

void SURFACE_OT_box_three_point(wmOperatorType *ot)
{
  begin_op(ot, "Three Point Box", "SURFACE_OT_box_three_point", "Closed sheet box from three base points and a height", box_three_point_exec, false);
  vec_prop(ot, "origin", "Origin", k_zero);
  vec_prop(ot, "width_point", "Width", k_x);
  vec_prop(ot, "depth_point", "Depth", k_y);
  RNA_def_float(ot->srna, "height", 1.0f, -1.0e6f, 1.0e6f, "Height", "", -10.0f, 10.0f);
}

void SURFACE_OT_pipe(wmOperatorType *ot)
{
  begin_op(ot, "Pipe", "SURFACE_OT_pipe", "Pipe a circle along a curve with a rotation-minimizing frame and cap the ends", pipe_exec, true);
  RNA_def_float(ot->srna, "radius", 0.2f, 1.0e-5f, 1.0e6f, "Radius", "", 0.01f, 10.0f);
}

void SURFACE_OT_square(wmOperatorType *ot)
{
  begin_op(ot, "Square", "SURFACE_OT_square", "Untrimmed Coons patch from four boundary curves", square_exec, true);
  RNA_def_int(ot->srna, "points", 8, 4, 24, "Points", "Fallback control net size per boundary when the cubic fit misses the tolerance", 4, 16);
}

void SURFACE_OT_constrained(wmOperatorType *ot)
{
  begin_op(ot, "Constrained Surface", "SURFACE_OT_constrained", "Coons patch pulled toward extra selected curves, then faired", constrained_exec, true);
  RNA_def_int(ot->srna, "points", 8, 4, 24, "Points", "Points on each boundary of the fairing net. The output rows follow the fit tolerance", 4, 16);
}

void SURFACE_OT_draft_face(wmOperatorType *ot)
{
  begin_op(ot, "Draft Face", "SURFACE_OT_draft_face", "Shear a face so its section shrinks along a pull direction", draft_face_exec, true);
  vec_prop(ot, "pull", "Pull", k_z);
  RNA_def_float(ot->srna, "angle", DEG2RADF(5.0f), -1.5f, 1.5f, "Angle", "", -0.8f, 0.8f);
}

void SURFACE_OT_thicken_face(wmOperatorType *ot)
{
  begin_op(ot, "Thicken Face", "SURFACE_OT_thicken_face", "Offset the active face and add wall faces around it", thicken_face_exec, true);
  RNA_def_float(ot->srna, "thickness", 0.1f, -1.0e6f, 1.0e6f, "Thickness", "", -10.0f, 10.0f);
}

void SURFACE_OT_delete_face(wmOperatorType *ot)
{
  begin_op(ot, "Delete Face", "SURFACE_OT_delete_face", "Remove one face from the active surface object", delete_face_exec, true);
  RNA_def_int(ot->srna, "face_index", 0, 0, 100000, "Face", "1-based face index. Zero removes the last face", 0, 32);
}

void SURFACE_OT_remove_fillets(wmOperatorType *ot)
{
  begin_op(ot, "Remove Fillets", "SURFACE_OT_remove_fillets", "Delete fillet objects, clear trims, and drop faces narrower than Max Width", remove_fillets_exec, false);
  RNA_def_float(ot->srna, "max_width", 0.35f, 0.0f, 1.0e6f, "Max Width", "", 0.0f, 2.0f);
}

void SURFACE_OT_unjoin_faces(wmOperatorType *ot)
{
  begin_op(ot, "Unjoin Faces", "SURFACE_OT_unjoin_faces", "Move the selected sheet faces into a new sheet, sewn where they meet. Without a face selection, split every face after the first into its own object", unjoin_faces_exec, true);
  PropertyRNA *prop = RNA_def_boolean(ot->srna, "selected_only", false, "Selected Only", "Only move selected sheet faces; do nothing without a face selection");
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
}

void SURFACE_OT_isoparam(wmOperatorType *ot)
{
  begin_op(ot, "Isoparam", "SURFACE_OT_isoparam", "Extract an isoparameter curve from the active surface", isoparam_exec, true);
  static const EnumPropertyItem items[] = {
      {0, "U", 0, "U", "Curve of constant V"},
      {1, "V", 0, "V", "Curve of constant U"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "direction", items, 0, "Direction", "Which parameter stays fixed");
  RNA_def_float(ot->srna, "parameter", 0.5f, 0.0f, 1.0f, "Parameter", "", 0.0f, 1.0f);
}

void SURFACE_OT_unwrap_face(wmOperatorType *ot)
{
  begin_op(ot,
           "Unwrap Face",
           "SURFACE_OT_unwrap_face",
           "Create a planar reference face with the same normalized parameter domain and trim",
           unwrap_face_exec,
           true);
}

void SURFACE_OT_find_boundary(wmOperatorType *ot)
{
  begin_op(ot, "Find Boundary Edges", "SURFACE_OT_find_boundary", "Select every open edge of the sheet; Shift+D copies them as curves", find_boundary_exec, true);
}

void SURFACE_OT_complete_edge(wmOperatorType *ot)
{
  begin_op(ot, "Complete Edge", "SURFACE_OT_complete_edge", "Extend the first open sheet edge outward along the face", complete_edge_exec, true);
  RNA_def_float(ot->srna, "distance", 0.25f, -1.0e6f, 1.0e6f, "Distance", "", -10.0f, 10.0f);
}

void CURVE_OT_copy_with_placement(wmOperatorType *ot)
{
  begin_op(ot, "Copy with Placement", "CURVE_OT_copy_with_placement", "Duplicate the selection and map one three-point frame onto another", copy_with_placement_exec, false);
  vec_prop(ot, "from_a", "From A", k_zero);
  vec_prop(ot, "from_b", "From B", k_x);
  vec_prop(ot, "from_c", "From C", k_y);
  static const float to_a[3] = {2.0f, 0.0f, 0.0f};
  static const float to_b[3] = {3.0f, 0.0f, 0.0f};
  static const float to_c[3] = {2.0f, 1.0f, 0.0f};
  vec_prop(ot, "to_a", "To A", to_a);
  vec_prop(ot, "to_b", "To B", to_b);
  vec_prop(ot, "to_c", "To C", to_c);
}

void CURVE_OT_paste_with_placement(wmOperatorType *ot)
{
  begin_op(ot, "Paste with Placement", "CURVE_OT_paste_with_placement", "Duplicate the last Copy with Placement sources onto a new frame", paste_with_placement_exec, false);
  static const float to_a[3] = {0.0f, 2.0f, 0.0f};
  static const float to_b[3] = {1.0f, 2.0f, 0.0f};
  static const float to_c[3] = {0.0f, 3.0f, 0.0f};
  vec_prop(ot, "to_a", "To A", to_a);
  vec_prop(ot, "to_b", "To B", to_b);
  vec_prop(ot, "to_c", "To C", to_c);
}

void CURVE_OT_place(wmOperatorType *ot)
{
  begin_op(ot, "Place", "CURVE_OT_place", "Duplicate the active object and move the copy to a point", place_exec, false);
  vec_prop(ot, "point", "Point", k_x);
}

void CURVE_OT_dimension(wmOperatorType *ot)
{
  begin_op(ot, "Dimension", "CURVE_OT_dimension", "Persistent distance annotation: a leader curve and a text object", dimension_exec, false);
  vec_prop(ot, "point_a", "Point A", k_zero);
  vec_prop(ot, "point_b", "Point B", k_x);
}

void CURVE_OT_measure_radius(wmOperatorType *ot)
{
  begin_op(ot, "Measure Radius", "CURVE_OT_measure_radius", "Measure the radius of the selected curve and write a persistent annotation", measure_radius_exec, true);
}

}  // namespace blender
