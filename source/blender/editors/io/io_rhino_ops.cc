/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editor/io
 *
 * Rhino 3DM import/export against the OpenNURBS currently in extern/opennurbs.
 * Trim loops are stored on Nurb.trims in normalized 0-1 UV, which is the space
 * the trimmed displist grid uses.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "MEM_guardedalloc.h"

#include "BLI_color.hh"
#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_path_utils.hh"
#include "BLI_span.hh"
#include "BLI_string.hh"
#include "BLI_string_utf8.hh"
#include "BLI_utildefines.hh"

#include "BKE_attribute.hh"
#include "BKE_collection.hh"
#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_curves.hh"
#include "BKE_geometry_set.hh"
#include "BKE_geometry_set_instances.hh"
#include "BKE_idprop.hh"
#include "BKE_layer.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_material.hh"
#include "BKE_mesh.hh"
#include "BKE_node.hh"
#include "BKE_object.hh"
#include "BKE_pointcloud.hh"
#include "BKE_report.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"
#include "DEG_depsgraph_query.hh"
#include "GEO_sheet_query.hh"
#include "GEO_sheet_surface.hh"

#include "DNA_collection_types.h"
#include "DNA_curve_types.h"
#include "DNA_light_types.h"
#include "DNA_material_types.h"
#include "DNA_mesh_types.h"
#include "DNA_node_types.h"
#include "DNA_object_types.h"
#include "DNA_pointcloud_types.h"
#include "DNA_scene_types.h"
#include "DNA_space_types.h"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "opennurbs.h"
#include "opennurbs_extensions.h"

#include "io_rhino_import.h"


namespace blender {
static void name_from_wide(char *dst, const size_t dst_len, const ON_wString &wide, const char *fallback)
{
  const ON_String utf8(wide);
  if (utf8.IsEmpty()) {
    BLI_strncpy_utf8(dst, fallback, dst_len);
    return;
  }
  BLI_strncpy_utf8(dst, utf8.Array(), dst_len);
}

static void set_cv(BPoint *bp, const ON_4dPoint &cv)
{
  const double w = (fabs(cv.w) > 1.0e-12) ? cv.w : 1.0;
  bp->vec[0] = float(cv.x / w);
  bp->vec[1] = float(cv.y / w);
  bp->vec[2] = float(cv.z / w);
  bp->vec[3] = float(w);
  bp->radius = 1.0f;
  bp->weight = 1.0f;
}

/* Euclidean xyz and weight, about 1e-8. OpenNURBS GetCV(ON_4dPoint) is homogeneous. */
static bool on_cv_match(const ON_4dPoint &a, const ON_4dPoint &b)
{
  const double wa = (fabs(a.w) > 1.0e-12) ? a.w : 1.0;
  const double wb = (fabs(b.w) > 1.0e-12) ? b.w : 1.0;
  const double dx = a.x / wa - b.x / wb;
  const double dy = a.y / wa - b.y / wb;
  const double dz = a.z / wa - b.z / wb;
  return (dx * dx + dy * dy + dz * dz) <= 1.0e-16 && fabs(wa - wb) <= 1.0e-8;
}

/* Interior knots, excluding the domain ends, all have multiplicity order-1. */
static bool internal_knots_are_bezier(const int order,
                                      const int cv_count,
                                      const int knot_count,
                                      const double *knots)
{
  if (order < 2 || cv_count < 2 || knots == nullptr || knot_count <= order - 2 ||
      knot_count <= cv_count - 1)
  {
    return false;
  }
  const double t0 = knots[order - 2];
  const double t1 = knots[cv_count - 1];
  const double scale = fabs(t1 - t0);
  const double tol = (scale > 1.0) ? scale * 1.0e-9 : 1.0e-9;
  const int need = order - 1;
  int i = 0;
  while (i < knot_count) {
    int j = i + 1;
    while (j < knot_count && fabs(knots[j] - knots[i]) <= tol) {
      j++;
    }
    const double v = knots[i];
    if (v > t0 + tol && v < t1 - tol && (j - i) != need) {
      return false;
    }
    i = j;
  }
  return true;
}

static eNurbKnotFlag direction_flags(const bool cyclic, const bool clamped, const bool bezier)
{
  eNurbKnotFlag flag{};
  if (cyclic) {
    flag |= CU_NURB_CYCLIC;
  }
  else if (clamped) {
    flag |= CU_NURB_ENDPOINT;
  }
  if (bezier) {
    flag |= CU_NURB_BEZIER;
  }
  return flag;
}

/* OpenNURBS length is order+cv-2. Blender stores two extra end knots and does not normalize. */
static bool assign_custom_knots(float **dst,
                                const int blender_len,
                                const double *src,
                                const int on_len,
                                const char *alloc_name)
{
  if (dst == nullptr || src == nullptr || on_len <= 0 || blender_len != on_len + 2) {
    return false;
  }
  float *knots = MEM_calloc_arrayN<float>(size_t(blender_len), alloc_name);
  knots[0] = float(src[0]);
  for (int i = 0; i < on_len; i++) {
    knots[i + 1] = float(src[i]);
  }
  knots[on_len + 1] = float(src[on_len - 1]);
  *dst = knots;
  return true;
}

static int curve_periodic_wrap(const ON_NurbsCurve &nc)
{
  if (!nc.IsPeriodic()) {
    return 0;
  }
  const int order = nc.Order();
  const int cv_count = nc.CVCount();
  const int wrap = order - 1;
  if (wrap < 1 || cv_count - wrap < order) {
    return 0;
  }
  for (int i = 0; i < wrap; i++) {
    ON_4dPoint a(0.0, 0.0, 0.0, 1.0);
    ON_4dPoint b(0.0, 0.0, 0.0, 1.0);
    if (!nc.GetCV(i, a) || !nc.GetCV(cv_count - wrap + i, b) || !on_cv_match(a, b)) {
      return 0;
    }
  }
  return wrap;
}

static int surface_periodic_wrap_u(const ON_NurbsSurface &ns)
{
  if (!ns.IsPeriodic(0)) {
    return 0;
  }
  const int order = ns.Order(0);
  const int nu = ns.CVCount(0);
  const int nv = ns.CVCount(1);
  const int wrap = order - 1;
  if (wrap < 1 || nu - wrap < order) {
    return 0;
  }
  for (int j = 0; j < nv; j++) {
    for (int i = 0; i < wrap; i++) {
      ON_4dPoint a(0.0, 0.0, 0.0, 1.0);
      ON_4dPoint b(0.0, 0.0, 0.0, 1.0);
      if (!ns.GetCV(i, j, a) || !ns.GetCV(nu - wrap + i, j, b) || !on_cv_match(a, b)) {
        return 0;
      }
    }
  }
  return wrap;
}

static int surface_periodic_wrap_v(const ON_NurbsSurface &ns)
{
  if (!ns.IsPeriodic(1)) {
    return 0;
  }
  const int order = ns.Order(1);
  const int nu = ns.CVCount(0);
  const int nv = ns.CVCount(1);
  const int wrap = order - 1;
  if (wrap < 1 || nv - wrap < order) {
    return 0;
  }
  for (int j = 0; j < wrap; j++) {
    for (int i = 0; i < nu; i++) {
      ON_4dPoint a(0.0, 0.0, 0.0, 1.0);
      ON_4dPoint b(0.0, 0.0, 0.0, 1.0);
      if (!ns.GetCV(i, j, a) || !ns.GetCV(i, nv - wrap + j, b) || !on_cv_match(a, b)) {
        return 0;
      }
    }
  }
  return wrap;
}

static Nurb *nurb_from_curve(const ON_NurbsCurve &nc, bool *knot_fallback)
{
  if (knot_fallback != nullptr) {
    *knot_fallback = false;
  }
  if (nc.CVCount() < 2 || nc.Order() < 2) {
    return nullptr;
  }
  const int wrap = curve_periodic_wrap(nc);
  Nurb *nu = static_cast<Nurb *>(MEM_callocN(sizeof(Nurb), "rhino_curve"));
  nu->type = CU_NURBS;
  nu->pntsu = nc.CVCount() - wrap;
  nu->pntsv = 1;
  nu->orderu = short(nc.Order());
  nu->orderv = 1;
  nu->resolu = 12;
  nu->resolv = 1;
  nu->flag = CU_SMOOTH;
  nu->flagu = direction_flags(wrap > 0,
                              nc.IsClamped(2),
                              internal_knots_are_bezier(nc.Order(), nc.CVCount(), nc.KnotCount(), nc.Knot()));
  nu->bp = static_cast<BPoint *>(MEM_callocN(sizeof(BPoint) * size_t(nu->pntsu), "rhino_curve_cv"));
  for (int i = 0; i < nu->pntsu; i++) {
    ON_4dPoint cv(0.0, 0.0, 0.0, 1.0);
    nc.GetCV(i, cv);
    set_cv(&nu->bp[i], cv);
  }
  if (assign_custom_knots(&nu->knotsu, KNOTSU(nu), nc.Knot(), nc.KnotCount(), "rhino_knotsu")) {
    nu->flagu |= CU_NURB_CUSTOM;
  }
  else {
    BKE_nurb_knot_calc_u(nu);
    if (knot_fallback != nullptr) {
      *knot_fallback = true;
    }
  }
  return nu;
}

static Nurb *nurb_from_surface(const ON_NurbsSurface &ns, bool *knot_fallback)
{
  if (knot_fallback != nullptr) {
    *knot_fallback = false;
  }
  if (ns.CVCount(0) < 2 || ns.CVCount(1) < 2 || ns.Order(0) < 2 || ns.Order(1) < 2) {
    return nullptr;
  }
  const int u_wrap = surface_periodic_wrap_u(ns);
  const int v_wrap = surface_periodic_wrap_v(ns);
  Nurb *nu = static_cast<Nurb *>(MEM_callocN(sizeof(Nurb), "rhino_surf"));
  nu->type = CU_NURBS;
  nu->pntsu = ns.CVCount(0) - u_wrap;
  nu->pntsv = ns.CVCount(1) - v_wrap;
  nu->orderu = short(ns.Order(0));
  nu->orderv = short(ns.Order(1));
  nu->resolu = 8;
  nu->resolv = 8;
  nu->flag = CU_SMOOTH;
  nu->flagu = direction_flags(
      u_wrap > 0,
      ns.IsClamped(0, 2),
      internal_knots_are_bezier(ns.Order(0), ns.CVCount(0), ns.KnotCount(0), ns.Knot(0)));
  nu->flagv = direction_flags(
      v_wrap > 0,
      ns.IsClamped(1, 2),
      internal_knots_are_bezier(ns.Order(1), ns.CVCount(1), ns.KnotCount(1), ns.Knot(1)));
  nu->bp = static_cast<BPoint *>(
      MEM_callocN(sizeof(BPoint) * size_t(nu->pntsu) * size_t(nu->pntsv), "rhino_surf_cv"));
  /* Wrapped U columns and V rows are dropped. Index remains j * pntsu + i. */
  for (int j = 0; j < nu->pntsv; j++) {
    for (int i = 0; i < nu->pntsu; i++) {
      ON_4dPoint cv(0.0, 0.0, 0.0, 1.0);
      ns.GetCV(i, j, cv);
      set_cv(&nu->bp[j * nu->pntsu + i], cv);
    }
  }
  bool fallback = false;
  if (assign_custom_knots(&nu->knotsu, KNOTSU(nu), ns.Knot(0), ns.KnotCount(0), "rhino_knotsu")) {
    nu->flagu |= CU_NURB_CUSTOM;
  }
  else {
    BKE_nurb_knot_calc_u(nu);
    fallback = true;
  }
  if (assign_custom_knots(&nu->knotsv, KNOTSV(nu), ns.Knot(1), ns.KnotCount(1), "rhino_knotsv")) {
    nu->flagv |= CU_NURB_CUSTOM;
  }
  else {
    BKE_nurb_knot_calc_v(nu);
    fallback = true;
  }
  if (knot_fallback != nullptr) {
    *knot_fallback = fallback;
  }
  return nu;
}

static Object *add_curve_object(bContext *C, const char *name, const ObjectType type)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  Object *ob = BKE_object_add(bmain, scene, view_layer, type, name);
  Curve *cu = id_cast<Curve *>(ob->data);
  cu->resolu = (type == OB_SURF) ? 8 : 12;
  cu->resolv = (type == OB_SURF) ? 8 : 1;
  cu->flag |= CU_3D;
  return ob;
}

static double deviation_tolerance(const double diag)
{
  const double relative = 1.0e-4 * diag;
  return (relative > 1.0e-6) ? relative : 1.0e-6;
}

static double dist3(const double x, const double y, const double z, const float *p)
{
  const double dx = x - double(p[0]);
  const double dy = y - double(p[1]);
  const double dz = z - double(p[2]);
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

static double clamp_param(const ON_Interval &dom, double t)
{
  const double a = dom.Min();
  const double b = dom.Max();
  if (t < a) {
    t = a;
  }
  if (t > b) {
    t = b;
  }
  return t;
}

static void report_knot_fallback(ReportList *reports, const char *name)
{
  BKE_reportf(reports,
              RPT_WARNING,
              "Rhino NURBS \"%s\" knot vector does not match, using uniform knots",
              name);
}

static void report_deviation(ReportList *reports, const char *name, const double dist)
{
  BKE_reportf(reports, RPT_WARNING, "Rhino NURBS \"%s\" deviates by %.6g", name, dist);
}

static double geometry_diag(const ON_Geometry *geo,
                            const ON_Interval *map_u,
                            const ON_Interval *map_v)
{
  if (geo == nullptr) {
    return 0.0;
  }
  const ON_BoundingBox bbox = geo->BoundingBox();
  if (!bbox.IsValid()) {
    return 0.0;
  }
  double x0 = bbox.Min().x;
  double y0 = bbox.Min().y;
  double x1 = bbox.Max().x;
  double y1 = bbox.Max().y;
  const double z0 = bbox.Min().z;
  const double z1 = bbox.Max().z;
  if (map_u != nullptr && map_v != nullptr) {
    const double du = map_u->Length();
    const double dv = map_v->Length();
    if (fabs(du) < 1.0e-12 || fabs(dv) < 1.0e-12) {
      return 0.0;
    }
    x0 = (bbox.Min().x - map_u->Min()) / du;
    x1 = (bbox.Max().x - map_u->Min()) / du;
    y0 = (bbox.Min().y - map_v->Min()) / dv;
    y1 = (bbox.Max().y - map_v->Min()) / dv;
  }
  const double dx = x1 - x0;
  const double dy = y1 - y0;
  const double dz = z1 - z0;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

static int spread_index(const int count, const int sample)
{
  if (count <= 1) {
    return 0;
  }
  return (sample * (count - 1)) / 7;
}

/* Eight samples along the same parameters BKE_nurb_makeCurve uses. */
static void verify_imported_curve(ReportList *reports,
                                  const char *name,
                                  const ON_Curve *curve,
                                  const Nurb *nu,
                                  const ON_Interval *map_u,
                                  const ON_Interval *map_v)
{
  const double diag = geometry_diag(curve, map_u, map_v);
  const double tol = deviation_tolerance(diag);
  if (nu == nullptr || nu->knotsu == nullptr || nu->bp == nullptr || nu->pntsu < 2 ||
      nu->orderu < 2)
  {
    report_deviation(reports, name, (diag > 0.0) ? diag : 1.0);
    return;
  }

  const int segments = SEGMENTSU(nu);
  if (segments <= 0) {
    report_deviation(reports, name, (diag > 0.0) ? diag : 1.0);
    return;
  }
  const int resolu_arg = (segments >= 8) ? 1 : (8 + segments - 1) / segments;
  const int sample_count = resolu_arg * segments;
  const bool cyclic = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const float ustart = nu->knotsu[nu->orderu - 1];
  const float uend = cyclic ? nu->knotsu[nu->pntsu + nu->orderu - 1] : nu->knotsu[nu->pntsu];
  const float ustep = (uend - ustart) / float(sample_count - (cyclic ? 0 : 1));
  const float u0 = BKE_nurb_sample_u0(nu, ustart, ustep, CU_TESS_AUTO);
  const ON_Interval dom = curve->Domain();
  const double map_du = (map_u != nullptr) ? map_u->Length() : 1.0;
  const double map_dv = (map_v != nullptr) ? map_v->Length() : 1.0;

  float *coords = MEM_calloc_arrayN<float>(size_t(sample_count) * 3, "rhino_verify_cu");
  BKE_nurb_makeCurve(nu, coords, nullptr, nullptr, nullptr, resolu_arg, int(sizeof(float[3])));

  double max_dist = 0.0;
  int compared = 0;
  for (int s = 0; s < 8; s++) {
    const int idx = spread_index(sample_count, s);
    const double t = clamp_param(dom, double(u0 + float(idx) * ustep));
    ON_3dPoint p;
    if (!curve->EvPoint(t, p)) {
      continue;
    }
    double x = p.x;
    double y = p.y;
    double z = p.z;
    if (map_u != nullptr && map_v != nullptr && fabs(map_du) >= 1.0e-12 && fabs(map_dv) >= 1.0e-12) {
      x = (p.x - map_u->Min()) / map_du;
      y = (p.y - map_v->Min()) / map_dv;
    }
    const double d = dist3(x, y, z, coords + idx * 3);
    if (!(d <= max_dist)) {
      max_dist = d;
    }
    compared++;
  }
  MEM_freeN(coords);

  if (compared == 0 || !(max_dist <= tol)) {
    const double shown = (compared == 0) ? ((diag > 0.0) ? diag : 1.0) : max_dist;
    report_deviation(reports, name, shown);
  }
}

/* Interior spans only. BKE_nurb_eval_surface treats order as the NURBS-book degree, so the
 * first span and cyclic wraps are not a reliable shape check. */
static bool surface_eval_trusted(const Nurb *nu, const float u, const float v)
{
  if (nu->knotsu == nullptr || nu->knotsv == nullptr) {
    return false;
  }
  if ((nu->flagu & CU_NURB_CYCLIC) || (nu->flagv & CU_NURB_CYCLIC)) {
    return false;
  }
  if (nu->orderu < 2 || nu->orderv < 2 || nu->orderu >= NURBS_MAX_ORDER ||
      nu->orderv >= NURBS_MAX_ORDER)
  {
    return false;
  }
  if (!(u > nu->knotsu[nu->orderu] && u < nu->knotsu[nu->pntsu])) {
    return false;
  }
  if (!(v > nu->knotsv[nu->orderv] && v < nu->knotsv[nu->pntsv])) {
    return false;
  }
  const int uspan = BKE_nurb_find_span(nu->pntsu, nu->orderu, u, nu->knotsu);
  const int vspan = BKE_nurb_find_span(nu->pntsv, nu->orderv, v, nu->knotsv);
  const int u0 = uspan - nu->orderu + 1;
  const int v0 = vspan - nu->orderv + 1;
  if (u0 < 0 || v0 < 0 || u0 + nu->orderu > nu->pntsu || v0 + nu->orderv > nu->pntsv) {
    return false;
  }
  if (uspan + nu->orderu >= KNOTSU(nu) || vspan + nu->orderv >= KNOTSV(nu)) {
    return false;
  }
  return true;
}

static void verify_imported_surface(ReportList *reports,
                                    const char *name,
                                    const ON_Surface *surface,
                                    const Nurb *nu)
{
  const double diag = geometry_diag(surface, nullptr, nullptr);
  const double tol = deviation_tolerance(diag);
  if (nu == nullptr || nu->knotsu == nullptr || nu->knotsv == nullptr || nu->bp == nullptr ||
      nu->pntsu < 2 || nu->pntsv < 2)
  {
    report_deviation(reports, name, (diag > 0.0) ? diag : 1.0);
    return;
  }

  int resolu = 1;
  int resolv = 1;
  if (nu->pntsu < 8) {
    resolu = (8 + nu->pntsu - 1) / nu->pntsu;
  }
  if (nu->pntsv < 8) {
    resolv = (8 + nu->pntsv - 1) / nu->pntsv;
  }
  const int totu = nu->pntsu * resolu;
  const int totv = nu->pntsv * resolv;
  const bool cyclic_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyclic_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
  const float ustart = nu->knotsu[nu->orderu - 1];
  const float uend = cyclic_u ? nu->knotsu[nu->pntsu + nu->orderu - 1] : nu->knotsu[nu->pntsu];
  const float vstart = nu->knotsv[nu->orderv - 1];
  const float vend = cyclic_v ? nu->knotsv[nu->pntsv + nu->orderv - 1] : nu->knotsv[nu->pntsv];
  const float ustep = (uend - ustart) / (cyclic_u ? float(totu) : float(totu - 1));
  const float vstep = (vend - vstart) / (cyclic_v ? float(totv) : float(totv - 1));
  const ON_Interval dom_u = surface->Domain(0);
  const ON_Interval dom_v = surface->Domain(1);

  float *coords = MEM_calloc_arrayN<float>(size_t(totu) * size_t(totv) * 3, "rhino_verify_sf");
  BKE_nurb_makeFaces(nu, coords, 0, resolu, resolv);

  double max_dist = 0.0;
  int compared = 0;
  for (int s = 0; s < 8; s++) {
    const int iu = spread_index(totu, s);
    const int iv = spread_index(totv, s);
    const float u = ustart + float(iu) * ustep;
    const float v = vstart + float(iv) * vstep;
    ON_3dPoint p;
    if (!surface->EvPoint(clamp_param(dom_u, double(u)), clamp_param(dom_v, double(v)), p)) {
      continue;
    }
    const float *bp = coords + (iu * totv + iv) * 3;
    double d = dist3(p.x, p.y, p.z, bp);
    if (surface_eval_trusted(nu, u, v)) {
      float eval_pt[3] = {0.0f, 0.0f, 0.0f};
      BKE_nurb_eval_surface(nu, u, v, eval_pt, nullptr, nullptr, nullptr, nullptr, nullptr);
      const double d_eval = dist3(p.x, p.y, p.z, eval_pt);
      if (!(d <= tol) && d_eval > d) {
        d = d_eval;
      }
    }
    if (!(d <= max_dist)) {
      max_dist = d;
    }
    compared++;
  }
  MEM_freeN(coords);

  if (compared == 0 || !(max_dist <= tol)) {
    const double shown = (compared == 0) ? ((diag > 0.0) ? diag : 1.0) : max_dist;
    report_deviation(reports, name, shown);
  }
}

static Nurb *nurb_polyline(const ON_3dPoint *pts, const int count)
{
  if (pts == nullptr || count < 2) {
    return nullptr;
  }
  Nurb *nu = static_cast<Nurb *>(MEM_callocN(sizeof(Nurb), "rhino_polyline"));
  nu->type = CU_NURBS;
  nu->pntsu = count;
  nu->pntsv = 1;
  nu->orderu = 2;
  nu->orderv = 1;
  nu->resolu = 1;
  nu->resolv = 1;
  nu->flag = CU_SMOOTH;
  nu->flagu = CU_NURB_ENDPOINT;
  nu->bp = static_cast<BPoint *>(MEM_callocN(sizeof(BPoint) * size_t(count), "rhino_polyline_cv"));
  for (int i = 0; i < count; i++) {
    nu->bp[i].vec[0] = float(pts[i].x);
    nu->bp[i].vec[1] = float(pts[i].y);
    nu->bp[i].vec[2] = float(pts[i].z);
    nu->bp[i].vec[3] = 1.0f;
    nu->bp[i].radius = 1.0f;
    nu->bp[i].weight = 1.0f;
  }
  BKE_nurb_knot_calc_u(nu);
  return nu;
}

Object *import_nurbs_curve(bContext *C, ReportList *reports, const ON_Curve *curve, const char *name)
{
  ON_NurbsCurve nc;
  if (curve->GetNurbForm(nc) == 0) {
    return nullptr;
  }
  bool knot_fallback = false;
  Nurb *nu = nurb_from_curve(nc, &knot_fallback);
  if (nu == nullptr) {
    return nullptr;
  }
  if (knot_fallback) {
    report_knot_fallback(reports, name);
  }
  verify_imported_curve(reports, name, &nc, nu, nullptr, nullptr);
  Object *ob = add_curve_object(C, name, OB_CURVES_LEGACY);
  BLI_addtail(&id_cast<Curve *>(ob->data)->nurb, nu);
  return ob;
}

/* Seam and singular trims are the parameter-domain boundary of a closed face
 * (periodic cut, or the pole). ptonsrf has no 2D curve and is never written.
 * A loop that is only seam/singular is not a trimming curve: an untrimmed closed
 * face stores no trim, so the whole surface is drawn. A closed face that also
 * has a real hole must keep that boundary as the exterior loop and then subtract
 * the hole. Dropping it subtracts the hole from the untrimmed surface. */
static bool trim_is_closure_only(const ON_BrepTrim *trim)
{
  if (trim == nullptr) {
    return true;
  }
  switch (trim->m_type) {
    case ON_BrepTrim::seam:
    case ON_BrepTrim::singular:
    case ON_BrepTrim::ptonsrf:
      return true;
    default:
      return false;
  }
}

static bool trim_has_curve(const ON_BrepTrim *trim)
{
  return trim != nullptr && trim->TrimCurveOf() != nullptr &&
         trim->m_type != ON_BrepTrim::ptonsrf;
}

static bool loop_has_real_trim(const ON_BrepLoop &loop)
{
  for (int i = 0; i < loop.TrimCount(); i++) {
    const ON_BrepTrim *trim = loop.Trim(i);
    if (trim_has_curve(trim) && !trim_is_closure_only(trim)) {
      return true;
    }
  }
  return false;
}

/* A real hole is an inner loop with a trim curve that is not just the closed
 * surface's seam or pole. */
static bool face_has_real_hole(const ON_BrepFace *face)
{
  if (face == nullptr) {
    return false;
  }
  for (int i = 0; i < face->LoopCount(); i++) {
    const ON_BrepLoop *loop = face->Loop(i);
    if (loop != nullptr && loop->m_type == ON_BrepLoop::inner && loop_has_real_trim(*loop)) {
      return true;
    }
  }
  return false;
}

void add_loop_trim(ReportList *reports,
                          const char *name,
                          Nurb *nu,
                          const ON_BrepLoop &loop,
                          const ON_Interval &dom_u,
                          const ON_Interval &dom_v,
                          bool write_closure_outer)
{
  if (loop.m_type != ON_BrepLoop::outer && loop.m_type != ON_BrepLoop::inner) {
    return;
  }
  const double du = dom_u.Length();
  const double dv = dom_v.Length();
  if (fabs(du) < 1.0e-12 || fabs(dv) < 1.0e-12) {
    return;
  }

  bool has_real_trim = false;
  for (int i = 0; i < loop.TrimCount(); i++) {
    const ON_BrepTrim *trim = loop.Trim(i);
    if (trim_has_curve(trim) && !trim_is_closure_only(trim)) {
      has_real_trim = true;
      break;
    }
  }
  if (!has_real_trim) {
    /* Closure-only outer boundary is written only so a real hole is subtracted
     * from the parameter domain, not from the whole untrimmed surface. */
    if (!(write_closure_outer && loop.m_type == ON_BrepLoop::outer)) {
      return;
    }
  }

  NurbTrim *nt = nullptr;
  for (int i = 0; i < loop.TrimCount(); i++) {
    const ON_BrepTrim *trim = loop.Trim(i);
    if (!trim_has_curve(trim)) {
      continue;
    }
    ON_NurbsCurve nc;
    if (trim->TrimCurveOf()->GetNurbForm(nc) == 0) {
      continue;
    }
    bool knot_fallback = false;
    Nurb *poly = nurb_from_curve(nc, &knot_fallback);
    if (poly == nullptr) {
      continue;
    }
    if (knot_fallback) {
      report_knot_fallback(reports, name);
    }
    poly->resolu = 12;
    for (int k = 0; k < poly->pntsu; k++) {
      BPoint *bp = &poly->bp[k];
      bp->vec[0] = float((double(bp->vec[0]) - dom_u.Min()) / du);
      bp->vec[1] = float((double(bp->vec[1]) - dom_v.Min()) / dv);
    }
    verify_imported_curve(reports, name, &nc, poly, &dom_u, &dom_v);
    if (nt == nullptr) {
      nt = static_cast<NurbTrim *>(MEM_callocN(sizeof(NurbTrim), "rhino_trim"));
      nt->type = (loop.m_type == ON_BrepLoop::inner) ? CU_TRIM_INTERIOR : CU_TRIM_EXTERIOR;
      nt->parent_nurb = nu;
    }
    BLI_addtail(&nt->nurb_list, poly);
  }
  if (nt != nullptr) {
    BLI_addtail(&nu->trims, nt);
  }
}

Object *import_nurbs_surface(bContext *C,
                                    ReportList *reports,
                                    const ON_Surface *surface,
                                    const ON_Brep *brep,
                                    const ON_BrepFace *face,
                                    const char *name)
{
  ON_NurbsSurface ns;
  if (surface->GetNurbForm(ns) == 0) {
    return nullptr;
  }
  bool knot_fallback = false;
  Nurb *nu = nurb_from_surface(ns, &knot_fallback);
  if (nu == nullptr) {
    return nullptr;
  }
  if (knot_fallback) {
    report_knot_fallback(reports, name);
  }
  verify_imported_surface(reports, name, &ns, nu);
  if (brep != nullptr && face != nullptr) {
    const ON_Interval dom_u = surface->Domain(0);
    const ON_Interval dom_v = surface->Domain(1);
    const bool write_closure_outer = face_has_real_hole(face);
    /* Exterior loop first, then holes, so the mesh intersects the domain before subtracting. */
    for (int pass = 0; pass < 2; pass++) {
      const bool want_outer = (pass == 0);
      for (int i = 0; i < face->LoopCount(); i++) {
        const ON_BrepLoop *loop = face->Loop(i);
        if (loop == nullptr) {
          continue;
        }
        const bool is_outer = loop->m_type == ON_BrepLoop::outer;
        if (is_outer != want_outer) {
          continue;
        }
        add_loop_trim(reports, name, nu, *loop, dom_u, dom_v, write_closure_outer);
      }
    }
  }
  Object *ob = add_curve_object(C, name, OB_SURF);
  Curve *imported = id_cast<Curve *>(ob->data);
  BLI_addtail(&imported->nurb, nu);
  IDPropertyTemplate imported_flag{};
  imported_flag.i = 1;
  IDProperty *group = IDP_EnsureProperties(&imported->id);
  if (IDP_GetPropertyFromGroup(group, "sheet_imported") == nullptr) {
    IDP_AddToGroup(group, IDP_New(IDP_INT, &imported_flag, "sheet_imported"));
  }
  return ob;
}

/* Included once from io_rhino_ops.cc. Not a separate translation unit. */

static void prop_add(ID *id, IDProperty *prop)
{
  if (id == nullptr || prop == nullptr) {
    if (prop != nullptr) {
      IDP_FreeProperty(prop);
    }
    return;
  }
  IDProperty *group = IDP_EnsureProperties(id);
  if (!IDP_AddToGroup(group, prop)) {
    IDP_FreeProperty(prop);
  }
}

static void prop_int(ID *id, const char *key, const int value)
{
  prop_add(id, blender::bke::idprop::create(key, int32_t(value)).release());
}

static void prop_bool(ID *id, const char *key, const bool value)
{
  prop_add(id, blender::bke::idprop::create_bool(key, value).release());
}

static void prop_double(ID *id, const char *key, const double value)
{
  prop_add(id, blender::bke::idprop::create(key, value).release());
}

static void prop_string(ID *id, const char *key, const char *value)
{
  char buf[4096];
  BLI_strncpy_utf8(buf, value ? value : "", sizeof(buf));
  prop_add(id, blender::bke::idprop::create(key, blender::StringRefNull(buf)).release());
}

static void prop_wide(ID *id, const char *key, const ON_wString &wide)
{
  char buf[4096];
  name_from_wide(buf, sizeof(buf), wide, "");
  prop_string(id, key, buf);
}

static void prop_floats(ID *id, const char *key, const float *values, const int count)
{
  prop_add(id,
           blender::bke::idprop::create(key, blender::Span<float>(values, count)).release());
}

static void prop_doubles(ID *id, const char *key, const double *values, const int count)
{
  prop_add(id,
           blender::bke::idprop::create(key, blender::Span<double>(values, count)).release());
}

static void on_color_rgb(const ON_Color &color, float rgb[3])
{
  rgb[0] = float(color.FractionRed());
  rgb[1] = float(color.FractionGreen());
  rgb[2] = float(color.FractionBlue());
}

static void uuid_to_buf(const ON_UUID &id, char *dst, const size_t dst_len)
{
  if (ON_UuidIsNil(id)) {
    BLI_strncpy_utf8(dst, "", dst_len);
    return;
  }
  char buf[40];
  ON_UuidToString(id, buf);
  BLI_strncpy_utf8(dst, buf, dst_len);
}

static double vec_dot(const ON_3dVector &a, const ON_3dVector &b)
{
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

static void mat_from_axes(float mat[4][4],
                          const ON_3dPoint &origin,
                          const ON_3dVector &x_axis,
                          const ON_3dVector &y_axis,
                          const ON_3dVector &z_axis)
{
  mat[0][0] = float(x_axis.x);
  mat[0][1] = float(x_axis.y);
  mat[0][2] = float(x_axis.z);
  mat[0][3] = 0.0f;
  mat[1][0] = float(y_axis.x);
  mat[1][1] = float(y_axis.y);
  mat[1][2] = float(y_axis.z);
  mat[1][3] = 0.0f;
  mat[2][0] = float(z_axis.x);
  mat[2][1] = float(z_axis.y);
  mat[2][2] = float(z_axis.z);
  mat[2][3] = 0.0f;
  mat[3][0] = float(origin.x);
  mat[3][1] = float(origin.y);
  mat[3][2] = float(origin.z);
  mat[3][3] = 1.0f;
}

static void apply_on_xform(Object *ob, const ON_Xform &xform)
{
  float mat[4][4];
  for (int row = 0; row < 4; row++) {
    for (int col = 0; col < 4; col++) {
      /* OpenNURBS multiplies column vectors on the left. Blender stores the transpose. */
      mat[row][col] = float(xform.m_xform[col][row]);
    }
  }
  BKE_object_apply_mat4(ob, mat, false, false);
}

static bool axes_for_light(const ON_3dVector &direction,
                           const ON_3dVector *length_axis,
                           ON_3dVector &x_axis,
                           ON_3dVector &y_axis,
                           ON_3dVector &z_axis)
{
  ON_3dVector emit = direction;
  if (!emit.Unitize()) {
    emit = ON_3dVector(0.0, 0.0, -1.0);
  }
  /* Blender lamps emit along local -Z. */
  z_axis = ON_3dVector(-emit.x, -emit.y, -emit.z);
  if (length_axis != nullptr && length_axis->Length() > 1.0e-12) {
    x_axis = *length_axis;
    if (!x_axis.Unitize()) {
      x_axis = ON_3dVector(1.0, 0.0, 0.0);
    }
  }
  else {
    ON_3dVector up(0.0, 0.0, 1.0);
    if (fabs(vec_dot(z_axis, up)) > 0.9) {
      up = ON_3dVector(1.0, 0.0, 0.0);
    }
    x_axis = ON_CrossProduct(up, z_axis);
    if (!x_axis.Unitize()) {
      x_axis = ON_3dVector(1.0, 0.0, 0.0);
    }
  }
  y_axis = ON_CrossProduct(z_axis, x_axis);
  if (!y_axis.Unitize()) {
    return false;
  }
  x_axis = ON_CrossProduct(y_axis, z_axis);
  x_axis.Unitize();
  return true;
}

static const char *object_mode_name(const ON::object_mode mode)
{
  switch (mode) {
    case ON::normal_object:
      return "normal";
    case ON::hidden_object:
      return "hidden";
    case ON::locked_object:
      return "locked";
    case ON::idef_object:
      return "idef";
    default:
      return "unknown";
  }
}

static const char *color_source_name(const ON::object_color_source source)
{
  switch (source) {
    case ON::color_from_layer:
      return "layer";
    case ON::color_from_object:
      return "object";
    case ON::color_from_material:
      return "material";
    case ON::color_from_parent:
      return "parent";
    default:
      return "unknown";
  }
}

static const char *material_source_name(const ON::object_material_source source)
{
  switch (source) {
    case ON::material_from_layer:
      return "layer";
    case ON::material_from_object:
      return "object";
    case ON::material_from_parent:
      return "parent";
    default:
      return "unknown";
  }
}

static const char *linetype_source_name(const ON::object_linetype_source source)
{
  switch (source) {
    case ON::linetype_from_layer:
      return "layer";
    case ON::linetype_from_object:
      return "object";
    case ON::linetype_from_parent:
      return "parent";
    default:
      return "unknown";
  }
}

static const char *plot_color_source_name(const ON::plot_color_source source)
{
  switch (source) {
    case ON::plot_color_from_layer:
      return "layer";
    case ON::plot_color_from_object:
      return "object";
    case ON::plot_color_from_display:
      return "display";
    case ON::plot_color_from_parent:
      return "parent";
    default:
      return "unknown";
  }
}

static const char *plot_weight_source_name(const ON::plot_weight_source source)
{
  switch (source) {
    case ON::plot_weight_from_layer:
      return "layer";
    case ON::plot_weight_from_object:
      return "object";
    case ON::plot_weight_from_parent:
      return "parent";
    default:
      return "unknown";
  }
}

static const char *active_space_name(const ON::active_space space)
{
  switch (space) {
    case ON::model_space:
      return "model";
    case ON::page_space:
      return "page";
    default:
      return "unset";
  }
}

static const char *annotation_type_name(const ON::AnnotationType type)
{
  switch (type) {
    case ON::AnnotationType::Aligned:
      return "aligned";
    case ON::AnnotationType::Angular:
      return "angular";
    case ON::AnnotationType::Diameter:
      return "diameter";
    case ON::AnnotationType::Radius:
      return "radius";
    case ON::AnnotationType::Rotated:
      return "rotated";
    case ON::AnnotationType::Ordinate:
      return "ordinate";
    case ON::AnnotationType::ArcLen:
      return "arclength";
    case ON::AnnotationType::CenterMark:
      return "centermark";
    case ON::AnnotationType::Text:
      return "text";
    case ON::AnnotationType::Leader:
      return "leader";
    case ON::AnnotationType::Angular3pt:
      return "angular3pt";
    default:
      return "unset";
  }
}

static const char *light_style_name(const ON::light_style style)
{
  switch (style) {
    case ON::camera_directional_light:
      return "camera_directional";
    case ON::camera_point_light:
      return "camera_point";
    case ON::camera_spot_light:
      return "camera_spot";
    case ON::world_directional_light:
      return "world_directional";
    case ON::world_point_light:
      return "world_point";
    case ON::world_spot_light:
      return "world_spot";
    case ON::ambient_light:
      return "ambient";
    case ON::world_linear_light:
      return "world_linear";
    case ON::world_rectangular_light:
      return "world_rectangular";
    default:
      return "unknown";
  }
}

static const char *geometry_class_name(const ON_Object *object)
{
  if (object != nullptr && object->ClassId() != nullptr && object->ClassId()->ClassName() != nullptr &&
      object->ClassId()->ClassName()[0] != '\0')
  {
    return object->ClassId()->ClassName();
  }
  return "UnknownGeometry";
}

static void set_font_text(Curve *cu, const char *text)
{
  if (text == nullptr || text[0] == '\0') {
    text = " ";
  }
  size_t len_bytes = 0;
  const size_t len_char32 = BLI_strlen_utf8_ex(text, &len_bytes);
  MEM_SAFE_FREE(cu->str);
  MEM_SAFE_FREE(cu->strinfo);
  cu->str = MEM_malloc_arrayN<char>(len_bytes + 1, "rhino_font");
  memcpy(cu->str, text, len_bytes + 1);
  cu->len = int(len_bytes);
  cu->len_char32 = int(len_char32);
  cu->pos = int(len_char32);
  cu->strinfo = MEM_calloc_arrayN<CharInfo>(len_char32 + 1, "rhino_font_info");
}

static Nurb *nurb_from_on_curve(const ON_Curve *curve)
{
  if (curve == nullptr) {
    return nullptr;
  }
  ON_NurbsCurve nc;
  if (curve->GetNurbForm(nc) != 0) {
    bool knot_fallback = false;
    return nurb_from_curve(nc, &knot_fallback);
  }
  const ON_Interval domain = curve->Domain();
  if (!domain.IsIncreasing()) {
    return nullptr;
  }
  std::vector<ON_3dPoint> points;
  points.reserve(24);
  for (int i = 0; i < 24; i++) {
    const double t = domain.ParameterAt(double(i) / 23.0);
    ON_3dPoint point;
    if (!curve->EvPoint(t, point)) {
      continue;
    }
    if (!points.empty() && points.back().DistanceTo(point) < 1.0e-8) {
      continue;
    }
    points.push_back(point);
  }
  return nurb_polyline(points.empty() ? nullptr : points.data(), int(points.size()));
}

static void push_poly(std::vector<std::vector<ON_3dPoint>> &polys, const std::vector<ON_3dPoint> &points)
{
  std::vector<ON_3dPoint> clean;
  for (const ON_3dPoint &point : points) {
    if (!clean.empty() && clean.back().DistanceTo(point) < 1.0e-8) {
      continue;
    }
    clean.push_back(point);
  }
  if (clean.size() >= 2) {
    polys.push_back(clean);
  }
}

static void push_seg(std::vector<std::vector<ON_3dPoint>> &polys, const ON_3dPoint &a, const ON_3dPoint &b)
{
  std::vector<ON_3dPoint> points;
  points.push_back(a);
  points.push_back(b);
  push_poly(polys, points);
}

static int on_mesh_face_corners(const ON_MeshFace &face, const int vertex_count, int *corners)
{
  const int declared = (face.vi[2] == face.vi[3]) ? 3 : 4;
  int unique = 0;
  int previous = -1;
  for (int i = 0; i < declared; i++) {
    const int index = face.vi[i];
    if (index < 0 || index >= vertex_count) {
      return 0;
    }
    if (index == previous) {
      continue;
    }
    corners[unique++] = index;
    previous = index;
  }
  if (unique >= 2 && corners[0] == corners[unique - 1]) {
    unique--;
  }
  return (unique >= 3) ? unique : 0;
}

struct RhinoLayerSlot {
  int index;
  ON_UUID id;
  ON_UUID parent_id;
  Collection *collection;
  bool visible;
  bool locked;
  bool persistent_visibility;
  float color[3];
  int material_index;
  int linetype_index;
  double plot_weight;
  char name[256];
  char viewport_visibility[512];
};

struct RhinoMaterialSlot {
  int index;
  Material *material;
  float diffuse[3];
  char name[256];
};

struct RhinoBlockSlot {
  ON_UUID id;
  Collection *collection;
};

struct RhinoObjectBlock {
  ON_UUID object_id;
  Collection *collection;
};

struct RhinoSkipItem {
  char name[64];
  int count;
};

struct RhinoImport {
  bContext *C;
  Main *bmain;
  Scene *scene;
  ViewLayer *view_layer;
  ReportList *reports;
  const ONX_Model *model;
  int imported;
  std::vector<RhinoLayerSlot> layers;
  std::vector<RhinoMaterialSlot> materials;
  std::vector<RhinoBlockSlot> blocks;
  std::vector<RhinoObjectBlock> object_blocks;
  std::vector<ON_UUID> seen_components;
  std::vector<RhinoSkipItem> skips;
  Collection *orphan_blocks;

  RhinoImport(bContext *context, ReportList *report_list, const ONX_Model *source_model)
      : C(context),
        bmain(CTX_data_main(context)),
        scene(CTX_data_scene(context)),
        view_layer(CTX_data_view_layer(context)),
        reports(report_list),
        model(source_model),
        imported(0),
        orphan_blocks(nullptr)
  {
  }

  void skip_type(const char *name);
  bool seen_component(const ON_UUID &id);
  RhinoLayerSlot *find_layer(const int index);
  Material *find_material(const int index, float diffuse[3], char *name, const size_t name_len);
  Collection *block_for_object(const ON_UUID &object_id);
  Collection *block_for_definition(const ON_UUID &definition_id);
  Collection *orphan_block_collection();
  void build_layers();
  void build_materials();
  void build_blocks();
  Object *add_object(ObjectType type, const char *name);
  void adopt(Object *ob, const ON_3dmObjectAttributes *attr, const char *geometry);
  void import_component(const ON_ModelComponentReference &reference);
  void import_all();
  void report() const;
};

void RhinoImport::skip_type(const char *name)
{
  if (name == nullptr || name[0] == '\0') {
    name = "Unknown";
  }
  for (RhinoSkipItem &item : skips) {
    if (STREQ(item.name, name)) {
      item.count++;
      return;
    }
  }
  RhinoSkipItem item{};
  BLI_strncpy(item.name, name, sizeof(item.name));
  item.count = 1;
  skips.push_back(item);
}

bool RhinoImport::seen_component(const ON_UUID &id)
{
  if (ON_UuidIsNil(id)) {
    return false;
  }
  for (const ON_UUID &seen : seen_components) {
    if (ON_UuidCompare(seen, id) == 0) {
      return true;
    }
  }
  seen_components.push_back(id);
  return false;
}

RhinoLayerSlot *RhinoImport::find_layer(const int index)
{
  for (RhinoLayerSlot &layer : layers) {
    if (layer.index == index) {
      return &layer;
    }
  }
  return nullptr;
}

Material *RhinoImport::find_material(const int index,
                                    float diffuse[3],
                                    char *name,
                                    const size_t name_len)
{
  for (const RhinoMaterialSlot &slot : materials) {
    if (slot.index == index) {
      if (diffuse != nullptr) {
        copy_v3_v3(diffuse, slot.diffuse);
      }
      if (name != nullptr) {
        BLI_strncpy_utf8(name, slot.name, name_len);
      }
      return slot.material;
    }
  }
  return nullptr;
}

Collection *RhinoImport::block_for_object(const ON_UUID &object_id)
{
  if (ON_UuidIsNil(object_id)) {
    return nullptr;
  }
  for (const RhinoObjectBlock &block : object_blocks) {
    if (ON_UuidCompare(block.object_id, object_id) == 0) {
      return block.collection;
    }
  }
  return nullptr;
}

Collection *RhinoImport::block_for_definition(const ON_UUID &definition_id)
{
  if (ON_UuidIsNil(definition_id)) {
    return nullptr;
  }
  for (const RhinoBlockSlot &block : blocks) {
    if (ON_UuidCompare(block.id, definition_id) == 0) {
      return block.collection;
    }
  }
  return nullptr;
}

Collection *RhinoImport::orphan_block_collection()
{
  if (orphan_blocks == nullptr) {
    orphan_blocks = BKE_collection_add(bmain, nullptr, "RhinoBlocks");
    id_fake_user_set(&orphan_blocks->id);
    prop_string(&orphan_blocks->id, "rhino_block_name", "RhinoBlocks");
  }
  return orphan_blocks;
}

static void layer_viewport_visibility(const ON_Layer &layer, char *dst, const size_t dst_len)
{
  dst[0] = '\0';
  ON_SimpleArray<ON_UUID> ids;
  layer.GetPerViewportVisibilityViewportIds(ids);
  for (int i = 0; i < ids.Count(); i++) {
    char id_buf[40];
    char piece[80];
    ON_UuidToString(ids[i], id_buf);
    BLI_snprintf_utf8(piece,
                      sizeof(piece),
                      "%s%s=%d",
                      dst[0] ? ";" : "",
                      id_buf,
                      layer.PerViewportIsVisible(ids[i]) ? 1 : 0);
    if (strlen(dst) + strlen(piece) + 1 >= dst_len) {
      break;
    }
    BLI_strncat({dst, int64_t(dst_len)}, piece);
  }
}

void RhinoImport::build_layers()
{
  ONX_ModelComponentIterator iterator(*model, ON_ModelComponent::Type::Layer);
  for (ON_ModelComponentReference reference = iterator.FirstComponentReference(); !reference.IsEmpty();
       reference = iterator.NextComponentReference())
  {
    const ON_Layer *layer = ON_Layer::Cast(reference.ModelComponent());
    if (layer == nullptr) {
      continue;
    }
    RhinoLayerSlot slot{};
    slot.index = layer->Index();
    slot.id = layer->Id();
    slot.parent_id = layer->ParentLayerId();
    slot.visible = layer->IsVisible();
    slot.locked = layer->IsLocked();
    slot.persistent_visibility = layer->PersistentVisibility();
    on_color_rgb(layer->Color(), slot.color);
    slot.material_index = layer->RenderMaterialIndex();
    slot.linetype_index = layer->LinetypeIndex();
    slot.plot_weight = layer->PlotWeight();
    name_from_wide(slot.name, sizeof(slot.name), layer->Name(), "RhinoLayer");
    layer_viewport_visibility(*layer, slot.viewport_visibility, sizeof(slot.viewport_visibility));
    slot.collection = BKE_collection_add(bmain, nullptr, slot.name);
    if (!slot.visible) {
      slot.collection->flag |= COLLECTION_HIDE_VIEWPORT | COLLECTION_HIDE_RENDER;
    }
    if (slot.locked) {
      slot.collection->flag |= COLLECTION_HIDE_SELECT;
    }
    ID *id = &slot.collection->id;
    prop_string(id, "rhino_layer_name", slot.name);
    prop_int(id, "rhino_layer_index", slot.index);
    prop_bool(id, "rhino_layer_visible", slot.visible);
    prop_bool(id, "rhino_layer_locked", slot.locked);
    prop_floats(id, "rhino_layer_color", slot.color, 3);
    char parent_buf[40];
    uuid_to_buf(slot.parent_id, parent_buf, sizeof(parent_buf));
    prop_string(id, "rhino_parent_layer_id", parent_buf);
    char id_buf[40];
    uuid_to_buf(slot.id, id_buf, sizeof(id_buf));
    prop_string(id, "rhino_layer_id", id_buf);
    prop_int(id, "rhino_layer_render_material_index", slot.material_index);
    prop_bool(id, "rhino_persistent_visibility", slot.persistent_visibility);
    prop_string(id, "rhino_viewport_visibility", slot.viewport_visibility);
    prop_double(id, "rhino_plot_weight_mm", slot.plot_weight);
    prop_int(id, "rhino_linetype_index", slot.linetype_index);
    layers.push_back(slot);
  }

  for (RhinoLayerSlot &slot : layers) {
    Collection *parent = scene->master_collection;
    if (!ON_UuidIsNil(slot.parent_id)) {
      for (RhinoLayerSlot &other : layers) {
        if (&other != &slot && ON_UuidCompare(other.id, slot.parent_id) == 0) {
          parent = other.collection;
          break;
        }
      }
    }
    if (!BKE_collection_child_add(bmain, parent, slot.collection) && parent != scene->master_collection) {
      BKE_collection_child_add(bmain, scene->master_collection, slot.collection);
    }
  }
}

static void material_set_diffuse(Material *material, const float rgb[3])
{
  material->r = rgb[0];
  material->g = rgb[1];
  material->b = rgb[2];
  material->a = 1.0f;
  if (material->nodetree == nullptr) {
    return;
  }
    for (bNode &node_ref : listbase_typed<bNode>(material->nodetree->nodes)) {
    bNode * node = &node_ref;
    if (!STREQ(node->idname, "ShaderNodeBsdfPrincipled")) {
      continue;
    }
    bNodeSocket *socket = blender::bke::node_find_socket(*node, SOCK_IN, "Base Color"_ustr);
    if (socket == nullptr || socket->default_value == nullptr) {
      continue;
    }
    float *value = static_cast<bNodeSocketValueRGBA *>(socket->default_value)->value;
    value[0] = rgb[0];
    value[1] = rgb[1];
    value[2] = rgb[2];
    value[3] = 1.0f;
  }
}

void RhinoImport::build_materials()
{
  ONX_ModelComponentIterator iterator(*model, ON_ModelComponent::Type::RenderMaterial);
  for (ON_ModelComponentReference reference = iterator.FirstComponentReference(); !reference.IsEmpty();
       reference = iterator.NextComponentReference())
  {
    const ON_Material *source = ON_Material::Cast(reference.ModelComponent());
    if (source == nullptr) {
      continue;
    }
    RhinoMaterialSlot slot{};
    slot.index = source->Index();
    on_color_rgb(source->Diffuse(), slot.diffuse);
    name_from_wide(slot.name, sizeof(slot.name), source->Name(), "RhinoMaterial");
    Material *material = nullptr;
    if (Material *defaults = BKE_material_default_surface()) {
      material = reinterpret_cast<Material *>(BKE_id_copy(bmain, &defaults->id));
    }
    if (material == nullptr) {
      material = BKE_material_add(bmain, slot.name);
    }
    else {
      BKE_id_rename(*bmain, material->id, slot.name);
    }
    id_us_min(&material->id);
    material_set_diffuse(material, slot.diffuse);
    id_fake_user_set(&material->id);
    prop_string(&material->id, "rhino_material_name", slot.name);
    prop_int(&material->id, "rhino_material_index", slot.index);
    prop_floats(&material->id, "rhino_diffuse", slot.diffuse, 3);
    slot.material = material;
    materials.push_back(slot);
  }
}

void RhinoImport::build_blocks()
{
  ONX_ModelComponentIterator iterator(*model, ON_ModelComponent::Type::InstanceDefinition);
  for (ON_ModelComponentReference reference = iterator.FirstComponentReference(); !reference.IsEmpty();
       reference = iterator.NextComponentReference())
  {
    const ON_InstanceDefinition *definition = ON_InstanceDefinition::Cast(reference.ModelComponent());
    if (definition == nullptr) {
      continue;
    }
    char raw_name[MAX_ID_NAME];
    char collection_name[MAX_ID_NAME];
    name_from_wide(raw_name, sizeof(raw_name), definition->Name(), "RhinoBlock");
    BLI_snprintf_utf8(collection_name, sizeof(collection_name), "Block_%s", raw_name);
    /* Not linked into the scene, so definition geometry is not a second visible copy.
     * Do not set hide_viewport: that flag also suppresses instance_collection drawing. */
    Collection *collection = BKE_collection_add(bmain, nullptr, collection_name);
    id_fake_user_set(&collection->id);
    char id_buf[40];
    uuid_to_buf(definition->Id(), id_buf, sizeof(id_buf));
    prop_string(&collection->id, "rhino_block_name", raw_name);
    prop_string(&collection->id, "rhino_block_id", id_buf);
    prop_wide(&collection->id, "rhino_block_description", definition->Description());
    prop_int(&collection->id, "rhino_block_update_type", int(definition->InstanceDefinitionType()));
    const ON_SimpleArray<ON_UUID> &geometry_ids = definition->InstanceGeometryIdList();
    prop_int(&collection->id, "rhino_block_object_count", geometry_ids.Count());
    for (int i = 0; i < geometry_ids.Count(); i++) {
      RhinoObjectBlock object_block;
      object_block.object_id = geometry_ids[i];
      object_block.collection = collection;
      object_blocks.push_back(object_block);
    }
    RhinoBlockSlot block;
    block.id = definition->Id();
    block.collection = collection;
    blocks.push_back(block);
  }
}

Object *RhinoImport::add_object(const ObjectType type, const char *name)
{
  return BKE_object_add(bmain, scene, view_layer, type, name);
}

static void linetype_name_from_index(const ONX_Model &model, const int index, char *dst, const size_t dst_len)
{
  dst[0] = '\0';
  if (index < 0) {
    return;
  }
  const ON_ModelComponentReference reference = model.LinePatternFromIndex(index);
  const ON_Linetype *linetype = ON_Linetype::Cast(reference.ModelComponent());
  if (linetype != nullptr) {
    name_from_wide(dst, dst_len, linetype->Name(), "");
  }
}

static void group_list_string(const ONX_Model &model, const ON_3dmObjectAttributes &attr, char *dst, const size_t dst_len)
{
  dst[0] = '\0';
  const int count = attr.GroupCount();
  const int *groups = attr.GroupList();
  if (count <= 0 || groups == nullptr) {
    return;
  }
  for (int i = 0; i < count; i++) {
    char piece[160];
    char group_name[96];
    group_name[0] = '\0';
    const ON_ModelComponentReference reference = model.ComponentFromIndex(ON_ModelComponent::Type::Group, groups[i]);
    const ON_Group *group = ON_Group::Cast(reference.ModelComponent());
    if (group != nullptr) {
      name_from_wide(group_name, sizeof(group_name), group->Name(), "");
    }
    BLI_snprintf_utf8(piece, sizeof(piece), "%s%d:%s", dst[0] ? "," : "", groups[i], group_name);
    if (strlen(dst) + strlen(piece) + 1 >= dst_len) {
      break;
    }
    BLI_strncat({dst, int64_t(dst_len)}, piece);
  }
}

void RhinoImport::adopt(Object *ob, const ON_3dmObjectAttributes *attr, const char *geometry)
{
  if (ob == nullptr) {
    return;
  }
  ID *id = &ob->id;
  prop_string(id, "rhino_geometry", geometry ? geometry : "");

  RhinoLayerSlot *layer = (attr != nullptr) ? find_layer(attr->m_layer_index) : nullptr;
  const bool idef = attr != nullptr && attr->Mode() == ON::idef_object;
  if (idef) {
    Collection *block = block_for_object(attr->m_uuid);
    if (block == nullptr) {
      block = orphan_block_collection();
    }
    if (BKE_collection_object_add_notest(bmain, block, ob)) {
      BKE_scene_collections_object_remove(bmain, scene, ob, false);
    }
  }
  else {
    Collection *destination = (layer != nullptr) ? layer->collection : scene->master_collection;
    BKE_collection_object_move(bmain, scene, destination, nullptr, ob);
  }

  const bool object_hidden = attr != nullptr &&
                             (attr->Mode() == ON::hidden_object ||
                              (attr->Mode() != ON::idef_object && !attr->IsVisible()));
  if (object_hidden) {
    ob->visibility_flag |= OB_HIDE_VIEWPORT | OB_HIDE_RENDER;
  }
  const bool object_locked = (attr != nullptr && attr->Mode() == ON::locked_object) ||
                             (layer != nullptr && layer->locked);
  if (object_locked) {
    ob->visibility_flag |= OB_HIDE_SELECT;
  }

  float layer_color[3] = {0.0f, 0.0f, 0.0f};
  float object_color[3] = {0.0f, 0.0f, 0.0f};
  float plot_color[3] = {0.0f, 0.0f, 0.0f};
  float material_diffuse[3] = {0.8f, 0.8f, 0.8f};
  char layer_name[256] = "";
  char parent_id[40] = "";
  char object_uuid[40] = "";
  char linetype_name[256] = "";
  char material_name[256] = "";
  char viewport_visibility[512] = "";
  int layer_index = -1;
  int layer_material = -1;
  int material_index = -1;
  bool layer_visible = true;
  bool layer_locked = false;
  bool persistent_visibility = true;
  bool object_visible = true;
  const char *mode_name = "none";
  const char *color_source = "unset";
  const char *material_source = "unset";
  const char *linetype_source = "unset";
  const char *plot_color_source = "unset";
  const char *plot_weight_source = "unset";
  int linetype_index = -1;
  double plot_weight = 0.0;
  if (layer != nullptr) {
    layer_index = layer->index;
    layer_visible = layer->visible;
    layer_locked = layer->locked;
    persistent_visibility = layer->persistent_visibility;
    layer_material = layer->material_index;
    copy_v3_v3(layer_color, layer->color);
    BLI_strncpy_utf8(layer_name, layer->name, sizeof(layer_name));
    uuid_to_buf(layer->parent_id, parent_id, sizeof(parent_id));
    BLI_strncpy_utf8(viewport_visibility, layer->viewport_visibility, sizeof(viewport_visibility));
  }
  if (attr != nullptr) {
    mode_name = object_mode_name(attr->Mode());
    object_visible = attr->IsVisible();
    color_source = color_source_name(attr->ColorSource());
    material_source = material_source_name(attr->MaterialSource());
    linetype_source = linetype_source_name(attr->LinetypeSource());
    plot_color_source = plot_color_source_name(attr->PlotColorSource());
    plot_weight_source = plot_weight_source_name(attr->PlotWeightSource());
    on_color_rgb(attr->m_color, object_color);
    on_color_rgb(attr->m_plot_color, plot_color);
    material_index = attr->m_material_index;
    linetype_index = attr->m_linetype_index;
    plot_weight = attr->m_plot_weight_mm;
    uuid_to_buf(attr->m_uuid, object_uuid, sizeof(object_uuid));
    linetype_name_from_index(*model, linetype_index, linetype_name, sizeof(linetype_name));
    if (layer_index < 0) {
      layer_index = attr->m_layer_index;
    }
  }

  float display_color[3];
  copy_v3_v3(display_color, layer_color);
  if (attr != nullptr && attr->ColorSource() == ON::color_from_object) {
    copy_v3_v3(display_color, object_color);
  }
  else if (attr != nullptr && attr->ColorSource() == ON::color_from_material) {
    int resolved_material = material_index;
    if (find_material(resolved_material, material_diffuse, nullptr, 0) != nullptr) {
      copy_v3_v3(display_color, material_diffuse);
    }
    else {
      copy_v3_v3(display_color, object_color);
    }
  }
  copy_v3_v3(ob->color, display_color);
  ob->color[3] = 1.0f;

  int assign_index = -1;
  if (attr != nullptr) {
    if (attr->MaterialSource() == ON::material_from_object) {
      assign_index = attr->m_material_index;
    }
    else if (attr->MaterialSource() == ON::material_from_layer) {
      assign_index = layer_material;
    }
  }
  Material *assigned = find_material(assign_index, nullptr, material_name, sizeof(material_name));
  if (assigned != nullptr &&
      ELEM(ob->type, OB_MESH, OB_CURVES_LEGACY, OB_SURF, OB_FONT, OB_POINTCLOUD))
  {
    BKE_object_material_assign(bmain, ob, assigned, 1, BKE_MAT_ASSIGN_OBDATA);
  }

  prop_string(id, "rhino_layer_name", layer_name);
  prop_int(id, "rhino_layer_index", layer_index);
  prop_bool(id, "rhino_layer_visible", layer_visible);
  prop_bool(id, "rhino_layer_locked", layer_locked);
  prop_floats(id, "rhino_layer_color", layer_color, 3);
  prop_string(id, "rhino_parent_layer_id", parent_id);
  prop_int(id, "rhino_layer_render_material_index", layer_material);
  prop_string(id, "rhino_object_mode", mode_name);
  prop_bool(id, "rhino_object_visible", object_visible);
  prop_string(id, "rhino_color_source", color_source);
  prop_floats(id, "rhino_object_color", object_color, 3);
  prop_floats(id, "rhino_display_color", display_color, 3);
  prop_int(id, "rhino_material_index", material_index);
  prop_string(id, "rhino_material_source", material_source);
  prop_string(id, "rhino_material_name", material_name);
  prop_int(id, "rhino_linetype_index", linetype_index);
  prop_string(id, "rhino_linetype_source", linetype_source);
  prop_string(id, "rhino_linetype_name", linetype_name);
  prop_floats(id, "rhino_plot_color", plot_color, 3);
  prop_string(id, "rhino_plot_color_source", plot_color_source);
  prop_double(id, "rhino_plot_weight_mm", plot_weight);
  prop_string(id, "rhino_plot_weight_source", plot_weight_source);
  prop_string(id, "rhino_viewport_visibility", viewport_visibility);
  prop_bool(id, "rhino_persistent_visibility", persistent_visibility);
  prop_string(id, "rhino_object_uuid", object_uuid);
  if (attr != nullptr) {
    prop_wide(id, "rhino_url", attr->m_url);
    prop_int(id, "rhino_display_order", attr->m_display_order);
    prop_int(id, "rhino_wire_density", attr->m_wire_density);
    prop_int(id, "rhino_decoration", int(attr->m_object_decoration));
    prop_string(id, "rhino_active_space", active_space_name(attr->m_space));
    char viewport_id[40];
    uuid_to_buf(attr->m_viewport_id, viewport_id, sizeof(viewport_id));
    prop_string(id, "rhino_viewport_id", viewport_id);
    char groups[1024];
    group_list_string(*model, *attr, groups, sizeof(groups));
    prop_string(id, "rhino_groups", groups);
  }

  DEG_id_tag_update(&ob->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
  if (ob->data != nullptr) {
    DEG_id_tag_update(static_cast<ID *>(ob->data), ID_RECALC_GEOMETRY);
  }
  imported++;
}

static void pointcloud_set_color(PointCloud *pointcloud, const float rgb[3])
{
  if (pointcloud == nullptr || pointcloud->totpoint <= 0) {
    return;
  }
  blender::bke::SpanAttributeWriter<blender::ColorGeometry4f> colors =
      pointcloud->attributes_for_write().lookup_or_add_for_write_only_span<blender::ColorGeometry4f>(
          "color", blender::bke::AttrDomain::Point);
  if (!colors) {
    return;
  }
  for (int i = 0; i < pointcloud->totpoint; i++) {
    colors.span[i] = blender::ColorGeometry4f(rgb[0], rgb[1], rgb[2], 1.0f);
  }
  colors.finish();
}

static Object *object_from_on_mesh(RhinoImport &importer, const ON_Mesh &source, const char *name)
{
  const int vertex_count = source.VertexCount();
  const int face_count = source.FaceCount();
  std::vector<int> corner_counts(size_t(face_count > 0 ? face_count : 0), 0);
  int corners_num = 0;
  int faces_num = 0;
  for (int face_index = 0; face_index < face_count; face_index++) {
    int corners[4];
    const int count = on_mesh_face_corners(source.m_F[face_index], vertex_count, corners);
    if (count < 3) {
      continue;
    }
    corner_counts[size_t(face_index)] = count;
    corners_num += count;
    faces_num++;
  }

  Object *ob = importer.add_object(OB_MESH, name);
  Mesh *mesh = BKE_mesh_new_nomain(vertex_count > 0 ? vertex_count : 0, 0, faces_num, corners_num);
  if (vertex_count > 0) {
    blender::MutableSpan<blender::float3> positions = mesh->vert_positions_for_write();
    for (int i = 0; i < vertex_count; i++) {
      const ON_3fPoint &point = source.m_V[i];
      positions[i] = blender::float3(point.x, point.y, point.z);
    }
  }
  if (faces_num > 0) {
    blender::MutableSpan<int> offsets = mesh->face_offsets_for_write();
    blender::MutableSpan<int> corner_verts = mesh->corner_verts_for_write();
    int corner = 0;
    int out_face = 0;
    for (int face_index = 0; face_index < face_count; face_index++) {
      const int count = corner_counts[size_t(face_index)];
      if (count < 3) {
        continue;
      }
      int corners[4];
      on_mesh_face_corners(source.m_F[face_index], vertex_count, corners);
      offsets[out_face++] = corner;
      for (int k = 0; k < count; k++) {
        corner_verts[corner++] = corners[k];
      }
    }
    offsets[out_face] = corner;
  }
  blender::bke::mesh_calc_edges(*mesh, false, false);

  if (source.HasVertexNormals() && source.m_N.Count() == vertex_count && vertex_count > 0) {
    std::vector<blender::float3> normals;
    normals.resize(size_t(vertex_count));
    for (int i = 0; i < vertex_count; i++) {
      const ON_3fVector &normal = source.m_N[i];
      normals[size_t(i)] = blender::float3(normal.x, normal.y, normal.z);
    }
    blender::bke::mesh_set_custom_normals_from_verts_normalized(*mesh, normals);
  }
  else if (source.HasFaceNormals() && faces_num > 0) {
    std::vector<blender::float3> corner_normals;
    corner_normals.reserve(size_t(corners_num));
    for (int face_index = 0; face_index < face_count; face_index++) {
      const int count = corner_counts[size_t(face_index)];
      if (count < 3 || face_index >= source.m_FN.Count()) {
        if (count >= 3) {
          for (int k = 0; k < count; k++) {
            corner_normals.push_back(blender::float3(0.0f, 0.0f, 1.0f));
          }
        }
        continue;
      }
      const ON_3fVector &normal = source.m_FN[face_index];
      for (int k = 0; k < count; k++) {
        corner_normals.push_back(blender::float3(normal.x, normal.y, normal.z));
      }
    }
    if (int(corner_normals.size()) == mesh->corners_num) {
      blender::bke::mesh_set_custom_normals(*mesh, corner_normals);
    }
  }
  blender::bke::mesh_smooth_set(*mesh, true);

  if (source.HasVertexColors() && source.m_C.Count() == vertex_count && vertex_count > 0) {
    blender::bke::SpanAttributeWriter<blender::ColorGeometry4f> colors =
        mesh->attributes_for_write().lookup_or_add_for_write_only_span<blender::ColorGeometry4f>(
            "color", blender::bke::AttrDomain::Point);
    if (colors) {
      for (int i = 0; i < vertex_count; i++) {
        float rgb[3];
        on_color_rgb(source.m_C[i], rgb);
        colors.span[i] = blender::ColorGeometry4f(rgb[0], rgb[1], rgb[2], 1.0f);
      }
      colors.finish();
      if (mesh->default_color_attribute == nullptr) {
        mesh->default_color_attribute = BLI_strdup("color");
      }
      if (mesh->active_color_attribute == nullptr) {
        mesh->active_color_attribute = BLI_strdup("color");
      }
    }
  }

  BKE_mesh_nomain_to_mesh(mesh, id_cast<Mesh *>(ob->data), ob);
  prop_int(&ob->id, "rhino_mesh_vertices", vertex_count);
  prop_int(&ob->id, "rhino_mesh_faces", faces_num);
  prop_int(&ob->id, "rhino_mesh_ngons", source.NgonCount());
  prop_bool(&ob->id, "rhino_mesh_vertex_normals", source.HasVertexNormals());
  prop_bool(&ob->id, "rhino_mesh_face_normals", source.HasFaceNormals());
  return ob;
}

static int import_points(RhinoImport &importer,
                         const ON_Geometry *geo,
                         const char *name,
                         const ON_3dmObjectAttributes *attr)
{
  if (const ON_PointCloud *cloud = ON_PointCloud::Cast(geo)) {
    const int count = cloud->PointCount() > 0 ? cloud->PointCount() : 0;
    Object *ob = importer.add_object(OB_POINTCLOUD, name);
    PointCloud *pointcloud = BKE_pointcloud_new_nomain(PointCloudType::Points, count);
    blender::MutableSpan<blender::float3> positions = pointcloud->positions_for_write();
    for (int i = 0; i < count; i++) {
      const ON_3dPoint &point = cloud->m_P[i];
      positions[i] = blender::float3(float(point.x), float(point.y), float(point.z));
    }
    const bool has_colors = cloud->HasPointColors();
    if (has_colors) {
      blender::bke::SpanAttributeWriter<blender::ColorGeometry4f> colors =
          pointcloud->attributes_for_write()
              .lookup_or_add_for_write_only_span<blender::ColorGeometry4f>(
                  "color", blender::bke::AttrDomain::Point);
      if (colors) {
        for (int i = 0; i < count; i++) {
          float rgb[3];
          on_color_rgb(cloud->m_C[i], rgb);
          colors.span[i] = blender::ColorGeometry4f(rgb[0], rgb[1], rgb[2], 1.0f);
        }
        colors.finish();
      }
    }
    if (cloud->HasPointNormals()) {
      blender::bke::SpanAttributeWriter<blender::float3> normals =
          pointcloud->attributes_for_write().lookup_or_add_for_write_only_span<blender::float3>(
              "rhino_normal", blender::bke::AttrDomain::Point);
      if (normals) {
        for (int i = 0; i < count; i++) {
          const ON_3dVector &normal = cloud->m_N[i];
          normals.span[i] = blender::float3(float(normal.x), float(normal.y), float(normal.z));
        }
        normals.finish();
      }
    }
    if (cloud->HasPointValues()) {
      blender::bke::SpanAttributeWriter<float> values =
          pointcloud->attributes_for_write().lookup_or_add_for_write_only_span<float>(
              "rhino_value", blender::bke::AttrDomain::Point);
      if (values) {
        for (int i = 0; i < count; i++) {
          values.span[i] = float(cloud->m_V[i]);
        }
        values.finish();
      }
    }
    BKE_pointcloud_nomain_to_pointcloud(pointcloud, id_cast<PointCloud *>(ob->data));
    importer.adopt(ob, attr, "pointcloud");
    prop_int(&ob->id, "rhino_point_count", count);
    prop_bool(&ob->id, "rhino_point_radius", false);
    if (!has_colors) {
      pointcloud_set_color(id_cast<PointCloud *>(ob->data), ob->color);
    }
    return 1;
  }

  const ON_Point *point = ON_Point::Cast(geo);
  if (point == nullptr) {
    return 0;
  }
  Object *ob = importer.add_object(OB_POINTCLOUD, name);
  PointCloud *pointcloud = BKE_pointcloud_new_nomain(PointCloudType::Points, 1);
  pointcloud->positions_for_write()[0] = blender::float3(
      float(point->point.x), float(point->point.y), float(point->point.z));
  BKE_pointcloud_nomain_to_pointcloud(pointcloud, id_cast<PointCloud *>(ob->data));
  importer.adopt(ob, attr, "point");
  prop_int(&ob->id, "rhino_point_count", 1);
  prop_bool(&ob->id, "rhino_point_radius", false);
  pointcloud_set_color(id_cast<PointCloud *>(ob->data), ob->color);
  return 1;
}

static int import_mesh(RhinoImport &importer,
                       const ON_Mesh &source,
                       const char *name,
                       const ON_3dmObjectAttributes *attr,
                       const char *geometry)
{
  Object *ob = object_from_on_mesh(importer, source, name);
  if (ob == nullptr) {
    importer.skip_type(geometry_class_name(&source));
    return 0;
  }
  importer.adopt(ob, attr, geometry);
  return 1;
}

static int import_light(RhinoImport &importer,
                        const ON_Light &light,
                        const char *name,
                        const ON_3dmObjectAttributes *attr)
{
  Object *ob = importer.add_object(OB_LAMP, name);
  Light *lamp = id_cast<Light *>(ob->data);
  const ON::light_style style = light.m_style;
  const bool camera_space = ELEM(style,
                                 ON::camera_directional_light,
                                 ON::camera_point_light,
                                 ON::camera_spot_light);
  const bool directional = ELEM(style, ON::world_directional_light, ON::camera_directional_light);
  const bool spot = ELEM(style, ON::world_spot_light, ON::camera_spot_light);
  const bool rectangular = (style == ON::world_rectangular_light);
  const bool linear = (style == ON::world_linear_light);
  const bool point = ELEM(style, ON::world_point_light, ON::camera_point_light);
  const bool ambient = (style == ON::ambient_light);

  if (directional || ambient) {
    lamp->type = LA_SUN;
  }
  else if (spot) {
    lamp->type = LA_SPOT;
  }
  else if (rectangular || linear) {
    lamp->type = LA_AREA;
    lamp->area_shape = LA_AREA_RECT;
  }
  else {
    lamp->type = LA_LOCAL;
  }

  float rgb[3];
  on_color_rgb(light.Diffuse(), rgb);
  lamp->r = rgb[0];
  lamp->g = rgb[1];
  lamp->b = rgb[2];
  double energy = 0.0;
  if (light.m_watts > 0.0) {
    energy = light.m_watts;
  }
  else if (light.m_intensity > 0.0) {
    energy = light.m_intensity * 10.0;
  }
  else if (light.m_bOn) {
    energy = 10.0;
  }
  if (!light.m_bOn) {
    energy = 0.0;
  }
  lamp->energy = float(energy);
  if (light.m_shadow_intensity > 0.0) {
    lamp->mode |= LA_SHADOW;
  }
  else {
    lamp->mode &= ~LA_SHADOW;
  }
  if (spot) {
    const float full_angle = float(light.SpotAngleDegrees() * 2.0 * 0.017453292519943295);
    lamp->spotsize = full_angle < 0.0175f ? 0.0175f : (full_angle > 3.14159265f ? 3.14159265f : full_angle);
    const double hotspot = light.m_hotspot < 0.0 ? 0.0 : (light.m_hotspot > 1.0 ? 1.0 : light.m_hotspot);
    lamp->spotblend = float(1.0 - hotspot);
  }
  if (rectangular || linear) {
    const double length = light.m_length.Length();
    const double width_floor = length * 0.02 > 0.01 ? length * 0.02 : 0.01;
    const double width = rectangular ? light.m_width.Length() : width_floor;
    lamp->area_size = float(length > 1.0e-8 ? length : 1.0);
    lamp->area_sizey = float(width > 1.0e-8 ? width : 1.0);
  }

  ON_3dVector x_axis, y_axis, z_axis;
  const ON_3dVector *length_axis = (rectangular || linear) ? &light.m_length : nullptr;
  if (!point && !ambient && axes_for_light(light.m_direction, length_axis, x_axis, y_axis, z_axis)) {
    float mat[4][4];
    mat_from_axes(mat, light.m_location, x_axis, y_axis, z_axis);
    BKE_object_apply_mat4(ob, mat, false, false);
  }
  else {
    ob->loc[0] = float(light.m_location.x);
    ob->loc[1] = float(light.m_location.y);
    ob->loc[2] = float(light.m_location.z);
  }

  importer.adopt(ob, attr, "light");
  prop_string(&ob->id, "rhino_light_style", light_style_name(style));
  prop_bool(&ob->id, "rhino_light_on", light.m_bOn);
  prop_double(&ob->id, "rhino_light_intensity", light.m_intensity);
  prop_double(&ob->id, "rhino_light_watts", light.m_watts);
  prop_double(&ob->id, "rhino_light_spot_angle_deg", light.SpotAngleDegrees());
  prop_double(&ob->id, "rhino_light_hotspot", light.m_hotspot);
  prop_double(&ob->id, "rhino_light_spot_exponent", light.m_spot_exponent);
  prop_double(&ob->id, "rhino_light_shadow_intensity", light.m_shadow_intensity);
  prop_string(&ob->id, "rhino_light_frame", camera_space ? "camera" : "world");
  const double attenuation[3] = {light.m_attenuation.x, light.m_attenuation.y, light.m_attenuation.z};
  prop_doubles(&ob->id, "rhino_light_attenuation", attenuation, 3);
  const double direction[3] = {light.m_direction.x, light.m_direction.y, light.m_direction.z};
  prop_doubles(&ob->id, "rhino_light_direction", direction, 3);
  const double length_v[3] = {light.m_length.x, light.m_length.y, light.m_length.z};
  const double width_v[3] = {light.m_width.x, light.m_width.y, light.m_width.z};
  prop_doubles(&ob->id, "rhino_light_length", length_v, 3);
  prop_doubles(&ob->id, "rhino_light_width", width_v, 3);
  float ambient_rgb[3];
  on_color_rgb(light.Ambient(), ambient_rgb);
  prop_floats(&ob->id, "rhino_light_ambient", ambient_rgb, 3);
  if (ambient) {
    prop_string(&ob->id, "rhino_light_note", "ambient has no Blender lamp type; imported as sun");
  }
  return 1;
}

static int import_subd(RhinoImport &importer,
                       const ON_SubD &subd,
                       const char *name,
                       const ON_3dmObjectAttributes *attr)
{
  /* GetSurfaceMesh is not declared in this OpenNURBS. UpdateSurfaceMeshCache is only
   * named in a comment on ON_SubDFace::MeshFragments. GetControlNetMesh is the mesh API. */
  ON_Mesh mesh_local;
  ON_Mesh *mesh = subd.GetControlNetMesh(&mesh_local, ON_SubDGetControlNetMeshPriority::Geometry);
  if (mesh == nullptr) {
    importer.skip_type("ON_SubD");
    return 0;
  }
  Object *ob = object_from_on_mesh(importer, *mesh, name);
  if (ob == nullptr) {
    importer.skip_type("ON_SubD");
    return 0;
  }
  importer.adopt(ob, attr, "subd");
  const unsigned int active = subd.ActiveLevelIndex();
  prop_int(&ob->id, "rhino_subd_level_count", int(subd.LevelCount()));
  prop_int(&ob->id,
           "rhino_subd_active_level",
           active == ON_UNSET_UINT_INDEX ? -1 : int(active));
  prop_string(&ob->id, "rhino_subd_mesh", "GetControlNetMesh");
  return 1;
}

static int import_instance(RhinoImport &importer,
                           const ON_InstanceRef &ref,
                           const char *name,
                           const ON_3dmObjectAttributes *attr)
{
  Object *ob = importer.add_object(OB_EMPTY, name);
  ob->transflag |= OB_DUPLICOLLECTION;
  Collection *block = importer.block_for_definition(ref.m_instance_definition_uuid);
  if (block != nullptr) {
    id_us_plus(&block->id);
    ob->instance_collection = block;
  }
  apply_on_xform(ob, ref.m_xform);
  importer.adopt(ob, attr, "instance");
  char id_buf[40];
  uuid_to_buf(ref.m_instance_definition_uuid, id_buf, sizeof(id_buf));
  prop_string(&ob->id, "rhino_instance_definition_id", id_buf);
  prop_bool(&ob->id, "rhino_instance_missing", block == nullptr);
  double xform[16];
  for (int row = 0; row < 4; row++) {
    for (int col = 0; col < 4; col++) {
      xform[row * 4 + col] = ref.m_xform.m_xform[row][col];
    }
  }
  prop_doubles(&ob->id, "rhino_xform", xform, 16);
  return 1;
}

static void add_polys_to_curve(Object *ob, const std::vector<std::vector<ON_3dPoint>> &polys)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  for (const std::vector<ON_3dPoint> &poly : polys) {
    Nurb *nu = nurb_polyline(poly.empty() ? nullptr : poly.data(), int(poly.size()));
    if (nu != nullptr) {
      BLI_addtail(&cu->nurb, nu);
    }
  }
}

static void annotation_common_props(ID *id, const ON_Annotation &annotation)
{
  prop_wide(id, "rhino_text", annotation.PlainText());
  prop_wide(id, "rhino_rich_text", annotation.RichText());
  prop_string(id, "rhino_annotation_type", annotation_type_name(annotation.Type()));
  prop_int(id, "rhino_annotation_type_id", int(annotation.Type()));
  char dimstyle[40];
  uuid_to_buf(annotation.DimensionStyleId(), dimstyle, sizeof(dimstyle));
  prop_string(id, "rhino_dimstyle_id", dimstyle);
  const double height = annotation.DimensionStyle(ON_DimStyle::Default).TextHeight();
  prop_double(id, "rhino_text_height", height);
  if (const ON_Dimension *dimension = ON_Dimension::Cast(&annotation)) {
    prop_double(id, "rhino_measurement", dimension->Measurement());
  }
}

static void place_on_plane(Object *ob, const ON_Plane &plane)
{
  float mat[4][4];
  mat_from_axes(mat, plane.origin, plane.xaxis, plane.yaxis, plane.zaxis);
  BKE_object_apply_mat4(ob, mat, false, false);
}

static int import_annotation(RhinoImport &importer,
                             const ON_Geometry *geo,
                             const char *name,
                             const ON_3dmObjectAttributes *attr)
{
  if (const ON_TextDot *dot = ON_TextDot::Cast(geo)) {
    Object *ob = importer.add_object(OB_FONT, name);
    char text[4096];
    char secondary[4096];
    name_from_wide(text, sizeof(text), ON_wString(dot->PrimaryText() ? dot->PrimaryText() : L""), "TextDot");
    name_from_wide(secondary,
                   sizeof(secondary),
                   ON_wString(dot->SecondaryText() ? dot->SecondaryText() : L""),
                   "");
    set_font_text(id_cast<Curve *>(ob->data), text);
    const int points = dot->HeightInPoints();
    if (points > 0) {
      id_cast<Curve *>(ob->data)->fsize = float(points) * 0.1f;
    }
    const ON_3dPoint center = dot->CenterPoint();
    ob->loc[0] = float(center.x);
    ob->loc[1] = float(center.y);
    ob->loc[2] = float(center.z);
    importer.adopt(ob, attr, "annotation");
    prop_string(&ob->id, "rhino_annotation_type", "textdot");
    prop_string(&ob->id, "rhino_text", text);
    prop_string(&ob->id, "rhino_text_secondary", secondary);
    prop_int(&ob->id, "rhino_text_height_points", points);
    return 1;
  }

  const ON_Annotation *annotation = ON_Annotation::Cast(geo);
  if (annotation == nullptr) {
    return 0;
  }

  std::vector<std::vector<ON_3dPoint>> polys;
  if (const ON_Leader *leader = ON_Leader::Cast(geo)) {
    std::vector<ON_3dPoint> points;
    for (unsigned int i = 0; i < leader->PointCount(); i++) {
      ON_3dPoint point;
      if (leader->Point3d(int(i), point)) {
        points.push_back(point);
      }
    }
    push_poly(polys, points);
  }
  else if (const ON_DimLinear *linear = ON_DimLinear::Cast(geo)) {
    ON_3dPoint def1, def2, arrow1, arrow2, dimline, text_point;
    if (linear->Get3dPoints(&def1, &def2, &arrow1, &arrow2, &dimline, &text_point)) {
      push_seg(polys, def1, arrow1);
      push_seg(polys, def2, arrow2);
      std::vector<ON_3dPoint> dim_line;
      dim_line.push_back(arrow1);
      dim_line.push_back(dimline);
      dim_line.push_back(arrow2);
      push_poly(polys, dim_line);
    }
  }
  else if (const ON_DimAngular *angular = ON_DimAngular::Cast(geo)) {
    ON_3dPoint center, def1, def2, arrow1, arrow2, dimline, text_point;
    if (angular->Get3dPoints(&center, &def1, &def2, &arrow1, &arrow2, &dimline, &text_point)) {
      push_seg(polys, center, def1);
      push_seg(polys, center, def2);
      std::vector<ON_3dPoint> arc_pts;
      arc_pts.push_back(arrow1);
      arc_pts.push_back(dimline);
      arc_pts.push_back(arrow2);
      push_poly(polys, arc_pts);
    }
  }
  else if (const ON_DimRadial *radial = ON_DimRadial::Cast(geo)) {
    ON_3dPoint center, radius_point, dimline, knee;
    if (radial->Get3dPoints(&center, &radius_point, &dimline, &knee)) {
      std::vector<ON_3dPoint> points;
      points.push_back(center);
      points.push_back(radius_point);
      points.push_back(knee);
      points.push_back(dimline);
      push_poly(polys, points);
    }
  }
  else if (const ON_DimOrdinate *ordinate = ON_DimOrdinate::Cast(geo)) {
    ON_3dPoint base, def_point, leader, kink1, kink2;
    if (ordinate->Get3dPoints(&base, &def_point, &leader, &kink1, &kink2)) {
      std::vector<ON_3dPoint> points;
      points.push_back(base);
      points.push_back(def_point);
      points.push_back(kink1);
      points.push_back(kink2);
      points.push_back(leader);
      push_poly(polys, points);
    }
  }
  else if (const ON_Centermark *mark = ON_Centermark::Cast(geo)) {
    const ON_Plane &plane = mark->Plane();
    const ON_2dPoint center_2d = mark->CenterPoint();
    const ON_3dPoint center = plane.PointAt(center_2d.x, center_2d.y);
    const double radius = (mark->Radius() > 1.0e-8) ? mark->Radius() : 1.0;
    const ON_3dVector x_step(plane.xaxis.x * radius, plane.xaxis.y * radius, plane.xaxis.z * radius);
    const ON_3dVector y_step(plane.yaxis.x * radius, plane.yaxis.y * radius, plane.yaxis.z * radius);
    push_seg(polys,
             ON_3dPoint(center.x - x_step.x, center.y - x_step.y, center.z - x_step.z),
             ON_3dPoint(center.x + x_step.x, center.y + x_step.y, center.z + x_step.z));
    push_seg(polys,
             ON_3dPoint(center.x - y_step.x, center.y - y_step.y, center.z - y_step.z),
             ON_3dPoint(center.x + y_step.x, center.y + y_step.y, center.z + y_step.z));
  }

  char plain[4096];
  name_from_wide(plain, sizeof(plain), annotation->PlainText(), "");
  const double text_height = annotation->DimensionStyle(ON_DimStyle::Default).TextHeight();
  if (!polys.empty()) {
    Object *ob = add_curve_object(importer.C, name, OB_CURVES_LEGACY);
    add_polys_to_curve(ob, polys);
    importer.adopt(ob, attr, "annotation");
    annotation_common_props(&ob->id, *annotation);
    prop_string(&ob->id, "rhino_annotation_geometry", "curves");
    return 1;
  }

  Object *ob = importer.add_object(OB_FONT, name);
  if (plain[0] == '\0') {
    BLI_strncpy_utf8(plain, annotation_type_name(annotation->Type()), sizeof(plain));
  }
  set_font_text(id_cast<Curve *>(ob->data), plain);
  if (text_height > 1.0e-8) {
    id_cast<Curve *>(ob->data)->fsize = float(text_height);
  }
  place_on_plane(ob, annotation->Plane());
  importer.adopt(ob, attr, "annotation");
  annotation_common_props(&ob->id, *annotation);
  prop_string(&ob->id, "rhino_annotation_geometry", "font");
  return 1;
}

static int import_hatch(RhinoImport &importer,
                        const ON_Hatch &hatch,
                        const char *name,
                        const ON_3dmObjectAttributes *attr)
{
  Object *ob = add_curve_object(importer.C, name, OB_CURVES_LEGACY);
  Curve *cu = id_cast<Curve *>(ob->data);
  int curves = 0;
  char loop_types[512];
  loop_types[0] = '\0';
  for (int i = 0; i < hatch.LoopCount(); i++) {
    const ON_HatchLoop *loop = hatch.Loop(i);
    if (loop != nullptr) {
      const char *loop_name = (loop->Type() == ON_HatchLoop::ltInner) ? "inner" : "outer";
      char piece[32];
      BLI_snprintf_utf8(piece, sizeof(piece), "%s%s", loop_types[0] ? "," : "", loop_name);
      if (strlen(loop_types) + strlen(piece) + 1 < sizeof(loop_types)) {
        BLI_strncat({loop_types, sizeof(loop_types)}, piece);
      }
    }
    ON_Curve *curve = hatch.LoopCurve3d(i);
    if (curve == nullptr) {
      continue;
    }
    Nurb *nu = nurb_from_on_curve(curve);
    delete curve;
    if (nu == nullptr) {
      continue;
    }
    BLI_addtail(&cu->nurb, nu);
    curves++;
  }
  place_on_plane(ob, hatch.Plane());
  importer.adopt(ob, attr, "hatch");
  prop_int(&ob->id, "rhino_hatch_pattern_index", hatch.PatternIndex());
  prop_double(&ob->id, "rhino_hatch_pattern_scale", hatch.PatternScale());
  prop_double(&ob->id, "rhino_hatch_pattern_rotation", hatch.PatternRotation());
  prop_int(&ob->id, "rhino_hatch_loop_count", hatch.LoopCount());
  prop_int(&ob->id, "rhino_hatch_curve_count", curves);
  prop_string(&ob->id, "rhino_hatch_loops", loop_types);
  prop_string(&ob->id, "rhino_hatch_boundary", curves > 0 ? "curves" : "missing");
  const ON_3dPoint base = hatch.BasePoint();
  const double base_point[3] = {base.x, base.y, base.z};
  prop_doubles(&ob->id, "rhino_hatch_basepoint", base_point, 3);
  char pattern_name[256];
  pattern_name[0] = '\0';
  if (hatch.PatternIndex() >= 0) {
    const ON_ModelComponentReference reference = importer.model->ComponentFromIndex(
        ON_ModelComponent::Type::HatchPattern, hatch.PatternIndex());
    const ON_HatchPattern *pattern = ON_HatchPattern::Cast(reference.ModelComponent());
    if (pattern != nullptr) {
      name_from_wide(pattern_name, sizeof(pattern_name), pattern->Name(), "");
    }
  }
  prop_string(&ob->id, "rhino_hatch_pattern_name", pattern_name);
  return 1;
}

int import_brep(RhinoImport &importer,
                       const ON_Brep &brep,
                       const char *name,
                       const ON_3dmObjectAttributes *attr,
                       const bool from_extrusion)
{
  if (brep.m_F.Count() <= 0) {
    importer.skip_type(from_extrusion ? "ON_Extrusion" : "ON_Brep");
    return 0;
  }
  int created = 0;
  for (int face_index = 0; face_index < brep.m_F.Count(); face_index++) {
    const ON_BrepFace &face = brep.m_F[face_index];
    const ON_Surface *surface = face.SurfaceOf();
    if (surface == nullptr) {
      importer.skip_type(from_extrusion ? "ON_ExtrusionFace" : "ON_BrepFace");
      continue;
    }
    char face_name[MAX_ID_NAME];
    BLI_snprintf_utf8(face_name, sizeof(face_name), "%s_%d", name, face_index);
    Object *ob = import_nurbs_surface(importer.C, importer.reports, surface, &brep, &face, face_name);
    if (ob == nullptr) {
      importer.skip_type(from_extrusion ? "ON_ExtrusionFace" : "ON_BrepFace");
      continue;
    }
    importer.adopt(ob, attr, from_extrusion ? "extrusion" : "brep");
    prop_int(&ob->id, "rhino_face_index", face_index);
    prop_bool(&ob->id, "rhino_brep_valid", brep.IsValid());
    prop_bool(&ob->id, "rhino_brep_solid", brep.IsSolid());
    prop_bool(&ob->id, "rhino_face_reversed", face.m_bRev);
    prop_int(&ob->id, "rhino_brep_edge_count", brep.m_E.Count());
    prop_int(&ob->id, "rhino_brep_vertex_count", brep.m_V.Count());
    if (from_extrusion) {
      prop_int(&ob->id, "rhino_extrusion_brep_form", 1);
    }
    created++;
  }
  return created;
}

static int import_geometry(RhinoImport &importer,
                           const ON_Geometry *geo,
                           const char *name,
                           const ON_3dmObjectAttributes *attr)
{
  if (ON_Point::Cast(geo) != nullptr || ON_PointCloud::Cast(geo) != nullptr) {
    const int created = import_points(importer, geo, name, attr);
    if (created == 0) {
      importer.skip_type(geometry_class_name(geo));
    }
    return created;
  }
  if (const ON_Mesh *mesh = ON_Mesh::Cast(geo)) {
    return import_mesh(importer, *mesh, name, attr, "mesh");
  }
  if (const ON_Light *light = ON_Light::Cast(geo)) {
    return import_light(importer, *light, name, attr);
  }
  if (const ON_SubD *subd = ON_SubD::Cast(geo)) {
    return import_subd(importer, *subd, name, attr);
  }
  if (const ON_InstanceRef *ref = ON_InstanceRef::Cast(geo)) {
    return import_instance(importer, *ref, name, attr);
  }
  if (const ON_Hatch *hatch = ON_Hatch::Cast(geo)) {
    return import_hatch(importer, *hatch, name, attr);
  }
  if (ON_TextDot::Cast(geo) != nullptr || ON_Annotation::Cast(geo) != nullptr) {
    const int created = import_annotation(importer, geo, name, attr);
    if (created == 0) {
      importer.skip_type(geometry_class_name(geo));
    }
    return created;
  }
  if (const ON_Extrusion *extrusion = ON_Extrusion::Cast(geo)) {
    ON_Brep brep_local;
    ON_Brep *brep = extrusion->BrepForm(&brep_local);
    if (brep != nullptr) {
      return import_brep(importer, *brep, name, attr, true);
    }
    Object *ob = import_nurbs_surface(importer.C, importer.reports, extrusion, nullptr, nullptr, name);
    if (ob == nullptr) {
      importer.skip_type("ON_Extrusion");
      return 0;
    }
    importer.adopt(ob, attr, "extrusion");
    prop_int(&ob->id, "rhino_extrusion_brep_form", 0);
    return 1;
  }
  if (const ON_Brep *brep = ON_Brep::Cast(geo)) {
    return import_brep(importer, *brep, name, attr, false);
  }
  if (const ON_Curve *curve = ON_Curve::Cast(geo)) {
    Object *ob = import_nurbs_curve(importer.C, importer.reports, curve, name);
    if (ob == nullptr) {
      importer.skip_type("ON_Curve");
      return 0;
    }
    importer.adopt(ob, attr, "curve");
    return 1;
  }
  if (const ON_Surface *surface = ON_Surface::Cast(geo)) {
    Object *ob = import_nurbs_surface(importer.C, importer.reports, surface, nullptr, nullptr, name);
    if (ob == nullptr) {
      importer.skip_type("ON_Surface");
      return 0;
    }
    importer.adopt(ob, attr, "surface");
    return 1;
  }
  importer.skip_type(geometry_class_name(geo));
  return 0;
}

void RhinoImport::import_component(const ON_ModelComponentReference &reference)
{
  const ON_ModelGeometryComponent *component = ON_ModelGeometryComponent::Cast(reference.ModelComponent());
  if (component == nullptr) {
    return;
  }
  if (seen_component(component->Id())) {
    return;
  }
  const ON_Geometry *geo = component->Geometry(nullptr);
  const ON_3dmObjectAttributes *attr = component->Attributes(nullptr);
  if (geo == nullptr) {
    skip_type("NullGeometry");
    return;
  }
  ON_wString wide_name;
  if (attr != nullptr && !attr->Name().IsEmpty()) {
    wide_name = attr->Name();
  }
  else {
    wide_name = component->Name();
  }
  if (wide_name.IsEmpty()) {
    if (const ON_Light *light = ON_Light::Cast(geo)) {
      wide_name = light->LightName();
    }
  }
  char name[MAX_ID_NAME];
  name_from_wide(name, sizeof(name), wide_name, "RhinoObject");
  import_geometry(*this, geo, name, attr);
}

void RhinoImport::import_all()
{
  build_layers();
  build_materials();
  build_blocks();
  const ON_ModelComponent::Type types[2] = {ON_ModelComponent::Type::ModelGeometry,
                                            ON_ModelComponent::Type::RenderLight};
  for (int type_index = 0; type_index < 2; type_index++) {
    ONX_ModelComponentIterator iterator(*model, types[type_index]);
    for (ON_ModelComponentReference reference = iterator.FirstComponentReference(); !reference.IsEmpty();
         reference = iterator.NextComponentReference())
    {
      import_component(reference);
    }
  }
  BKE_main_collection_sync(bmain);
  DEG_relations_tag_update(bmain);
  DEG_id_tag_update(&scene->id, ID_RECALC_SYNC_TO_EVAL);
}

void RhinoImport::report() const
{
  char message[1400];
  BLI_snprintf_utf8(message,
                    sizeof(message),
                    "Imported %d Rhino object(s), %d layer(s). Unexpressible: ",
                    imported,
                    int(layers.size()));
  if (skips.empty()) {
    BLI_strncat({message, sizeof(message)}, "none");
  }
  else {
    for (size_t i = 0; i < skips.size(); i++) {
      char piece[96];
      BLI_snprintf_utf8(piece,
                        sizeof(piece),
                        "%s%s x%d",
                        (i == 0) ? "" : ", ",
                        skips[i].name,
                        skips[i].count);
      if (strlen(message) + strlen(piece) + 8 >= sizeof(message)) {
        BLI_strncat({message, sizeof(message)}, ", ...");
        break;
      }
      BLI_strncat({message, sizeof(message)}, piece);
    }
  }
  printf("Rhino import: %s\n", message);
  fflush(stdout);
  BKE_report(reports, RPT_INFO, message);
}

static wmOperatorStatus rhino_import_exec(bContext *C, wmOperator *op)
{
  char filepath[FILE_MAX];
  RNA_string_get(op->ptr, "filepath", filepath);
  if (filepath[0] == '\0') {
    BKE_report(op->reports, RPT_ERROR, "No filename given");
    return OPERATOR_CANCELLED;
  }

  ONX_Model model;
  if (!model.Read(filepath, nullptr)) {
    BKE_reportf(op->reports, RPT_ERROR, "OpenNURBS could not read \"%s\"", filepath);
    return OPERATOR_CANCELLED;
  }

  RhinoImport importer(C, op->reports, &model);
  importer.import_all();
  importer.report();
  return OPERATOR_FINISHED;
}

#include "io_rhino_sheet_export.inc"

static wmOperatorStatus rhino_export_invoke(bContext *C, wmOperator *op, const wmEvent * /*event*/)
{
  if (!RNA_struct_property_is_set(op->ptr, "filepath")) {
    char filepath[FILE_MAX];
    const Main *bmain = CTX_data_main(C);
    if (bmain->filepath[0] == '\0') {
      STRNCPY(filepath, "untitled.3dm");
    }
    else {
      STRNCPY(filepath, bmain->filepath);
      BLI_path_extension_replace({filepath, sizeof(filepath)}, ".3dm");
    }
    RNA_string_set(op->ptr, "filepath", filepath);
  }
  WM_event_add_fileselect(C, op);
  return OPERATOR_RUNNING_MODAL;
}

RhinoImport *rhino_import_session_begin(bContext *C, ReportList *reports, const ONX_Model *model)
{
  return new RhinoImport(C, reports, model);
}

void rhino_import_session_end(RhinoImport *importer)
{
  delete importer;
}

void rhino_import_build_layers(RhinoImport *importer)
{
  if (importer != nullptr && importer->model != nullptr) {
    importer->build_layers();
  }
}

void rhino_import_adopt(RhinoImport *importer,
                        Object *ob,
                        const ON_3dmObjectAttributes *attr,
                        const char *geometry)
{
  if (importer != nullptr) {
    importer->adopt(ob, attr, geometry);
  }
}

void WM_OT_rhino_import(wmOperatorType *ot)
{
  ot->name = "Import Rhino 3DM";
  ot->description = "Import points, curves, surfaces, meshes, lights, annotations, hatches, SubD and blocks from a Rhino .3dm file";
  ot->idname = "WM_OT_rhino_import";
  ot->invoke = WM_operator_filesel;
  ot->exec = rhino_import_exec;
  ot->poll = WM_operator_winactive;
  ot->flag = OPTYPE_UNDO | OPTYPE_REGISTER;

  WM_operator_properties_filesel(ot,
                                 FILE_TYPE_FOLDER,
                                 FILE_BLENDER,
                                 FILE_OPENFILE,
                                 WM_FILESEL_FILEPATH | WM_FILESEL_FILES | WM_FILESEL_DIRECTORY,
                                 FILE_DEFAULTDISPLAY,
                                 FILE_SORT_DEFAULT);

  /* .3dm is not a built-in file type. Without this glob the browser only lists folders. */
  PropertyRNA *prop = RNA_def_string(ot->srna, "filter_glob", "*.3dm", 0, "Extension Filter", "");
  RNA_def_property_flag(prop, PROP_HIDDEN);
}

void WM_OT_rhino_export(wmOperatorType *ot)
{
  ot->name = "Export Rhino 3DM";
  ot->description = "Export evaluated exact curves and trimmed Sheet Breps with world placement to 3DM";
  ot->idname = "WM_OT_rhino_export";
  ot->invoke = rhino_export_invoke;
  ot->exec = rhino_export_exec;
  ot->poll = WM_operator_winactive;
  ot->flag = OPTYPE_UNDO | OPTYPE_REGISTER;

  WM_operator_properties_filesel(ot,
                                 FILE_TYPE_FOLDER,
                                 FILE_BLENDER,
                                 FILE_SAVE,
                                 WM_FILESEL_FILEPATH,
                                 FILE_DEFAULTDISPLAY,
                                 FILE_SORT_DEFAULT);

  PropertyRNA *prop = RNA_def_string(ot->srna, "filter_glob", "*.3dm", 0, "Extension Filter", "");
  RNA_def_property_flag(prop, PROP_HIDDEN);
  RNA_def_float(ot->srna, "tolerance", 1e-5f, 1e-9f, 1.0f, "Tolerance",
                "World Blender length tolerance for exported topology; sampled boundaries remain approximate",
                1e-7f, .01f);
}
}  // namespace blender
