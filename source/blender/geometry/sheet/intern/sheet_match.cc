/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Boundary rows of a surface fitted to meet another surface, as the patch fill builds them.
 * Split out of editcurve_match.cc (GN3 of memo/geometry_nodes_port_plan.md); what
 * editcurve_match.cc still uses of it is in GEO_sheet_match.hh.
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
#include "BLI_listbase.hh"
#include "BLI_math_base.hh"
#include "BLI_string.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_utildefines.hh"
#include "BLI_array.hh"
#include "BLI_vector.hh"
#include "BKE_curve.hh"
#include "BKE_global.hh"
#include "BKE_nurbs_deriv.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_nurbs_quality.hh"
#include "BKE_nurbs_seam.hh"
#include "BKE_idprop.hh"
#include "BKE_main.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BLI_math_base_c.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector_c.hh"

#include "GEO_sheet.hh"
#include "GEO_sheet_match.hh"

using blender::Vector;

namespace blender {

bool is_surface(const Nurb *nu)
{
  return nu != nullptr && nu->type == CU_NURBS && nu->pntsv > 1 && nu->bp != nullptr &&
         nu->knotsu != nullptr && nu->knotsv != nullptr && nu->orderu >= 2 && nu->orderv >= 2;
}

static bool stock_span_safe(const Nurb *nu, const float u, const float v)
{
  if (!is_surface(nu) || nu->orderu >= NURBS_MAX_ORDER || nu->orderv >= NURBS_MAX_ORDER) {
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

static void xform_point(const float mat[4][4], float p[3])
{
  mul_m4_v3(mat, p);
}

static void xform_dir(const float mat[4][4], float d[3])
{
  mul_mat3_m4_v3(mat, d);
}

bool eval_jet(Object *ob, const Nurb *nu, float u, float v, const bool want_d3, Jet &jet)
{
  memset(&jet, 0, sizeof(jet));
  if (!is_surface(nu) || ob == nullptr || !std::isfinite(u) || !std::isfinite(v)) {
    return false;
  }
  EdNurbDeriv3 d3;
  const bool got3 = ED_nurb_eval_surface_d3(nu, u, v, &d3);
  bool got_stock = false;
  float sp[3], sdu[3], sdv[3], sduu[3], sduv[3], sdvv[3];
  zero_v3(sp);
  zero_v3(sdu);
  zero_v3(sdv);
  zero_v3(sduu);
  zero_v3(sduv);
  zero_v3(sdvv);
  if (stock_span_safe(nu, u, v)) {
    BKE_nurb_eval_surface(nu, u, v, sp, sdu, sdv, sduu, sduv, sdvv);
    got_stock = std::isfinite(sp[0]) && std::isfinite(sp[1]) && std::isfinite(sp[2]) &&
                std::isfinite(sdu[0]) && std::isfinite(sdv[0]);
  }
  if (!got_stock && !got3) {
    return false;
  }
  float mat[4][4];
  BKE_object_to_mat4(ob, mat);
  if (got_stock) {
    copy_v3_v3(jet.p, sp);
    copy_v3_v3(jet.du, sdu);
    copy_v3_v3(jet.dv, sdv);
    copy_v3_v3(jet.duu, sduu);
    copy_v3_v3(jet.duv, sduv);
    copy_v3_v3(jet.dvv, sdvv);
    jet.stock = true;
  }
  else {
    copy_v3_v3(jet.p, d3.point);
    copy_v3_v3(jet.du, d3.du);
    copy_v3_v3(jet.dv, d3.dv);
    copy_v3_v3(jet.duu, d3.duu);
    copy_v3_v3(jet.duv, d3.duv);
    copy_v3_v3(jet.dvv, d3.dvv);
  }
  xform_point(mat, jet.p);
  xform_dir(mat, jet.du);
  xform_dir(mat, jet.dv);
  xform_dir(mat, jet.duu);
  xform_dir(mat, jet.duv);
  xform_dir(mat, jet.dvv);
  if (want_d3 && got3) {
    copy_v3_v3(jet.duuu, d3.duuu);
    copy_v3_v3(jet.duuv, d3.duuv);
    copy_v3_v3(jet.duvv, d3.duvv);
    copy_v3_v3(jet.dvvv, d3.dvvv);
    xform_dir(mat, jet.duuu);
    xform_dir(mat, jet.duuv);
    xform_dir(mat, jet.duvv);
    xform_dir(mat, jet.dvvv);
    jet.has_d3 = true;
  }
  return std::isfinite(jet.p[0]) && std::isfinite(jet.p[1]) && std::isfinite(jet.p[2]);
}

bool side_is_boundary(const Nurb *nu, const int side)
{
  if (side == SIDE_U0 || side == SIDE_U1) {
    return (nu->flagu & CU_NURB_CYCLIC) == 0;
  }
  if (side == SIDE_V0 || side == SIDE_V1) {
    return (nu->flagv & CU_NURB_CYCLIC) == 0;
  }
  return false;
}

static void side_uv(const Nurb *nu, const int side, const float t, float &u, float &v)
{
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  const float s = clamp_f(t, 0.0f, 1.0f);
  if (side == SIDE_U0 || side == SIDE_U1) {
    u = (side == SIDE_U0) ? umin : umax;
    v = vmin + s * (vmax - vmin);
  }
  else {
    v = (side == SIDE_V0) ? vmin : vmax;
    u = umin + s * (umax - umin);
  }
}

static void outward_from_jet(const int side, const Jet &jet, EdgeSample &sample)
{
  copy_v3_v3(sample.p, jet.p);
  sample.stock = jet.stock;
  sample.has_d3 = jet.has_d3;
  if (side == SIDE_U0) {
    copy_v3_v3(sample.d1, jet.du);
    negate_v3(sample.d1);
    copy_v3_v3(sample.d2, jet.duu);
    copy_v3_v3(sample.d3, jet.duuu);
    negate_v3(sample.d3);
  }
  else if (side == SIDE_U1) {
    copy_v3_v3(sample.d1, jet.du);
    copy_v3_v3(sample.d2, jet.duu);
    copy_v3_v3(sample.d3, jet.duuu);
  }
  else if (side == SIDE_V0) {
    copy_v3_v3(sample.d1, jet.dv);
    negate_v3(sample.d1);
    copy_v3_v3(sample.d2, jet.dvv);
    copy_v3_v3(sample.d3, jet.dvvv);
    negate_v3(sample.d3);
  }
  else {
    copy_v3_v3(sample.d1, jet.dv);
    copy_v3_v3(sample.d2, jet.dvv);
    copy_v3_v3(sample.d3, jet.dvvv);
  }
}

/* Exact domain ends sit on a repeated knot. Stock evaluation there can
 * return the origin of a symmetric patch, and the blend row collapses. */
static void inset_open_side(const Nurb *nu, const int side, float &u, float &v)
{
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  const float eu = 1.0e-4f * max_ff(umax - umin, 1.0e-3f);
  const float ev = 1.0e-4f * max_ff(vmax - vmin, 1.0e-3f);
  if (side == SIDE_U0) {
    u = min_ff(umin + eu, umax);
  }
  else if (side == SIDE_U1) {
    u = max_ff(umax - eu, umin);
  }
  else if (side == SIDE_V0) {
    v = min_ff(vmin + ev, vmax);
  }
  else if (side == SIDE_V1) {
    v = max_ff(vmax - ev, vmin);
  }
}

static void stabilize_cross_derivatives(Object *ob,
                                        const Nurb *nu,
                                        const int side,
                                        const float t,
                                        EdgeSample &sample);

bool sample_boundary(Object *ob,
                            const Nurb *nu,
                            const int side,
                            const float t,
                            const bool want_d3,
                            EdgeSample &sample)
{
  memset(&sample, 0, sizeof(sample));
  float u = 0.0f, v = 0.0f;
  side_uv(nu, side, t, u, v);
  inset_open_side(nu, side, u, v);
  Jet jet;
  if (!eval_jet(ob, nu, u, v, want_d3, jet)) {
    float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
    BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
    const float eu = 1.0e-3f * max_ff(umax - umin, 1.0e-4f);
    const float ev = 1.0e-3f * max_ff(vmax - vmin, 1.0e-4f);
    if (side == SIDE_U0) {
      u = umin + eu;
    }
    else if (side == SIDE_U1) {
      u = umax - eu;
    }
    else if (side == SIDE_V0) {
      v = vmin + ev;
    }
    else {
      v = vmax - ev;
    }
    if (!eval_jet(ob, nu, u, v, want_d3, jet)) {
      return false;
    }
  }
  outward_from_jet(side, jet, sample);
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  sample.uv[0] = (fabsf(umax - umin) < 1.0e-8f) ? 0.0f : clamp_f((u - umin) / (umax - umin), 0.0f, 1.0f);
  sample.uv[1] = (fabsf(vmax - vmin) < 1.0e-8f) ? 0.0f : clamp_f((v - vmin) / (vmax - vmin), 0.0f, 1.0f);
  /* Higher derivatives on a repeated end knot are not usable. Rebuild them
   * from the first derivative at stations inside the first real span. */
  stabilize_cross_derivatives(ob, nu, side, t, sample);
  return true;
}

static void cross_partial(const int side, const Jet &jet, float out[3])
{
  if (side == SIDE_U0 || side == SIDE_U1) {
    copy_v3_v3(out, jet.du);
  }
  else {
    copy_v3_v3(out, jet.dv);
  }
}

static bool jet_inward(Object *ob,
                       const Nurb *nu,
                       const int side,
                       const float t,
                       const float inward,
                       Jet &jet,
                       float &param)
{
  float u = 0.0f, v = 0.0f;
  side_uv(nu, side, t, u, v);
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  if (side == SIDE_U0) {
    u = min_ff(umin + inward, umax);
    param = u;
  }
  else if (side == SIDE_U1) {
    u = max_ff(umax - inward, umin);
    param = u;
  }
  else if (side == SIDE_V0) {
    v = min_ff(vmin + inward, vmax);
    param = v;
  }
  else if (side == SIDE_V1) {
    v = max_ff(vmax - inward, vmin);
    param = v;
  }
  else {
    return false;
  }
  return eval_jet(ob, nu, u, v, false, jet);
}

static void stabilize_cross_derivatives(Object *ob,
                                        const Nurb *nu,
                                        const int side,
                                        const float t,
                                        EdgeSample &sample)
{
  if (side > SIDE_V1) {
    return;
  }
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  const float span = (side <= SIDE_U1) ? (umax - umin) : (vmax - vmin);
  const float h = 0.08f * span;
  if (!(h > 1.0e-5f)) {
    return;
  }
  /* The end Greville point sits on a repeated knot. A third derivative there
   * divides by that zero gap and the control row flies off. */
  const float t_use = clamp_f(t, 0.04f, 0.96f);
  const float a0 = 0.02f * span;
  Jet j0, j1, j2;
  float p0 = 0.0f, p1 = 0.0f, p2 = 0.0f;
  if (!jet_inward(ob, nu, side, t_use, a0, j0, p0) ||
      !jet_inward(ob, nu, side, t_use, a0 + h, j1, p1) ||
      !jet_inward(ob, nu, side, t_use, a0 + 2.0f * h, j2, p2))
  {
    return;
  }
  float r0[3], r1[3], r2[3], d1[3], d2[3], d3[3], slope[3];
  cross_partial(side, j0, r0);
  cross_partial(side, j1, r1);
  cross_partial(side, j2, r2);
  const float dp = p1 - p0;
  const float dp2 = p2 - p1;
  if (!(fabsf(dp) > 1.0e-8f) || !(fabsf(dp2) > 1.0e-8f)) {
    return;
  }
  sub_v3_v3v3(d2, r1, r0);
  mul_v3_fl(d2, 1.0f / dp);
  sub_v3_v3v3(slope, r2, r1);
  mul_v3_fl(slope, 1.0f / dp2);
  sub_v3_v3v3(d3, slope, d2);
  mul_v3_fl(d3, 2.0f / (dp + dp2));
  copy_v3_v3(d1, r0);
  if (side == SIDE_U0 || side == SIDE_V0) {
    negate_v3(d1);
    negate_v3(d3);
  }
  if (!std::isfinite(d1[0]) || !std::isfinite(d1[1]) || !std::isfinite(d1[2]) ||
      !std::isfinite(d2[0]) || !std::isfinite(d2[1]) || !std::isfinite(d2[2]) ||
      !std::isfinite(d3[0]) || !std::isfinite(d3[1]) || !std::isfinite(d3[2]))
  {
    return;
  }
  const float new_len = len_v3(d1);
  /* A repeated end knot can report a tiny first derivative and a huge higher
   * one. Keep the interior finite difference whenever it has a real tangent. */
  if (!(new_len > 1.0e-8f)) {
    return;
  }
  const float step = max_ff(new_len * fabsf(h), 1.0e-4f);
  const float d2_step = len_v3(d2) * fabsf(h);
  const float d3_step = len_v3(d3) * h * h;
  if (d2_step > 8.0f * step) {
    mul_v3_fl(d2, (8.0f * step) / max_ff(d2_step, 1.0e-8f));
  }
  if (d3_step > 8.0f * step) {
    mul_v3_fl(d3, (8.0f * step) / max_ff(d3_step, 1.0e-8f));
  }
  copy_v3_v3(sample.d1, d1);
  copy_v3_v3(sample.d2, d2);
  copy_v3_v3(sample.d3, d3);
}

static bool uv_on_border(const float u, const float v)
{
  const float e = 0.02f;
  return u <= e || u >= 1.0f - e || v <= e || v >= 1.0f - e;
}

static bool uv_inside_poly(const Vector<TrimUV> &poly, const float x, const float y)
{
  bool in = false;
  const int n = int(poly.size());
  for (int i = 0, j = n - 1; i < n; j = i++) {
    const float yi = poly[i].y;
    const float yj = poly[j].y;
    const float xi = poly[i].x;
    const float xj = poly[j].x;
    const bool hit = ((yi > y) != (yj > y)) &&
                     (x < (xj - xi) * (y - yi) / (yj - yi + 1.0e-20f) + xi);
    if (hit) {
      in = !in;
    }
  }
  return in;
}

/* UV points of one trim curve in order. A polyline gives its control points. A
 * smooth curve (trim loops may be fitted cubics with custom knots) is evaluated at
 * every knot and between them, as the trim tessellator does, so a C0 knot stays a
 * vertex. A cyclic curve does not repeat its first point. */
static void trim_curve_uv(Nurb *cnu, Vector<TrimUV> &out)
{
  if (cnu->bp == nullptr || cnu->pntsu < 1) {
    return;
  }
  if (cnu->orderu <= 2 || cnu->knotsu == nullptr || cnu->pntsu < cnu->orderu) {
    for (int i = 0; i < cnu->pntsu; i++) {
      out.append({cnu->bp[i].vec[0], cnu->bp[i].vec[1]});
    }
    return;
  }
  const bool cyclic = (cnu->flagu & CU_NURB_CYCLIC) != 0;
  const int p = cnu->orderu - 1;
  /* Cyclic evaluation wraps the first `p` points onto the end. */
  const int eval_pnts = cnu->pntsu + (cyclic ? p : 0);
  Array<BPoint> eval_bp(eval_pnts);
  for (int i = 0; i < eval_pnts; i++) {
    eval_bp[i] = cnu->bp[i % cnu->pntsu];
  }
  float umin = 0.0f, umax = 1.0f;
  BKE_nurbs_domain(cnu, &umin, &umax, nullptr, nullptr);
  const int steps = max_ii(int(cnu->resolu), 8);
  auto eval_at = [&](const float u) {
    BPoint pt;
    BKE_nurbs_curve_eval(u, cnu->knotsu, eval_pnts, cnu->orderu, eval_bp.data(), 1, 0, &pt);
    out.append({pt.vec[0], pt.vec[1]});
  };
  for (int k = p; k < eval_pnts; k++) {
    const float a = cnu->knotsu[k];
    const float b = cnu->knotsu[k + 1];
    if (!(b > a)) {
      continue;
    }
    for (int s = 0; s < steps; s++) {
      eval_at(a + (b - a) * float(s) / float(steps));
    }
  }
  if (!cyclic) {
    eval_at(umax);
  }
}

void trim_chain_from_surface(const Nurb *nu, TrimChain &out)
{
  out = TrimChain();
  if (nu == nullptr) {
    return;
  }
  Vector<TrimUV> poly;
  for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(nu->trims)) {
    NurbTrim *nt = &nt_ref;
    if (nt->type != CU_TRIM_EXTERIOR) {
      continue;
    }
    for (Nurb &cnu_ref : listbase_typed<Nurb>(nt->nurb_list)) {
      Nurb *cnu = &cnu_ref;
      if (cnu->bp == nullptr) {
        continue;
      }
      Vector<TrimUV> curve_pts;
      trim_curve_uv(cnu, curve_pts);
      for (const TrimUV &p : curve_pts) {
        if (!poly.is_empty() && fabsf(poly.last().x - p.x) < 1.0e-5f &&
            fabsf(poly.last().y - p.y) < 1.0e-5f)
        {
          continue;
        }
        poly.append(p);
      }
    }
    break;
  }
  if (poly.size() >= 2 && fabsf(poly.first().x - poly.last().x) < 1.0e-4f &&
      fabsf(poly.first().y - poly.last().y) < 1.0e-4f)
  {
    poly.remove_last();
  }
  int interior = 0;
  bool any_border = false;
  for (const TrimUV &p : poly) {
    if (uv_on_border(p.x, p.y)) {
      any_border = true;
    }
    else {
      interior++;
    }
  }
  if (interior < 4) {
    return;
  }
  out.poly = poly;
  const int n = int(poly.size());
  if (!any_border) {
    out.pts = poly;
    out.closed = true;
    out.valid = true;
    return;
  }
  int best_len = 0;
  int best_s = 0;
  for (int s = 0; s < n; s++) {
    const int prev = (s + n - 1) % n;
    if (uv_on_border(poly[s].x, poly[s].y) || !uv_on_border(poly[prev].x, poly[prev].y)) {
      continue;
    }
    int len = 0;
    for (int k = 0; k < n; k++) {
      const int i = (s + k) % n;
      if (uv_on_border(poly[i].x, poly[i].y)) {
        break;
      }
      len++;
    }
    if (len > best_len) {
      best_len = len;
      best_s = s;
    }
  }
  if (best_len < 4) {
    return;
  }
  /* A trim loop also walks the untrimmed parameter border. Only keep a border
   * vertex when it actually meets the cut; a far corner belongs to the cage. */
  const int last = (best_s + best_len - 1) % n;
  const int s0 = (best_s - 1 + n) % n;
  const int s1 = (best_s + best_len) % n;
  auto uv_close = [](const TrimUV &a, const TrimUV &b) {
    const float du = a.x - b.x;
    const float dv = a.y - b.y;
    return du * du + dv * dv <= 0.04f;
  };
  const int start = uv_close(poly[s0], poly[best_s]) ? s0 : best_s;
  const int end = uv_close(poly[s1], poly[last]) ? s1 : last;
  for (int k = 0; k < n; k++) {
    const int i = (start + k) % n;
    out.pts.append(poly[i]);
    if (i == end) {
      break;
    }
  }
  out.closed = false;
  out.valid = out.pts.size() >= 4;
}

bool trim_chain_from_logical_edge(
    const Curve &curve, const Nurb &surface, const int edge_id, TrimChain &out, const char **r_err)
{
  out = TrimChain();
  auto fail = [&](const char *message) {
    *r_err = message;
    return false;
  };
  if (!is_surface(&surface) || (surface.flagu & CU_NURB_CYCLIC) ||
      (surface.flagv & CU_NURB_CYCLIC))
  {
    return fail("Logical trim construction requires a non-periodic regular surface");
  }
  const CurveSheetEdge *selected = nullptr;
  for (const CurveSheetEdge &edge : curve.sheet_edges) {
    if (edge.edge_id == edge_id) {
      if (selected != nullptr) {
        return fail("The logical boundary edge identity is ambiguous");
      }
      selected = &edge;
    }
  }
  if (selected == nullptr) {
    return fail("The logical boundary edge is absent from its owning Sheet");
  }
  int index = 0, surface_index = -1;
  for (const Nurb &nu : curve.nurb) {
    if (&nu == &surface) {
      surface_index = index;
    }
    index++;
  }
  const CurveSheetLoop *loop = nullptr;
  const CurveSheetFace *face = nullptr;
  for (const CurveSheetLoop &candidate : curve.sheet_loops) {
    if (candidate.loop_id == selected->loop_id) {
      loop = &candidate;
    }
  }
  for (const CurveSheetFace &candidate : curve.sheet_faces) {
    if (candidate.face_id == selected->face_id) {
      face = &candidate;
    }
  }
  if (surface_index < 0 || face == nullptr || loop == nullptr || face->nu_index != surface_index ||
      selected->nu_index != surface_index || loop->face_id != face->face_id ||
      !ELEM(loop->kind, CU_SHEET_LOOP_OUTER, CU_SHEET_LOOP_HOLE))
  {
    return fail("The logical boundary edge, face and surface owners do not agree");
  }
  Vector<const CurveSheetEdge *> walk;
  for (const CurveSheetEdge &edge : curve.sheet_edges) {
    if (edge.loop_id == loop->loop_id) {
      walk.append(&edge);
    }
  }
  std::sort(walk.begin(), walk.end(), [](const auto *a, const auto *b) {
    return a->loop_order < b->loop_order;
  });
  auto close = [](const TrimUV &a, const TrimUV &b) {
    return std::max(fabsf(a.x - b.x), fabsf(a.y - b.y)) <= 1.0e-4f;
  };
  for (const int k : walk.index_range()) {
    const CurveSheetEdge &edge = *walk[k];
    const CurveSheetEdge &next = *walk[(k + 1) % walk.size()];
    if (edge.face_id != face->face_id || edge.nu_index != surface_index ||
        (walk.size() > 1 && edge.loop_order == next.loop_order) ||
        edge.vert_b_id != next.vert_a_id)
    {
      return fail("The logical boundary has no continuous ordered loop");
    }
    const CurveSheetCurve *carrier = nullptr;
    for (const CurveSheetCurve &candidate : curve.sheet_curves) {
      if (candidate.curve_id == edge.curve_id) {
        carrier = &candidate;
        break;
      }
    }
    const float *uv = carrier == nullptr                ? nullptr :
                      carrier->coedge_a == edge.edge_id ? carrier->uv_a :
                      carrier->coedge_b == edge.edge_id ? carrier->uv_b :
                                                          nullptr;
    if (uv == nullptr || carrier->co_num < 2) {
      return fail("The selected logical boundary loop has a missing pcurve; no side was guessed");
    }
    Vector<TrimUV> points;
    for (int j = 0; j < carrier->co_num; j++) {
      const int at = edge.reversed ? carrier->co_num - 1 - j : j;
      const TrimUV p{uv[2 * at], uv[2 * at + 1]};
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || p.x < -1.0e-5f || p.x > 1.00001f ||
          p.y < -1.0e-5f || p.y > 1.00001f)
      {
        return fail("The logical boundary pcurve is non-finite or outside its normalized domain");
      }
      if (points.is_empty() || !close(points.last(), p)) {
        points.append(p);
      }
    }
    if (points.size() < 2 || (!out.poly.is_empty() && !close(out.poly.last(), points.first()))) {
      return fail("The logical boundary pcurve is degenerate or disconnected");
    }
    if (&edge == selected) {
      out.pts = points;
    }
    for (const TrimUV &p : points) {
      if (out.poly.is_empty() || !close(out.poly.last(), p)) {
        out.poly.append(p);
      }
    }
  }
  if (out.poly.size() < 4 || !close(out.poly.first(), out.poly.last()) || out.pts.size() < 2) {
    return fail("The logical boundary loop is not closed in UV");
  }
  out.poly.remove_last();
  auto orientation = [](const TrimUV &a, const TrimUV &b, const TrimUV &p) {
    return (double(b.x) - a.x) * (double(p.y) - a.y) - (double(b.y) - a.y) * (double(p.x) - a.x);
  };
  for (const int i : out.poly.index_range()) {
    const int next_i = (i + 1) % out.poly.size();
    const TrimUV &a = out.poly[i], &b = out.poly[next_i];
    for (int j = i + 1; j < out.poly.size(); j++) {
      const int next_j = (j + 1) % out.poly.size();
      if (j == next_i || next_j == i) {
        continue;
      }
      const TrimUV &c = out.poly[j], &d = out.poly[next_j];
      if (std::max(a.x, b.x) < std::min(c.x, d.x) || std::max(c.x, d.x) < std::min(a.x, b.x) ||
          std::max(a.y, b.y) < std::min(c.y, d.y) || std::max(c.y, d.y) < std::min(a.y, b.y))
      {
        continue;
      }
      const double ac = orientation(a, b, c), ad = orientation(a, b, d);
      const double ca = orientation(c, d, a), cb = orientation(c, d, b);
      if (ac * ad <= 0.0 && ca * cb <= 0.0) {
        return fail("A self-intersecting or overlapping logical boundary is unsupported");
      }
    }
  }
  double area = 0.0;
  for (const int i : out.poly.index_range()) {
    const TrimUV &a = out.poly[i], &b = out.poly[(i + 1) % out.poly.size()];
    area += double(a.x) * b.y - double(b.x) * a.y;
  }
  if (fabs(area) < 1.0e-12) {
    return fail("The logical boundary loop has a degenerate UV area");
  }
  out.closed = close(out.pts.first(), out.pts.last());
  if (out.closed) {
    out.pts.remove_last();
  }
  out.outward_sign = ((area > 0.0) != (loop->kind == CU_SHEET_LOOP_HOLE)) ? -1.0f : 1.0f;
  out.logical_edge = true;
  out.valid = true;
  return true;
}

static void knot_from_norm(const Nurb *nu,
                           const float nu_u,
                           const float nu_v,
                           float &u,
                           float &v,
                           const bool exact_endpoints = false)
{
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  const float inset = exact_endpoints ? 0.0f : 1.0e-4f;
  const float uu = clamp_f(nu_u, inset, 1.0f - inset);
  const float vv = clamp_f(nu_v, inset, 1.0f - inset);
  u = umin + uu * (umax - umin);
  v = vmin + vv * (vmax - vmin);
}

static bool sample_trim_chain(Object *ob,
                              const Nurb *nu,
                              const TrimChain &chain,
                              const float t,
                              const bool want_d3,
                              EdgeSample &sample)
{
  memset(&sample, 0, sizeof(sample));
  const int n = int(chain.pts.size());
  if (n < 2) {
    return false;
  }
  Vector<float> acc(n, 0.0f);
  Vector<Jet> jets(n);
  for (int i = 0; i < n; i++) {
    float u = 0.0f, v = 0.0f;
    knot_from_norm(nu, chain.pts[i].x, chain.pts[i].y, u, v, chain.logical_edge);
    if (!eval_jet(ob, nu, u, v, false, jets[i])) {
      return false;
    }
    if (i > 0) {
      acc[i] = acc[i - 1] + len_v3v3(jets[i].p, jets[i - 1].p);
    }
  }
  float total = acc[n - 1];
  if (chain.closed) {
    total += len_v3v3(jets[0].p, jets[n - 1].p);
  }
  if (!(total > 1.0e-8f)) {
    return false;
  }
  float dist = clamp_f(t, 0.0f, 1.0f) * total;
  if (chain.closed && t >= 1.0f) {
    dist = 0.0f;
  }
  int seg = 0;
  float frac = 0.0f;
  if (chain.closed) {
    for (int i = 0; i < n; i++) {
      const int j = (i + 1) % n;
      const float a = acc[i];
      const float b = (j == 0) ? total : acc[j];
      if (dist <= b || i == n - 1) {
        seg = i;
        frac = (b > a + 1.0e-8f) ? (dist - a) / (b - a) : 0.0f;
        break;
      }
    }
  }
  else {
    seg = n - 2;
    for (int i = 0; i < n - 1; i++) {
      if (dist <= acc[i + 1] || i == n - 2) {
        seg = i;
        const float span = acc[i + 1] - acc[i];
        frac = (span > 1.0e-8f) ? (dist - acc[i]) / span : 0.0f;
        break;
      }
    }
  }
  frac = clamp_f(frac, 0.0f, 1.0f);
  const int i0 = seg;
  const int i1 = chain.closed ? (seg + 1) % n : std::min(seg + 1, n - 1);
  const float ux = chain.pts[i0].x + (chain.pts[i1].x - chain.pts[i0].x) * frac;
  const float vy = chain.pts[i0].y + (chain.pts[i1].y - chain.pts[i0].y) * frac;
  float u = 0.0f, v = 0.0f;
  knot_from_norm(nu, ux, vy, u, v, chain.logical_edge);
  Jet jet;
  if (!eval_jet(ob, nu, u, v, want_d3, jet)) {
    return false;
  }
  float tu = chain.pts[i1].x - chain.pts[i0].x;
  float tv = chain.pts[i1].y - chain.pts[i0].y;
  const float tlen = sqrtf(tu * tu + tv * tv);
  if (tlen < 1.0e-8f) {
    tu = 1.0f;
    tv = 0.0f;
  }
  else {
    tu /= tlen;
    tv /= tlen;
  }
  float wu = -tv;
  float wv = tu;
  if (chain.logical_edge) {
    /* A hole's outside is inside the hole. Derive this from the actual ordered loop,
     * without an arbitrary UV inset that can jump across a thin retained region. */
    float u0, u1, v0, v1;
    BKE_nurbs_domain(const_cast<Nurb *>(nu), &u0, &u1, &v0, &v1);
    wu *= chain.outward_sign * (u1 - u0);
    wv *= chain.outward_sign * (v1 - v0);
  }
  else if (uv_inside_poly(chain.poly, ux + wu * 0.02f, vy + wv * 0.02f)) {
    wu = -wu;
    wv = -wv;
  }
  copy_v3_v3(sample.p, jet.p);
  zero_v3(sample.d1);
  madd_v3_v3fl(sample.d1, jet.du, wu);
  madd_v3_v3fl(sample.d1, jet.dv, wv);
  zero_v3(sample.d2);
  madd_v3_v3fl(sample.d2, jet.duu, wu * wu);
  madd_v3_v3fl(sample.d2, jet.duv, 2.0f * wu * wv);
  madd_v3_v3fl(sample.d2, jet.dvv, wv * wv);
  if (want_d3 && jet.has_d3) {
    zero_v3(sample.d3);
    madd_v3_v3fl(sample.d3, jet.duuu, wu * wu * wu);
    madd_v3_v3fl(sample.d3, jet.duuv, 3.0f * wu * wu * wv);
    madd_v3_v3fl(sample.d3, jet.duvv, 3.0f * wu * wv * wv);
    madd_v3_v3fl(sample.d3, jet.dvvv, wv * wv * wv);
    sample.has_d3 = true;
  }
  sample.uv[0] = clamp_f(ux, 0.0f, 1.0f);
  sample.uv[1] = clamp_f(vy, 0.0f, 1.0f);
  sample.stock = jet.stock;
  return std::isfinite(sample.p[0]) && std::isfinite(sample.p[1]) && std::isfinite(sample.p[2]);
}

bool sample_visible(Object *ob,
                           const Nurb *nu,
                           const int side,
                           const TrimChain *chain,
                           const float t,
                           const bool want_d3,
                           EdgeSample &sample)
{
  if (side == SIDE_TRIM) {
    if (chain == nullptr || !chain->valid) {
      return false;
    }
    return sample_trim_chain(ob, nu, *chain, t, want_d3, sample);
  }
  return sample_boundary(ob, nu, side, t, want_d3, sample);
}

void curve_domain(const float *knots, const int knot_count, const int order, float &t0, float &t1)
{
  const int degree = order - 1;
  t0 = knots[degree];
  t1 = knots[knot_count - degree - 1];
}

float greville_norm(const float *knots,
                           const int index,
                           const int degree,
                           const float t0,
                           const float t1)
{
  float s = 0.0f;
  for (int k = 1; k <= degree; k++) {
    s += knots[index + k];
  }
  s /= float(max_ii(degree, 1));
  const float span = t1 - t0;
  if (fabsf(span) < 1.0e-12f) {
    return 0.0f;
  }
  return clamp_f((s - t0) / span, 0.0f, 1.0f);
}

static bool solve_linear(Vector<double> &A, Vector<double> &b, const int n)
{
  for (int col = 0; col < n; col++) {
    int piv = col;
    double best = fabs(A[col * n + col]);
    for (int row = col + 1; row < n; row++) {
      const double v = fabs(A[row * n + col]);
      if (v > best) {
        best = v;
        piv = row;
      }
    }
    if (!(best > 1.0e-10)) {
      return false;
    }
    if (piv != col) {
      for (int c = 0; c < n; c++) {
        std::swap(A[col * n + c], A[piv * n + c]);
      }
      std::swap(b[col], b[piv]);
    }
    const double div = A[col * n + col];
    for (int c = 0; c < n; c++) {
      A[col * n + c] /= div;
    }
    b[col] /= div;
    for (int row = 0; row < n; row++) {
      if (row == col) {
        continue;
      }
      const double f = A[row * n + col];
      if (f == 0.0) {
        continue;
      }
      for (int c = 0; c < n; c++) {
        A[row * n + c] -= f * A[col * n + c];
      }
      b[row] -= f * b[col];
    }
  }
  return true;
}

static void copy_samples(const Vec3 *samples, Vec3 *cvs, const int n)
{
  for (int i = 0; i < n; i++) {
    copy_v3_v3(cvs[i].v, samples[i].v);
  }
}

static bool interp_along(const float *knots,
                         const int npts,
                         const int order,
                         const bool cyclic,
                         const Vec3 *samples,
                         Vec3 *cvs,
                         bool &approx)
{
  if (npts < 2 || samples == nullptr || cvs == nullptr) {
    return false;
  }
  if (order <= 2 || cyclic || order > npts) {
    copy_samples(samples, cvs, npts);
    if (order > 2) {
      approx = true;
    }
    return true;
  }
  const int degree = order - 1;
  float t0 = 0.0f, t1 = 1.0f;
  curve_domain(knots, npts + order, order, t0, t1);
  Vector<double> A(int64_t(npts) * npts, 0.0);
  Vector<float> basis(npts, 0.0f);
  for (int i = 0; i < npts; i++) {
    const float u = greville_norm(knots, i, degree, t0, t1);
    const float param = t0 + u * (t1 - t0);
    if (!ED_nurb_curve_basis(param, npts, order, knots, basis.data())) {
      copy_samples(samples, cvs, npts);
      approx = true;
      return true;
    }
    float sum = 0.0f;
    for (int j = 0; j < npts; j++) {
      A[int64_t(i) * npts + j] = basis[j];
      sum += basis[j];
    }
    if (fabsf(sum - 1.0f) > 0.05f) {
      copy_samples(samples, cvs, npts);
      approx = true;
      return true;
    }
  }
  for (int comp = 0; comp < 3; comp++) {
    Vector<double> M = A;
    Vector<double> rhs(npts, 0.0);
    for (int i = 0; i < npts; i++) {
      rhs[i] = samples[i].v[comp];
    }
    if (!solve_linear(M, rhs, npts)) {
      copy_samples(samples, cvs, npts);
      approx = true;
      return true;
    }
    for (int i = 0; i < npts; i++) {
      cvs[i].v[comp] = float(rhs[i]);
    }
  }
  return true;
}

void reverse_knots(const float *U, const int count, Vector<float> &out)
{
  out.resize(count);
  const float last = U[count - 1];
  for (int i = 0; i < count; i++) {
    out[i] = last - U[count - 1 - i];
  }
}

/* Row k = 0 is the boundary. Higher k steps inward. Knot reversal for an end
 * edge is internal, so callers always pass derivatives aimed into the patch. */
bool fit_cross_rows(const Nurb *nu,
                           const bool cross_u,
                           const bool at_end,
                           const int continuity,
                           const Vec3 *pos,
                           const Vec3 *d1,
                           const Vec3 *d2,
                           const Vec3 *d3,
                           Vec3 *rows,
                           bool &approx,
                           const char **r_err)
{
  const int nc = cross_u ? nu->pntsu : nu->pntsv;
  const int na = cross_u ? nu->pntsv : nu->pntsu;
  const int cross_order = cross_u ? nu->orderu : nu->orderv;
  const int along_order = cross_u ? nu->orderv : nu->orderu;
  const float *cross_k = cross_u ? nu->knotsu : nu->knotsv;
  const float *along_k = cross_u ? nu->knotsv : nu->knotsu;
  const int cross_kn = cross_u ? KNOTSU(nu) : KNOTSV(nu);
  const bool along_cyclic = cross_u ? ((nu->flagv & CU_NURB_CYCLIC) != 0) :
                                      ((nu->flagu & CU_NURB_CYCLIC) != 0);
  const int degree = cross_order - 1;
  if (rows == nullptr || pos == nullptr || cross_k == nullptr || along_k == nullptr ||
      nc < continuity + 1 || degree < continuity || na < 2)
  {
    *r_err = "The surface does not have enough rows for this continuity";
    return false;
  }
  if ((continuity >= 1 && d1 == nullptr) || (continuity >= 2 && d2 == nullptr) ||
      (continuity >= 3 && d3 == nullptr))
  {
    *r_err = "The continuity rows are missing derivative samples";
    return false;
  }
  Vector<float> used;
  const float *Uk = cross_k;
  if (at_end) {
    reverse_knots(cross_k, cross_kn, used);
    Uk = used.data();
  }
  const float denom1 = Uk[degree + 1] - Uk[1];
  if (!(denom1 > 1.0e-8f)) {
    *r_err = "The cross-boundary knot span is degenerate";
    return false;
  }

  Vector<Vec3> P0(na), P1(na), P2(na), P3(na), D1(na), D2(na), D3(na), P11(na), P21(na), P12(na);
  if (!interp_along(along_k, na, along_order, along_cyclic, pos, P0.data(), approx)) {
    *r_err = "Could not fit the boundary row";
    return false;
  }
  if (continuity >= 1) {
    if (!interp_along(along_k, na, along_order, along_cyclic, d1, D1.data(), approx)) {
      *r_err = "Could not fit the tangent row";
      return false;
    }
    const float s = denom1 / float(degree);
    for (int j = 0; j < na; j++) {
      copy_v3_v3(P1[j].v, P0[j].v);
      madd_v3_v3fl(P1[j].v, D1[j].v, s);
    }
  }
  if (continuity >= 2) {
    const float den_a = Uk[degree + 1] - Uk[2];
    const float den_b = Uk[degree + 2] - Uk[2];
    if (!(den_a > 1.0e-8f) || !(den_b > 1.0e-8f)) {
      *r_err = "The second-derivative knot span is degenerate";
      return false;
    }
    if (!interp_along(along_k, na, along_order, along_cyclic, d2, D2.data(), approx)) {
      *r_err = "Could not fit the curvature row";
      return false;
    }
    for (int j = 0; j < na; j++) {
      copy_v3_v3(P11[j].v, D1[j].v);
      madd_v3_v3fl(P11[j].v, D2[j].v, den_a / float(degree - 1));
      copy_v3_v3(P2[j].v, P1[j].v);
      madd_v3_v3fl(P2[j].v, P11[j].v, den_b / float(degree));
    }
  }
  if (continuity >= 3) {
    const float den_a = Uk[degree + 1] - Uk[3];
    const float den_b = Uk[degree + 2] - Uk[3];
    const float den_c = Uk[degree + 3] - Uk[3];
    if (!(den_a > 1.0e-8f) || !(den_b > 1.0e-8f) || !(den_c > 1.0e-8f)) {
      *r_err = "The third-derivative knot span is degenerate";
      return false;
    }
    if (!interp_along(along_k, na, along_order, along_cyclic, d3, D3.data(), approx)) {
      *r_err = "Could not fit the third-derivative row";
      return false;
    }
    for (int j = 0; j < na; j++) {
      copy_v3_v3(P21[j].v, D2[j].v);
      madd_v3_v3fl(P21[j].v, D3[j].v, den_a / float(degree - 2));
      copy_v3_v3(P12[j].v, P11[j].v);
      madd_v3_v3fl(P12[j].v, P21[j].v, den_b / float(degree - 1));
      copy_v3_v3(P3[j].v, P2[j].v);
      madd_v3_v3fl(P3[j].v, P12[j].v, den_c / float(degree));
    }
  }

  const Vec3 *src[4] = {P0.data(), P1.data(), P2.data(), P3.data()};
  float edge = 0.0f;
  for (int j = 1; j < na; j++) {
    edge += len_v3v3(P0[j].v, P0[j - 1].v);
  }
  const float step = max_ff(edge / float(max_ii(na - 1, 1)), 1.0e-4f);
  Vec3 *built[4] = {P0.data(), P1.data(), P2.data(), P3.data()};
  /* A sample on a repeated knot can throw one control point off the row.
   * When that happens, rebuild the row from the previous step instead of
   * keeping the zigzag. */
  for (int k = 1; k <= continuity; k++) {
    const float limit = step * float(k + 1);
    float max_len = 0.0f;
    for (int j = 0; j < na; j++) {
      float delta[3];
      sub_v3_v3v3(delta, built[k][j].v, built[k - 1][j].v);
      max_len = max_ff(max_len, len_v3(delta));
    }
    if (!(max_len > limit)) {
      continue;
    }
    if (k == 1) {
      float avg[3] = {0.0f, 0.0f, 0.0f};
      for (int j = 0; j < na; j++) {
        float delta[3];
        sub_v3_v3v3(delta, built[k][j].v, built[k - 1][j].v);
        add_v3_v3(avg, delta);
      }
      mul_v3_fl(avg, 1.0f / float(na));
      const float alen = len_v3(avg);
      if (alen > 1.0e-8f) {
        mul_v3_fl(avg, min_ff(limit, alen) / alen);
      }
      else {
        zero_v3(avg);
      }
      for (int j = 0; j < na; j++) {
        add_v3_v3v3(built[k][j].v, built[k - 1][j].v, avg);
      }
    }
    else {
      for (int j = 0; j < na; j++) {
        float step_v[3];
        sub_v3_v3v3(step_v, built[k - 1][j].v, built[k - 2][j].v);
        add_v3_v3v3(built[k][j].v, built[k - 1][j].v, step_v);
      }
    }
  }
  for (int k = 0; k <= continuity; k++) {
    for (int j = 0; j < na; j++) {
      copy_v3_v3(rows[int64_t(k) * na + j].v, src[k][j].v);
    }
  }
  return true;
}

int ED_patch_list_sides(Nurb *nu, int *sides, int capacity)
{
  if (nu == nullptr || sides == nullptr || capacity <= 0 || !is_surface(nu)) {
    return 0;
  }
  TrimChain chain;
  trim_chain_from_surface(nu, chain);
  int n = 0;
  auto push = [&](const int side) {
    if (n < capacity) {
      sides[n++] = side;
    }
  };
  /* An open exterior trim is the visible cut. A closed trim is a loop, not one
   * side of a four-sided patch, so the parameter edges stay available. */
  if (chain.valid && !chain.closed) {
    push(SIDE_TRIM);
    return n;
  }
  for (int side = 0; side < 4; side++) {
    if (side_is_boundary(nu, side)) {
      push(side);
    }
  }
  return n;
}

bool ED_patch_sample_side(Object *ob,
                          Nurb *nu,
                          const int side,
                          const float t,
                          float p[3],
                          float d1[3],
                          float d2[3])
{
  if (ob == nullptr || nu == nullptr || p == nullptr) {
    return false;
  }
  TrimChain chain;
  trim_chain_from_surface(nu, chain);
  EdgeSample sample;
  if (!sample_visible(ob, nu, side, &chain, t, false, sample)) {
    return false;
  }
  if (!std::isfinite(sample.p[0]) || !std::isfinite(sample.p[1]) || !std::isfinite(sample.p[2])) {
    return false;
  }
  copy_v3_v3(p, sample.p);
  if (d1 != nullptr) {
    copy_v3_v3(d1, sample.d1);
  }
  if (d2 != nullptr) {
    copy_v3_v3(d2, sample.d2);
  }
  return true;
}

bool ED_patch_fit_cross_rows(const Nurb *nu,
                             const bool cross_u,
                             const bool at_end,
                             const int continuity,
                             const float *pos_xyz,
                             const float *d1_xyz,
                             const float *d2_xyz,
                             const int na,
                             float *rows_xyz,
                             const char **r_err,
                             const float *d3_xyz)
{
  if (r_err == nullptr) {
    return false;
  }
  if (continuity < 0 || continuity > 3 || (continuity == 3 && d3_xyz == nullptr) || nu == nullptr ||
      pos_xyz == nullptr || rows_xyz == nullptr || na < 2)
  {
    *r_err = "The patch row fit was given a bad continuity";
    return false;
  }
  const int expect = cross_u ? nu->pntsv : nu->pntsu;
  if (expect != na) {
    *r_err = "The boundary sample count does not match the patch";
    return false;
  }
  Vector<Vec3> pos(na), d1(na), d2(na), d3(na), rows(int64_t(continuity + 1) * na);
  for (int j = 0; j < na; j++) {
    copy_v3_v3(pos[j].v, pos_xyz + int64_t(j) * 3);
    if (d1_xyz != nullptr) {
      copy_v3_v3(d1[j].v, d1_xyz + int64_t(j) * 3);
    }
    if (d2_xyz != nullptr) {
      copy_v3_v3(d2[j].v, d2_xyz + int64_t(j) * 3);
    }
    if (d3_xyz != nullptr) {
      copy_v3_v3(d3[j].v, d3_xyz + int64_t(j) * 3);
    }
  }
  bool approx = false;
  if (!fit_cross_rows(nu, cross_u, at_end, continuity, pos.data(),
                      (continuity >= 1) ? d1.data() : nullptr,
                      (continuity >= 2) ? d2.data() : nullptr,
                      (continuity >= 3) ? d3.data() : nullptr, rows.data(), approx, r_err))
  {
    return false;
  }
  for (int k = 0; k <= continuity; k++) {
    for (int j = 0; j < na; j++) {
      copy_v3_v3(rows_xyz + (int64_t(k) * na + j) * 3, rows[int64_t(k) * na + j].v);
    }
  }
  return true;
}

}  // namespace blender
