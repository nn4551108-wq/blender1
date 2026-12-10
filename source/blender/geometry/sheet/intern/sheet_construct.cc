/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <algorithm>
#include <cmath>
#include <cstring>

#include "BKE_curve.hh"
#include "BKE_nurbs_fit.hh"
#include "BLI_listbase.hh"
#include "BLI_math_base_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_rotation_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_vector.hh"
#include "DNA_curve_types.h"
#include "GEO_sheet_construct.hh"
#include "MEM_guardedalloc.h"

namespace blender::surface_construct {
static constexpr int SKIN_MAX_PTS = 64;
bool elevate_v(Nurb *nu, const char **r_err);
static void bp_to_h(const BPoint &bp, float h[4])
{
  float w = bp.vec[3];
  if (fabsf(w) < 1.0e-8f) {
    w = 1.0f;
  }
  h[0] = bp.vec[0] * w;
  h[1] = bp.vec[1] * w;
  h[2] = bp.vec[2] * w;
  h[3] = w;
}

static void h_to_bp(const float h[4], BPoint *bp)
{
  float w = h[3];
  if (fabsf(w) < 1.0e-8f) {
    w = 1.0f;
  }
  float co[3] = {h[0] / w, h[1] / w, h[2] / w};
  bp_set(bp, co, w, 1.0f, 0.0f);
}

static int knot_count_u(const Nurb *nu)
{
  return KNOTSU(nu);
}

static void domain_u(const Nurb *nu, float *umin, float *umax)
{
  float vmin, vmax;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), umin, umax, &vmin, &vmax);
}

static bool nurb_curve_eval(
    const Nurb *nu, float t01, float co[3], float tan[3], bool do_tan, float *r_radius)
{
  if (nu == nullptr || nu->bp == nullptr || nu->knotsu == nullptr || nu->pntsu < 1 ||
      nu->orderu < 2)
  {
    return false;
  }
  float umin, umax;
  domain_u(nu, &umin, &umax);
  const float span = umax - umin;
  if (fabsf(span) < 1.0e-12f) {
    return false;
  }
  t01 = clamp_f(t01, 0.0f, 1.0f);
  const bool cyclic = (nu->flagu & CU_NURB_CYCLIC) != 0;
  if (cyclic && t01 >= 1.0f) {
    t01 = 0.0f;
  }
  float u = umin + t01 * span;
  if (cyclic && u >= umax) {
    u = umin;
  }

  const int cycl = cyclic ? (nu->orderu - 1) : 0;
  const int eval_n = nu->pntsu + cycl;
  const int expect_knots = eval_n + nu->orderu;
  Vector<BPoint> ext;
  BPoint *pts = nu->bp;
  int npts = nu->pntsu;
  if (cyclic && cycl > 0 && knot_count_u(nu) == expect_knots) {
    ext.resize(eval_n);
    for (int i = 0; i < nu->pntsu; i++) {
      ext[i] = nu->bp[i];
    }
    for (int i = 0; i < cycl; i++) {
      ext[nu->pntsu + i] = nu->bp[i];
    }
    pts = ext.data();
    npts = eval_n;
  }

  BPoint out[2];
  memset(out, 0, sizeof(out));
  const int nd = (do_tan && nu->orderu - 1 >= 1) ? 1 : 0;
  BKE_nurbs_curve_eval(u, nu->knotsu, npts, nu->orderu, pts, 1, nd, out);
  copy_v3_v3(co, out[0].vec);
  if (!finite3(co)) {
    return false;
  }
  if (do_tan) {
    if (nd == 1 && finite3(out[1].vec) && normalize_v3_v3(tan, out[1].vec) > 1.0e-8f) {
      /* tangent from the derivative */
    }
    else {
      zero_v3(tan);
    }
  }
  if (r_radius != nullptr) {
    const int n = nu->pntsu;
    float r = 1.0f;
    if (n == 1) {
      r = nu->bp[0].radius;
    }
    else if (cyclic) {
      const float f = t01 * float(n);
      const int i0 = clamp_i(int(floorf(f)), 0, n - 1);
      const int i1 = (i0 + 1) % n;
      const float s = f - floorf(f);
      r = (1.0f - s) * nu->bp[i0].radius + s * nu->bp[i1].radius;
    }
    else {
      const float f = t01 * float(n - 1);
      const int i0 = clamp_i(int(floorf(f)), 0, n - 2);
      const float s = f - float(i0);
      r = (1.0f - s) * nu->bp[i0].radius + s * nu->bp[i0 + 1].radius;
    }
    *r_radius = (r > 1.0e-6f) ? r : 1.0f;
  }
  return true;
}

/** Point on the curve. Falls back to the control polygon if evaluation fails. */
static bool sample_curve(const Nurb *nu, float t01, float co[3], float tan[3], bool do_tan)
{
  float rad = 1.0f;
  if (nurb_curve_eval(nu, t01, co, tan, do_tan, &rad)) {
    if (!do_tan || len_v3(tan) > 1.0e-8f) {
      return true;
    }
  }
  if (nu == nullptr || nu->bp == nullptr || nu->pntsu < 1) {
    return false;
  }
  const int n = nu->pntsu;
  const bool cyclic = (nu->flagu & CU_NURB_CYCLIC) != 0;
  if (n == 1) {
    copy_v3_v3(co, nu->bp[0].vec);
    if (do_tan) {
      tan[0] = 1.0f;
      tan[1] = tan[2] = 0.0f;
    }
    return finite3(co);
  }
  t01 = clamp_f(t01, 0.0f, 1.0f);
  if (cyclic && t01 >= 1.0f) {
    t01 = 0.0f;
  }
  const float f = cyclic ? (t01 * float(n)) : (t01 * float(n - 1));
  const int i0 = clamp_i(int(floorf(f)), 0, n - 1);
  const int i1 = cyclic ? ((i0 + 1) % n) : min_ii(i0 + 1, n - 1);
  const float s = f - floorf(f);
  interp_v3_v3v3(co, nu->bp[i0].vec, nu->bp[i1].vec, s);
  if (do_tan) {
    sub_v3_v3v3(tan, nu->bp[i1].vec, nu->bp[i0].vec);
    if (normalize_v3(tan) < 1.0e-8f) {
      tan[0] = 1.0f;
      tan[1] = tan[2] = 0.0f;
    }
  }
  return finite3(co);
}

bool surf_eval_01(const Nurb *nu, float un, float vn, float co[3], float du[3], float dv[3])
{
  if (nu == nullptr || nu->bp == nullptr || nu->knotsu == nullptr || nu->pntsv < 2 ||
      nu->knotsv == nullptr)
  {
    return false;
  }
  float umin, umax, vmin, vmax;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  if (fabsf(umax - umin) < 1.0e-12f || fabsf(vmax - vmin) < 1.0e-12f) {
    return false;
  }
  un = clamp_f(un, 0.0f, 1.0f);
  vn = clamp_f(vn, 0.0f, 1.0f);
  const bool uc = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool vc = (nu->flagv & CU_NURB_CYCLIC) != 0;
  if (uc && un >= 1.0f) {
    un = 0.0f;
  }
  if (vc && vn >= 1.0f) {
    vn = 0.0f;
  }
  const float u = umin + un * (umax - umin);
  const float v = vmin + vn * (vmax - vmin);
  const bool deriv = du != nullptr && dv != nullptr;
  BPoint out[3];
  memset(out, 0, sizeof(out));
  BKE_nurbs_surf_eval(u,
                      v,
                      nu->pntsu,
                      nu->orderu,
                      nu->knotsu,
                      nu->pntsv,
                      nu->orderv,
                      nu->knotsv,
                      nu->bp,
                      deriv ? 1 : 0,
                      out,
                      nullptr,
                      uc,
                      vc);
  copy_v3_v3(co, out[0].vec);
  if (!finite3(co)) {
    return false;
  }
  if (deriv) {
    copy_v3_v3(du, out[1].vec);
    copy_v3_v3(dv, out[2].vec);
  }
  return true;
}

static float greville_abs(const float *U, int i, int degree)
{
  float s = 0.0f;
  for (int k = 1; k <= degree; k++) {
    s += U[i + k];
  }
  return s / float(degree);
}

static bool solve_linear(double *A, double *b, int n)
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
    if (best < 1.0e-12) {
      return false;
    }
    if (piv != col) {
      for (int c = col; c < n; c++) {
        std::swap(A[col * n + c], A[piv * n + c]);
      }
      std::swap(b[col], b[piv]);
    }
    const double diag = A[col * n + col];
    for (int row = col + 1; row < n; row++) {
      const double f = A[row * n + col] / diag;
      A[row * n + col] = 0.0;
      for (int c = col + 1; c < n; c++) {
        A[row * n + c] -= f * A[col * n + c];
      }
      b[row] -= f * b[col];
    }
  }
  for (int col = n - 1; col >= 0; col--) {
    double s = b[col];
    for (int c = col + 1; c < n; c++) {
      s -= A[col * n + c] * b[c];
    }
    const double diag = A[col * n + col];
    if (fabs(diag) < 1.0e-14) {
      return false;
    }
    b[col] = s / diag;
  }
  return true;
}

static bool basis_row(const float *knots, int npts, int order, float u, float *N)
{
  for (int i = 0; i < npts; i++) {
    N[i] = 0.0f;
  }
  if (order < 2 || order > NURBS_MAX_ORDER || npts < order) {
    return false;
  }
  const int p = order - 1;
  const float lo = knots[p];
  const float hi = knots[npts];
  if (u < lo) {
    u = lo;
  }
  if (u > hi) {
    u = hi;
  }
  const int span = BKE_bspline_nz_basis_range(u, const_cast<float *>(knots), npts, order);
  float b[NURBS_MAX_ORDER][NURBS_MAX_ORDER];
  memset(b, 0, sizeof(b));
  BKE_bspline_basis_eval(u, span, const_cast<float *>(knots), npts + order, order, 0, b);
  for (int j = 0; j <= p; j++) {
    const int idx = span - p + j;
    if (idx >= 0 && idx < npts) {
      N[idx] = b[0][j];
    }
  }
  float sum = 0.0f;
  for (int i = 0; i < npts; i++) {
    sum += N[i];
  }
  return fabsf(sum) > 1.0e-4f;
}

static bool should_preserve(const Nurb *nu)
{
  return is_rational_circle(nu) || ((nu->flagu & CU_NURB_CUSTOM) != 0);
}

static bool same_structure(const Nurb *a, const Nurb *b)
{
  if (a->pntsu != b->pntsu || a->orderu != b->orderu || a->flagu != b->flagu) {
    return false;
  }
  if ((a->knotsu == nullptr) != (b->knotsu == nullptr)) {
    return false;
  }
  if (a->knotsu == nullptr) {
    return true;
  }
  const int n = KNOTSU(a);
  for (int i = 0; i < n; i++) {
    if (fabsf(a->knotsu[i] - b->knotsu[i]) > 1.0e-5f) {
      return false;
    }
  }
  return true;
}

static bool make_target_knots(int pnts, short order, short flag, Vector<float> &knots)
{
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = pnts;
  nu->pntsv = 1;
  nu->orderu = order;
  nu->orderv = 1;
  nu->flagu = eNurbKnotFlag(int(flag) & ~int(CU_NURB_CUSTOM));
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(pnts), __func__);
  for (int i = 0; i < pnts; i++) {
    nu->bp[i].vec[3] = 1.0f;
  }
  BKE_nurb_knot_calc_u(nu);
  const bool ok = nu->knotsu != nullptr;
  if (ok) {
    const int nk = KNOTSU(nu);
    knots.resize(nk);
    for (int i = 0; i < nk; i++) {
      knots[i] = nu->knotsu[i];
    }
  }
  BKE_nurb_free(nu);
  return ok;
}

SkinRow row_from_nurb(const Nurb *nu)
{
  SkinRow row;
  row.pnts = nu->pntsu;
  row.order = nu->orderu;
  row.flag = nu->flagu;
  row.custom_knots = ((nu->flagu & CU_NURB_CUSTOM) != 0) && nu->knotsu != nullptr;
  if (nu->knotsu != nullptr) {
    const int nk = KNOTSU(nu);
    row.knots.resize(nk);
    for (int i = 0; i < nk; i++) {
      row.knots[i] = nu->knotsu[i];
    }
  }
  row.bp.resize(nu->pntsu);
  for (int i = 0; i < nu->pntsu; i++) {
    row.bp[i] = nu->bp[i];
    if (fabsf(row.bp[i].vec[3]) < 1.0e-8f) {
      row.bp[i].vec[3] = 1.0f;
    }
    row.bp[i].f1 = SELECT;
  }
  return row;
}

static SkinRow resample_samples(const Nurb *src, const SkinRow &proto)
{
  SkinRow row = proto;
  row.bp.resize(proto.pnts);
  const bool cyclic = (proto.flag & CU_NURB_CYCLIC) != 0;
  for (int i = 0; i < proto.pnts; i++) {
    const float t = cyclic ? (float(i) / float(proto.pnts)) :
                             ((proto.pnts == 1) ? 0.0f : float(i) / float(proto.pnts - 1));
    float co[3];
    float tan[3];
    float radius = 1.0f;
    if (!nurb_curve_eval(src, t, co, tan, false, &radius)) {
      sample_curve(src, t, co, tan, false);
      radius = 1.0f;
    }
    bp_set(&row.bp[i], co, 1.0f, radius, 0.0f);
  }
  return row;
}

static SkinRow resample_interpolate(
    const Nurb *src, int pnts, short order, short flag, const Vector<float> &knots)
{
  SkinRow row;
  row.pnts = pnts;
  row.order = order;
  row.flag = flag;
  row.custom_knots = false;
  row.knots = knots;
  row.bp.resize(pnts);
  const bool cyclic = (flag & CU_NURB_CYCLIC) != 0;
  auto as_samples = [&]() {
    for (int i = 0; i < pnts; i++) {
      const float t = cyclic ? (float(i) / float(pnts)) : float(i) / float(pnts - 1);
      float co[3], tan[3];
      sample_curve(src, t, co, tan, false);
      bp_set(&row.bp[i], co, 1.0f, 1.0f, 0.0f);
    }
  };
  if (cyclic || knots.size() < 2) {
    as_samples();
    return row;
  }
  const int degree = order - 1;
  float umin = knots[degree];
  float umax = knots[pnts];
  const float span = umax - umin;
  if (fabsf(span) < 1.0e-12f) {
    as_samples();
    return row;
  }
  Vector<double> A(size_t(pnts) * size_t(pnts), 0.0);
  Vector<double> bx(pnts), by(pnts), bz(pnts);
  Vector<float> N(pnts);
  bool ok = true;
  for (int i = 0; i < pnts; i++) {
    const float g = greville_abs(knots.data(), i, degree);
    const float t = clamp_f((g - umin) / span, 0.0f, 1.0f);
    float co[3], tan[3];
    if (!sample_curve(src, t, co, tan, false)) {
      ok = false;
      break;
    }
    if (!basis_row(knots.data(), pnts, order, g, N.data())) {
      ok = false;
      break;
    }
    for (int k = 0; k < pnts; k++) {
      A[size_t(i) * size_t(pnts) + size_t(k)] = double(N[k]);
    }
    bx[i] = co[0];
    by[i] = co[1];
    bz[i] = co[2];
  }
  Vector<double> Ax = A, Ay = A, Az = A;
  if (!ok || !solve_linear(Ax.data(), bx.data(), pnts) ||
      !solve_linear(Ay.data(), by.data(), pnts) || !solve_linear(Az.data(), bz.data(), pnts))
  {
    as_samples();
    return row;
  }
  for (int i = 0; i < pnts; i++) {
    float co[3] = {float(bx[i]), float(by[i]), float(bz[i])};
    if (!finite3(co)) {
      as_samples();
      return row;
    }
    bp_set(&row.bp[i], co, 1.0f, 1.0f, 0.0f);
  }
  return row;
}

bool align_curves(const Vector<Nurb *> &src, Vector<SkinRow> &rows, const char **r_err)
{
  if (src.is_empty()) {
    *r_err = "No curves to skin";
    return false;
  }
  bool same = true;
  for (int i = 1; i < src.size(); i++) {
    if (!same_structure(src[0], src[i])) {
      same = false;
    }
  }
  if (same) {
    for (const Nurb *nu : src) {
      rows.append(row_from_nurb(nu));
    }
    return true;
  }
  int pres = -1;
  for (int i = 0; i < src.size(); i++) {
    if (should_preserve(src[i])) {
      pres = i;
      break;
    }
  }
  if (pres >= 0) {
    SkinRow proto = row_from_nurb(src[pres]);
    if (proto.knots.is_empty()) {
      if (!make_target_knots(
              proto.pnts, proto.order, proto.flag & short(~CU_NURB_CUSTOM), proto.knots))
      {
        *r_err = "Could not build knots for the preserved curve";
        return false;
      }
    }
    for (int i = 0; i < src.size(); i++) {
      if (i == pres) {
        rows.append(row_from_nurb(src[i]));
      }
      else {
        rows.append(resample_samples(src[i], proto));
      }
    }
    return true;
  }
  bool all_cyclic = true;
  int maxp = 2;
  for (const Nurb *nu : src) {
    if ((nu->flagu & CU_NURB_CYCLIC) == 0) {
      all_cyclic = false;
    }
    maxp = max_ii(maxp, nu->pntsu);
  }
  const short order = 4;
  const int pnts = max_ii(int(order), maxp);
  const short flag = all_cyclic ? short(CU_NURB_CYCLIC) : short(CU_NURB_ENDPOINT);
  Vector<float> knots;
  if (!make_target_knots(pnts, order, flag, knots)) {
    *r_err = "Could not build a common knot vector";
    return false;
  }
  for (const Nurb *nu : src) {
    rows.append(resample_interpolate(nu, pnts, order, flag, knots));
  }
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Curve collection
 * \{ */

Nurb *duplicate_as_nurbs(const Nurb *src)
{
  if (src == nullptr) {
    return nullptr;
  }
  Nurb *nu = BKE_nurb_duplicate(src);
  if (nu->type == CU_BEZIER) {
    const char *err = nullptr;
    if (!BKE_nurb_type_convert(nu, CU_NURBS, true, &err)) {
      BKE_nurb_free(nu);
      return nullptr;
    }
  }
  else if (nu->type == CU_POLY) {
    nu->type = CU_NURBS;
    if (nu->pntsv < 1) {
      nu->pntsv = 1;
    }
    nu->orderv = 1;
    nu->orderu = (nu->pntsu < 4) ? short(max_ii(2, nu->pntsu)) : 4;
    nu->flagu = eNurbKnotFlag((nu->flagu & CU_NURB_CYCLIC) | CU_NURB_ENDPOINT);
    if (nu->bp != nullptr) {
      for (int i = 0; i < nu->pntsu; i++) {
        if (fabsf(nu->bp[i].vec[3]) < 1.0e-8f) {
          nu->bp[i].vec[3] = 1.0f;
        }
      }
    }
    BKE_nurb_knot_calc_u(nu);
  }
  if (nu->type != CU_NURBS || nu->bp == nullptr || nu->pntsu < 2) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  if (nu->pntsv < 1) {
    nu->pntsv = 1;
  }
  if (nu->orderu < 2 || nu->orderu > nu->pntsu) {
    nu->orderu = short(clamp_i(nu->pntsu, 2, min_ii(nu->pntsu, NURBS_MAX_ORDER)));
  }
  if (nu->knotsu == nullptr) {
    BKE_nurb_knot_calc_u(nu);
  }
  if (nu->knotsu == nullptr || !BKE_nurb_check_valid_u(nu)) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

struct Frame {
  float pos[3];
  float x[3], y[3], z[3];
};

static void frame_init(Frame &f, const float pos[3], const float tang[3])
{
  copy_v3_v3(f.pos, pos);
  copy_v3_v3(f.z, tang);
  if (normalize_v3(f.z) < 1.0e-8f) {
    f.z[0] = 0.0f;
    f.z[1] = 0.0f;
    f.z[2] = 1.0f;
  }
  float up[3] = {0.0f, 0.0f, 1.0f};
  if (fabsf(dot_v3v3(up, f.z)) > 0.9f) {
    up[0] = 0.0f;
    up[1] = 1.0f;
    up[2] = 0.0f;
  }
  cross_v3_v3v3(f.x, up, f.z);
  normalize_v3(f.x);
  cross_v3_v3v3(f.y, f.z, f.x);
  normalize_v3(f.y);
}

static void frame_advance(const Frame &prev, const float pos[3], const float tang[3], Frame &next)
{
  copy_v3_v3(next.pos, pos);
  copy_v3_v3(next.z, tang);
  if (normalize_v3(next.z) < 1.0e-8f) {
    next = prev;
    copy_v3_v3(next.pos, pos);
    return;
  }
  float v1[3];
  sub_v3_v3v3(v1, pos, prev.pos);
  const float c1 = dot_v3v3(v1, v1);
  float rl[3], tl[3];
  if (c1 < 1.0e-12f) {
    copy_v3_v3(rl, prev.x);
    copy_v3_v3(tl, prev.z);
  }
  else {
    const float f = 2.0f / c1;
    copy_v3_v3(rl, prev.x);
    madd_v3_v3fl(rl, v1, -f * dot_v3v3(v1, prev.x));
    copy_v3_v3(tl, prev.z);
    madd_v3_v3fl(tl, v1, -f * dot_v3v3(v1, prev.z));
  }
  float v2[3];
  sub_v3_v3v3(v2, next.z, tl);
  const float c2 = dot_v3v3(v2, v2);
  if (c2 < 1.0e-12f) {
    copy_v3_v3(next.x, rl);
  }
  else {
    const float f = 2.0f / c2;
    copy_v3_v3(next.x, rl);
    madd_v3_v3fl(next.x, v2, -f * dot_v3v3(v2, rl));
  }
  madd_v3_v3fl(next.x, next.z, -dot_v3v3(next.x, next.z));
  if (normalize_v3(next.x) < 1.0e-8f) {
    frame_init(next, pos, next.z);
    return;
  }
  cross_v3_v3v3(next.y, next.z, next.x);
  normalize_v3(next.y);
}

static bool section_locals(const Nurb *sec, Vector<float> &local, float origin[3])
{
  const int n = sec->pntsu;
  if (n < 2) {
    return false;
  }
  zero_v3(origin);
  for (int i = 0; i < n; i++) {
    add_v3_v3(origin, sec->bp[i].vec);
  }
  mul_v3_fl(origin, 1.0f / float(n));
  float nrm[3] = {0.0f, 0.0f, 0.0f};
  for (int i = 0; i < n; i++) {
    const int j = (i + 1) % n;
    const float *a = sec->bp[i].vec;
    const float *b = sec->bp[j].vec;
    nrm[0] += (a[1] - b[1]) * (a[2] + b[2]);
    nrm[1] += (a[2] - b[2]) * (a[0] + b[0]);
    nrm[2] += (a[0] - b[0]) * (a[1] + b[1]);
  }
  if (normalize_v3(nrm) < 1.0e-8f) {
    float chord[3];
    sub_v3_v3v3(chord, sec->bp[n - 1].vec, sec->bp[0].vec);
    if (normalize_v3(chord) < 1.0e-8f) {
      nrm[0] = 0.0f;
      nrm[1] = 0.0f;
      nrm[2] = 1.0f;
    }
    else {
      float tmp[3] = {0.0f, 0.0f, 1.0f};
      if (fabsf(dot_v3v3(tmp, chord)) > 0.9f) {
        tmp[0] = 0.0f;
        tmp[1] = 1.0f;
        tmp[2] = 0.0f;
      }
      cross_v3_v3v3(nrm, chord, tmp);
      if (normalize_v3(nrm) < 1.0e-8f) {
        nrm[0] = 0.0f;
        nrm[1] = 0.0f;
        nrm[2] = 1.0f;
      }
    }
  }
  float x_axis[3];
  sub_v3_v3v3(x_axis, sec->bp[0].vec, origin);
  madd_v3_v3fl(x_axis, nrm, -dot_v3v3(x_axis, nrm));
  if (normalize_v3(x_axis) < 1.0e-8f) {
    ortho_v3_v3(x_axis, nrm);
    normalize_v3(x_axis);
  }
  float y_axis[3];
  cross_v3_v3v3(y_axis, nrm, x_axis);
  normalize_v3(y_axis);
  local.resize(size_t(n) * 3);
  for (int i = 0; i < n; i++) {
    float rel[3];
    sub_v3_v3v3(rel, sec->bp[i].vec, origin);
    local[size_t(i) * 3 + 0] = dot_v3v3(rel, x_axis);
    local[size_t(i) * 3 + 1] = dot_v3v3(rel, y_axis);
    local[size_t(i) * 3 + 2] = dot_v3v3(rel, nrm);
  }
  return true;
}

static void place_section(
    const Nurb *sec, const Vector<float> &local, const Frame &f, float scale, Vector<BPoint> &out)
{
  const int n = sec->pntsu;
  out.resize(n);
  for (int i = 0; i < n; i++) {
    out[i] = sec->bp[i];
    float p[3];
    copy_v3_v3(p, f.pos);
    madd_v3_v3fl(p, f.x, local[size_t(i) * 3 + 0] * scale);
    madd_v3_v3fl(p, f.y, local[size_t(i) * 3 + 1] * scale);
    madd_v3_v3fl(p, f.z, local[size_t(i) * 3 + 2] * scale);
    copy_v3_v3(out[i].vec, p);
    out[i].f1 = SELECT;
  }
}

/** A polyline rail keeps its corners, so it keeps the old fixed stations and order 2. */
static bool sweep_fits_rail(const Nurb *rail)
{
  return rail->orderu > 2;
}

/** Polynomial spans of a curve, for #bke::nurbs_fit::dense_sample_count. */
static int curve_spans(const Nurb *nu)
{
  const bool cyclic = (nu->flagu & CU_NURB_CYCLIC) != 0;
  return cyclic ? nu->pntsu : max_ii(nu->pntsu - nu->orderu + 1, 1);
}

static int station_count(const Nurb *rail)
{
  if (!sweep_fits_rail(rail)) {
    int n = max_ii(rail->pntsu, 8);
    return min_ii(n, 32);
  }
  return bke::nurbs_fit::dense_sample_count(curve_spans(rail));
}

/** Distinct knots strictly inside `[lo, hi]`, as parameters in [0, 1]. */
static void append_knots_01(const float *knots, int nk, float lo, float hi, Vector<float> &r)
{
  if (knots == nullptr || hi - lo < 1.0e-12f) {
    return;
  }
  for (int k = 0; k < nk; k++) {
    if (knots[k] <= lo || knots[k] >= hi || (k > 0 && knots[k] == knots[k - 1])) {
      continue;
    }
    r.append((knots[k] - lo) / (hi - lo));
  }
}

static void append_curve_knots(const Nurb *nu, Vector<float> &r)
{
  float umin, umax;
  domain_u(nu, &umin, &umax);
  append_knots_01(nu->knotsu, KNOTSU(nu), umin, umax, r);
}

/**
 * `count` uniform station parameters in [0, 1] ([0, 1) when cyclic), with the
 * nearest one moved onto each of `knots`. A polyline input then has a station on
 * every corner, which the fit keeps sharp.
 */
static Vector<float> station_params(int count, bool cyclic, const Vector<float> &knots)
{
  const float step = 1.0f / float(cyclic ? count : count - 1);
  Vector<float> params(count);
  Vector<bool> moved(count, false);
  for (int i = 0; i < count; i++) {
    params[i] = float(i) * step;
  }
  if (!cyclic) {
    params[count - 1] = 1.0f;
  }
  for (const float k : knots) {
    if (k < 0.01f * step || k > 1.0f - 0.01f * step) {
      continue;
    }
    const int i = clamp_i(int(roundf(k / step)), 0, count - 1);
    if (fabsf(params[i] - k) < 1.0e-6f) {
      moved[i] = true;
    }
    else if (!moved[i] && i > 0 && (cyclic || i < count - 1)) {
      params[i] = k;
      moved[i] = true;
    }
    else {
      params.append(k);
    }
  }
  std::sort(params.begin(), params.end());
  Vector<float> out;
  for (const float t : params) {
    if (out.is_empty() || t - out.last() > 0.01f * step) {
      out.append(t);
    }
  }
  return out;
}

/**
 * Refit the V direction of a strip of exact station rows at `params` as a cubic.
 * Returns the strip itself when no fit reaches the tolerance.
 */
static Nurb *fit_station_strip(Nurb *strip, const Span<float> params)
{
  Vector<float3> pts;
  for (int i = 0; i < strip->pntsu * strip->pntsv; i++) {
    pts.append(float3(strip->bp[i].vec));
  }
  bke::nurbs_fit::FitStats stats;
  Nurb *fit = bke::nurbs_fit::fit_rows_v(*strip,
                                         params,
                                         bke::nurbs_fit::default_order,
                                         bke::nurbs_fit::tolerance_from_points(pts),
                                         bke::nurbs_fit::max_fit_rows,
                                         &stats);
  if (fit == nullptr) {
    /* Order two already represents each exact station span without subdivisions. */
    strip->resolv = 1;
    return strip;
  }
  fit->resolv = short(bke::nurbs_fit::display_resolution(stats));
  BKE_nurb_free(strip);
  return fit;
}

Nurb *build_sweep(const Nurb *rail, const Nurb *section, bool rotate, const char **r_err)
{
  Vector<float> local;
  float origin[3];
  if (!section_locals(section, local, origin)) {
    *r_err = "Section curve needs at least two points";
    return nullptr;
  }
  const bool cyclic = (rail->flagu & CU_NURB_CYCLIC) != 0;
  /* A fitted rail gets a station on each of its knots, so its C0 knots stay sharp. */
  Vector<float> rail_knots;
  if (sweep_fits_rail(rail)) {
    append_curve_knots(rail, rail_knots);
  }
  const Vector<float> params = station_params(station_count(rail), cyclic, rail_knots);
  const int nV = int(params.size());
  Vector<Frame> frames(nV);
  float p0[3], t0[3];
  if (!sample_curve(rail, 0.0f, p0, t0, true)) {
    *r_err = "Could not evaluate the rail";
    return nullptr;
  }
  frame_init(frames[0], p0, t0);
  for (int i = 1; i < nV; i++) {
    const float t = params[i];
    float p[3], tan[3];
    if (!sample_curve(rail, t, p, tan, true)) {
      *r_err = "Could not evaluate the rail";
      return nullptr;
    }
    frame_advance(frames[i - 1], p, tan, frames[i]);
  }
  SkinRow proto = row_from_nurb(section);
  Vector<SkinRow> rows;
  for (int i = 0; i < nV; i++) {
    const float t = params[i];
    float rad = 1.0f;
    float dummy[3], dtan[3];
    nurb_curve_eval(rail, t, dummy, dtan, false, &rad);
    SkinRow row = proto;
    if (rotate) {
      place_section(section, local, frames[i], rad, row.bp);
    }
    else {
      float delta[3];
      sub_v3_v3v3(delta, frames[i].pos, frames[0].pos);
      row.bp.resize(section->pntsu);
      for (int u = 0; u < section->pntsu; u++) {
        row.bp[u] = section->bp[u];
        add_v3_v3(row.bp[u].vec, delta);
        row.bp[u].f1 = SELECT;
      }
    }
    rows.append(std::move(row));
  }
  const short vflag = cyclic ? short(CU_NURB_CYCLIC) : short(CU_NURB_ENDPOINT);
  Nurb *strip = surface_from_rows(rows, 2, vflag, false, nullptr, 0, r_err);
  if (strip == nullptr || !sweep_fits_rail(rail)) {
    return strip;
  }
  /* The rows are exact sections at the station parameters. One cubic fit along
   * the rail replaces the ruled strip between them. */
  return fit_station_strip(strip, params);
}

static void map_section_between(
    const BPoint *sec, int n, const float A[3], const float B[3], Vector<BPoint> &out)
{
  out.resize(n);
  float s0[3], s1[3], chord_s[3], chord_t[3];
  copy_v3_v3(s0, sec[0].vec);
  copy_v3_v3(s1, sec[n - 1].vec);
  sub_v3_v3v3(chord_s, s1, s0);
  sub_v3_v3v3(chord_t, B, A);
  const float len_s = len_v3(chord_s);
  float dir_s[3], dir_t[3];
  copy_v3_v3(dir_s, chord_s);
  copy_v3_v3(dir_t, chord_t);
  float rot[3][3];
  unit_m3(rot);
  if (normalize_v3(dir_s) > 1.0e-8f && normalize_v3(dir_t) > 1.0e-8f) {
    const float d = dot_v3v3(dir_s, dir_t);
    if (d < -0.9999f) {
      float axis[3];
      ortho_v3_v3(axis, dir_s);
      axis_angle_to_mat3(rot, axis, float(M_PI));
    }
    else if (d <= 0.9999f) {
      rotation_between_vecs_to_mat3(rot, dir_s, dir_t);
    }
  }
  for (int i = 0; i < n; i++) {
    out[i] = sec[i];
    float rel[3], perp[3];
    sub_v3_v3v3(rel, sec[i].vec, s0);
    const float along = (len_s > 1.0e-8f) ? dot_v3v3(rel, dir_s) : 0.0f;
    const float t = (len_s > 1.0e-8f) ? (along / len_s) : 0.0f;
    madd_v3_v3v3fl(perp, rel, dir_s, -along);
    mul_m3_v3(rot, perp);
    float pos[3];
    copy_v3_v3(pos, A);
    madd_v3_v3fl(pos, chord_t, t);
    add_v3_v3(pos, perp);
    copy_v3_v3(out[i].vec, pos);
    out[i].f1 = SELECT;
  }
  copy_v3_v3(out[0].vec, A);
  copy_v3_v3(out[n - 1].vec, B);
}

/** Two polyline rails keep their corner stations: one row per rail point and order 2. */
static bool birail_fits_rails(const Vector<Nurb *> &rails)
{
  return rails[0]->orderu > 2 || rails[1]->orderu > 2;
}

/** Control row of the iso curve at `v01` of a surface with an open V, in its U form. */
static bool iso_row_v(const Nurb *surf, float v01, Vector<BPoint> &out)
{
  const int nu = surf->pntsu;
  const int nv = surf->pntsv;
  if (surf->knotsv == nullptr || (surf->flagv & CU_NURB_CYCLIC) != 0) {
    return false;
  }
  const float lo = surf->knotsv[surf->orderv - 1];
  const float hi = surf->knotsv[nv];
  Vector<float> N(nv);
  if (!basis_row(
          surf->knotsv, nv, surf->orderv, lo + clamp_f(v01, 0.0f, 1.0f) * (hi - lo), N.data()))
  {
    return false;
  }
  out.resize(nu);
  for (int u = 0; u < nu; u++) {
    float h[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    for (int j = 0; j < nv; j++) {
      float hj[4];
      bp_to_h(surf->bp[j * nu + u], hj);
      madd_v4_v4fl(h, hj, N[j]);
    }
    out[u] = surf->bp[u];
    const float w = (fabsf(h[3]) < 1.0e-8f) ? 1.0f : h[3];
    out[u].vec[0] = h[0] / w;
    out[u].vec[1] = h[1] / w;
    out[u].vec[2] = h[2] / w;
    out[u].vec[3] = w;
  }
  return true;
}

Nurb *build_birail(const Vector<Nurb *> &rails_in,
                   const Vector<Nurb *> &sections,
                   const char **r_err)
{
  if (sections.is_empty()) {
    *r_err = "Birail needs a section curve";
    return nullptr;
  }
  if (sections.size() == 1 && !birail_fits_rails(rails_in)) {
    Vector<SkinRow> rail_rows;
    if (!align_curves(rails_in, rail_rows, r_err)) {
      return nullptr;
    }
    SkinRow proto = row_from_nurb(sections[0]);
    Vector<SkinRow> rows;
    for (int j = 0; j < rail_rows[0].pnts; j++) {
      SkinRow row = proto;
      map_section_between(sections[0]->bp,
                          sections[0]->pntsu,
                          rail_rows[0].bp[j].vec,
                          rail_rows[1].bp[j].vec,
                          row.bp);
      rows.append(std::move(row));
    }
    return surface_from_rows(rows,
                             rail_rows[0].order,
                             rail_rows[0].flag,
                             rail_rows[0].custom_knots,
                             rail_rows[0].knots.data(),
                             int(rail_rows[0].knots.size()),
                             r_err);
  }
  /* The section shape between the rails: the one section, or the skin of the
   * sections mapped onto the rails at their own stations. */
  SkinRow proto;
  Nurb *shape = nullptr;
  if (sections.size() == 1) {
    proto = row_from_nurb(sections[0]);
  }
  else {
    const int nV = int(sections.size());
    Vector<SkinRow> sec_rows;
    if (!align_curves(sections, sec_rows, r_err)) {
      return nullptr;
    }
    Vector<SkinRow> rows;
    for (int j = 0; j < nV; j++) {
      const float t = float(j) / float(nV - 1);
      float a[3], b[3], tan[3];
      sample_curve(rails_in[0], t, a, tan, false);
      sample_curve(rails_in[1], t, b, tan, false);
      SkinRow row = sec_rows[j];
      map_section_between(sec_rows[j].bp.data(), sec_rows[j].pnts, a, b, row.bp);
      rows.append(std::move(row));
    }
    const short vorder = short(min_ii(4, nV));
    shape = surface_from_rows(rows, vorder, CU_NURB_ENDPOINT, false, nullptr, 0, r_err);
    if (shape == nullptr) {
      return nullptr;
    }
    proto = rows[0];
  }
  /* Dense stations on the exact rails, each with the shape mapped between the
   * two rail points, then one cubic fit along the rails. */
  const bool cyclic = shape == nullptr && (rails_in[0]->flagu & CU_NURB_CYCLIC) != 0 &&
                      (rails_in[1]->flagu & CU_NURB_CYCLIC) != 0;
  int spans = max_ii(curve_spans(rails_in[0]), curve_spans(rails_in[1]));
  if (shape != nullptr) {
    spans = max_ii(spans, shape->pntsv - shape->orderv + 1);
  }
  Vector<float> knots;
  append_curve_knots(rails_in[0], knots);
  append_curve_knots(rails_in[1], knots);
  const Vector<float> params = station_params(
      bke::nurbs_fit::dense_sample_count(spans), cyclic, knots);
  Vector<SkinRow> rows;
  Vector<BPoint> iso;
  for (const float t : params) {
    float a[3], b[3], tan[3];
    if (!sample_curve(rails_in[0], t, a, tan, false) ||
        !sample_curve(rails_in[1], t, b, tan, false))
    {
      if (shape != nullptr) {
        BKE_nurb_free(shape);
      }
      *r_err = "Could not evaluate a rail";
      return nullptr;
    }
    const BPoint *sec = proto.bp.data();
    if (shape != nullptr) {
      if (!iso_row_v(shape, t, iso)) {
        BKE_nurb_free(shape);
        *r_err = "Could not evaluate the section blend";
        return nullptr;
      }
      sec = iso.data();
    }
    SkinRow row = proto;
    map_section_between(sec, proto.pnts, a, b, row.bp);
    rows.append(std::move(row));
  }
  if (shape != nullptr) {
    BKE_nurb_free(shape);
  }
  const short vflag = cyclic ? short(CU_NURB_CYCLIC) : short(CU_NURB_ENDPOINT);
  Nurb *strip = surface_from_rows(rows, 2, vflag, false, nullptr, 0, r_err);
  if (strip == nullptr) {
    return nullptr;
  }
  return fit_station_strip(strip, params);
}

static float curves_tol(const Vector<Nurb *> &curves)
{
  float mn[3] = {1.0e30f, 1.0e30f, 1.0e30f};
  float mx[3] = {-1.0e30f, -1.0e30f, -1.0e30f};
  for (const Nurb *nu : curves) {
    for (int i = 0; i < nu->pntsu; i++) {
      minmax_v3v3_v3(mn, mx, nu->bp[i].vec);
    }
  }
  float d[3];
  sub_v3_v3v3(d, mx, mn);
  return max_ff(1.0e-4f, 1.0e-3f * len_v3(d));
}

/** One side of a Coons patch: a piece of an input curve, or a straight line. */
struct CoonsSide {
  const Nurb *nu = nullptr;
  bool flip = false;
  float t0 = 0.0f;
  float t1 = 1.0f;
  float a[3] = {0.0f, 0.0f, 0.0f};
  float b[3] = {0.0f, 0.0f, 0.0f};

  void eval(float s, float r[3]) const
  {
    if (nu == nullptr) {
      interp_v3_v3v3(r, a, b, s);
      return;
    }
    float t = t0 + (t1 - t0) * s;
    if (flip) {
      t = 1.0f - t;
    }
    float tan[3];
    sample_curve(nu, clamp_f(t, 0.0f, 1.0f), r, tan, false);
  }
  /** Knots of the curve inside this side, as side parameters. */
  void knots(bool reverse, Vector<float> &r) const
  {
    if (nu == nullptr) {
      return;
    }
    Vector<float> k01;
    append_curve_knots(nu, k01);
    for (float t : k01) {
      if (flip) {
        t = 1.0f - t;
      }
      const float s = (t - t0) / (t1 - t0);
      if (s > 0.0f && s < 1.0f) {
        r.append(reverse ? 1.0f - s : s);
      }
    }
  }
  int spans() const
  {
    return (nu == nullptr) ? 1 : curve_spans(nu);
  }
};

/**
 * Coons patch of four sides in loop order. Opposite sides are (0, 2) and (1, 3).
 * The patch is sampled densely, with rows on the corners of polyline sides, and
 * fitted as a cubic. A direction that does not fit keeps its exact sample rows.
 */
static Nurb *coons_quad(const CoonsSide sides[4], const char **r_err)
{
  Vector<float> knots_u, knots_v;
  sides[0].knots(false, knots_u);
  sides[2].knots(true, knots_u);
  sides[1].knots(false, knots_v);
  sides[3].knots(true, knots_v);
  const Vector<float> pu = station_params(
      bke::nurbs_fit::dense_sample_count(max_ii(sides[0].spans(), sides[2].spans())),
      false,
      knots_u);
  const Vector<float> pv = station_params(
      bke::nurbs_fit::dense_sample_count(max_ii(sides[1].spans(), sides[3].spans())),
      false,
      knots_v);
  const int nu = int(pu.size());
  const int nv = int(pv.size());
  Nurb *grid = ed_nurb_new_surface(nu, nv, 2, 2, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (grid == nullptr) {
    *r_err = "Could not allocate the Coons patch";
    return nullptr;
  }
  Array<float3> bottom(nu), top(nu), left(nv), right(nv);
  for (int i = 0; i < nu; i++) {
    sides[0].eval(pu[i], bottom[i]);
    sides[2].eval(1.0f - pu[i], top[i]);
  }
  for (int j = 0; j < nv; j++) {
    sides[3].eval(1.0f - pv[j], left[j]);
    sides[1].eval(pv[j], right[j]);
  }
  const float3 P00 = bottom[0];
  const float3 P10 = bottom[nu - 1];
  const float3 P01 = top[0];
  const float3 P11 = top[nu - 1];
  Vector<float3> pts;
  for (int j = 0; j < nv; j++) {
    for (int i = 0; i < nu; i++) {
      const float u = pu[i];
      const float v = pv[j];
      const float3 s = bottom[i] * (1.0f - v) + top[i] * v + left[j] * (1.0f - u) + right[j] * u -
                       P00 * ((1.0f - u) * (1.0f - v)) - P10 * (u * (1.0f - v)) -
                       P01 * ((1.0f - u) * v) - P11 * (u * v);
      bp_set(&grid->bp[j * nu + i], s, 1.0f, 1.0f, 0.0f);
      pts.append(s);
    }
  }
  bke::nurbs_fit::FitStats stats_u, stats_v;
  Nurb *fit = bke::nurbs_fit::fit_surface(*grid,
                                          pu,
                                          pv,
                                          bke::nurbs_fit::default_order,
                                          bke::nurbs_fit::tolerance_from_points(pts),
                                          bke::nurbs_fit::max_fit_rows,
                                          &stats_u,
                                          &stats_v);
  if (fit == nullptr) {
    return grid;
  }
  BKE_nurb_free(grid);
  if (fit->orderu > 2) {
    fit->resolu = short(bke::nurbs_fit::display_resolution(stats_u));
  }
  if (fit->orderv > 2) {
    fit->resolv = short(bke::nurbs_fit::display_resolution(stats_v));
  }
  return fit;
}

Nurb *try_trirail_coons(const Vector<Nurb *> &curves, const char **r_err)
{
  if (curves.size() != 3) {
    return nullptr;
  }
  const float tol = curves_tol(curves);
  float ends[3][2][3];
  for (int i = 0; i < 3; i++) {
    float tan[3];
    sample_curve(curves[i], 0.0f, ends[i][0], tan, false);
    sample_curve(curves[i], 1.0f, ends[i][1], tan, false);
  }
  int seq[3];
  bool flip[3];
  bool used[3] = {false, false, false};
  seq[0] = 0;
  flip[0] = false;
  used[0] = true;
  float cur[3];
  copy_v3_v3(cur, ends[0][1]);
  int chained = 1;
  for (int step = 1; step < 3; step++) {
    bool found = false;
    for (int c = 0; c < 3; c++) {
      if (used[c]) {
        continue;
      }
      if (len_v3v3(cur, ends[c][0]) <= tol) {
        seq[step] = c;
        flip[step] = false;
        copy_v3_v3(cur, ends[c][1]);
        used[c] = true;
        found = true;
        break;
      }
      if (len_v3v3(cur, ends[c][1]) <= tol) {
        seq[step] = c;
        flip[step] = true;
        copy_v3_v3(cur, ends[c][0]);
        used[c] = true;
        found = true;
        break;
      }
    }
    if (!found) {
      return nullptr;
    }
    chained++;
  }
  if (chained < 3) {
    return nullptr;
  }
  const bool closed = len_v3v3(cur, ends[0][0]) <= tol;
  CoonsSide sides[4];
  if (!closed) {
    /* Open chain: the fourth edge is the straight line between the loose ends. */
    for (int i = 0; i < 3; i++) {
      sides[i].nu = curves[seq[i]];
      sides[i].flip = flip[i];
    }
    sides[2].eval(1.0f, sides[3].a);
    sides[0].eval(0.0f, sides[3].b);
    return coons_quad(sides, r_err);
  }
  /* Closed triangle: split the longest edge so the patch stays four-sided. */
  int longest = 0;
  float longest_len = -1.0f;
  for (int i = 0; i < 3; i++) {
    const Nurb *nu = curves[seq[i]];
    float len = 0.0f;
    for (int k = 1; k < nu->pntsu; k++) {
      len += len_v3v3(nu->bp[k - 1].vec, nu->bp[k].vec);
    }
    if (len > longest_len) {
      longest_len = len;
      longest = i;
    }
  }
  for (int i = 0; i < 2; i++) {
    sides[i].nu = curves[seq[longest]];
    sides[i].flip = flip[longest];
    sides[i].t0 = (i == 0) ? 0.0f : 0.5f;
    sides[i].t1 = (i == 0) ? 0.5f : 1.0f;
  }
  const int o1 = (longest + 1) % 3;
  const int o2 = (longest + 2) % 3;
  sides[2].nu = curves[seq[o1]];
  sides[2].flip = flip[o1];
  sides[3].nu = curves[seq[o2]];
  sides[3].flip = flip[o2];
  return coons_quad(sides, r_err);
}

Nurb *build_trirail_columns(const Vector<Nurb *> &curves, const char **r_err)
{
  Vector<SkinRow> aligned;
  if (!align_curves(curves, aligned, r_err)) {
    return nullptr;
  }
  const int pntsv = aligned[0].pnts;
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = 3;
  nu->pntsv = pntsv;
  nu->orderu = 3;
  nu->orderv = aligned[0].order;
  if (nu->orderv > nu->pntsv) {
    nu->orderv = short(nu->pntsv);
  }
  if (nu->orderv < 2) {
    nu->orderv = 2;
  }
  nu->flagu = CU_NURB_ENDPOINT;
  nu->flagv = eNurbKnotFlag(aligned[0].flag);
  nu->resolu = SKIN_RES;
  nu->resolv = SKIN_RES;
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(3) * size_t(pntsv), __func__);
  for (int v = 0; v < pntsv; v++) {
    /* Column 0 and 2 are the boundary rails; column 1 is the profile. */
    nu->bp[v * 3 + 0] = aligned[0].bp[v];
    nu->bp[v * 3 + 1] = aligned[2].bp[v];
    nu->bp[v * 3 + 2] = aligned[1].bp[v];
    nu->bp[v * 3 + 0].f1 = SELECT;
    nu->bp[v * 3 + 1].f1 = SELECT;
    nu->bp[v * 3 + 2].f1 = SELECT;
  }
  if (!install_knots(nu, true, false, nullptr, 0)) {
    BKE_nurb_free(nu);
    *r_err = "Could not build trirail U knots";
    return nullptr;
  }
  if (!install_knots(nu,
                     false,
                     aligned[0].custom_knots,
                     aligned[0].knots.data(),
                     int(aligned[0].knots.size())))
  {
    BKE_nurb_free(nu);
    *r_err = "Could not build trirail V knots";
    return nullptr;
  }
  if (!BKE_nurb_check_valid_uv(nu)) {
    BKE_nurb_free(nu);
    *r_err = "Trirail surface is not a valid NURBS";
    return nullptr;
  }
  return nu;
}

Nurb *boundary_curve_from_surface(const Nurb *surf)
{
  if (surf == nullptr || surf->bp == nullptr || surf->knotsu == nullptr ||
      surf->knotsv == nullptr || surf->pntsv < 2)
  {
    return nullptr;
  }
  /* Dense samples of the boundary, with a sample on every knot of the trim or of
   * the surface edges, so the cubic fit keeps their corners. */
  Vector<float> uv;
  NurbTrim *ext = nullptr;
  for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(surf->trims)) {
    NurbTrim *nt = &nt_ref;
    if (nt->type == CU_TRIM_EXTERIOR) {
      ext = nt;
      break;
    }
  }
  if (ext != nullptr) {
    for (Nurb &cnu_ref : listbase_typed<Nurb>(ext->nurb_list)) {
      Nurb *cnu = &cnu_ref;
      if (cnu->bp == nullptr || cnu->knotsu == nullptr || cnu->pntsu < 2) {
        continue;
      }
      const bool cyclic = (cnu->flagu & CU_NURB_CYCLIC) != 0;
      Vector<float> knots;
      append_curve_knots(cnu, knots);
      const Vector<float> params = station_params(
          bke::nurbs_fit::dense_sample_count(curve_spans(cnu)), cyclic, knots);
      for (const float t : params) {
        float co[3], tan[3];
        if (!sample_curve(cnu, t, co, tan, false)) {
          continue;
        }
        uv.append(co[0]);
        uv.append(co[1]);
      }
    }
  }
  if (uv.is_empty()) {
    float umin, umax, vmin, vmax;
    BKE_nurbs_domain(const_cast<Nurb *>(surf), &umin, &umax, &vmin, &vmax);
    Vector<float> knots_u, knots_v;
    append_knots_01(surf->knotsu, KNOTSU(surf), umin, umax, knots_u);
    append_knots_01(surf->knotsv, KNOTSV(surf), vmin, vmax, knots_v);
    const int spans_u = (surf->flagu & CU_NURB_CYCLIC) ? surf->pntsu :
                                                         max_ii(surf->pntsu - surf->orderu + 1, 1);
    const int spans_v = (surf->flagv & CU_NURB_CYCLIC) ? surf->pntsv :
                                                         max_ii(surf->pntsv - surf->orderv + 1, 1);
    const Vector<float> pu = station_params(
        bke::nurbs_fit::dense_sample_count(spans_u), false, knots_u);
    const Vector<float> pv = station_params(
        bke::nurbs_fit::dense_sample_count(spans_v), false, knots_v);
    const int last_u = int(pu.size()) - 1;
    const int last_v = int(pv.size()) - 1;
    for (int edge = 0; edge < 4; edge++) {
      const int count = (edge % 2 == 0) ? last_u : last_v;
      for (int i = 0; i < count; i++) {
        float un = 0.0f, vn = 0.0f;
        if (edge == 0) {
          un = pu[i];
          vn = 0.0f;
        }
        else if (edge == 1) {
          un = 1.0f;
          vn = pv[i];
        }
        else if (edge == 2) {
          un = pu[last_u - i];
          vn = 1.0f;
        }
        else {
          un = 0.0f;
          vn = pv[last_v - i];
        }
        uv.append(un);
        uv.append(vn);
      }
    }
  }
  Vector<float3> pts;
  for (int i = 0; i < int(uv.size() / 2); i++) {
    const float un = clamp_f(uv[size_t(i) * 2 + 0], 0.0f, 1.0f);
    const float vn = clamp_f(uv[size_t(i) * 2 + 1], 0.0f, 1.0f);
    float co[3];
    if (surf_eval_01(surf, un, vn, co, nullptr, nullptr)) {
      pts.append(float3(co));
    }
  }
  /* Trim pieces share their end samples, and a collapsed edge samples one point. */
  const float eps = 0.01f * bke::nurbs_fit::tolerance_from_points(pts);
  Vector<float3> loop;
  for (const float3 &p : pts) {
    if (loop.is_empty() || math::distance(loop.last(), p) > eps) {
      loop.append(p);
    }
  }
  while (loop.size() > 1 && math::distance(loop.first(), loop.last()) <= eps) {
    loop.remove_last();
  }
  if (loop.size() < 3) {
    return nullptr;
  }
  return bke::nurbs_fit::fit_curve_or_polyline(loop, true);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Revolve and extrude
 * \{ */

static const float circle_xy[8][2] = {
    {1.0f, 0.0f},
    {1.0f, 1.0f},
    {0.0f, 1.0f},
    {-1.0f, 1.0f},
    {-1.0f, 0.0f},
    {-1.0f, -1.0f},
    {0.0f, -1.0f},
    {1.0f, -1.0f},
};

Nurb *build_revolve(const Nurb *sec,
                    const float center[3],
                    const float axis_in[3],
                    float angle,
                    const char **r_err)
{
  float axis[3];
  copy_v3_v3(axis, axis_in);
  if (normalize_v3(axis) < 1.0e-8f) {
    *r_err = "Revolve axis has zero length";
    return nullptr;
  }
  const float abs_ang = fabsf(angle);
  const bool full = abs_ang >= (float(M_PI) * 2.0f - 1.0e-3f);
  int pntsv = 8;
  short flagv = short(CU_NURB_CYCLIC | CU_NURB_BEZIER);
  int nseg = 4;
  if (!full) {
    if (abs_ang < 1.0e-4f) {
      *r_err = "Revolve angle is zero";
      return nullptr;
    }
    nseg = max_ii(1, int(ceilf(abs_ang / float(M_PI_2) - 1.0e-4f)));
    pntsv = nseg * 2 + 1;
    flagv = short(CU_NURB_ENDPOINT | CU_NURB_BEZIER);
  }
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = sec->pntsu;
  nu->pntsv = pntsv;
  nu->orderu = sec->orderu;
  nu->orderv = 3;
  nu->flagu = sec->flagu;
  nu->flagv = eNurbKnotFlag(flagv);
  nu->resolu = SKIN_RES;
  nu->resolv = SKIN_RES;
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(nu->pntsu) * size_t(nu->pntsv), __func__);
  const float circ_w = 0.5f * float(M_SQRT2);
  for (int i = 0; i < sec->pntsu; i++) {
    float rel[3], radial[3];
    sub_v3_v3v3(rel, sec->bp[i].vec, center);
    const float axial = dot_v3v3(rel, axis);
    copy_v3_v3(radial, rel);
    madd_v3_v3fl(radial, axis, -axial);
    const float radius = len_v3(radial);
    float ux[3], uy[3];
    if (radius > 1.0e-8f) {
      copy_v3_v3(ux, radial);
      mul_v3_fl(ux, 1.0f / radius);
      cross_v3_v3v3(uy, axis, ux);
      normalize_v3(uy);
    }
    else {
      float tmp[3] = {1.0f, 0.0f, 0.0f};
      if (fabsf(axis[0]) > 0.9f) {
        tmp[0] = 0.0f;
        tmp[1] = 1.0f;
        tmp[2] = 0.0f;
      }
      cross_v3_v3v3(ux, tmp, axis);
      normalize_v3(ux);
      cross_v3_v3v3(uy, axis, ux);
      normalize_v3(uy);
    }
    float axis_pt[3];
    copy_v3_v3(axis_pt, center);
    madd_v3_v3fl(axis_pt, axis, axial);
    const float sec_w = (fabsf(sec->bp[i].vec[3]) < 1.0e-8f) ? 1.0f : sec->bp[i].vec[3];
    for (int j = 0; j < pntsv; j++) {
      float pos[3];
      float w = 1.0f;
      float rr = radius;
      if (full) {
        const float lx = circle_xy[j][0];
        const float ly = circle_xy[j][1];
        copy_v3_v3(pos, axis_pt);
        madd_v3_v3fl(pos, ux, radius * lx);
        madd_v3_v3fl(pos, uy, radius * ly);
        w = (j & 1) ? circ_w : 1.0f;
      }
      else {
        const float dtheta = angle / float(nseg);
        const int seg = j / 2;
        const bool mid = (j % 2) == 1;
        const float a0 = float(seg) * dtheta;
        const float ang = mid ? (a0 + dtheta * 0.5f) : a0;
        w = 1.0f;
        if (mid) {
          float c = cosf(fabsf(dtheta) * 0.5f);
          if (c < 0.05f) {
            c = 0.05f;
          }
          w = c;
          rr = (radius > 1.0e-8f) ? (radius / c) : 0.0f;
        }
        copy_v3_v3(pos, axis_pt);
        madd_v3_v3fl(pos, ux, rr * cosf(ang));
        madd_v3_v3fl(pos, uy, rr * sinf(ang));
      }
      BPoint *bp = &nu->bp[j * nu->pntsu + i];
      bp_set(bp, pos, sec_w * w, sec->bp[i].radius, sec->bp[i].tilt);
    }
  }
  if (!install_knots(nu,
                     true,
                     (sec->flagu & CU_NURB_CUSTOM) != 0,
                     sec->knotsu,
                     sec->knotsu ? KNOTSU(sec) : 0))
  {
    BKE_nurb_free(nu);
    *r_err = "Could not build revolve U knots";
    return nullptr;
  }
  if (!install_knots(nu, false, false, nullptr, 0)) {
    BKE_nurb_free(nu);
    *r_err = "Could not build revolve V knots";
    return nullptr;
  }
  if (!BKE_nurb_check_valid_uv(nu)) {
    BKE_nurb_free(nu);
    *r_err = "Revolved surface is not a valid NURBS";
    return nullptr;
  }
  return nu;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name In-place spline edits
 * \{ */

struct HCurve {
  int npts = 0;
  int order = 0;
  short flag = 0;
  Vector<float> U;
  Vector<float> P;
};

static HCurve hcurve_from_row(const Nurb *nu, int v)
{
  HCurve c;
  c.npts = nu->pntsu;
  c.order = nu->orderu;
  c.flag = nu->flagu;
  const int nk = KNOTSU(nu);
  c.U.resize(nk);
  for (int i = 0; i < nk; i++) {
    c.U[i] = nu->knotsu[i];
  }
  c.P.resize(size_t(c.npts) * 4);
  for (int i = 0; i < c.npts; i++) {
    bp_to_h(nu->bp[v * nu->pntsu + i], &c.P[size_t(i) * 4]);
  }
  return c;
}

static HCurve hcurve_from_col(const Nurb *nu, int u)
{
  HCurve c;
  c.npts = nu->pntsv;
  c.order = nu->orderv;
  c.flag = nu->flagv;
  const int nk = KNOTSV(nu);
  c.U.resize(nk);
  for (int i = 0; i < nk; i++) {
    c.U[i] = nu->knotsv[i];
  }
  c.P.resize(size_t(c.npts) * 4);
  for (int j = 0; j < c.npts; j++) {
    bp_to_h(nu->bp[j * nu->pntsu + u], &c.P[size_t(j) * 4]);
  }
  return c;
}

static bool h_insert(HCurve &c, float u)
{
  const int p = c.order - 1;
  const int n = c.npts;
  if (p < 1 || n < c.order || c.U.size() < size_t(n + c.order)) {
    return false;
  }
  float uu = u;
  const float lo = c.U[p];
  const float hi = c.U[n];
  if (uu <= lo || uu >= hi) {
    return false;
  }
  const int k = BKE_bspline_nz_basis_range(uu, c.U.data(), n, c.order);
  if (k < p) {
    return false;
  }
  const int nnew = n + 1;
  const int old_knots = int(c.U.size());
  Vector<float> Unew(old_knots + 1);
  Vector<float> Pnew(size_t(nnew) * 4);
  for (int i = 0; i <= k; i++) {
    Unew[i] = c.U[i];
  }
  Unew[k + 1] = uu;
  for (int i = k + 1; i < old_knots; i++) {
    Unew[i + 1] = c.U[i];
  }
  auto pget = [&](int i, int comp) -> float { return c.P[size_t(i) * 4 + size_t(comp)]; };
  for (int i = 0; i <= k - p; i++) {
    for (int comp = 0; comp < 4; comp++) {
      Pnew[size_t(i) * 4 + size_t(comp)] = pget(i, comp);
    }
  }
  for (int i = k - p + 1; i <= k; i++) {
    const float denom = c.U[i + p] - c.U[i];
    const float alpha = (fabsf(denom) < 1.0e-12f) ? 0.0f : (uu - c.U[i]) / denom;
    for (int comp = 0; comp < 4; comp++) {
      Pnew[size_t(i) * 4 + size_t(comp)] = alpha * pget(i, comp) +
                                           (1.0f - alpha) * pget(i - 1, comp);
    }
  }
  for (int i = k + 1; i < nnew; i++) {
    for (int comp = 0; comp < 4; comp++) {
      Pnew[size_t(i) * 4 + size_t(comp)] = pget(i - 1, comp);
    }
  }
  c.U = std::move(Unew);
  c.P = std::move(Pnew);
  c.npts = nnew;
  return true;
}

static void elevate_span_h(const float *P, int n_old, float *Q)
{
  const int p = n_old - 1;
  const int ph = p + 1;
  for (int c = 0; c < 4; c++) {
    Q[c] = P[c];
  }
  for (int i = 1; i <= p; i++) {
    const float a = float(i) / float(ph);
    for (int c = 0; c < 4; c++) {
      Q[i * 4 + c] = a * P[(i - 1) * 4 + c] + (1.0f - a) * P[i * 4 + c];
    }
  }
  for (int c = 0; c < 4; c++) {
    Q[ph * 4 + c] = P[p * 4 + c];
  }
}

static bool elevate_open_curve(const HCurve &in, HCurve &out, const char **r_err)
{
  if (in.flag & CU_NURB_CYCLIC) {
    *r_err = "Cannot elevate a cyclic direction";
    return false;
  }
  if (in.order >= NURBS_MAX_ORDER) {
    *r_err = "Order is already at the maximum";
    return false;
  }
  if (in.npts < in.order || in.U.size() < size_t(in.npts + in.order)) {
    *r_err = "Curve knots do not match its point count";
    return false;
  }
  const int p = in.order - 1;
  if (in.npts == in.order) {
    out.npts = in.npts + 1;
    out.order = short(in.order + 1);
    out.flag = CU_NURB_ENDPOINT;
    out.P.resize(size_t(out.npts) * 4);
    elevate_span_h(in.P.data(), in.npts, out.P.data());
    if (!make_target_knots(out.npts, out.order, out.flag, out.U)) {
      *r_err = "Could not build elevated knots";
      return false;
    }
    return true;
  }
  HCurve c = in;
  const float u0 = c.U[p];
  const float u1 = c.U[c.npts];
  Vector<float> interiors;
  for (int i = 0; i < int(c.U.size()); i++) {
    const float u = c.U[i];
    if (u <= u0 + 1.0e-5f || u >= u1 - 1.0e-5f) {
      continue;
    }
    bool seen = false;
    for (float s : interiors) {
      if (fabsf(s - u) < 1.0e-5f) {
        seen = true;
      }
    }
    if (!seen) {
      interiors.append(u);
    }
  }
  for (float u : interiors) {
    int mult = 0;
    for (float ku : c.U) {
      if (fabsf(ku - u) < 1.0e-5f) {
        mult++;
      }
    }
    const int need = p - mult;
    for (int t = 0; t < need; t++) {
      if (!h_insert(c, u)) {
        *r_err = "Knot insertion failed while elevating";
        return false;
      }
    }
  }
  if (p <= 0 || ((c.npts - 1) % p) != 0) {
    *r_err = "Could not split the curve into Bézier spans";
    return false;
  }
  const int spans = (c.npts - 1) / p;
  const int new_npts = spans * (p + 1) + 1;
  out.P.resize(size_t(new_npts) * 4);
  int dst = 0;
  Vector<float> Q(size_t(p + 2) * 4);
  for (int s = 0; s < spans; s++) {
    const float *seg = c.P.data() + size_t(s * p) * 4;
    elevate_span_h(seg, p + 1, Q.data());
    const int copy_from = (s == 0) ? 0 : 1;
    for (int i = copy_from; i < p + 2; i++) {
      for (int comp = 0; comp < 4; comp++) {
        out.P[size_t(dst) * 4 + size_t(comp)] = Q[size_t(i) * 4 + size_t(comp)];
      }
      dst++;
    }
  }
  if (dst != new_npts) {
    *r_err = "Degree elevation size mismatch";
    return false;
  }
  out.npts = new_npts;
  out.order = short(in.order + 1);
  out.flag = short(CU_NURB_ENDPOINT | CU_NURB_BEZIER);
  if (!make_target_knots(out.npts, out.order, out.flag, out.U)) {
    *r_err = "Could not build elevated knots";
    return false;
  }
  return true;
}

bool elevate_u(Nurb *nu, const char **r_err)
{
  if (nu->flagu & CU_NURB_CYCLIC) {
    *r_err = "Cannot elevate a cyclic U direction";
    return false;
  }
  HCurve proto = hcurve_from_row(nu, 0);
  HCurve raised;
  if (!elevate_open_curve(proto, raised, r_err)) {
    return false;
  }
  const int new_n = raised.npts;
  BPoint *bp = MEM_calloc_arrayN<BPoint>(size_t(new_n) * size_t(nu->pntsv), __func__);
  for (int v = 0; v < nu->pntsv; v++) {
    HCurve row = hcurve_from_row(nu, v);
    HCurve out;
    if (!elevate_open_curve(row, out, r_err) || out.npts != new_n) {
      MEM_freeN(bp);
      if (out.npts != new_n && out.npts != 0) {
        *r_err = "Rows elevated to different sizes";
      }
      return false;
    }
    for (int u = 0; u < new_n; u++) {
      h_to_bp(&out.P[size_t(u) * 4], &bp[v * new_n + u]);
    }
  }
  MEM_freeN(nu->bp);
  nu->bp = bp;
  nu->pntsu = new_n;
  nu->orderu = raised.order;
  nu->flagu = eNurbKnotFlag(raised.flag);
  if (nu->knotsu != nullptr) {
    MEM_freeN(nu->knotsu);
    nu->knotsu = nullptr;
  }
  BKE_nurb_knot_calc_u(nu);
  if (nu->knotsu == nullptr) {
    *r_err = "Failed to build elevated U knots";
    return false;
  }
  return true;
}

bool elevate_v(Nurb *nu, const char **r_err)
{
  if (nu->flagv & CU_NURB_CYCLIC) {
    *r_err = "Cannot elevate a cyclic V direction";
    return false;
  }
  HCurve proto = hcurve_from_col(nu, 0);
  HCurve raised;
  if (!elevate_open_curve(proto, raised, r_err)) {
    return false;
  }
  const int new_n = raised.npts;
  BPoint *bp = MEM_calloc_arrayN<BPoint>(size_t(nu->pntsu) * size_t(new_n), __func__);
  for (int u = 0; u < nu->pntsu; u++) {
    HCurve col = hcurve_from_col(nu, u);
    HCurve out;
    if (!elevate_open_curve(col, out, r_err) || out.npts != new_n) {
      MEM_freeN(bp);
      if (out.npts != new_n && out.npts != 0) {
        *r_err = "Columns elevated to different sizes";
      }
      return false;
    }
    for (int v = 0; v < new_n; v++) {
      h_to_bp(&out.P[size_t(v) * 4], &bp[v * nu->pntsu + u]);
    }
  }
  MEM_freeN(nu->bp);
  nu->bp = bp;
  nu->pntsv = new_n;
  nu->orderv = raised.order;
  nu->flagv = eNurbKnotFlag(raised.flag);
  if (nu->knotsv != nullptr) {
    MEM_freeN(nu->knotsv);
    nu->knotsv = nullptr;
  }
  BKE_nurb_knot_calc_v(nu);
  if (nu->knotsv == nullptr) {
    *r_err = "Failed to build elevated V knots";
    return false;
  }
  return true;
}

bool insert_direction(Nurb *nu, bool u_dir, float t01, const char **r_err)
{
  const short flag = u_dir ? nu->flagu : nu->flagv;
  if (flag & CU_NURB_CYCLIC) {
    *r_err = "Cannot insert a knot on a cyclic direction";
    return false;
  }
  if (t01 <= 1.0e-4f || t01 >= 1.0f - 1.0e-4f) {
    *r_err = "Knot parameter must lie inside the domain";
    return false;
  }
  float umin, umax, vmin, vmax;
  BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
  const float a = u_dir ? umin : vmin;
  const float b = u_dir ? umax : vmax;
  const float param = a + t01 * (b - a);
  const float *knots = u_dir ? nu->knotsu : nu->knotsv;
  const int nk = u_dir ? KNOTSU(nu) : KNOTSV(nu);
  const int order = u_dir ? nu->orderu : nu->orderv;
  int mult = 0;
  for (int i = 0; i < nk; i++) {
    if (fabsf(knots[i] - param) <= 1.0e-5f * max_ff(1.0f, fabsf(b - a))) {
      mult++;
    }
  }
  if (mult >= order - 1) {
    *r_err = "Knot multiplicity is already at the degree";
    return false;
  }
  if (u_dir) {
    HCurve row0 = hcurve_from_row(nu, 0);
    if (!h_insert(row0, param)) {
      *r_err = "Knot insertion failed";
      return false;
    }
    const int new_n = row0.npts;
    BPoint *bp = MEM_calloc_arrayN<BPoint>(size_t(new_n) * size_t(nu->pntsv), __func__);
    for (int v = 0; v < nu->pntsv; v++) {
      HCurve row = hcurve_from_row(nu, v);
      if (!h_insert(row, param) || row.npts != new_n) {
        MEM_freeN(bp);
        *r_err = "Knot insertion failed";
        return false;
      }
      for (int u = 0; u < new_n; u++) {
        h_to_bp(&row.P[size_t(u) * 4], &bp[v * new_n + u]);
      }
    }
    MEM_freeN(nu->bp);
    nu->bp = bp;
    nu->pntsu = new_n;
    if (nu->knotsu != nullptr) {
      MEM_freeN(nu->knotsu);
    }
    nu->knotsu = MEM_malloc_arrayN<float>(row0.U.size(), __func__);
    for (int i = 0; i < int(row0.U.size()); i++) {
      nu->knotsu[i] = row0.U[i];
    }
    nu->flagu = eNurbKnotFlag(nu->flagu | CU_NURB_CUSTOM);
  }
  else {
    HCurve col0 = hcurve_from_col(nu, 0);
    if (!h_insert(col0, param)) {
      *r_err = "Knot insertion failed";
      return false;
    }
    const int new_n = col0.npts;
    BPoint *bp = MEM_calloc_arrayN<BPoint>(size_t(nu->pntsu) * size_t(new_n), __func__);
    for (int u = 0; u < nu->pntsu; u++) {
      HCurve col = hcurve_from_col(nu, u);
      if (!h_insert(col, param) || col.npts != new_n) {
        MEM_freeN(bp);
        *r_err = "Knot insertion failed";
        return false;
      }
      for (int v = 0; v < new_n; v++) {
        h_to_bp(&col.P[size_t(v) * 4], &bp[v * nu->pntsu + u]);
      }
    }
    MEM_freeN(nu->bp);
    nu->bp = bp;
    nu->pntsv = new_n;
    if (nu->knotsv != nullptr) {
      MEM_freeN(nu->knotsv);
    }
    nu->knotsv = MEM_malloc_arrayN<float>(col0.U.size(), __func__);
    for (int i = 0; i < int(col0.U.size()); i++) {
      nu->knotsv[i] = col0.U[i];
    }
    nu->flagv = eNurbKnotFlag(nu->flagv | CU_NURB_CUSTOM);
  }
  BKE_nurbs_editKnot_destroy(nu);
  return BKE_nurb_check_valid_uv(nu);
}

void replace_geometry(Nurb *dst, Nurb *src)
{
  if (dst->bp != nullptr) {
    MEM_freeN(dst->bp);
  }
  dst->bp = src->bp;
  src->bp = nullptr;
  if (dst->knotsu != nullptr) {
    MEM_freeN(dst->knotsu);
  }
  if (dst->knotsv != nullptr) {
    MEM_freeN(dst->knotsv);
  }
  dst->knotsu = src->knotsu;
  dst->knotsv = src->knotsv;
  src->knotsu = nullptr;
  src->knotsv = nullptr;
  dst->pntsu = src->pntsu;
  dst->pntsv = src->pntsv;
  dst->orderu = src->orderu;
  dst->orderv = src->orderv;
  dst->flagu = src->flagu;
  dst->flagv = src->flagv;
  BKE_nurbs_editKnot_destroy(dst);
  BKE_nurb_free(src);
}

bool rebuild_surface(Nurb *nu,
                     int pntsu,
                     int pntsv,
                     short orderu,
                     short orderv,
                     const char **r_err,
                     const bool bezier)
{
  if (pntsu < orderu || pntsv < orderv || orderu > NURBS_MAX_ORDER || orderv > NURBS_MAX_ORDER ||
      pntsu > SKIN_MAX_PTS || pntsv > SKIN_MAX_PTS)
  {
    *r_err = "Rebuild point count or order is out of range";
    return false;
  }
  /* A Bézier rebuild keeps one span per direction when the point count equals the order, and
   * marks the flag so that points added later still make Bézier spans. */
  const short knot_flag = short(bezier ? (CU_NURB_ENDPOINT | CU_NURB_BEZIER) : CU_NURB_ENDPOINT);
  Nurb *tmp = ed_nurb_new_surface(pntsu, pntsv, orderu, orderv, knot_flag, knot_flag);
  if (tmp == nullptr) {
    *r_err = "Could not allocate the rebuilt surface";
    return false;
  }
  const int du = orderu - 1;
  const int dv = orderv - 1;
  Vector<float> gu(pntsu), gv(pntsv);
  for (int i = 0; i < pntsu; i++) {
    gu[i] = greville_abs(tmp->knotsu, i, du);
  }
  for (int j = 0; j < pntsv; j++) {
    gv[j] = greville_abs(tmp->knotsv, j, dv);
  }
  const float umin = tmp->knotsu[du];
  const float umax = tmp->knotsu[pntsu];
  const float vmin = tmp->knotsv[dv];
  const float vmax = tmp->knotsv[pntsv];
  Vector<float> Q(size_t(pntsv) * size_t(pntsu) * 3);
  for (int j = 0; j < pntsv; j++) {
    for (int i = 0; i < pntsu; i++) {
      const float tu = clamp_f((gu[i] - umin) / (umax - umin), 0.0f, 1.0f);
      const float tv = clamp_f((gv[j] - vmin) / (vmax - vmin), 0.0f, 1.0f);
      float co[3];
      if (!surf_eval_01(nu, tu, tv, co, nullptr, nullptr)) {
        BKE_nurb_free(tmp);
        *r_err = "Could not evaluate the surface being rebuilt";
        return false;
      }
      copy_v3_v3(&Q[(size_t(j) * size_t(pntsu) + size_t(i)) * 3], co);
    }
  }
  Vector<double> Au(size_t(pntsu) * size_t(pntsu), 0.0);
  Vector<float> Nrow(pntsu);
  for (int i = 0; i < pntsu; i++) {
    if (!basis_row(tmp->knotsu, pntsu, orderu, gu[i], Nrow.data())) {
      BKE_nurb_free(tmp);
      *r_err = "Could not evaluate U basis functions";
      return false;
    }
    for (int k = 0; k < pntsu; k++) {
      Au[size_t(i) * size_t(pntsu) + size_t(k)] = double(Nrow[k]);
    }
  }
  Vector<float> mid(size_t(pntsv) * size_t(pntsu) * 3);
  for (int j = 0; j < pntsv; j++) {
    Vector<double> bx(pntsu), by(pntsu), bz(pntsu), Ax = Au, Ay = Au, Az = Au;
    for (int i = 0; i < pntsu; i++) {
      const float *q = &Q[(size_t(j) * size_t(pntsu) + size_t(i)) * 3];
      bx[i] = q[0];
      by[i] = q[1];
      bz[i] = q[2];
    }
    const bool solved = solve_linear(Ax.data(), bx.data(), pntsu) &&
                        solve_linear(Ay.data(), by.data(), pntsu) &&
                        solve_linear(Az.data(), bz.data(), pntsu);
    for (int i = 0; i < pntsu; i++) {
      float *m = &mid[(size_t(j) * size_t(pntsu) + size_t(i)) * 3];
      if (solved) {
        m[0] = float(bx[i]);
        m[1] = float(by[i]);
        m[2] = float(bz[i]);
      }
      else {
        copy_v3_v3(m, &Q[(size_t(j) * size_t(pntsu) + size_t(i)) * 3]);
      }
    }
  }
  Vector<double> Av(size_t(pntsv) * size_t(pntsv), 0.0);
  Vector<float> Ncol(pntsv);
  for (int j = 0; j < pntsv; j++) {
    if (!basis_row(tmp->knotsv, pntsv, orderv, gv[j], Ncol.data())) {
      BKE_nurb_free(tmp);
      *r_err = "Could not evaluate V basis functions";
      return false;
    }
    for (int k = 0; k < pntsv; k++) {
      Av[size_t(j) * size_t(pntsv) + size_t(k)] = double(Ncol[k]);
    }
  }
  for (int i = 0; i < pntsu; i++) {
    Vector<double> bx(pntsv), by(pntsv), bz(pntsv), Ax = Av, Ay = Av, Az = Av;
    for (int j = 0; j < pntsv; j++) {
      const float *m = &mid[(size_t(j) * size_t(pntsu) + size_t(i)) * 3];
      bx[j] = m[0];
      by[j] = m[1];
      bz[j] = m[2];
    }
    const bool solved = solve_linear(Ax.data(), bx.data(), pntsv) &&
                        solve_linear(Ay.data(), by.data(), pntsv) &&
                        solve_linear(Az.data(), bz.data(), pntsv);
    for (int j = 0; j < pntsv; j++) {
      float co[3];
      if (solved) {
        co[0] = float(bx[j]);
        co[1] = float(by[j]);
        co[2] = float(bz[j]);
      }
      else {
        copy_v3_v3(co, &mid[(size_t(j) * size_t(pntsu) + size_t(i)) * 3]);
      }
      if (!finite3(co)) {
        copy_v3_v3(co, &Q[(size_t(j) * size_t(pntsu) + size_t(i)) * 3]);
      }
      bp_set(&tmp->bp[j * pntsu + i], co, 1.0f, 1.0f, 0.0f);
    }
  }
  tmp->flagu = eNurbKnotFlag(knot_flag);
  tmp->flagv = eNurbKnotFlag(knot_flag);
  replace_geometry(nu, tmp);
  return true;
}

/**
 * Refit `nu` within `tol` from a dense grid of its own points: V within half of
 * `tol` with `orderv`, then U with `orderu`. The grid has a row on every knot of
 * the surface, so its C0 rows stay sharp. Both directions come out open, as with
 * #rebuild_surface. False leaves `nu` unchanged.
 */
bool refit_surface(Nurb *nu, short orderu, short orderv, float tol)
{
  if (nu->knotsu == nullptr || nu->knotsv == nullptr || nu->pntsv < 2) {
    return false;
  }
  float umin, umax, vmin, vmax;
  BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
  Vector<float> knots_u, knots_v;
  append_knots_01(nu->knotsu, KNOTSU(nu), umin, umax, knots_u);
  append_knots_01(nu->knotsv, KNOTSV(nu), vmin, vmax, knots_v);
  const int spans_u = (nu->flagu & CU_NURB_CYCLIC) ? nu->pntsu :
                                                     max_ii(nu->pntsu - nu->orderu + 1, 1);
  const int spans_v = (nu->flagv & CU_NURB_CYCLIC) ? nu->pntsv :
                                                     max_ii(nu->pntsv - nu->orderv + 1, 1);
  const Vector<float> pu = station_params(
      bke::nurbs_fit::dense_sample_count(spans_u), false, knots_u);
  const Vector<float> pv = station_params(
      bke::nurbs_fit::dense_sample_count(spans_v), false, knots_v);
  const int nsu = int(pu.size());
  const int nsv = int(pv.size());
  Nurb *samples = ed_nurb_new_surface(nsu, nsv, 2, 2, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (samples == nullptr) {
    return false;
  }
  for (int j = 0; j < nsv; j++) {
    for (int i = 0; i < nsu; i++) {
      float co[3];
      if (!surf_eval_01(nu, pu[i], pv[j], co, nullptr, nullptr)) {
        BKE_nurb_free(samples);
        return false;
      }
      bp_set(&samples->bp[j * nsu + i], co, 1.0f, 1.0f, 0.0f);
    }
  }
  bke::nurbs_fit::FitStats stats_u, stats_v;
  Nurb *fit_v = bke::nurbs_fit::fit_rows_v(
      *samples, pv, orderv, 0.5f * tol, bke::nurbs_fit::max_fit_rows, &stats_v);
  BKE_nurb_free(samples);
  if (fit_v == nullptr) {
    return false;
  }
  Nurb *fit = bke::nurbs_fit::fit_rows_u(
      *fit_v, pu, orderu, 0.5f * tol, bke::nurbs_fit::max_fit_rows, &stats_u);
  BKE_nurb_free(fit_v);
  if (fit == nullptr) {
    return false;
  }
  replace_geometry(nu, fit);
  nu->resolu = short(bke::nurbs_fit::display_resolution(stats_u));
  nu->resolv = short(bke::nurbs_fit::display_resolution(stats_v));
  return true;
}

bool smooth_interior(Nurb *nu, float factor, int repeat)
{
  const bool cu = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cv = (nu->flagv & CU_NURB_CYCLIC) != 0;
  bool any = false;
  factor = clamp_f(factor, 0.0f, 1.0f);
  for (int iter = 0; iter < repeat; iter++) {
    Vector<BPoint> prev(size_t(nu->pntsu) * size_t(nu->pntsv));
    for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
      prev[i] = nu->bp[i];
    }
    for (int v = 0; v < nu->pntsv; v++) {
      if (!cv && (v == 0 || v == nu->pntsv - 1)) {
        continue;
      }
      for (int u = 0; u < nu->pntsu; u++) {
        if (!cu && (u == 0 || u == nu->pntsu - 1)) {
          continue;
        }
        const int u0 = cu ? ((u - 1 + nu->pntsu) % nu->pntsu) : (u - 1);
        const int u1 = cu ? ((u + 1) % nu->pntsu) : (u + 1);
        const int v0 = cv ? ((v - 1 + nu->pntsv) % nu->pntsv) : (v - 1);
        const int v1 = cv ? ((v + 1) % nu->pntsv) : (v + 1);
        float avg[3] = {0.0f, 0.0f, 0.0f};
        add_v3_v3(avg, prev[v * nu->pntsu + u0].vec);
        add_v3_v3(avg, prev[v * nu->pntsu + u1].vec);
        add_v3_v3(avg, prev[v0 * nu->pntsu + u].vec);
        add_v3_v3(avg, prev[v1 * nu->pntsu + u].vec);
        mul_v3_fl(avg, 0.25f);
        BPoint *bp = &nu->bp[v * nu->pntsu + u];
        interp_v3_v3v3(bp->vec, prev[v * nu->pntsu + u].vec, avg, factor);
        any = true;
      }
    }
  }
  return any;
}

bool offset_surface(Nurb *nu, float distance, const char **r_err)
{
  const int nu_count = nu->pntsu * nu->pntsv;
  /* Evaluate every normal on the untouched surface, then move the points.
   * Writing as we go tilts later normals, so a flat boundary bows. */
  Vector<float> delta(int64_t(nu_count) * 3, 0.0f);
  const int du = nu->orderu - 1;
  const int dv = nu->orderv - 1;
  float umin, umax, vmin, vmax;
  BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
  const float su = umax - umin;
  const float sv = vmax - vmin;
  if (!(fabsf(su) > 1.0e-12f) || !(fabsf(sv) > 1.0e-12f)) {
    *r_err = "Offset surface has an empty parameter domain";
    return false;
  }
  for (int v = 0; v < nu->pntsv; v++) {
    for (int u = 0; u < nu->pntsu; u++) {
      const float gu = greville_abs(nu->knotsu, u, du);
      const float gv = greville_abs(nu->knotsv, v, dv);
      const float tu = clamp_f((gu - umin) / su, 0.0f, 1.0f);
      const float tv = clamp_f((gv - vmin) / sv, 0.0f, 1.0f);
      float co[3], Su[3], Sv[3], nrm[3];
      if (!surf_eval_01(nu, tu, tv, co, Su, Sv)) {
        continue;
      }
      cross_v3_v3v3(nrm, Su, Sv);
      if (normalize_v3(nrm) < 1.0e-8f) {
        continue;
      }
      mul_v3_fl(nrm, distance);
      copy_v3_v3(&delta[(v * nu->pntsu + u) * 3], nrm);
    }
  }
  for (int i = 0; i < nu_count; i++) {
    add_v3_v3(nu->bp[i].vec, &delta[int64_t(i) * 3]);
  }
  if (!BKE_nurb_check_valid_uv(nu)) {
    *r_err = "Offset surface is not a valid NURBS";
    return false;
  }
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Operators
 * \{ */

bool build_prism(
    const Nurb *sec, const float dir[3], Vector<Nurb *> &parts, int &r_walls, const char **r_err)
{
  int n = sec->pntsu;
  Vector<float> bottom;
  for (int i = 0; i < n; i++) {
    bottom.append(sec->bp[i].vec[0]);
    bottom.append(sec->bp[i].vec[1]);
    bottom.append(sec->bp[i].vec[2]);
  }
  if ((n % 2) == 1) {
    bottom.append(sec->bp[n - 1].vec[0]);
    bottom.append(sec->bp[n - 1].vec[1]);
    bottom.append(sec->bp[n - 1].vec[2]);
    n++;
  }
  float cen[3] = {0.0f, 0.0f, 0.0f};
  for (int i = 0; i < n; i++) {
    add_v3_v3(cen, &bottom[int64_t(i) * 3]);
  }
  mul_v3_fl(cen, 1.0f / float(n));
  float topc[3];
  add_v3_v3v3(topc, cen, dir);
  auto at = [&](int i, float out[3], bool top) {
    copy_v3_v3(out, &bottom[int64_t(i) * 3]);
    if (top) {
      add_v3_v3(out, dir);
    }
  };
  for (int i = 0; i < n; i++) {
    const int j = (i + 1) % n;
    float a[3], b[3], c[3], dpt[3];
    at(i, a, false);
    at(j, b, false);
    at(j, c, true);
    at(i, dpt, true);
    Nurb *side = quad_corners(a, b, c, dpt, r_err);
    if (side == nullptr) {
      return false;
    }
    parts.append(side);
  }
  r_walls = n;
  if (n == 4) {
    for (int pass = 0; pass < 2; pass++) {
      const bool top = pass == 1;
      float p0[3], p1[3], p2[3], p3[3];
      at(0, p0, top);
      at(1, p1, top);
      at(2, p2, top);
      at(3, p3, top);
      Nurb *cap = top ? quad_corners(p0, p1, p2, p3, r_err) : quad_corners(p0, p3, p2, p1, r_err);
      if (cap == nullptr) {
        return false;
      }
      parts.append(cap);
    }
  }
  else {
    for (int pass = 0; pass < 2; pass++) {
      const bool top = pass == 1;
      const float *center = top ? topc : cen;
      for (int i = 0; i < n; i++) {
        const int j = (i + 1) % n;
        float a[3], b[3];
        at(i, a, top);
        at(j, b, top);
        Nurb *fan = quad_corners(a, b, center, center, r_err);
        if (fan == nullptr) {
          return false;
        }
        parts.append(fan);
      }
    }
  }
  return !parts.is_empty();
}

Nurb *build_loft(const Vector<Nurb *> &profiles,
                 const Vector<Nurb *> &guides,
                 const int clamp,
                 const int clamp_end,
                 const float tangent_scale,
                 const char **r_error)
{
  if (profiles.size() < 2) {
    *r_error = "Loft needs at least two profiles";
    return nullptr;
  }
  Vector<SkinRow> rows;
  if (!align_curves(profiles, rows, r_error)) {
    return nullptr;
  }
  Nurb *surface = surface_from_rows(
      rows, short(std::min<int>(4, rows.size())), CU_NURB_ENDPOINT, false, nullptr, 0, r_error);
  if (surface == nullptr) {
    return nullptr;
  }
  while (surface->orderv < bke::nurbs_fit::default_order) {
    if (!elevate_v(surface, r_error)) {
      if (surface->knotsv == nullptr) {
        BKE_nurb_free(surface);
        return nullptr;
      }
      break;
    }
  }
  ed_surf_apply_end_clamps(surface, clamp, clamp_end, tangent_scale);
  if (!ed_surf_apply_guides(surface, guides, 0.0f, r_error)) {
    BKE_nurb_free(surface);
    return nullptr;
  }
  return surface;
}

Nurb *build_extrude(const Nurb *section, const float direction[3], const char **r_error)
{
  if (section == nullptr || section->bp == nullptr || len_squared_v3(direction) < 1.0e-16f) {
    *r_error = "Extrude needs a curve and a nonzero direction";
    return nullptr;
  }
  Vector<SkinRow> rows;
  rows.append(row_from_nurb(section));
  SkinRow moved = rows[0];
  for (BPoint &point : moved.bp) {
    add_v3_v3(point.vec, direction);
  }
  rows.append(std::move(moved));
  return surface_from_rows(rows, 2, CU_NURB_ENDPOINT, false, nullptr, 0, r_error);
}

}  // namespace blender::surface_construct
