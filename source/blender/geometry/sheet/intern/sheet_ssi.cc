/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Tracing where two NURBS surfaces meet (surface-surface intersection).
 * Split out of editcurve_ssi.cc (GN3 of memo/geometry_nodes_port_plan.md); what
 * editcurve_ssi.cc still uses of it is in GEO_sheet_ssi.hh.
 */

#include "BKE_curve.hh"
#include "BKE_global.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BLI_array.hh"
#include "BLI_listbase.hh"
#include "BLI_math_base.hh"
#include "BLI_math_base_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_rotation.hh"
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
#include <cmath>
#include <cstdio>
#include <cstring>
#include <utility>

#include "GEO_sheet.hh"
#include "GEO_sheet_solve.hh"
#include "GEO_sheet_ssi.hh"

using blender::Vector;

namespace blender {

struct Seed {
  float co[3];
  float ua, va, ub, vb;
};

void surf_init(Surf &s, Object *ob, Nurb *nu)
{
  s.ob = ob;
  s.nu = nu;
  BKE_object_to_mat4(ob, s.mat);
  BKE_nurbs_domain(nu, &s.umin, &s.umax, &s.vmin, &s.vmax);
}

void surf_init(Surf &s, Nurb *nu, const float4x4 &to_world)
{
  s.ob = nullptr;
  s.nu = nu;
  copy_m4_m4(s.mat, to_world.ptr());
  BKE_nurbs_domain(nu, &s.umin, &s.umax, &s.vmin, &s.vmax);
}

static bool surf_cyclic_u(const Surf &s)
{
  return s.nu != nullptr && (s.nu->flagu & CU_NURB_CYCLIC) != 0;
}

static bool surf_cyclic_v(const Surf &s)
{
  return s.nu != nullptr && (s.nu->flagv & CU_NURB_CYCLIC) != 0;
}

/* A periodic seam is the same point, not an edge of the surface. */
static float wrap_param(float t, float tmin, float tmax, bool cyclic)
{
  if (!(tmax > tmin)) {
    return tmin;
  }
  if (!cyclic) {
    return clamp_f(t, tmin, tmax);
  }
  const float span = tmax - tmin;
  float x = fmodf(t - tmin, span);
  if (x < 0.0f) {
    x += span;
  }
  return tmin + x;
}

bool surf_eval(const Surf &s, float u, float v, float co[3], float Su[3], float Sv[3], float n[3])
{
  if (sheet_solve_cancelled()) {
    return false;
  }
  const bool uc = surf_cyclic_u(s);
  const bool vc = surf_cyclic_v(s);
  u = wrap_param(u, s.umin, s.umax, uc);
  v = wrap_param(v, s.vmin, s.vmax, vc);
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
                      s.nu->bp,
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
  /* Su and Sv are already in world space, so their cross product is the world
   * normal. A second normal matrix made rotated sheets look parallel. */
  cross_v3_v3v3(n, Su, Sv);
  if (!std::isfinite(co[0]) || !std::isfinite(n[0])) {
    return false;
  }
  return normalize_v3(n) > 1.0e-8f;
}

static bool solve3(const float m[3][3], const float b[3], float x[3])
{
  float a[3][4];
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      a[i][j] = m[i][j];
    }
    a[i][3] = b[i];
  }
  for (int col = 0; col < 3; col++) {
    int piv = col;
    float best = fabsf(a[col][col]);
    for (int row = col + 1; row < 3; row++) {
      if (fabsf(a[row][col]) > best) {
        best = fabsf(a[row][col]);
        piv = row;
      }
    }
    if (best < 1.0e-12f) {
      return false;
    }
    if (piv != col) {
      for (int c = col; c < 4; c++) {
        std::swap(a[col][c], a[piv][c]);
      }
    }
    const float div = a[col][col];
    for (int c = col; c < 4; c++) {
      a[col][c] /= div;
    }
    for (int row = 0; row < 3; row++) {
      if (row == col) {
        continue;
      }
      const float f = a[row][col];
      for (int c = col; c < 4; c++) {
        a[row][c] -= f * a[col][c];
      }
    }
  }
  for (int i = 0; i < 3; i++) {
    x[i] = a[i][3];
  }
  return true;
}

static void project_seed_guess(const Surf &s, const float p[3], float &u, float &v)
{
  float best_d = 1.0e20f;
  const int g = 12;
  for (int j = 0; j < g; j++) {
    for (int i = 0; i < g; i++) {
      const float uu = s.umin + (s.umax - s.umin) * float(i) / float(g - 1);
      const float vv = s.vmin + (s.vmax - s.vmin) * float(j) / float(g - 1);
      float co[3], Su[3], Sv[3], n[3];
      if (!surf_eval(s, uu, vv, co, Su, Sv, n)) {
        continue;
      }
      const float d = len_v3v3(co, p);
      if (d < best_d) {
        best_d = d;
        u = uu;
        v = vv;
      }
    }
  }
}

static bool project_newton(const Surf &s, const float p[3], float &u, float &v, int max_iter = 25)
{
  for (int iter = 0; iter < max_iter; iter++) {
    float co[3], Su[3], Sv[3], n[3];
    if (!surf_eval(s, u, v, co, Su, Sv, n)) {
      return false;
    }
    float r[3];
    sub_v3_v3v3(r, co, p);
    const float a = dot_v3v3(Su, Su);
    const float b = dot_v3v3(Su, Sv);
    const float c = dot_v3v3(Sv, Sv);
    const float d = -dot_v3v3(Su, r);
    const float e = -dot_v3v3(Sv, r);
    const float det = a * c - b * b;
    if (fabsf(det) < 1.0e-16f) {
      break;
    }
    const float du = (d * c - e * b) / det;
    const float dv = (a * e - b * d) / det;
    u = wrap_param(u + du, s.umin, s.umax, surf_cyclic_u(s));
    v = wrap_param(v + dv, s.vmin, s.vmax, surf_cyclic_v(s));
    if (du * du + dv * dv < 1.0e-16f) {
      break;
    }
  }
  return true;
}

bool project_uv(
    const Surf &s, const float p[3], float &u, float &v, bool global, float tol, int max_iter)
{
  if (global) {
    project_seed_guess(s, p, u, v);
  }
  if (!project_newton(s, p, u, v, max_iter)) {
    return false;
  }
  float co[3], Su[3], Sv[3], n[3];
  if (!surf_eval(s, u, v, co, Su, Sv, n)) {
    return false;
  }
  return len_v3v3(co, p) <= tol * 25.0f;
}

/* Closest-point projection used to hunt for a crossing. Unlike project_uv it
 * keeps the foot even when the point is not already on the surface. */
bool project_closest(const Surf &s, const float p[3], float &u, float &v, bool global)
{
  if (global) {
    project_seed_guess(s, p, u, v);
  }
  if (!project_newton(s, p, u, v)) {
    return false;
  }
  float co[3], Su[3], Sv[3], n[3];
  return surf_eval(s, u, v, co, Su, Sv, n);
}

static void edge_uv(const Surf &s, int edge, float t, float &u, float &v, float &du, float &dv)
{
  const float us = s.umax - s.umin;
  const float vs = s.vmax - s.vmin;
  t = clamp_f(t, 0.0f, 1.0f);
  du = 0.0f;
  dv = 0.0f;
  switch (edge) {
    case 0:
      u = s.umin + t * us;
      v = s.vmin;
      du = us;
      break;
    case 1:
      u = s.umax;
      v = s.vmin + t * vs;
      dv = vs;
      break;
    case 2:
      u = s.umax - t * us;
      v = s.vmax;
      du = -us;
      break;
    default:
      u = s.umin;
      v = s.vmax - t * vs;
      dv = -vs;
      break;
  }
}

static bool edge_hit(const Surf &a, const Surf &b, int edge, float tol, Seed &seed)
{
  float best_t = 0.0f;
  float best_d = 1.0e20f;
  float bu = 0.5f * (b.umin + b.umax);
  float bv = 0.5f * (b.vmin + b.vmax);
  for (int i = 0; i < 24; i++) {
    const float t = float(i) / 23.0f;
    float u, v, du, dv;
    edge_uv(a, edge, t, u, v, du, dv);
    float co[3], Su[3], Sv[3], n[3];
    if (!surf_eval(a, u, v, co, Su, Sv, n)) {
      continue;
    }
    float uu = bu, vv = bv;
    /* The samples of an edge are close together, so the foot of the last one is a good
     * start: the global grid is only searched where that foot is no foot at all. The coarse
     * pass only needs a start for the Newton below, so it stops early. */
    if (!project_uv(b, co, uu, vv, false, tol, 8)) {
      uu = 0.5f * (b.umin + b.umax);
      vv = 0.5f * (b.vmin + b.vmax);
      if (!project_closest(b, co, uu, vv, true)) {
        continue;
      }
    }
    float bo[3], bSu[3], bSv[3], bn[3];
    if (!surf_eval(b, uu, vv, bo, bSu, bSv, bn)) {
      continue;
    }
    const float d = len_v3v3(co, bo);
    if (d < best_d) {
      best_d = d;
      best_t = t;
      bu = uu;
      bv = vv;
    }
  }
  /* The coarse edge samples can sit a fraction of the surface away from a
   * crossing. Newton below still has to land on the other surface. */
  if (best_d > max_ff(tol * 500.0f, 1.0e-3f)) {
    return false;
  }
  float t = best_t;
  float u = bu, v = bv;
  for (int iter = 0; iter < 16; iter++) {
    float eu, ev, du, dv;
    edge_uv(a, edge, t, eu, ev, du, dv);
    float e[3], aSu[3], aSv[3], an[3];
    float s[3], bSu[3], bSv[3], bn[3];
    if (!surf_eval(a, eu, ev, e, aSu, aSv, an) || !surf_eval(b, u, v, s, bSu, bSv, bn)) {
      return false;
    }
    float dE[3];
    zero_v3(dE);
    madd_v3_v3fl(dE, aSu, du);
    madd_v3_v3fl(dE, aSv, dv);
    float r[3];
    sub_v3_v3v3(r, e, s);
    if (len_v3(r) <= tol) {
      copy_v3_v3(seed.co, e);
      seed.ua = (a.umax == a.umin) ? 0.0f : (eu - a.umin) / (a.umax - a.umin);
      seed.va = (a.vmax == a.vmin) ? 0.0f : (ev - a.vmin) / (a.vmax - a.vmin);
      seed.ub = (b.umax == b.umin) ? 0.0f : (u - b.umin) / (b.umax - b.umin);
      seed.vb = (b.vmax == b.vmin) ? 0.0f : (v - b.vmin) / (b.vmax - b.vmin);
      return true;
    }
    float M[3][3], rhs[3], x[3];
    for (int row = 0; row < 3; row++) {
      M[row][0] = dE[row];
      M[row][1] = -bSu[row];
      M[row][2] = -bSv[row];
      rhs[row] = -r[row];
    }
    if (!solve3(M, rhs, x)) {
      break;
    }
    t = clamp_f(t + x[0], 0.0f, 1.0f);
    u = clamp_f(u + x[1], b.umin, b.umax);
    v = clamp_f(v + x[2], b.vmin, b.vmax);
  }
  return false;
}

static bool boxes_overlap(const Surf &a, const Surf &b, float pad)
{
  auto fill = [](const Surf &s, float mn[3], float mx[3]) {
    copy_v3_fl(mn, 1.0e30f);
    copy_v3_fl(mx, -1.0e30f);
    const int n = s.nu->pntsu * s.nu->pntsv;
    for (int i = 0; i < n; i++) {
      float co[3];
      copy_v3_v3(co, s.nu->bp[i].vec);
      mul_m4_v3(s.mat, co);
      minmax_v3v3_v3(mn, mx, co);
    }
  };
  float amn[3], amx[3], bmn[3], bmx[3];
  fill(a, amn, amx);
  fill(b, bmn, bmx);
  for (int i = 0; i < 3; i++) {
    if (amx[i] + pad < bmn[i] || bmx[i] + pad < amn[i]) {
      return false;
    }
  }
  return true;
}

float scene_tol(Object *ob_a, Nurb *nu_a, Object *ob_b, Nurb *nu_b)
{
  Surf a, b;
  surf_init(a, ob_a, nu_a);
  surf_init(b, ob_b, nu_b);
  return scene_tol(a, b);
}

float scene_tol(const Surf &a, const Surf &b)
{
  float mn[3] = {1.0e30f, 1.0e30f, 1.0e30f};
  float mx[3] = {-1.0e30f, -1.0e30f, -1.0e30f};
  for (const Surf *s : {&a, &b}) {
    const int n = s->nu->pntsu * s->nu->pntsv;
    for (int i = 0; i < n; i++) {
      float co[3];
      copy_v3_v3(co, s->nu->bp[i].vec);
      mul_m4_v3(s->mat, co);
      minmax_v3v3_v3(mn, mx, co);
    }
  }
  float d[3];
  sub_v3_v3v3(d, mx, mn);
  return bke::nurbs_fit::tolerance_from_size(len_v3(d));
}

bool normals_transverse(const float na[3], const float nb[3])
{
  float c[3];
  cross_v3_v3v3(c, na, nb);
  return len_v3(c) > 1.0e-3f;
}

static bool hit_from_uv(
    const Surf &a, const Surf &b, float ua, float va, float ub, float vb, Hit &h)
{
  float Su[3], Sv[3];
  float coa[3], cob[3];
  const float kau = a.umin + clamp_f(ua, 0.0f, 1.0f) * (a.umax - a.umin);
  const float kav = a.vmin + clamp_f(va, 0.0f, 1.0f) * (a.vmax - a.vmin);
  const float kbu = b.umin + clamp_f(ub, 0.0f, 1.0f) * (b.umax - b.umin);
  const float kbv = b.vmin + clamp_f(vb, 0.0f, 1.0f) * (b.vmax - b.vmin);
  if (!surf_eval(a, kau, kav, coa, Su, Sv, h.na) || !surf_eval(b, kbu, kbv, cob, Su, Sv, h.nb)) {
    return false;
  }
  if (!normals_transverse(h.na, h.nb)) {
    return false;
  }
  mid_v3_v3v3(h.co, coa, cob);
  h.ua = clamp_f(ua, 0.0f, 1.0f);
  h.va = clamp_f(va, 0.0f, 1.0f);
  h.ub = clamp_f(ub, 0.0f, 1.0f);
  h.vb = clamp_f(vb, 0.0f, 1.0f);
  return true;
}

/**
 * Where the intersection crosses one open border of `s`: Newton on the border curve of
 * `s` against the surface `o`, three equations in the parameter along the border and
 * the two parameters of `o`. `ks`, `ko_u`, `ko_v` seed it in knot domain parameters
 * and return the solution. `side` is 0..3: u = min, u = max, v = min, v = max.
 */
static bool border_cross(const Surf &s,
                         const int side,
                         const Surf &o,
                         float &ks,
                         float &ko_u,
                         float &ko_v,
                         const float tol,
                         float r_co[3])
{
  const bool along_v = side <= 1;
  const float fixed = (side == 0) ? s.umin : (side == 1) ? s.umax : (side == 2) ? s.vmin : s.vmax;
  const float lo = along_v ? s.vmin : s.umin;
  const float hi = along_v ? s.vmax : s.umax;
  for (int iter = 0; iter < 20; iter++) {
    const float su = along_v ? fixed : ks;
    const float sv = along_v ? ks : fixed;
    float cs[3], Su[3], Sv[3], ns[3], co[3], Ou[3], Ov[3], no[3];
    if (!surf_eval(s, su, sv, cs, Su, Sv, ns) || !surf_eval(o, ko_u, ko_v, co, Ou, Ov, no)) {
      return false;
    }
    float f[3];
    sub_v3_v3v3(f, cs, co);
    if (len_v3(f) <= tol * 0.01f) {
      mid_v3_v3v3(r_co, cs, co);
      return ks >= lo - 1.0e-6f && ks <= hi + 1.0e-6f;
    }
    const float *dc = along_v ? Sv : Su;
    /* J = [dc, -Ou, -Ov], J x = -f. */
    const float m[3][3] = {
        {dc[0], -Ou[0], -Ov[0]}, {dc[1], -Ou[1], -Ov[1]}, {dc[2], -Ou[2], -Ov[2]}};
    const float rhs[3] = {-f[0], -f[1], -f[2]};
    float x[3];
    if (!solve3(m, rhs, x)) {
      return false;
    }
    ks = clamp_f(ks + x[0], lo, hi);
    ko_u = wrap_param(ko_u + x[1], o.umin, o.umax, surf_cyclic_u(o));
    ko_v = wrap_param(ko_v + x[2], o.vmin, o.vmax, surf_cyclic_v(o));
  }
  float cs[3], Su[3], Sv[3], ns[3], co[3], Ou[3], Ov[3], no[3];
  const float su = along_v ? fixed : ks;
  const float sv = along_v ? ks : fixed;
  if (!surf_eval(s, su, sv, cs, Su, Sv, ns) || !surf_eval(o, ko_u, ko_v, co, Ou, Ov, no)) {
    return false;
  }
  if (len_v3v3(cs, co) > tol) {
    return false;
  }
  mid_v3_v3v3(r_co, cs, co);
  return true;
}

/**
 * Put the end of an open branch exactly where it crosses a border of either surface.
 * The march stops within a step of the border, before it or past it, so the end is
 * neither on the intersection nor on the border; the faces cut by it then do not meet
 * at a common vertex. `prev` is the neighbor of `end` in the branch.
 */
static void ssi_end_on_border(
    const Surf &A, const Surf &B, const float tol, const float reach, const Hit &prev, Hit &end)
{
  float best_d = reach;
  Hit best = end;
  bool found = false;
  for (int which = 0; which < 2; which++) {
    const Surf &s = (which == 0) ? A : B;
    const Surf &o = (which == 0) ? B : A;
    const float su = (which == 0) ? end.ua : end.ub;
    const float sv = (which == 0) ? end.va : end.vb;
    const float ou = (which == 0) ? end.ub : end.ua;
    const float ov = (which == 0) ? end.vb : end.va;
    for (int side = 0; side < 4; side++) {
      const bool along_v = side <= 1;
      if ((along_v && surf_cyclic_u(s)) || (!along_v && surf_cyclic_v(s))) {
        continue;
      }
      float ks = along_v ? s.vmin + sv * (s.vmax - s.vmin) : s.umin + su * (s.umax - s.umin);
      float ko_u = o.umin + ou * (o.umax - o.umin);
      float ko_v = o.vmin + ov * (o.vmax - o.vmin);
      float co[3];
      if (!border_cross(s, side, o, ks, ko_u, ko_v, tol, co)) {
        continue;
      }
      /* The crossing has to continue the branch: not behind `prev` by more than the
       * step that reached `end`. */
      const float d = len_v3v3(co, end.co);
      if (d >= best_d || len_v3v3(co, prev.co) > len_v3v3(end.co, prev.co) + reach) {
        continue;
      }
      Hit h;
      copy_v3_v3(h.co, co);
      float sn[2];
      if (along_v) {
        sn[0] = (side == 0) ? 0.0f : 1.0f;
        sn[1] = (s.vmax > s.vmin) ? (ks - s.vmin) / (s.vmax - s.vmin) : 0.0f;
      }
      else {
        sn[0] = (s.umax > s.umin) ? (ks - s.umin) / (s.umax - s.umin) : 0.0f;
        sn[1] = (side == 2) ? 0.0f : 1.0f;
      }
      const float on[2] = {(o.umax > o.umin) ? (ko_u - o.umin) / (o.umax - o.umin) : 0.0f,
                           (o.vmax > o.vmin) ? (ko_v - o.vmin) / (o.vmax - o.vmin) : 0.0f};
      h.ua = (which == 0) ? sn[0] : on[0];
      h.va = (which == 0) ? sn[1] : on[1];
      h.ub = (which == 0) ? on[0] : sn[0];
      h.vb = (which == 0) ? on[1] : sn[1];
      float p[3], Su[3], Sv[3];
      if (!surf_eval(A,
                     A.umin + h.ua * (A.umax - A.umin),
                     A.vmin + h.va * (A.vmax - A.vmin),
                     p,
                     Su,
                     Sv,
                     h.na) ||
          !surf_eval(B,
                     B.umin + h.ub * (B.umax - B.umin),
                     B.vmin + h.vb * (B.vmax - B.vmin),
                     p,
                     Su,
                     Sv,
                     h.nb))
      {
        continue;
      }
      best_d = d;
      best = h;
      found = true;
    }
  }
  if (found) {
    end = best;
  }
}

static bool march_step(
    const Surf &a, const Surf &b, const Hit &cur, float sign, float h, float tol, Hit &next)
{
  float T[3];
  cross_v3_v3v3(T, cur.na, cur.nb);
  if (normalize_v3(T) < 1.0e-4f) {
    return false;
  }
  mul_v3_fl(T, sign);
  float guess[3];
  copy_v3_v3(guess, cur.co);
  madd_v3_v3fl(guess, T, h);
  float kau = a.umin + cur.ua * (a.umax - a.umin);
  float kav = a.vmin + cur.va * (a.vmax - a.vmin);
  float kbu = b.umin + cur.ub * (b.umax - b.umin);
  float kbv = b.vmin + cur.vb * (b.vmax - b.vmin);
  if (!project_uv(a, guess, kau, kav, false, tol) || !project_uv(b, guess, kbu, kbv, false, tol)) {
    return false;
  }
  float coa[3], cob[3], Su[3], Sv[3];
  if (!surf_eval(a, kau, kav, coa, Su, Sv, next.na) ||
      !surf_eval(b, kbu, kbv, cob, Su, Sv, next.nb))
  {
    return false;
  }
  if (len_v3v3(coa, cob) > tol * 8.0f) {
    /* The tangent step only lands near the curve. Pull it back onto both surfaces
     * instead of giving up, or a start point a little off the curve never moves. */
    Hit fixed;
    fixed.ua = (a.umax == a.umin) ? 0.0f : (kau - a.umin) / (a.umax - a.umin);
    fixed.va = (a.vmax == a.vmin) ? 0.0f : (kav - a.vmin) / (a.vmax - a.vmin);
    fixed.ub = (b.umax == b.umin) ? 0.0f : (kbu - b.umin) / (b.umax - b.umin);
    fixed.vb = (b.vmax == b.vmin) ? 0.0f : (kbv - b.vmin) / (b.vmax - b.vmin);
    if (!ssi_refine(a, b, guess, tol, fixed) || len_v3v3(fixed.co, cur.co) > h * 1.5f ||
        !normals_transverse(fixed.na, fixed.nb))
    {
      return false;
    }
    next = fixed;
    return len_v3v3(next.co, cur.co) > tol * 0.25f;
  }
  if (!normals_transverse(next.na, next.nb)) {
    return false;
  }
  mid_v3_v3v3(next.co, coa, cob);
  next.ua = (a.umax == a.umin) ? 0.0f : (kau - a.umin) / (a.umax - a.umin);
  next.va = (a.vmax == a.vmin) ? 0.0f : (kav - a.vmin) / (a.vmax - a.vmin);
  next.ub = (b.umax == b.umin) ? 0.0f : (kbu - b.umin) / (b.umax - b.umin);
  next.vb = (b.vmax == b.vmin) ? 0.0f : (kbv - b.vmin) / (b.vmax - b.vmin);
  return len_v3v3(next.co, cur.co) > tol * 0.25f;
}

static bool param_on_border(float t)
{
  return t <= 0.015f || t >= 0.985f;
}

/**
 * Whether the hit is within `reach` of an open border of either surface, measured in
 * 3D. A fixed share of the parameter range is far from the border on a long face: on
 * a wall four units long, 1.5% of it is 6 cm, and the march stopped halfway up a cut
 * that ran close to the wall's end.
 */
static bool on_boundary(const Surf &a, const Surf &b, const Hit &h, const float reach)
{
  auto near = [&](const Surf &s, const float u, const float v) {
    float co[3], Su[3], Sv[3], n[3];
    const float ku = s.umin + u * (s.umax - s.umin);
    const float kv = s.vmin + v * (s.vmax - s.vmin);
    if (!surf_eval(s, ku, kv, co, Su, Sv, n)) {
      return (!surf_cyclic_u(s) && param_on_border(u)) ||
             (!surf_cyclic_v(s) && param_on_border(v));
    }
    const float du = std::min(u, 1.0f - u) * fabsf(s.umax - s.umin) * len_v3(Su);
    const float dv = std::min(v, 1.0f - v) * fabsf(s.vmax - s.vmin) * len_v3(Sv);
    return (!surf_cyclic_u(s) && du <= reach) || (!surf_cyclic_v(s) && dv <= reach);
  };
  return near(a, h.ua, h.va) || near(b, h.ub, h.vb);
}

void ed_ssi_result_free(EdSSIResult *result)
{
  EdSSIResult *extra = result->next;
  result->next = nullptr;
  while (extra != nullptr) {
    EdSSIResult *step = extra->next;
    if (extra->points != nullptr) {
      MEM_freeN(extra->points);
    }
    MEM_freeN(extra);
    extra = step;
  }
  if (result->points != nullptr) {
    MEM_freeN(result->points);
  }
  result->points = nullptr;
  result->count = 0;
  result->closed = false;
}

static float unit_param(float t, float tmin, float tmax)
{
  if (!(tmax > tmin)) {
    return 0.0f;
  }
  return clamp_f((t - tmin) / (tmax - tmin), 0.0f, 1.0f);
}

struct ProjSample {
  float u, v;
  float co[3];
};

struct PairHit {
  bool ok;
  float dist;
  float sd;
  float au, av, bu, bv;
  float na[3];
  float nb[3];
  float co[3];
};

static bool pair_hit(const Surf &a,
                     const Surf &b,
                     float au,
                     float av,
                     float bu,
                     float bv,
                     const ProjSample *b_samples,
                     int b_count,
                     float far_skip,
                     PairHit &h)
{
  h.ok = false;
  float co[3], Su[3], Sv[3], na[3];
  if (!surf_eval(a, au, av, co, Su, Sv, na)) {
    return false;
  }
  if (b_samples != nullptr && b_count > 0) {
    int best = 0;
    float best_d = 1.0e20f;
    for (int i = 0; i < b_count; i++) {
      const float d = len_v3v3(b_samples[i].co, co);
      if (d < best_d) {
        best_d = d;
        best = i;
      }
    }
    bu = b_samples[best].u;
    bv = b_samples[best].v;
    if (best_d > far_skip) {
      h.ok = true;
      h.dist = best_d;
      h.sd = 0.0f;
      h.au = au;
      h.av = av;
      h.bu = bu;
      h.bv = bv;
      copy_v3_v3(h.na, na);
      zero_v3(h.nb);
      copy_v3_v3(h.co, co);
      return true;
    }
  }
  if (!project_closest(b, co, bu, bv, false)) {
    return false;
  }
  float bo[3], bSu[3], bSv[3], nb[3];
  if (!surf_eval(b, bu, bv, bo, bSu, bSv, nb)) {
    return false;
  }
  float r[3];
  sub_v3_v3v3(r, co, bo);
  h.ok = true;
  h.dist = len_v3(r);
  h.sd = dot_v3v3(r, nb);
  h.au = au;
  h.av = av;
  h.bu = bu;
  h.bv = bv;
  copy_v3_v3(h.na, na);
  copy_v3_v3(h.nb, nb);
  mid_v3_v3v3(h.co, co, bo);
  return true;
}

static bool pair_to_seed(
    const Surf &a, const Surf &b, const PairHit &h, float accept, Seed &seed, bool &tangent)
{
  if (!h.ok || h.dist > accept) {
    return false;
  }
  if (!normals_transverse(h.na, h.nb)) {
    tangent = true;
    return false;
  }
  copy_v3_v3(seed.co, h.co);
  seed.ua = unit_param(h.au, a.umin, a.umax);
  seed.va = unit_param(h.av, a.vmin, a.vmax);
  seed.ub = unit_param(h.bu, b.umin, b.umax);
  seed.vb = unit_param(h.bv, b.vmin, b.vmax);
  return true;
}

/* A crossing between grid samples changes the sign of the distance to the
 * other surface. Bisect that edge instead of requiring a sample to already
 * lie on the intersection. */
static void collect_crossing_seeds(const Surf &A,
                                   const Surf &B,
                                   float tol,
                                   Vector<Seed> &out,
                                   bool &saw_tangent,
                                   float &best_dist)
{
  const int g = 21;
  const float diag = tol / 1.0e-4f;
  const float reach = max_ff(tol * 250.0f, diag * 0.08f);
  const float accept = max_ff(tol * 40.0f, 1.0e-5f);
  Vector<ProjSample> samples;
  samples.reserve(g * g);
  for (int j = 0; j < g; j++) {
    if (sheet_solve_cancelled()) {
      return;
    }
    for (int i = 0; i < g; i++) {
      ProjSample s;
      s.u = B.umin + (B.umax - B.umin) * float(i) / float(g - 1);
      s.v = B.vmin + (B.vmax - B.vmin) * float(j) / float(g - 1);
      float Su[3], Sv[3], n[3];
      if (!surf_eval(B, s.u, s.v, s.co, Su, Sv, n)) {
        continue;
      }
      samples.append(s);
    }
  }
  Vector<PairHit> cells;
  cells.resize(g * g);
  for (int j = 0; j < g; j++) {
    if (sheet_solve_cancelled()) {
      return;
    }
    for (int i = 0; i < g; i++) {
      const float au = A.umin + (A.umax - A.umin) * float(i) / float(g - 1);
      const float av = A.vmin + (A.vmax - A.vmin) * float(j) / float(g - 1);
      PairHit hit{};
      pair_hit(A, B, au, av, 0.0f, 0.0f, samples.data(), int(samples.size()), reach, hit);
      cells[j * g + i] = hit;
      if (hit.ok) {
        best_dist = min_ff(best_dist, hit.dist);
      }
    }
  }
  bool have_best = false;
  Seed best_seed{};
  float best_seed_dist = 1.0e20f;
  auto consider = [&](const PairHit &h) {
    Seed seed;
    if (!pair_to_seed(A, B, h, accept, seed, saw_tangent)) {
      return;
    }
    out.append(seed);
    if (h.dist < best_seed_dist) {
      best_seed_dist = h.dist;
      best_seed = seed;
      have_best = true;
    }
  };
  for (const PairHit &h : cells) {
    consider(h);
  }
  auto bisect = [&](PairHit left, PairHit right) {
    if (!left.ok || !right.ok || left.sd * right.sd >= 0.0f) {
      return;
    }
    if (max_ff(left.dist, right.dist) > reach) {
      return;
    }
    for (int k = 0; k < 12; k++) {
      const float au = 0.5f * (left.au + right.au);
      const float av = 0.5f * (left.av + right.av);
      const bool use_left = fabsf(left.sd) <= fabsf(right.sd);
      PairHit mid{};
      if (!pair_hit(A,
                    B,
                    au,
                    av,
                    use_left ? left.bu : right.bu,
                    use_left ? left.bv : right.bv,
                    nullptr,
                    0,
                    1.0e20f,
                    mid))
      {
        return;
      }
      if (mid.sd * left.sd <= 0.0f) {
        right = mid;
      }
      else {
        left = mid;
      }
      if (mid.dist <= accept) {
        break;
      }
    }
    consider((left.dist <= right.dist) ? left : right);
  };
  for (int j = 0; j < g; j++) {
    for (int i = 0; i < g; i++) {
      if (i + 1 < g) {
        bisect(cells[j * g + i], cells[j * g + i + 1]);
      }
      if (j + 1 < g) {
        bisect(cells[j * g + i], cells[(j + 1) * g + i]);
      }
    }
  }
  if (have_best && !out.is_empty()) {
    Vector<Seed> ordered;
    ordered.append(best_seed);
    for (const Seed &s : out) {
      ordered.append(s);
    }
    out = std::move(ordered);
  }
}

/**
 * Fill the long steps of a traced chain with refined points. The march accepts its
 * first step at full length and later steps shorter, and a loop that met a
 * periodic seam is joined where its two halves meet, a few steps apart. Every
 * tool that uses these points draws such a step as a straight chord: a flat piece
 * of a circle, which also makes the cubic fit of the loop fail.
 */
static void ssi_fill_long_steps(
    const Surf &a, const Surf &b, const float tol, const bool closed, Vector<Hit> &all)
{
  const int n = int(all.size());
  if (n < 4) {
    return;
  }
  Vector<float> steps;
  for (int i = 1; i < n; i++) {
    steps.append(len_v3v3(all[i - 1].co, all[i].co));
  }
  std::sort(steps.begin(), steps.end());
  const float typical = steps[steps.size() / 2];
  if (!(typical > 0.0f)) {
    return;
  }
  Vector<Hit> out;
  const int segs = closed ? n : n - 1;
  for (int i = 0; i < n; i++) {
    out.append(all[i]);
    if (i >= segs) {
      continue;
    }
    const Hit &h0 = all[i];
    const Hit &h1 = all[(i + 1) % n];
    const float len = len_v3v3(h0.co, h1.co);
    if (len < 1.3f * typical) {
      continue;
    }
    const int pieces = std::min(int(ceilf(len / typical)), 64);
    for (int j = 1; j < pieces; j++) {
      const float t = float(j) / float(pieces);
      float guess[3];
      interp_v3_v3v3(guess, h0.co, h1.co, t);
      /* Start from the nearer end: a blend of the parameters breaks across a seam. */
      Hit h = (t < 0.5f) ? h0 : h1;
      if (ssi_refine(a, b, guess, tol, h)) {
        out.append(h);
      }
    }
  }
  all = std::move(out);
}

bool ed_surf_ssi_trace(
    Object *ob_a, Nurb *nu_a, Object *ob_b, Nurb *nu_b, EdSSIResult *result, const char **r_err)
{
  Surf a, b;
  surf_init(a, ob_a, nu_a);
  surf_init(b, ob_b, nu_b);
  return ed_surf_ssi_trace(a, b, result, r_err);
}

bool ed_surf_ssi_trace(const Surf &A, const Surf &B, EdSSIResult *result, const char **r_err)
{
  result->points = nullptr;
  result->count = 0;
  result->closed = false;
  result->next = nullptr;
  const auto cancelled = [&]() {
    if (!sheet_solve_cancelled(true)) {
      return false;
    }
    ed_ssi_result_free(result);
    *r_err = "Surface intersection cancelled";
    return true;
  };
  if (cancelled()) {
    return false;
  }
  const char *profile = std::getenv("SHEET_SSI_PROFILE");
  const bool prof = profile != nullptr && profile[0] == '1' && profile[1] == '\0';
  const double t_all = prof ? BLI_time_now_seconds() : 0.0;
  double t_edge = 0.0, t_seeds = 0.0, t_probe = 0.0, t_march = 0.0, t_refine = 0.0, t_fill = 0.0;
  const float tol = scene_tol(A, B);
  if (!boxes_overlap(A, B, tol)) {
    *r_err = "The surface bounding boxes do not intersect";
    return false;
  }
  if (fabsf(A.umax - A.umin) < 1.0e-8f || fabsf(B.umax - B.umin) < 1.0e-8f) {
    *r_err = "A surface has an empty parameter domain";
    return false;
  }
  Vector<Seed> seeds;
  auto add_seed = [&](const Seed &s) {
    for (const Seed &e : seeds) {
      if (len_v3v3(e.co, s.co) <= tol * 30.0f) {
        return;
      }
    }
    seeds.append(s);
  };
  {
    const double t0 = prof ? BLI_time_now_seconds() : 0.0;
    for (int edge = 0; edge < 4; edge++) {
      Seed s;
      if (edge_hit(A, B, edge, tol, s)) {
        add_seed(s);
      }
      Seed t;
      if (edge_hit(B, A, edge, tol, t)) {
        Seed swapped;
        copy_v3_v3(swapped.co, t.co);
        swapped.ua = t.ub;
        swapped.va = t.vb;
        swapped.ub = t.ua;
        swapped.vb = t.va;
        add_seed(swapped);
      }
    }
    t_edge = prof ? (BLI_time_now_seconds() - t0) : 0.0;
  }
  bool saw_tangent = false;
  float best_dist = 1.0e20f;
  {
    Vector<Seed> interior;
    const double t_seed = prof ? BLI_time_now_seconds() : 0.0;
    collect_crossing_seeds(A, B, tol, interior, saw_tangent, best_dist);
    t_seeds = prof ? (BLI_time_now_seconds() - t_seed) : 0.0;
    const double t0 = prof ? BLI_time_now_seconds() : 0.0;
    /* Step to each side of every interior seed on A and read which side of B the surface
     * lies on. A crossing has points on both sides; a touch along a line, such as a cylinder
     * resting on a plane, has all of them on one side. A seed that lands exactly on the curve
     * shows no sign change in the grid itself, so the sides are read around it. */
    bool straddles = false;
    int probed = 0;
    for (const Seed &s : interior) {
      const float au = A.umin + s.ua * (A.umax - A.umin);
      const float av = A.vmin + s.va * (A.vmax - A.vmin);
      const float bu = B.umin + s.ub * (B.umax - B.umin);
      const float bv = B.vmin + s.vb * (B.vmax - B.vmin);
      bool pos = false;
      bool neg = false;
      for (int k = 0; k < 4; k++) {
        const float step = 0.03f;
        const float du = (k == 0 ? step : (k == 1 ? -step : 0.0f)) * (A.umax - A.umin);
        const float dv = (k == 2 ? step : (k == 3 ? -step : 0.0f)) * (A.vmax - A.vmin);
        PairHit side{};
        {
          /* Project globally: a seed on the seam of B would otherwise stay on the seam and
           * report the step itself as the distance. */
          float sco[3], sSu[3], sSv[3], sna[3];
          if (!surf_eval(A, au + du, av + dv, sco, sSu, sSv, sna)) {
            continue;
          }
          float pu = bu, pv = bv;
          if (!project_closest(B, sco, pu, pv, true)) {
            continue;
          }
          float bo[3], bSu[3], bSv[3], nb[3];
          if (!surf_eval(B, pu, pv, bo, bSu, bSv, nb)) {
            continue;
          }
          float r[3];
          sub_v3_v3v3(r, sco, bo);
          side.ok = true;
          side.dist = len_v3(r);
          side.sd = dot_v3v3(r, nb);
          side.bu = pu;
          side.bv = pv;
        }
        probed++;
        if (side.sd > tol) {
          pos = true;
        }
        else if (side.sd < -tol) {
          neg = true;
        }
      }
      if (pos && neg) {
        straddles = true;
        break;
      }
    }
    t_probe = prof ? (BLI_time_now_seconds() - t0) : 0.0;
    if (!interior.is_empty() && probed > 0 && !straddles) {
      /* Tracing a touch follows noise and makes false branches, so drop every seed, border
       * ones included, and let the tangent refusal below report it. */
      saw_tangent = true;
      seeds.clear();
    }
    else if (interior.is_empty() && saw_tangent && best_dist <= max_ff(tol * 80.0f, 1.0e-4f)) {
      /* Only tangent samples and no crossing: a border seed here lies on the line of
       * contact, and tracing it follows that line instead of an intersection. */
      seeds.clear();
    }
    else if (!interior.is_empty()) {
      seeds.clear();
      for (const Seed &s : interior) {
        add_seed(s);
      }
    }
  }
  if (cancelled()) {
    return false;
  }
  if (seeds.is_empty()) {
    if (saw_tangent && best_dist <= max_ff(tol * 80.0f, 1.0e-4f)) {
      *r_err = "The surfaces are tangent; this version does not trace a tangency";
      return false;
    }
    /* Outlives the call, as the other messages do; one for each thread that traces. */
    static thread_local char msg[180];
    if (best_dist < 1.0e19f) {
      snprintf(msg,
               sizeof(msg),
               "No intersection start point was found (closest approach %.4g)",
               double(best_dist));
      *r_err = msg;
    }
    else {
      *r_err = "No intersection start point was found";
    }
    return false;
  }
  const float diag = tol / 1.0e-4f;
  const float step = max_ff(tol * 20.0f, diag / 40.0f);
  const float branch_reach = max_ff(step * 2.0f, tol * 40.0f);
  const float border_reach = max_ff(tol * 10.0f, 1.0e-4f);
  Vector<Seed> pending = seeds;
  EdSSIResult *tail = nullptr;
  int branches = 0;
  while (!pending.is_empty()) {
    if (cancelled()) {
      return false;
    }
    Hit start;
    int used = -1;
    for (int i = 0; i < pending.size(); i++) {
      if (hit_from_uv(A, B, pending[i].ua, pending[i].va, pending[i].ub, pending[i].vb, start)) {
        used = i;
        break;
      }
    }
    if (used < 0) {
      break;
    }
    pending.remove(used);
    /* Seeds are accepted at up to 40 tol from the curve. Start the march on it. */
    {
      Hit refined = start;
      if (ssi_refine(A, B, start.co, tol, refined)) {
        start = refined;
      }
    }
    Vector<Hit> forward;
    Vector<Hit> backward;
    forward.append(start);
    Hit cur = start;
    bool closed = false;
    for (int n = 0; n < 400; n++) {
      if (cancelled()) {
        return false;
      }
      Hit next;
      float h = step;
      bool ok = false;
      for (int attempt = 0; attempt < 8; attempt++) {
        if (march_step(A, B, cur, 1.0f, h, tol, next)) {
          ok = true;
          break;
        }
        h *= 0.5f;
        if (h < tol) {
          break;
        }
      }
      if (!ok) {
        break;
      }
      /* Close on the length of the step just taken. `step` is only the first try;
       * the accepted step is often much shorter, and 0.6 of `step` stopped this
       * loop two or three samples early, so a straight chord replaced that arc. */
      if (forward.size() > 8) {
        const float seg = len_v3v3(next.co, cur.co);
        const float to_start = len_v3v3(next.co, start.co);
        if (to_start < seg * 1.2f) {
          if (to_start > seg * 0.5f) {
            forward.append(next);
          }
          closed = true;
          break;
        }
      }
      if (on_boundary(A, B, next, border_reach) && len_v3v3(next.co, cur.co) < step) {
        forward.append(next);
        break;
      }
      forward.append(next);
      cur = next;
    }
    if (!closed) {
      cur = start;
      for (int n = 0; n < 400; n++) {
        if (cancelled()) {
          return false;
        }
        Hit next;
        float h = step;
        bool ok = false;
        for (int attempt = 0; attempt < 8; attempt++) {
          if (march_step(A, B, cur, -1.0f, h, tol, next)) {
            ok = true;
            break;
          }
          h *= 0.5f;
          if (h < tol) {
            break;
          }
        }
        if (!ok) {
          break;
        }
        if (on_boundary(A, B, next, border_reach) && len_v3v3(next.co, cur.co) < step) {
          backward.append(next);
          break;
        }
        backward.append(next);
        cur = next;
      }
    }
    Vector<Hit> all;
    for (int i = int(backward.size()) - 1; i >= 0; i--) {
      all.append(backward[i]);
    }
    for (const Hit &h : forward) {
      if (!all.is_empty() && len_v3v3(all.last().co, h.co) < tol * 0.5f) {
        continue;
      }
      all.append(h);
    }
    for (int i = pending.size() - 1; i >= 0; i--) {
      float best = 1.0e20f;
      for (const Hit &h : all) {
        best = min_ff(best, len_v3v3(h.co, pending[i].co));
      }
      if (best <= branch_reach) {
        pending.remove(i);
      }
    }
    if (all.size() < 3) {
      continue;
    }
    /* Only a periodic seam can close a branch that stopped without returning to its
     * start. The initial step depends on both surface extents: on a large tool it can
     * exceed the length of an entire open branch. Distance alone then closes a short
     * line and fill_long_steps adds a retrace, creating a false hole in the Boolean. */
    if (!closed && all.size() >= 8 &&
        (surf_cyclic_u(A) || surf_cyclic_v(A) || surf_cyclic_u(B) || surf_cyclic_v(B)) &&
        !on_boundary(A, B, all.first(), border_reach) &&
        !on_boundary(A, B, all.last(), border_reach))
    {
      float incoming[3], outgoing[3], gap[3];
      sub_v3_v3v3(incoming, all.last().co, all[all.size() - 2].co);
      sub_v3_v3v3(outgoing, all[1].co, all.first().co);
      sub_v3_v3v3(gap, all.first().co, all.last().co);
      const float local_step = std::max(len_v3(incoming), len_v3(outgoing));
      closed = len_v3(gap) <= std::max(tol, local_step * 1.2f) &&
               dot_v3v3(incoming, outgoing) > 0.0f &&
               (len_v3(gap) <= tol ||
                (dot_v3v3(gap, incoming) > 0.0f && dot_v3v3(gap, outgoing) > 0.0f));
    }
    /* An open branch ends on a border of one of the surfaces. Solve for that point
     * instead of keeping where the march stopped. */
    if (!closed && all.size() >= 2) {
      const float reach = step * 1.5f;
      ssi_end_on_border(A, B, tol, reach, all[1], all.first());
      ssi_end_on_border(A, B, tol, reach, all[all.size() - 2], all.last());
    }
    /* The seed and the marched points are only projected until they are close to
     * both surfaces. Refine each onto the intersection: an unrefined seed sits off
     * the curve, and every tool that offsets or trims from these points shows it as
     * a dent where the loop starts. */
    const double t_ref = prof ? BLI_time_now_seconds() : 0.0;
    for (Hit &h : all) {
      if (cancelled()) {
        return false;
      }
      Hit refined = h;
      if (ssi_refine(A, B, h.co, tol, refined)) {
        h = refined;
      }
    }
    t_refine += prof ? (BLI_time_now_seconds() - t_ref) : 0.0;
    const double t_fil = prof ? BLI_time_now_seconds() : 0.0;
    ssi_fill_long_steps(A, B, tol, closed, all);
    t_fill += prof ? (BLI_time_now_seconds() - t_fil) : 0.0;
    EdSSIResult *node = (branches == 0) ? result : MEM_callocN<EdSSIResult>(__func__);
    node->count = int(all.size());
    node->closed = closed;
    node->next = nullptr;
    node->points = MEM_calloc_arrayN<EdSSIPoint>(size_t(node->count), __func__);
    for (int i = 0; i < node->count; i++) {
      EdSSIPoint &p = node->points[i];
      copy_v3_v3(p.co, all[i].co);
      p.uv_a[0] = all[i].ua;
      p.uv_a[1] = all[i].va;
      p.uv_b[0] = all[i].ub;
      p.uv_b[1] = all[i].vb;
      copy_v3_v3(p.n_a, all[i].na);
      copy_v3_v3(p.n_b, all[i].nb);
    }
    if (branches > 0) {
      tail->next = node;
    }
    tail = node;
    branches++;
  }
  if (cancelled()) {
    return false;
  }
  if (prof) {
    const double all_ms = (BLI_time_now_seconds() - t_all) * 1000.0;
    fprintf(stderr,
            "SHEET_SSI_TRACE nu=(%d,%d) branches=%d edge_ms=%.3f seeds_ms=%.3f probe_ms=%.3f "
            "march_ms=%.3f refine_ms=%.3f fill_ms=%.3f total_ms=%.3f\n",
            A.nu->knotsu != nullptr ? int(A.nu->pntsu) : 0,
            B.nu->knotsu != nullptr ? int(B.nu->pntsu) : 0,
            branches,
            t_edge * 1000.0,
            t_seeds * 1000.0,
            t_probe * 1000.0,
            all_ms - (t_edge + t_seeds + t_probe + t_refine + t_fill) * 1000.0,
            t_refine * 1000.0,
            t_fill * 1000.0,
            all_ms);
  }
  if (branches == 0) {
    *r_err = "Intersection tracing stopped before a usable curve was found";
    return false;
  }
  return true;
}

/* Newton onto the intersection of both surfaces, at the station of `guess`
 * along the curve: project onto each surface, then move to the point of both
 * tangent planes on the plane through `guess` normal to the crossing. The march
 * accepts a single alternating projection a few `tol` off; this converges. */
bool ssi_refine(const Surf &a, const Surf &b, const float guess[3], float tol, Hit &h)
{
  float kau = a.umin + h.ua * (a.umax - a.umin);
  float kav = a.vmin + h.va * (a.vmax - a.vmin);
  float kbu = b.umin + h.ub * (b.umax - b.umin);
  float kbv = b.vmin + h.vb * (b.vmax - b.vmin);
  float x[3];
  copy_v3_v3(x, guess);
  float pa[3], pb[3], Su[3], Sv[3];
  float gap = 1.0e20f;
  for (int iter = 0; iter < 12; iter++) {
    if (!project_newton(a, x, kau, kav) || !project_newton(b, x, kbu, kbv) ||
        !surf_eval(a, kau, kav, pa, Su, Sv, h.na) || !surf_eval(b, kbu, kbv, pb, Su, Sv, h.nb))
    {
      return false;
    }
    gap = len_v3v3(pa, pb);
    if (gap <= tol * 0.01f) {
      break;
    }
    float T[3];
    cross_v3_v3v3(T, h.na, h.nb);
    if (normalize_v3(T) < 1.0e-3f) {
      return false;
    }
    const float m[3][3] = {
        {h.na[0], h.na[1], h.na[2]}, {h.nb[0], h.nb[1], h.nb[2]}, {T[0], T[1], T[2]}};
    const float rhs[3] = {dot_v3v3(h.na, pa), dot_v3v3(h.nb, pb), dot_v3v3(T, guess)};
    if (!solve3(m, rhs, x)) {
      return false;
    }
  }
  if (gap > tol) {
    return false;
  }
  mid_v3_v3v3(h.co, pa, pb);
  h.ua = (a.umax == a.umin) ? 0.0f : (kau - a.umin) / (a.umax - a.umin);
  h.va = (a.vmax == a.vmin) ? 0.0f : (kav - a.vmin) / (a.vmax - a.vmin);
  h.ub = (b.umax == b.umin) ? 0.0f : (kbu - b.umin) / (b.umax - b.umin);
  h.vb = (b.vmax == b.vmin) ? 0.0f : (kbv - b.vmin) / (b.vmax - b.vmin);
  return true;
}

}  // namespace blender
