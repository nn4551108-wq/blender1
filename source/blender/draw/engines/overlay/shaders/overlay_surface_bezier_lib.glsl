/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/**
 * Rational Bézier evaluation for surface analysis.
 * Same steps as #bke::nurbs_bezier::evaluate: de Casteljau on homogeneous
 * controls, then the rational quotient. The SSBO layout is packed in
 * #SurfaceAnalysis.
 *
 * analysis_buf:
 *   [0]                      (surf_count, patch_count, cp_base, 0)
 *   [1 + 2s], [2 + 2s]       (spans_u, spans_v, patch_base, flags), (u0, u1, v0, v1)
 *   flags bit 0 = cyclic u, bit 1 = cyclic v
 *   patches at 1 + 2*surf_count, two vec4 per patch:
 *     (u0, u1, v0, v1), (degree_u, degree_v, cp_offset, 0)
 *   control points at cp_base, (x*w, y*w, z*w, w), V-major rows of U.
 */

#pragma once

#define BEZIER_MAX_DEGREE 9

struct BezierSample {
  float3 p;
  float3 du;
  float3 dv;
  float3 duu;
  float3 duv;
  float3 dvv;
  float3 n;
};

int bez_surf_count()
{
  return int(analysis_buf[0].x);
}

int bez_cp_base()
{
  return int(analysis_buf[0].z);
}

int bez_patch_table()
{
  return 1 + 2 * bez_surf_count();
}

float bez_wrap(float t, float lo, float hi, bool cyclic)
{
  if (!(hi > lo)) {
    return lo;
  }
  if (!cyclic) {
    return clamp(t, lo, hi);
  }
  float span = hi - lo;
  float x = t - lo;
  x = x - span * floor(x / span);
  if (x >= span) {
    x = 0.0f;
  }
  return lo + x;
}

int bez_find_patch(int surf, float u, float v)
{
  if (surf < 0 || surf >= bez_surf_count()) {
    return -1;
  }
  float4 info = analysis_buf[1 + 2 * surf];
  float4 domain = analysis_buf[2 + 2 * surf];
  int spans_u = int(info.x);
  int spans_v = int(info.y);
  int patch0 = int(info.z);
  int flags = int(info.w);
  if (spans_u < 1 || spans_v < 1) {
    return -1;
  }
  u = bez_wrap(u, domain.x, domain.y, (flags & 1) != 0);
  v = bez_wrap(v, domain.z, domain.w, (flags & 2) != 0);
  int table = bez_patch_table();
  int iu = spans_u - 1;
  for (int i = 0; i < 128; i++) {
    if (i >= spans_u) {
      break;
    }
    float u1 = analysis_buf[table + 2 * (patch0 + i * spans_v)].y;
    if (u < u1 || i == spans_u - 1) {
      iu = i;
      break;
    }
  }
  int iv = spans_v - 1;
  for (int j = 0; j < 128; j++) {
    if (j >= spans_v) {
      break;
    }
    float v1 = analysis_buf[table + 2 * (patch0 + iu * spans_v + j)].w;
    if (v < v1 || j == spans_v - 1) {
      iv = j;
      break;
    }
  }
  return patch0 + iu * spans_v + iv;
}

void bez_deriv(int degree, float t, float4 cp[BEZIER_MAX_DEGREE + 1], out float4 p, out float4 d1, out float4 d2)
{
  float4 pyr[BEZIER_MAX_DEGREE + 1];
  for (int i = 0; i <= BEZIER_MAX_DEGREE; i++) {
    pyr[i] = (i <= degree) ? cp[i] : float4(0.0f);
  }
  float4 lv1a = float4(0.0f);
  float4 lv1b = float4(0.0f);
  float4 lv2a = float4(0.0f);
  float4 lv2b = float4(0.0f);
  float4 lv2c = float4(0.0f);
  bool have1 = false;
  bool have2 = false;
  for (int r = 1; r <= BEZIER_MAX_DEGREE; r++) {
    if (r > degree) {
      break;
    }
    if (degree >= 2 && r == degree - 1) {
      lv2a = pyr[0];
      lv2b = pyr[1];
      lv2c = pyr[2];
      have2 = true;
    }
    if (r == degree) {
      lv1a = pyr[0];
      lv1b = pyr[1];
      have1 = true;
    }
    float s = 1.0f - t;
    for (int i = 0; i <= BEZIER_MAX_DEGREE; i++) {
      if (i > degree - r) {
        break;
      }
      pyr[i] = pyr[i] * s + pyr[i + 1] * t;
    }
  }
  p = pyr[0];
  d1 = have1 ? (lv1b - lv1a) * float(degree) : float4(0.0f);
  d2 = have2 ? (lv2c - lv2b * 2.0f + lv2a) * float(degree * (degree - 1)) : float4(0.0f);
}

bool bez_eval_patch(int patch_id, float u, float v, out BezierSample s)
{
  int table = bez_patch_table();
  float4 dom = analysis_buf[table + 2 * patch_id];
  float4 meta = analysis_buf[table + 2 * patch_id + 1];
  int degree_u = int(meta.x);
  int degree_v = int(meta.y);
  int cp_off = int(meta.z);
  float su = dom.y - dom.x;
  float sv = dom.w - dom.z;
  if (!(su > 0.0f) || !(sv > 0.0f) || degree_u < 1 || degree_v < 1 || degree_u > BEZIER_MAX_DEGREE ||
      degree_v > BEZIER_MAX_DEGREE)
  {
    return false;
  }
  float lu = clamp((u - dom.x) / su, 0.0f, 1.0f);
  float lv = clamp((v - dom.z) / sv, 0.0f, 1.0f);
  int nu_cp = degree_u + 1;
  int nv_cp = degree_v + 1;
  int base = bez_cp_base() + cp_off;

  float4 along_p[BEZIER_MAX_DEGREE + 1];
  float4 along_du[BEZIER_MAX_DEGREE + 1];
  float4 along_duu[BEZIER_MAX_DEGREE + 1];
  for (int b = 0; b <= BEZIER_MAX_DEGREE; b++) {
    if (b >= nv_cp) {
      break;
    }
    float4 row[BEZIER_MAX_DEGREE + 1];
    for (int a = 0; a <= BEZIER_MAX_DEGREE; a++) {
      if (a >= nu_cp) {
        break;
      }
      row[a] = analysis_buf[base + b * nu_cp + a];
    }
    float4 p, d1, d2;
    bez_deriv(degree_u, lu, row, p, d1, d2);
    along_p[b] = p;
    along_du[b] = d1;
    along_duu[b] = d2;
  }
  float4 H, Hv, Hvv, Hu, Huv, sink, Huu, sink1, sink2;
  bez_deriv(degree_v, lv, along_p, H, Hv, Hvv);
  bez_deriv(degree_v, lv, along_du, Hu, Huv, sink);
  bez_deriv(degree_v, lv, along_duu, Huu, sink1, sink2);
  float inv_u = 1.0f / su;
  float inv_v = 1.0f / sv;
  Hu *= inv_u;
  Huu *= inv_u * inv_u;
  Hv *= inv_v;
  Hvv *= inv_v * inv_v;
  Huv *= inv_u * inv_v;
  if (!(abs(H.w) > 1.0e-8f)) {
    return false;
  }
  float inv = 1.0f / H.w;
  float3 C = H.xyz * inv;
  float3 Cu = (Hu.xyz - C * Hu.w) * inv;
  float3 Cv = (Hv.xyz - C * Hv.w) * inv;
  float3 Cuu = (Huu.xyz - Cu * (2.0f * Hu.w) - C * Huu.w) * inv;
  float3 Cuv = (Huv.xyz - Cu * Hv.w - Cv * Hu.w - C * Huv.w) * inv;
  float3 Cvv = (Hvv.xyz - Cv * (2.0f * Hv.w) - C * Hvv.w) * inv;
  float3 nraw = cross(Cu, Cv);
  float nlen = length(nraw);
  if (!(nlen > 1.0e-10f)) {
    return false;
  }
  s.p = C;
  s.du = Cu;
  s.dv = Cv;
  s.duu = Cuu;
  s.duv = Cuv;
  s.dvv = Cvv;
  s.n = nraw / nlen;
  return true;
}

bool bez_project(int surf, float u, float v, float3 ro, float3 rd, float diag, out BezierSample s)
{
  if (surf < 0 || surf >= bez_surf_count()) {
    return false;
  }
  float4 domain = analysis_buf[2 + 2 * surf];
  float4 info = analysis_buf[1 + 2 * surf];
  int flags = int(info.w);
  float lim_u = 0.25f * max(domain.y - domain.x, 1.0e-4f);
  float lim_v = 0.25f * max(domain.w - domain.z, 1.0e-4f);
  bool any = false;
  for (int iter = 0; iter < 5; iter++) {
    u = bez_wrap(u, domain.x, domain.y, (flags & 1) != 0);
    v = bez_wrap(v, domain.z, domain.w, (flags & 2) != 0);
    int patch_id = bez_find_patch(surf, u, v);
    if (patch_id < 0 || !bez_eval_patch(patch_id, u, v, s)) {
      return false;
    }
    any = true;
    float3 r = s.p - ro;
    float t = dot(r, rd);
    float3 perp = r - rd * t;
    float3 Ju = s.du - rd * dot(s.du, rd);
    float3 Jv = s.dv - rd * dot(s.dv, rd);
    float A = dot(Ju, Ju);
    float B = dot(Ju, Jv);
    float C = dot(Jv, Jv);
    float det = A * C - B * B;
    if (abs(det) < 1.0e-18f) {
      break;
    }
    float ru = -dot(Ju, perp);
    float rv = -dot(Jv, perp);
    float du = clamp((C * ru - B * rv) / det, -lim_u, lim_u);
    float dv = clamp((A * rv - B * ru) / det, -lim_v, lim_v);
    u += du;
    v += dv;
    if (length(perp) <= max(diag, 1.0e-4f) * 1.0e-5f && abs(du) < lim_u * 1.0e-3f &&
        abs(dv) < lim_v * 1.0e-3f)
    {
      break;
    }
  }
  if (!any) {
    return false;
  }
  u = bez_wrap(u, domain.x, domain.y, (flags & 1) != 0);
  v = bez_wrap(v, domain.z, domain.w, (flags & 2) != 0);
  int patch_id = bez_find_patch(surf, u, v);
  if (patch_id < 0 || !bez_eval_patch(patch_id, u, v, s)) {
    return false;
  }
  float3 r = s.p - ro;
  float miss = length(r - rd * dot(r, rd));
  return miss <= max(diag, 1.0e-4f) * 2.0e-4f;
}
