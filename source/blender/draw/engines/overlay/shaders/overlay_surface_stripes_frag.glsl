/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "infos/overlay_surface_analysis_infos.hh"

FRAGMENT_SHADER_CREATE_INFO(overlay_surface_stripes_base)
FRAGMENT_SHADER_CREATE_INFO(draw_modelmat)

#include "draw_model_lib.glsl"
#include "draw_view_lib.glsl"
#include "overlay_surface_bezier_lib.glsl"

float aa_band(float coord)
{
  /* Sine stays continuous across the stripe boundary, so fwidth can soften it. */
  float phase = coord * 6.2831853f;
  float aa = max(fwidth(phase), 1e-3f);
  return smoothstep(-aa, aa, sin(phase));
}

float gaussian_of(float3 du, float3 dv, float3 duu, float3 duv, float3 dvv, float3 nrm)
{
  float E = max(dot(du, du), 1e-12f);
  float F = dot(du, dv);
  float G = max(dot(dv, dv), 1e-12f);
  float e = dot(duu, nrm);
  float f = dot(duv, nrm);
  float g = dot(dvv, nrm);
  float det1 = max(E * G - F * F, 1e-12f);
  return (e * g - f * f) / det1;
}

void main()
{
  /* Derivatives have to run in lockstep across the triangle, before any per-pixel branch. */
  float3 dx = dFdx(world_pos);
  float3 dy = dFdy(world_pos);
  float3 geom = cross(dx, dy);

  float3 P = world_pos;
  float3 N = world_nor;
  bool analytic = false;
  BezierSample hit;
  if (surf_id >= 0.0f && bez_surf_count() > 0) {
    float3 ro = drw_point_world_to_object(drw_view_position());
    float3 rd;
    if (drw_view_is_perspective()) {
      rd = object_pos - ro;
    }
    else {
      rd = drw_point_world_to_object(drw_view_position() + drw_view_forward()) - ro;
    }
    float rd_len = length(rd);
    int surf = int(surf_id + 0.5f);
    if (rd_len > 1.0e-8f && bez_project(surf, surf_uv.x, surf_uv.y, ro, rd / rd_len, surf_diag, hit)) {
      analytic = true;
      P = drw_point_object_to_world(hit.p);
      N = drw_normal_object_to_world(hit.n);
      if (dot(N, geom) < 0.0f) {
        N = -N;
      }
    }
  }
  if (!analytic) {
    float nlen = length(N);
    if (nlen < 1e-5f) {
      float glen = length(geom);
      N = (glen > 1e-8f) ? geom / glen : float3(0.0f, 0.0f, 1.0f);
    }
    else {
      N = N / nlen;
    }
  }
  else {
    float nlen = length(N);
    N = (nlen > 1e-8f) ? N / nlen : float3(0.0f, 0.0f, 1.0f);
  }
  if (!gl_FrontFacing) {
    N = -N;
  }
  float3 dnx = dFdx(N);
  float3 dny = dFdy(N);

  float alpha = 0.92f;
  float3 col;
  if (analysis_mode == 0) {
    /* Zebra: bands of the reflected view direction, in view space. */
    float3 V = drw_world_incident_vector(P);
    float3 R = reflect(-V, N);
    float3 view_R = drw_normal_world_to_view(R);
    float band = aa_band(view_R.y * stripe_count);
    col = mix(float3(0.02f), float3(0.95f), band);
  }
  else if (analysis_mode == 2) {
    /* Environment reflection: procedural sky, ground, and a sun in the reflection. */
    float3 V = drw_world_incident_vector(P);
    float3 R = reflect(-V, N);
    float sky = smoothstep(-0.15f, 0.35f, R.z);
    col = mix(float3(0.16f, 0.18f, 0.20f), float3(0.72f, 0.80f, 0.88f), sky);
    float3 sun_dir = (dot(light_dir, light_dir) > 0.0f) ? normalize(light_dir) :
                                                         normalize(float3(0.35f, 0.15f, 0.85f));
    float sun = pow(max(dot(R, sun_dir), 0.0f), 48.0f);
    col += float3(1.0f, 0.95f, 0.85f) * sun;
  }
  else if (analysis_mode == 3) {
    /* Draft against object +Z. Vertical walls are neutral, undercuts go red. */
    float3 pull = normalize(drw_normal_object_to_world(float3(0.0f, 0.0f, 1.0f)));
    float draft = 1.5707963f - acos(clamp(dot(N, pull), -1.0f, 1.0f));
    float deg = draft * 57.29578f;
    float3 neutral = float3(0.95f, 0.85f, 0.2f);
    if (deg < 0.0f) {
      col = mix(neutral, float3(0.85f, 0.15f, 0.12f), clamp(-deg / 3.0f, 0.0f, 1.0f));
    }
    else {
      col = mix(neutral, float3(0.15f, 0.55f, 0.25f), clamp(deg / 5.0f, 0.0f, 1.0f));
    }
  }
  else if (analysis_mode == 4) {
    /* Gaussian curvature. Analytic second derivatives when the ray hit the patch;
     * otherwise the shaded tessellation, which is constant on each triangle. */
    float gauss;
    if (analytic) {
      float3 nrm = hit.n;
      if (dot(drw_normal_object_to_world(nrm), N) < 0.0f) {
        nrm = -nrm;
      }
      gauss = gaussian_of(hit.du, hit.dv, hit.duu, hit.duv, hit.dvv, nrm);
    }
    else {
      float E = max(dot(dx, dx), 1e-12f);
      float F = dot(dx, dy);
      float G = max(dot(dy, dy), 1e-12f);
      float e = -dot(dnx, dx);
      float f = -0.5f * (dot(dnx, dy) + dot(dny, dx));
      float g = -dot(dny, dy);
      float det1 = max(E * G - F * F, 1e-12f);
      gauss = (e * g - f * f) / det1;
    }
    float k = clamp(gauss * 8.0f, -1.0f, 1.0f);
    float3 mid = float3(0.92f, 0.90f, 0.85f);
    float3 neg = float3(0.15f, 0.35f, 0.90f);
    float3 posc = float3(0.90f, 0.22f, 0.15f);
    col = (k < 0.0f) ? mix(mid, neg, -k) : mix(mid, posc, k);
  }
  else {
    /* Isophotes: constant angle between the normal and the light. A light fixed in the world
     * walks its bands across the seams as it is dragged; zero follows the view. */
    float3 up = drw_view().viewinv[1].xyz;
    float3 side = drw_view().viewinv[0].xyz;
    float3 L = (dot(light_dir, light_dir) > 0.0f) ?
                   normalize(light_dir) :
                   normalize(drw_view_forward() + up * 0.35f + side * 0.15f);
    float ndotl = clamp(dot(N, L), 0.0f, 1.0f);
    float phase = ndotl * stripe_count * 6.2831853f;
    float aa = max(fwidth(phase), 1e-3f);
    float line = 1.0f - smoothstep(0.0f, aa + 0.15f, abs(sin(phase)));
    col = float3(1.0f, 0.78f, 0.2f);
    alpha = line * 0.95f;
  }
  frag_color = float4(col * alpha, alpha);
}
