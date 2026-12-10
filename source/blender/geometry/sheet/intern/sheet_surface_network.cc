/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_curve.hh"
#include "BLI_listbase.hh"
#include "BLI_math_base_c.hh"
#include "BLI_math_rotation_c.hh"
#include "BLI_math_vector_c.hh"
#include "GEO_sheet_surface_network.hh"
#include "MEM_guardedalloc.h"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace blender::surface_network {
static void set_cv(BPoint *bp, const float co[3], float weight)
{
  copy_v3_v3(bp->vec, co);
  bp->vec[3] = weight;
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
static int knot_basis(
    const float *knots, const int order, const int count, const float u, float *N, float *dN)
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
  const float u = nu->knotsu[pu] +
                   (nu->knotsu[nu->pntsu] - nu->knotsu[pu]) * clamp_f(su, 0.0f, 1.0f);
  const float v = nu->knotsv[pv] +
                   (nu->knotsv[nu->pntsv] - nu->knotsv[pv]) * clamp_f(sv, 0.0f, 1.0f);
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
          const float sample = knots[k + 1] +
                               (knots[k + 2] - knots[k + 1]) * (float(j) / float(steps));
          samples.append((sample - u0) / (u1 - u0));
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

static short fitted_resolution(const bke::nurbs_fit::FitStats &stats, const short fallback)
{
  return stats.order > 2 ? short(bke::nurbs_fit::display_resolution(stats)) : fallback;
}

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

static void circle_cvs(const float center[3],
                       const float x_axis[3],
                       const float y_axis[3],
                       float radius,
                       BPoint *points)
{
  for (int i = 0; i < 8; i++) {
    float co[3];
    copy_v3_v3(co, center);
    madd_v3_v3fl(co, x_axis, k_circle[i][0] * radius);
    madd_v3_v3fl(co, y_axis, k_circle[i][1] * radius);
    set_cv(&points[i], co, (i & 1) ? (0.5f * float(M_SQRT2)) : 1.0f);
    points[i].f1 = SELECT;
    points[i].radius = 1.0f;
    points[i].weight = 1.0f;
  }
}

/** Rotate the frame `side, normal` by the rotation that takes `from` to `to`. */
static void frame_turn(const float from[3], const float to[3], float side[3], float normal[3])
{
  float axis[3];
  cross_v3_v3v3(axis, from, to);
  const float sine = len_v3(axis);
  if (sine <= 1.0e-6f) {
    return;
  }
  mul_v3_fl(axis, 1.0f / sine);
  const float angle = atan2f(sine, clamp_f(dot_v3v3(from, to), -1.0f, 1.0f));
  float rotated_n[3], rotated_s[3];
  rotate_v3_v3v3fl(rotated_n, normal, axis, angle);
  rotate_v3_v3v3fl(rotated_s, side, axis, angle);
  copy_v3_v3(normal, rotated_n);
  copy_v3_v3(side, rotated_s);
}

Nurb *build_pipe(const Nurb *rail, const float radius, const char **r_err)
{
  const bool polyline = is_polyline(rail);
  /* Stations along the rail. A polyline rail keeps its corners: one station per control point
   * and order 2 along it. A smooth rail gets dense exact stations that are fitted as one cubic
   * along it. The circle sections are exact either way. */
  Vector<float3> points, tangents;
  Vector<float> params;
  if (polyline) {
    if (rail->bp == nullptr) {
      *r_err = "Could not sample the rail";
      return nullptr;
    }
    const int total = rail->pntsu + (is_cyclic(rail) ? 1 : 0);
    for (int i = 0; i < total; i++) {
      const float3 co(rail->bp[i % rail->pntsu].vec);
      if (points.is_empty() || len_v3v3(points.last(), co) > 1.0e-8f) {
        points.append(co);
      }
    }
    /* The outgoing segment, and the incoming one at the end. */
    for (int i = 0; i < points.size(); i++) {
      const int segment = (i + 1 < points.size()) ? i : i - 1;
      tangents.append(segment >= 0 ? points[segment + 1] - points[segment] :
                                     float3(1.0f, 0.0f, 0.0f));
    }
  }
  else if (!dense_curve(rail, dense_curve_count(rail), true, points, params, &tangents)) {
    *r_err = "Could not sample the rail";
    return nullptr;
  }
  const int count = int(points.size());
  if (count < 2) {
    *r_err = "The rail is too short";
    return nullptr;
  }
  Nurb *nu = ed_nurb_new_surface(
      8, count, 3, 2, short(CU_NURB_CYCLIC | CU_NURB_BEZIER), CU_NURB_ENDPOINT);
  if (nu == nullptr) {
    *r_err = "Could not allocate the pipe";
    return nullptr;
  }
  for (float3 &tangent : tangents) {
    if (normalize_v3(tangent) < 1.0e-8f) {
      tangent = float3(1.0f, 0.0f, 0.0f);
    }
  }
  float normal[3] = {0.0f, 0.0f, 1.0f};
  float tangent[3];
  copy_v3_v3(tangent, tangents[0]);
  if (fabsf(dot_v3v3(normal, tangent)) > 0.9f) {
    normal[0] = 1.0f;
    normal[2] = 0.0f;
  }
  float side[3];
  cross_v3_v3v3(side, tangent, normal);
  normalize_v3(side);
  cross_v3_v3v3(normal, side, tangent);
  normalize_v3(normal);
  for (int i = 0; i < count; i++) {
    if (!polyline) {
      /* Rotation-minimizing frame: turn by the change of the exact tangent. */
      frame_turn(tangent, tangents[i], side, normal);
      copy_v3_v3(tangent, tangents[i]);
      circle_cvs(points[i], side, normal, radius, &nu->bp[i * 8]);
      continue;
    }
    if (i == 0 || i == count - 1) {
      circle_cvs(points[i], side, normal, radius, &nu->bp[i * 8]);
      continue;
    }
    /* Polyline corner: the section is the incoming circle projected along the incoming segment
     * onto the bisector plane, an exact ellipse that the outgoing circle projects onto too. */
    float miter[3], side_m[3], normal_m[3];
    add_v3_v3v3(miter, tangent, tangents[i]);
    const float along = normalize_v3(miter) > 1.0e-6f ? dot_v3v3(tangent, miter) : 0.0f;
    copy_v3_v3(side_m, side);
    copy_v3_v3(normal_m, normal);
    if (along > 1.0e-3f) {
      madd_v3_v3fl(side_m, tangent, -dot_v3v3(side, miter) / along);
      madd_v3_v3fl(normal_m, tangent, -dot_v3v3(normal, miter) / along);
    }
    circle_cvs(points[i], side_m, normal_m, radius, &nu->bp[i * 8]);
    frame_turn(tangent, tangents[i], side, normal);
    copy_v3_v3(tangent, tangents[i]);
  }
  bke::nurbs_fit::FitStats stats;
  if (!polyline) {
    Vector<float3> cvs;
    for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
      cvs.append(float3(nu->bp[i].vec));
    }
    Nurb *fit = bke::nurbs_fit::fit_rows_v(*nu,
                                           params,
                                           bke::nurbs_fit::default_order,
                                           bke::nurbs_fit::tolerance_from_points(cvs),
                                           bke::nurbs_fit::max_fit_rows,
                                           &stats);
    if (fit != nullptr) {
      BKE_nurb_free(nu);
      nu = fit;
    }
  }
  Nurb *tail = nu;
  nu->resolv = fitted_resolution(stats, nu->resolv);
  /* The fit keeps the first and the last row exactly, so the caps still share them. */
  for (int cap = 0; cap < 2; cap++) {
    Nurb *disk = ed_nurb_new_surface(
        8, 2, 3, 2, short(CU_NURB_CYCLIC | CU_NURB_BEZIER), CU_NURB_ENDPOINT);
    if (disk == nullptr) {
      continue;
    }
    const int row = cap == 0 ? 0 : nu->pntsv - 1;
    const float3 &center = cap == 0 ? points[0] : points[count - 1];
    for (int i = 0; i < 8; i++) {
      /* The start cap faces back along the rail. Reverse its clamped V direction, keeping
       * the periodic U seam in the same place as the wall. */
      disk->bp[(cap == 0 ? 8 : 0) + i] = nu->bp[row * 8 + i];
      set_cv(&disk->bp[(cap == 0 ? 0 : 8) + i], center, 1.0f);
    }
    tail->next = disk;
    disk->prev = tail;
    tail = disk;
  }
  return nu;
}

static bool resample_curve(const Nurb *nu, int count, Vector<float> &out)
{
  Vector<float> samples;
  if (!sample_curve(nu, 8, samples) || count < 2) {
    return false;
  }
  const int have = sample_count(samples);
  out.clear();
  for (int i = 0; i < count; i++) {
    const float t = float(i) / float(count - 1) * float(have - 1);
    const int i0 = clamp_i(int(floorf(t)), 0, have - 1);
    const int i1 = min_ii(i0 + 1, have - 1);
    float p[3], q[3], mixed[3];
    sample_at(samples, i0, p);
    sample_at(samples, i1, q);
    interp_v3_v3v3(mixed, p, q, t - float(i0));
    out.append(mixed[0]);
    out.append(mixed[1]);
    out.append(mixed[2]);
  }
  return true;
}

/** The Coons patch as an order 4 control net of `points` rows, optionally faired and pinned. */
static Nurb *coons_net(
    Span<Nurb *> curves, int points, bool fair, bool pin_extra, const char **r_err)
{
  if (curves.size() < 4) {
    *r_err = "Select four boundary curves";
    return nullptr;
  }
  const int n = clamp_i(points, 4, 24);
  Vector<float> edge[4];
  for (int i = 0; i < 4; i++) {
    if (!resample_curve(curves[i], n, edge[i])) {
      *r_err = "Could not sample a boundary";
      return nullptr;
    }
  }
  auto at = [](const Vector<float> &samples, int index, float out[3]) {
    copy_v3_v3(out, &samples[size_t(index) * 3]);
  };
  Nurb *nu = ed_nurb_new_surface(
      n, n, min_ii(4, n), min_ii(4, n), CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (nu == nullptr) {
    *r_err = "Could not allocate the surface";
    return nullptr;
  }
  float c00[3], c10[3], c01[3], c11[3];
  at(edge[0], 0, c00);
  at(edge[0], n - 1, c10);
  at(edge[1], 0, c01);
  at(edge[1], n - 1, c11);
  for (int v = 0; v < n; v++) {
    for (int u = 0; u < n; u++) {
      const float fu = float(u) / float(n - 1);
      const float fv = float(v) / float(n - 1);
      float e0[3], e1[3], e2[3], e3[3], point[3];
      at(edge[0], u, e0);
      at(edge[1], u, e1);
      at(edge[2], v, e2);
      at(edge[3], v, e3);
      for (int axis = 0; axis < 3; axis++) {
        const float ruled_u = (1.0f - fv) * e0[axis] + fv * e1[axis];
        const float ruled_v = (1.0f - fu) * e2[axis] + fu * e3[axis];
        const float corners = (1.0f - fu) * (1.0f - fv) * c00[axis] +
                              fu * (1.0f - fv) * c10[axis] + (1.0f - fu) * fv * c01[axis] +
                              fu * fv * c11[axis];
        point[axis] = ruled_u + ruled_v - corners;
      }
      set_cv(&nu->bp[v * n + u], point, 1.0f);
    }
  }
  if (pin_extra) {
    for (int extra = 4; extra < curves.size(); extra++) {
      Vector<float> constraint;
      if (!resample_curve(curves[extra], n, constraint)) {
        continue;
      }
      for (int i = 0; i < n; i++) {
        float target[3];
        at(constraint, i, target);
        int best = n + 1;
        float best_d = 1.0e30f;
        for (int v = 1; v < n - 1; v++) {
          for (int u = 1; u < n - 1; u++) {
            const float distance = len_v3v3(nu->bp[v * n + u].vec, target);
            if (distance < best_d) {
              best_d = distance;
              best = v * n + u;
            }
          }
        }
        if (best < n * n) {
          interp_v3_v3v3(nu->bp[best].vec, nu->bp[best].vec, target, 0.85f);
        }
      }
    }
  }
  if (fair || pin_extra) {
    Vector<float> pin(size_t(n) * size_t(n), 0.0f);
    if (pin_extra) {
      for (int extra = 4; extra < curves.size(); extra++) {
        Vector<float> constraint;
        if (!resample_curve(curves[extra], n, constraint)) {
          continue;
        }
        for (int i = 0; i < n; i++) {
          float target[3];
          at(constraint, i, target);
          int best = 0;
          float best_d = 1.0e30f;
          for (int id = 0; id < n * n; id++) {
            const float distance = len_v3v3(nu->bp[id].vec, target);
            if (distance < best_d) {
              best_d = distance;
              best = id;
            }
          }
          pin[best] = 1.0f;
        }
      }
    }
    for (int iter = 0; iter < 24; iter++) {
      Vector<float> next(size_t(n) * size_t(n) * 3);
      for (int v = 0; v < n; v++) {
        for (int u = 0; u < n; u++) {
          const int id = v * n + u;
          if (u == 0 || v == 0 || u == n - 1 || v == n - 1 || pin[id] > 0.5f) {
            copy_v3_v3(&next[size_t(id) * 3], nu->bp[id].vec);
            continue;
          }
          float acc[3] = {0.0f, 0.0f, 0.0f};
          add_v3_v3(acc, nu->bp[id - 1].vec);
          add_v3_v3(acc, nu->bp[id + 1].vec);
          add_v3_v3(acc, nu->bp[id - n].vec);
          add_v3_v3(acc, nu->bp[id + n].vec);
          mul_v3_fl(acc, 0.25f);
          interp_v3_v3v3(&next[size_t(id) * 3], nu->bp[id].vec, acc, 0.55f);
        }
      }
      for (int id = 0; id < n * n; id++) {
        copy_v3_v3(nu->bp[id].vec, &next[size_t(id) * 3]);
      }
    }
  }
  return nu;
}

/**
 * Coons samples along one direction of the patch: dense for both boundaries. Polyline
 * boundaries get a multiple of their segments, so their corners are samples.
 */
static int coons_count(const Nurb *a, const Nurb *b)
{
  const int count = max_ii(bke::nurbs_fit::dense_sample_count(curve_spans(a)),
                           bke::nurbs_fit::dense_sample_count(curve_spans(b)));
  int step = 1;
  for (const Nurb *nu : {a, b}) {
    if (is_polyline(nu)) {
      step = std::lcm(step, max_ii(SEGMENTSU(nu), 1));
    }
  }
  if (step <= 1 || step >= count) {
    return max_ii(count, step + 1);
  }
  return ((count - 1 + step - 1) / step) * step + 1;
}

/**
 * The Coons patch of the four boundaries, evaluated densely and exactly and fitted cubic in both
 * directions, so the patch meets its boundary curves within the fit tolerance. Fairing and
 * constraints still work on the `points` control net: the fitted patch adds the net's change
 * to the exact Coons patch, and that change is zero on the boundary.
 * Falls back to the control net when the fit fails.
 */
Nurb *build_coons(Span<Nurb *> curves,
                  int points,
                  bool fair,
                  bool pin_extra,
                  bke::nurbs_fit::FitStats *r_stats_u,
                  bke::nurbs_fit::FitStats *r_stats_v,
                  const char **r_err)
{
  Nurb *net = coons_net(curves, points, fair, pin_extra, r_err);
  if (net == nullptr) {
    return nullptr;
  }
  Nurb *base = (fair || pin_extra) ? coons_net(curves, points, false, false, r_err) : nullptr;
  if ((fair || pin_extra) && base == nullptr) {
    return net;
  }
  const Nurb *edges[4] = {curves[0], curves[1], curves[2], curves[3]};
  const int nu_count = coons_count(edges[0], edges[1]);
  const int nv_count = coons_count(edges[2], edges[3]);
  Vector<float3> e0(nu_count), e1(nu_count), e2(nv_count), e3(nv_count);
  Vector<float> params_u(nu_count), params_v(nv_count);
  bool ok = true;
  for (int i = 0; i < nu_count; i++) {
    params_u[i] = float(i) / float(nu_count - 1);
    ok &= curve_eval(edges[0], params_u[i], e0[i], nullptr);
    ok &= curve_eval(edges[1], params_u[i], e1[i], nullptr);
  }
  for (int i = 0; i < nv_count; i++) {
    params_v[i] = float(i) / float(nv_count - 1);
    ok &= curve_eval(edges[2], params_v[i], e2[i], nullptr);
    ok &= curve_eval(edges[3], params_v[i], e3[i], nullptr);
  }
  Nurb *samples = ok ? ed_nurb_new_surface(
                           nu_count, nv_count, 2, 2, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT) :
                       nullptr;
  if (samples == nullptr) {
    if (base != nullptr) {
      BKE_nurb_free(base);
    }
    return net;
  }
  const float3 c00 = e0[0];
  const float3 c10 = e0[nu_count - 1];
  const float3 c01 = e1[0];
  const float3 c11 = e1[nu_count - 1];
  Vector<float3> grid;
  for (int v = 0; v < nv_count; v++) {
    for (int u = 0; u < nu_count; u++) {
      const float fu = params_u[u];
      const float fv = params_v[v];
      float3 point = e0[u] * (1.0f - fv) + e1[u] * fv + e2[v] * (1.0f - fu) + e3[v] * fu -
                     (c00 * ((1.0f - fu) * (1.0f - fv)) + c10 * (fu * (1.0f - fv)) +
                      c01 * ((1.0f - fu) * fv) + c11 * (fu * fv));
      if (base != nullptr) {
        float3 faired, plain;
        surface_point(net, fu, fv, faired);
        surface_point(base, fu, fv, plain);
        point += faired - plain;
      }
      set_cv(&samples->bp[v * nu_count + u], point, 1.0f);
      grid.append(point);
    }
  }
  if (base != nullptr) {
    BKE_nurb_free(base);
  }
  Nurb *fit = bke::nurbs_fit::fit_surface(*samples,
                                          params_u,
                                          params_v,
                                          bke::nurbs_fit::default_order,
                                          bke::nurbs_fit::tolerance_from_points(grid),
                                          bke::nurbs_fit::max_fit_rows,
                                          r_stats_u,
                                          r_stats_v);
  BKE_nurb_free(samples);
  if (fit == nullptr) {
    return net;
  }
  BKE_nurb_free(net);
  return fit;
}

}  // namespace blender::surface_network
