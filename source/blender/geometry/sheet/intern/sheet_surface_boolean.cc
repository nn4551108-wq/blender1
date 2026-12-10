/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "BKE_curve.hh"
#include "BKE_nurbs_fit.hh"
#include "BLI_listbase.hh"
#include "BLI_math_base.hh"
#include "BLI_math_base_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "DNA_curve_types.h"
#include "GEO_sheet_surface_trim.hh"
#include "MEM_guardedalloc.h"
#include <algorithm>
#include <cmath>
#include <cstring>

#include "BLI_array.hh"
#include "BLI_math_matrix_c.hh"
#include "DNA_object_types.h"
#include "GEO_sheet.hh"
#include "GEO_sheet_surface_boolean.hh"
namespace blender::surface_boolean {
void boolean_clear_trims(Nurb *nu)
{
  while (NurbTrim *nt = static_cast<NurbTrim *>(BLI_pophead(&nu->trims))) {
    BKE_nurbTrim_free(nt);
  }
}

float uv_polygon_area(const float *xy, int n)
{
  if (xy == nullptr || n < 3) {
    return 0.0f;
  }
  double acc = 0.0;
  for (int i = 0; i < n; i++) {
    const int j = (i + 1) % n;
    acc += double(xy[i * 2 + 0]) * double(xy[j * 2 + 1]) -
           double(xy[j * 2 + 0]) * double(xy[i * 2 + 1]);
  }
  return fabsf(float(acc * 0.5));
}

bool boolean_uv_loop(
    Nurb *nu, const Vector<float> &uv, bool closed, float **r_xy, int *r_count, const char **r_err)
{
  const int count = int(uv.size() / 2);
  if (count < 2) {
    *r_err = "The intersection curve is too short";
    return false;
  }
  if (closed) {
    if (count < 3) {
      *r_err = "The intersection loop needs at least three points";
      return false;
    }
    *r_count = count;
    *r_xy = MEM_malloc_arrayN<float>(size_t(count) * 2, __func__);
    for (int i = 0; i < count * 2; i++) {
      (*r_xy)[i] = uv[i];
    }
    return true;
  }
  const float test[2] = {uv[size_t(count / 2) * 2 + 0], uv[size_t(count / 2) * 2 + 1]};
  return surface_trim::kept_loop(nu, uv.data(), count, test, false, true, r_xy, r_count, r_err);
}

/**
 * Control rows to rotate in the cyclic direction `dir` (0 = U, 1 = V) of `nu` so
 * that its seam falls in the widest gap of a closed UV loop. Zero when the loop
 * does not cross the seam, the direction is not cyclic, or its knots do not
 * repeat after a shift.
 */
int seam_shift(const Nurb *nu, const Vector<float> &uv, const int dir)
{
  const bool cyclic = ((dir == 0 ? nu->flagu : nu->flagv) & CU_NURB_CYCLIC) != 0;
  const int n = (dir == 0) ? nu->pntsu : nu->pntsv;
  const short flag = (dir == 0) ? nu->flagu : nu->flagv;
  const int order = (dir == 0) ? nu->orderu : nu->orderv;
  const int count = int(uv.size() / 2);
  if (!cyclic || n < 2 || count < 3 || (flag & CU_NURB_CUSTOM) != 0) {
    return 0;
  }
  bool crosses = false;
  Vector<float> t(count);
  for (int i = 0; i < count; i++) {
    t[i] = uv[i * 2 + dir];
    const float next = uv[((i + 1) % count) * 2 + dir];
    crosses |= fabsf(next - t[i]) > 0.5f;
  }
  if (!crosses) {
    return 0;
  }
  std::sort(t.begin(), t.end());
  float gap = 1.0f - t.last() + t.first();
  float mid = t.last() + 0.5f * gap;
  for (int i = 0; i + 1 < count; i++) {
    if (t[i + 1] - t[i] > gap) {
      gap = t[i + 1] - t[i];
      mid = 0.5f * (t[i] + t[i + 1]);
    }
  }
  /* Bezier knots repeat every span of `order - 1` rows, uniform knots every row. */
  const int step = (flag & CU_NURB_BEZIER) ? std::max(order - 1, 1) : 1;
  if (gap < 2.0f * float(step) / float(n)) {
    return 0;
  }
  mid -= floorf(mid);
  int k = int(lroundf(mid * float(n) / float(step))) * step;
  k = ((k % n) + n) % n;
  return k;
}

/** Shift the loop parameters to match #rotate_cyclic_rows by `k` of `n` rows. */
void shift_uv(Vector<float> &uv, const int dir, const int k, const int n)
{
  if (k == 0) {
    return;
  }
  for (int i = dir; i < uv.size(); i += 2) {
    float t = uv[i] - float(k) / float(n);
    t -= floorf(t);
    uv[i] = t;
  }
}

/** Start the cyclic direction at row `k`. The surface stays the same; its parameter moves by k /
 * n. */
void rotate_cyclic_rows(Nurb *nu, const int dir, const int k)
{
  if (k == 0) {
    return;
  }
  const int nu_u = nu->pntsu;
  const int nu_v = nu->pntsv;
  Array<BPoint> old(Span<BPoint>(nu->bp, nu_u * nu_v));
  for (int j = 0; j < nu_v; j++) {
    for (int i = 0; i < nu_u; i++) {
      const int si = (dir == 0) ? (i + k) % nu_u : i;
      const int sj = (dir == 1) ? (j + k) % nu_v : j;
      nu->bp[j * nu_u + i] = old[sj * nu_u + si];
    }
  }
}
/** The same two fits as Curve On Surface followed by trim commit, on a fresh carrier. */
bool attach_trim(Nurb *nu, const float *xy, const int count, const int type)
{
  using namespace surface_trim;
  Vector<float3> points;
  for (int i = 0; i < count; i++) {
    const float3 point(xy[i * 2], xy[i * 2 + 1], 0);
    if (points.is_empty() || len_v2v2(points.last(), point) >= 1.0e-5f) {
      points.append(point);
    }
    else if (i == count - 1 && points.size() > 1) {
      points.last() = point;
    }
  }
  if (points.size() > 3 && len_v2v2(points.first(), points.last()) < 1.0e-5f) {
    points.remove_last();
  }
  Nurb *curve = fit_uv_curve(points, true);
  Vector<float3> sampled;
  if (curve) {
    uv_curve_samples(curve, sampled);
    BKE_nurb_free(curve);
  }
  Vector<float> use;
  if (sampled.size() >= 3) {
    for (const float3 &point : sampled) {
      use.append(point.x);
      use.append(point.y);
    }
  }
  else {
    use.extend(Span<float>(xy, count * 2));
  }
  Vector<UV2> loop = uv_from_xy(use.data(), use.size() / 2);
  uv_orient_ccw(loop);
  Nurb *trim = uv_loop_nurb(loop, nu->resolu);
  if (!trim) {
    return false;
  }
  NurbTrim *nt = MEM_callocN<NurbTrim>(__func__);
  nt->type = short(type);
  nt->parent_nurb = nu;
  BLI_addtail(&nt->nurb_list, trim);
  BLI_addtail(&nu->trims, nt);
  return true;
}

bool build(Object *a,
           Nurb *nu_a,
           Object *b,
           Nurb *nu_b,
           const int operation,
           Vector<Nurb *> &parts,
           const char **r_error)
{
  EdSSIResult ssi = {nullptr, 0, false};
  if (!ed_surf_ssi_trace(a, nu_a, b, nu_b, &ssi, r_error)) {
    return false;
  }
  Vector<float> uv_a, uv_b;
  for (int i = 0; i < ssi.count; i++) {
    uv_a.extend(Span<float>(ssi.points[i].uv_a, 2));
    uv_b.extend(Span<float>(ssi.points[i].uv_b, 2));
  }
  const bool closed = ssi.closed;
  ed_ssi_result_free(&ssi);
  int seams[2][2] = {};
  if (closed) {
    for (int dir = 0; dir < 2; dir++) {
      seams[0][dir] = seam_shift(nu_a, uv_a, dir);
      shift_uv(uv_a, dir, seams[0][dir], dir == 0 ? nu_a->pntsu : nu_a->pntsv);
      seams[1][dir] = seam_shift(nu_b, uv_b, dir);
      shift_uv(uv_b, dir, seams[1][dir], dir == 0 ? nu_b->pntsu : nu_b->pntsv);
    }
  }
  float *loops[2] = {};
  int sizes[2] = {};
  const bool both = operation == CU_TRIM_EXTERIOR;
  const bool ok = boolean_uv_loop(nu_a, uv_a, closed, &loops[0], &sizes[0], r_error) &&
                  (!both || boolean_uv_loop(nu_b, uv_b, closed, &loops[1], &sizes[1], r_error));
  bool attached = ok;
  if (ok) {
    for (int side = 0; side < (both ? 2 : 1); side++) {
      if (!loops[side] || (closed && uv_polygon_area(loops[side], sizes[side]) < 1.0e-3f)) {
        continue;
      }
      Nurb *copy = BKE_nurb_duplicate(side == 0 ? nu_a : nu_b);
      rotate_cyclic_rows(copy, 0, seams[side][0]);
      rotate_cyclic_rows(copy, 1, seams[side][1]);
      boolean_clear_trims(copy);
      const float (*matrix)[4] = (side == 0 ? a : b)->object_to_world().ptr();
      for (int i = 0; i < copy->pntsu * copy->pntsv; i++) {
        mul_m4_v3(matrix, copy->bp[i].vec);
      }
      if (!attach_trim(copy, loops[side], sizes[side], side == 0 ? operation : CU_TRIM_EXTERIOR)) {
        BKE_nurb_free(copy);
        *r_error = "Could not build the Boolean trim";
        attached = false;
        break;
      }
      parts.append(copy);
    }
  }
  for (float *loop : loops) {
    if (loop)
      MEM_freeN(loop);
  }
  if (!attached || parts.is_empty()) {
    for (Nurb *part : parts)
      BKE_nurb_free(part);
    parts.clear();
    if (ok && attached)
      *r_error = "The intersection does not bound a region of either surface";
    return false;
  }
  return true;
}

}  // namespace blender::surface_boolean
