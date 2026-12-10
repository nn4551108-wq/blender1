/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_curve.hh"
#include "BKE_nurbs_deriv.hh"
#include "BKE_nurbs_fit.hh"
#include "BLI_array.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "GEO_sheet_surface_flange.hh"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace blender::surface_flange {
/** The station at \a t (0..1) along side \a side of \a nu, in world space. */
bool edge_frame(const Object *ob, const Nurb *nu, const int side, const float t, EdgeFrame &r)
{
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  const bool cross_u = side == FL_SIDE_U0 || side == FL_SIDE_U1;
  const double tt = std::clamp(double(t), 0.0, 1.0);
  const double u = cross_u ? double(side == FL_SIDE_U0 ? umin : umax) :
                             umin + tt * double(umax - umin);
  const double v = cross_u ? vmin + tt * double(vmax - vmin) :
                             double(side == FL_SIDE_V0 ? vmin : vmax);
  bke::nurbs_deriv::Deriv3<double> d;
  if (!bke::nurbs_deriv::eval_surface<double>(nu, u, v, d)) {
    return false;
  }
  const double4x4 m(ob->object_to_world());
  const double3x3 lin(m);
  const double3 du = lin * d.du, dv = lin * d.dv;
  const double3 along = cross_u ? dv : du;
  double3 out = cross_u ? du : dv;
  if (side == FL_SIDE_U0 || side == FL_SIDE_V0) {
    out = -out;
  }
  const double3 n = math::cross(du, dv);
  if (!(math::length(along) > 0.0) || !(math::length(n) > 0.0)) {
    return false;
  }
  const double3 e = math::normalize(along);
  out -= e * math::dot(out, e);
  if (!(math::length(out) > 0.0)) {
    return false;
  }
  r.p = float3(math::transform_point(m, d.point));
  r.e = float3(e);
  r.out = float3(math::normalize(out));
  r.n = float3(math::normalize(n));
  return true;
}

/** Normalized Greville abscissae of the along direction of \a side. */
static Vector<float> along_greville(const Nurb *nu, const int side)
{
  const bool cross_u = side == FL_SIDE_U0 || side == FL_SIDE_U1;
  const int n = cross_u ? nu->pntsv : nu->pntsu;
  const int order = cross_u ? nu->orderv : nu->orderu;
  const float *k = cross_u ? nu->knotsv : nu->knotsu;
  const int p = std::max(order - 1, 1);
  const float a0 = k[p], a1 = k[n];
  Vector<float> t(n);
  for (int j = 0; j < n; j++) {
    float g = 0.0f;
    for (int i = 1; i <= p; i++) {
      g += k[j + i];
    }
    g /= float(p);
    t[j] = (a1 > a0) ? std::clamp((g - a0) / (a1 - a0), 0.0f, 1.0f) : 0.0f;
  }
  return t;
}

/**
 * A ruled surface along side \a side of \a src: U along the edge with the edge's knots and order,
 * V across through \a rows rows of order 2 (C0 at each interior row). Row r at station j is
 * \a row_point(r, frame_j); the other rows are interpolated at the Greville points. Row 0 of a
 * non-rational edge is the edge's own control row, so the flange meets it exactly.
 */
template<typename Fn>
static Nurb *build_sampled_ruled(const Object *ob,
                                 Nurb *src,
                                 const TrimChain &chain,
                                 const int rows,
                                 Fn row_point,
                                 const char **r_err)
{
  if (!chain.valid) {
    *r_err = "The selected logical boundary has no valid pcurve";
    return nullptr;
  }
  const int count = std::clamp(int(chain.pts.size()) * 2 + 1, 65, 257);
  Nurb *grid = ed_nurb_new_surface(
      count, rows, 2, 2, chain.closed ? CU_NURB_CYCLIC : CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (!grid) {
    *r_err = "Could not allocate the sampled logical boundary surface";
    return nullptr;
  }
  Array<float> parameters(count);
  Vector<float3> points;
  for (int j = 0; j < count; j++) {
    const float t = float(j) / float(chain.closed ? count : count - 1);
    parameters[j] = t;
    EdgeSample sample, before, after;
    const float h = 0.25f / float(count);
    const float t0 = chain.closed && t < h ? t - h + 1.0f : std::max(0.0f, t - h);
    const float t1 = chain.closed && t + h >= 1.0f ? t + h - 1.0f : std::min(1.0f, t + h);
    Object *object = const_cast<Object *>(ob);
    if (!sample_visible(object, src, SIDE_TRIM, &chain, t, false, sample) ||
        !sample_visible(object, src, SIDE_TRIM, &chain, t0, false, before) ||
        !sample_visible(object, src, SIDE_TRIM, &chain, t1, false, after))
    {
      BKE_nurb_free(grid);
      *r_err = "Could not evaluate the selected logical boundary";
      return nullptr;
    }
    Jet jet;
    float u0, u1, v0, v1;
    BKE_nurbs_domain(src, &u0, &u1, &v0, &v1);
    if (!eval_jet(
            object, src, u0 + sample.uv[0] * (u1 - u0), v0 + sample.uv[1] * (v1 - v0), false, jet))
    {
      BKE_nurb_free(grid);
      *r_err = "Could not evaluate the logical boundary frame";
      return nullptr;
    }
    float3 along = float3(after.p) - float3(before.p);
    float3 normal = math::cross(float3(jet.du), float3(jet.dv));
    if (math::length_squared(along) < 1.0e-20f || math::length_squared(normal) < 1.0e-20f) {
      BKE_nurb_free(grid);
      *r_err = "The logical boundary has a degenerate tangent or surface normal";
      return nullptr;
    }
    along = math::normalize(along);
    float3 out(sample.d1);
    out -= along * math::dot(out, along);
    if (math::length_squared(out) < 1.0e-20f) {
      BKE_nurb_free(grid);
      *r_err = "The logical boundary has a degenerate outward direction";
      return nullptr;
    }
    const EdgeFrame frame{float3(sample.p), along, math::normalize(out), math::normalize(normal)};
    for (int r = 0; r < rows; r++) {
      const float3 p = row_point(r, frame);
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        BKE_nurb_free(grid);
        *r_err = "The logical boundary construction produced a non-finite point";
        return nullptr;
      }
      copy_v3_v3(grid->bp[r * count + j].vec, p);
      grid->bp[r * count + j].vec[3] = 1.0f;
      points.append(p);
    }
  }
  bke::nurbs_fit::FitStats stats;
  Nurb *fit = bke::nurbs_fit::fit_rows_u(*grid,
                                         parameters,
                                         bke::nurbs_fit::default_order,
                                         bke::nurbs_fit::tolerance_from_points(points),
                                         bke::nurbs_fit::max_fit_rows,
                                         &stats);
  if (fit) {
    BKE_nurb_free(grid);
    fit->resolu = short(bke::nurbs_fit::display_resolution(stats));
    return fit;
  }
  return grid;
}

template<typename Fn>
static Nurb *build_ruled(const Object *ob,
                         Nurb *src,
                         const int side,
                         const int rows,
                         Fn row_point,
                         const char **r_err,
                         const TrimChain *boundary)
{
  if (boundary) {
    return build_sampled_ruled(ob, src, *boundary, rows, row_point, r_err);
  }
  const bool cross_u = side == FL_SIDE_U0 || side == FL_SIDE_U1;
  if (((cross_u ? src->flagv : src->flagu) & CU_NURB_CYCLIC) != 0) {
    *r_err = "The edge is closed (a cyclic direction): flange an open edge";
    return nullptr;
  }
  const int na = cross_u ? src->pntsv : src->pntsu;
  const short order = cross_u ? src->orderv : src->orderu;
  const short flag = cross_u ? src->flagv : src->flagu;
  Nurb *nu = ed_nurb_new_surface(na, rows, order, 2, flag, CU_NURB_ENDPOINT);
  if (nu == nullptr) {
    *r_err = "Could not allocate the ruled surface";
    return nullptr;
  }
  /* The along knots exactly as the edge has them, custom ones too. */
  const float *src_k = cross_u ? src->knotsv : src->knotsu;
  const int kn = cross_u ? KNOTSV(src) : KNOTSU(src);
  if (kn == KNOTSU(nu)) {
    memcpy(nu->knotsu, src_k, sizeof(float) * size_t(kn));
  }
  const Vector<float> t = along_greville(src, side);
  Vector<EdgeFrame> frames(na);
  for (int j = 0; j < na; j++) {
    if (!edge_frame(ob, src, side, t[j], frames[j])) {
      BKE_nurb_free(nu);
      *r_err = "Could not evaluate the edge";
      return nullptr;
    }
  }
  /* Row 0 of a non-rational edge is the edge's own control row, moved to world space: exact. */
  bool rational = false;
  for (int i = 1; i < src->pntsu * src->pntsv; i++) {
    rational |= std::fabs(src->bp[i].vec[3] - src->bp[0].vec[3]) > 1.0e-6f;
  }
  const float4x4 &to_world = ob->object_to_world();
  Vector<float> pos(int64_t(na) * 3), row(int64_t(na) * 3);
  for (int r = 0; r < rows; r++) {
    if (r == 0 && !rational) {
      for (int j = 0; j < na; j++) {
        BPoint &bp = nu->bp[j];
        const int index = side == FL_SIDE_U0 ? j * src->pntsu :
                          side == FL_SIDE_U1 ? (j + 1) * src->pntsu - 1 :
                          side == FL_SIDE_V0 ? j :
                                               (src->pntsv - 1) * src->pntsu + j;
        const float3 co = math::transform_point(to_world, float3(src->bp[index].vec));
        copy_v3_v3(bp.vec, co);
        bp.vec[3] = 1.0f;
      }
      continue;
    }
    /* On an exact edge row only the offset from the edge is fitted, and added to that row: the
     * fit's float error then scales with the flange, not with where the part is. */
    for (int j = 0; j < na; j++) {
      const float3 q = row_point(r, frames[j]);
      copy_v3_v3(&pos[int64_t(j) * 3], rational ? q : q - frames[j].p);
    }
    const char *err = nullptr;
    if (!ED_patch_fit_cross_rows(
            nu, false, false, 0, pos.data(), nullptr, nullptr, na, row.data(), &err))
    {
      BKE_nurb_free(nu);
      *r_err = err ? err : "Could not fit a row of the ruled surface";
      return nullptr;
    }
    for (int j = 0; j < na; j++) {
      BPoint &bp = nu->bp[r * na + j];
      copy_v3_v3(bp.vec, &row[int64_t(j) * 3]);
      if (!rational) {
        add_v3_v3(bp.vec, nu->bp[j].vec);
      }
      bp.vec[3] = 1.0f;
    }
  }
  return nu;
}

/** The unit direction a flange leaves station \a f in. */
static float3 flange_dir(const EdgeFrame &f, const int mode, const float angle, const float3 &vec)
{
  float3 base = f.out, side = f.n;
  if (mode == FL_DIR_REVERSE) {
    side = -f.n;
  }
  else if (mode == FL_DIR_VECTOR) {
    float3 w = vec - f.e * math::dot(vec, f.e);
    if (math::length(w) > 1.0e-8f) {
      base = math::normalize(w);
      /* Turning toward the surface's normal side of the base direction. */
      side = math::cross(f.e, base);
      if (math::dot(side, f.n) < 0.0f) {
        side = -side;
      }
    }
  }
  return math::normalize(base * std::cos(angle) + side * std::sin(angle));
}

Nurb *build_flange(const Object *ob,
                   Nurb *src,
                   int side,
                   float length,
                   float angle,
                   int mode,
                   const float3 &vec,
                   const char **r_error,
                   const TrimChain *boundary)
{
  Nurb *nu = build_ruled(
      ob,
      src,
      side,
      2,
      [&](const int r, const EdgeFrame &f) {
        return r == 0 ? f.p : f.p + flange_dir(f, mode, angle, vec) * length;
      },
      r_error,
      boundary);
  return nu;
}

Nurb *build_hem(const Object *ob,
                Nurb *src,
                int side,
                float length,
                float angle,
                float thickness,
                float back,
                int mode,
                int segments,
                bool flip,
                const float3 &vec,
                const char **r_error,
                const TrimChain *boundary)
{
  if (back <= 0.0f) {
    back = std::max(length - thickness, 0.0f);
  }
  const int rows = (segments >= 3) ? 4 : 3;
  Nurb *nu = build_ruled(
      ob,
      src,
      side,
      rows,
      [&](const int r, const EdgeFrame &f) {
        const float3 d = flange_dir(f, mode, angle, vec);
        /* The fold goes to the far side of the flange from its bend: under the panel for a flat
         * hem, flip for the other side. */
        float3 m = math::cross(d, f.e);
        if (math::dot(m, f.n) > 0.0f ||
            (std::fabs(math::dot(m, f.n)) < 1.0e-6f && math::dot(m, f.out) > 0.0f))
        {
          m = -m;
        }
        if (flip) {
          m = -m;
        }
        const float3 tip = f.p + d * length;
        const float3 nose = tip + m * thickness;
        switch (r) {
          case 0:
            return f.p;
          case 1:
            return tip;
          case 2:
            return rows == 4 ? nose : nose - d * back;
          default:
            return nose - d * back;
        }
      },
      r_error,
      boundary);
  return nu;
}

}  // namespace blender::surface_flange
