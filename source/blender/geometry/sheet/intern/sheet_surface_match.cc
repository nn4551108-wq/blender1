/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_curve.hh"
#include "BKE_nurbs_deriv.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_nurbs_quality.hh"
#include "BKE_nurbs_seam.hh"
#include "BKE_object.hh"
#include "BLI_array.hh"
#include "BLI_listbase.hh"
#include "BLI_math_base.hh"
#include "BLI_math_base_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "GEO_sheet_surface_match.hh"
#include "MEM_guardedalloc.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

namespace blender::surface_match {
static const char *NOTE_G3 =
    "G3 is best-effort: the third cross-derivative comes from a separate evaluator and is "
    "matched at samples, not identically along the edge";
static const char *NOTE_BLEND_G3_EXACT =
    "G3 rows are exact: the two edges share their control polygon, so the blend's rows hold "
    "both edges' cross derivatives along the whole edge";
static const char *NOTE_G3_EXACT =
    "G3 rows are exact: both edges are single segments, so the four rows hold the target's cross "
    "derivatives along the whole edge, corners included";
static const char *NOTE_CORNER =
    "Corner continuity above G1 is best-effort: the cross derivatives fade out near the "
    "corners and the cubic follows them within the fit tolerance, so curvature is not "
    "identical along the edges";
static const char *NOTE_CORNER_G3 =
    "G3 on the corner patch is best-effort: the third cross derivative comes from a separate "
    "evaluator, fades out near the corners, and the cubic follows it within the fit tolerance";
static const char *NOTE_APPROX =
    "Edge rows were copied onto control points because the Greville fit was singular; the "
    "match is a sample fit";
static const char *NOTE_MATCH_ROWS =
    "The two edges share a control polygon, so the blend keeps those points and knots";
static constexpr int SIDE_AUTO = 4;

static const char *NOTE_TRIM =
    "The matched edge is an exterior trim, so the result is a strip along that trim "
    "rather than a copy of the untrimmed parameter rectangle";

bool exact_rows_surface(const Nurb *nu)
{
  bke::nurbs_quality::KnotReport rep;
  return bke::nurbs_quality::knot_report(nu, rep) && rep.single_segment() && !rep.rational;
}

/**
 * Point and outward cross derivatives 1 to 3 of side \a side at \a t (0..1 along it), from the
 * double evaluator on the edge itself (no inset, no finite differences), in world space when
 * \a ob is given.
 */
bool exact_edge_jet(Object *ob, const Nurb *nu, const int side, const float t, EdgeSample &s)
{
  memset(&s, 0, sizeof(s));
  if (!is_surface(nu) || side > SIDE_V1) {
    return false;
  }
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  const double tt = std::clamp(double(t), 0.0, 1.0);
  const bool cross_u = side == SIDE_U0 || side == SIDE_U1;
  const double u = cross_u ? double(side == SIDE_U0 ? umin : umax) :
                             umin + tt * double(umax - umin);
  const double v = cross_u ? vmin + tt * double(vmax - vmin) :
                             double(side == SIDE_V0 ? vmin : vmax);
  bke::nurbs_deriv::Deriv3<double> d;
  if (!bke::nurbs_deriv::eval_surface<double>(nu, u, v, d)) {
    return false;
  }
  const double4x4 m = ob ? double4x4(ob->object_to_world()) : double4x4::identity();
  const double3x3 lin(m);
  const double sgn = (side == SIDE_U0 || side == SIDE_V0) ? -1.0 : 1.0;
  const double3 p = math::transform_point(m, d.point);
  const double3 d1 = lin * (cross_u ? d.du : d.dv) * sgn;
  const double3 d2 = lin * (cross_u ? d.duu : d.dvv);
  const double3 d3 = lin * (cross_u ? d.duuu : d.dvvv) * sgn;
  for (int c = 0; c < 3; c++) {
    s.p[c] = float(p[c]);
    s.d1[c] = float(d1[c]);
    s.d2[c] = float(d2[c]);
    s.d3[c] = float(d3[c]);
  }
  s.uv[0] = cross_u ? (side == SIDE_U0 ? 0.0f : 1.0f) : float(tt);
  s.uv[1] = cross_u ? float(tt) : (side == SIDE_V0 ? 0.0f : 1.0f);
  s.has_d3 = true;
  return std::isfinite(s.p[0]) && std::isfinite(s.d1[0]) && std::isfinite(s.d3[0]);
}

static float edge_score(Object *oa,
                        const Nurb *na,
                        const int sa,
                        const TrimChain *ca,
                        Object *ob,
                        const Nurb *nb,
                        const int sb,
                        const TrimChain *cb,
                        const bool flip)
{
  float acc = 0.0f;
  for (int i = 0; i < 5; i++) {
    const float t = float(i) / 4.0f;
    const float tb = flip ? (1.0f - t) : t;
    EdgeSample a, b;
    if (!sample_visible(oa, na, sa, ca, t, false, a) ||
        !sample_visible(ob, nb, sb, cb, tb, false, b))
    {
      return 1.0e20f;
    }
    acc += len_v3v3(a.p, b.p);
  }
  return acc / 5.0f;
}

static bool choose_sides(Object *oa,
                         Nurb *na,
                         int side_a,
                         const TrimChain *chain_a,
                         Object *ob,
                         Nurb *nb,
                         int side_b,
                         const TrimChain *chain_b,
                         const bool user_flip,
                         int &out_a,
                         int &out_b,
                         bool &flip,
                         const char **r_err)
{
  if (side_a != SIDE_AUTO && side_a != SIDE_TRIM && !side_is_boundary(na, side_a)) {
    *r_err = "The first edge is cyclic, so it has no boundary";
    return false;
  }
  if (side_b != SIDE_AUTO && side_b != SIDE_TRIM && !side_is_boundary(nb, side_b)) {
    *r_err = "The second edge is cyclic, so it has no boundary";
    return false;
  }
  float best = 1.0e20f;
  bool found = false;
  out_a = (side_a == SIDE_AUTO) ? SIDE_U0 : side_a;
  out_b = (side_b == SIDE_AUTO) ? SIDE_U0 : side_b;
  flip = false;
  /* A trimmed surface's visible boundary is the trim. The parameter-cage edges
   * still exist in the discarded region and must not win by being closer. */
  const bool trim_only_a = side_a == SIDE_AUTO && chain_a != nullptr && chain_a->valid;
  const bool trim_only_b = side_b == SIDE_AUTO && chain_b != nullptr && chain_b->valid;
  for (int sa = 0; sa < 6; sa++) {
    if (sa == SIDE_AUTO) {
      continue;
    }
    if (trim_only_a && sa != SIDE_TRIM) {
      continue;
    }
    if (sa == SIDE_TRIM) {
      if ((side_a != SIDE_AUTO && side_a != SIDE_TRIM) || chain_a == nullptr || !chain_a->valid) {
        continue;
      }
    }
    else if ((side_a != SIDE_AUTO && sa != side_a) || !side_is_boundary(na, sa)) {
      continue;
    }
    for (int sb = 0; sb < 6; sb++) {
      if (sb == SIDE_AUTO) {
        continue;
      }
      if (trim_only_b && sb != SIDE_TRIM) {
        continue;
      }
      if (sb == SIDE_TRIM) {
        if ((side_b != SIDE_AUTO && side_b != SIDE_TRIM) || chain_b == nullptr || !chain_b->valid)
        {
          continue;
        }
      }
      else if ((side_b != SIDE_AUTO && sb != side_b) || !side_is_boundary(nb, sb)) {
        continue;
      }
      if (na == nb && sa == sb) {
        continue;
      }
      for (int rev = 0; rev < 2; rev++) {
        const float score = edge_score(oa, na, sa, chain_a, ob, nb, sb, chain_b, rev != 0);
        if (score < best) {
          best = score;
          out_a = sa;
          out_b = sb;
          flip = rev != 0;
          found = true;
        }
      }
    }
  }
  if (!found) {
    *r_err = "Could not find a pair of boundary edges";
    return false;
  }
  if (user_flip) {
    flip = !flip;
  }
  return true;
}

static BPoint *cv_at(Nurb *nu, const bool cross_u, const int cross, const int along)
{
  if (cross_u) {
    return &nu->bp[along * nu->pntsu + cross];
  }
  return &nu->bp[cross * nu->pntsu + along];
}

static bool write_cross_rows(Nurb *nu,
                             const bool cross_u,
                             const bool at_end,
                             const int continuity,
                             const Vec3 *pos,
                             const Vec3 *d1,
                             const Vec3 *d2,
                             const Vec3 *d3,
                             bool &approx,
                             const char **r_err)
{
  const int nc = cross_u ? nu->pntsu : nu->pntsv;
  const int na = cross_u ? nu->pntsv : nu->pntsu;
  Vector<Vec3> rows(int64_t(continuity + 1) * na);
  if (!fit_cross_rows(
          nu, cross_u, at_end, continuity, pos, d1, d2, d3, rows.data(), approx, r_err))
  {
    return false;
  }
  for (int k = 0; k <= continuity; k++) {
    const int cross = at_end ? (nc - 1 - k) : k;
    for (int j = 0; j < na; j++) {
      BPoint *bp = cv_at(nu, cross_u, cross, j);
      copy_v3_v3(bp->vec, rows[int64_t(k) * na + j].v);
      bp->vec[3] = 1.0f;
    }
  }
  if (!BKE_nurb_check_valid_uv(nu)) {
    *r_err = "The resulting surface is not a valid NURBS";
    return false;
  }
  return true;
}

static void clear_trims(Nurb *nu)
{
  while (NurbTrim *nt = static_cast<NurbTrim *>(BLI_pophead(&nu->trims))) {
    BKE_nurbTrim_free(nt);
  }
}

static Nurb *domain_loop(Nurb *nu)
{
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
  if (!(umax > umin) || !(vmax > vmin)) {
    return nullptr;
  }
  /* The parameter rectangle is four straight sides, so order 2 is exact and its
   * points are the corners. It stays a polyline on purpose. */
  Nurb *loop = MEM_callocN<Nurb>(__func__);
  loop->type = CU_NURBS;
  loop->pntsu = 4;
  loop->pntsv = 1;
  loop->orderu = 2;
  loop->orderv = 1;
  loop->flagu = CU_NURB_CYCLIC;
  loop->resolu = 8;
  loop->resolv = 1;
  loop->flag = CU_SMOOTH;
  loop->bp = MEM_calloc_arrayN<BPoint>(4, __func__);
  /* The tessellator normalizes the parameter domain to 0-1. Knot coordinates
   * (for example 0..15) make the exterior trim miss that domain and crash. */
  const float pts[4][2] = {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}};
  for (int i = 0; i < 4; i++) {
    loop->bp[i].vec[0] = pts[i][0];
    loop->bp[i].vec[1] = pts[i][1];
    loop->bp[i].vec[3] = 1.0f;
    loop->bp[i].radius = 1.0f;
    loop->bp[i].weight = 1.0f;
    loop->bp[i].f1 = SELECT;
  }
  BKE_nurb_knot_calc_u(loop);
  if (loop->knotsu == nullptr) {
    BKE_nurb_free(loop);
    return nullptr;
  }
  return loop;
}

bool attach_domain_trim(Nurb *nu, const char **r_err)
{
  Nurb *loop = domain_loop(nu);
  if (loop == nullptr) {
    *r_err = "Could not build the exterior trim";
    return false;
  }
  NurbTrim *nt = MEM_callocN<NurbTrim>(__func__);
  nt->type = CU_TRIM_EXTERIOR;
  nt->parent_nurb = nu;
  BLI_addtail(&nt->nurb_list, loop);
  BLI_addtail(&nu->trims, nt);
  return true;
}

static void axis_of(const Nurb *nu,
                    const int side,
                    bool &cross_u,
                    bool &at_end,
                    int &cross_pts,
                    int &cross_order,
                    int &along_pts,
                    int &along_order)
{
  cross_u = (side == SIDE_U0 || side == SIDE_U1);
  at_end = (side == SIDE_U1 || side == SIDE_V1);
  if (cross_u) {
    cross_pts = nu->pntsu;
    cross_order = nu->orderu;
    along_pts = nu->pntsv;
    along_order = nu->orderv;
  }
  else {
    cross_pts = nu->pntsv;
    cross_order = nu->orderv;
    along_pts = nu->pntsu;
    along_order = nu->orderu;
  }
}

static bool fill_from_source(Nurb *dst, Object *src_ob, const Nurb *src)
{
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(src), &umin, &umax, &vmin, &vmax);
  float du0 = 0.0f, du1 = 1.0f, dv0 = 0.0f, dv1 = 1.0f;
  curve_domain(dst->knotsu, KNOTSU(dst), dst->orderu, du0, du1);
  curve_domain(dst->knotsv, KNOTSV(dst), dst->orderv, dv0, dv1);
  const int pu = dst->orderu - 1;
  const int pv = dst->orderv - 1;
  for (int v = 0; v < dst->pntsv; v++) {
    const float tv = greville_norm(dst->knotsv, v, pv, dv0, dv1);
    for (int u = 0; u < dst->pntsu; u++) {
      const float tu = greville_norm(dst->knotsu, u, pu, du0, du1);
      Jet jet;
      const float su = umin + tu * (umax - umin);
      const float sv = vmin + tv * (vmax - vmin);
      if (!eval_jet(src_ob, src, su, sv, false, jet)) {
        return false;
      }
      copy_v3_v3(dst->bp[v * dst->pntsu + u].vec, jet.p);
      dst->bp[v * dst->pntsu + u].vec[3] = 1.0f;
    }
  }
  return true;
}

static Nurb *prepare_match_surface(Object *src_ob,
                                   Nurb *src,
                                   const int side,
                                   const int continuity,
                                   const bool preserve_opposite,
                                   const char **r_err)
{
  bool cross_u = true;
  bool at_end = false;
  int cross_pts = 0, cross_order = 0, along_pts = 0, along_order = 0;
  axis_of(src, side, cross_u, at_end, cross_pts, cross_order, along_pts, along_order);
  const bool clamped = cross_u ? ((src->flagu & CU_NURB_ENDPOINT) != 0) :
                                 ((src->flagv & CU_NURB_ENDPOINT) != 0);
  const bool along_cyclic = cross_u ? ((src->flagv & CU_NURB_CYCLIC) != 0) :
                                      ((src->flagu & CU_NURB_CYCLIC) != 0);
  /* Matching order k writes k + 1 rows. Reserve another only when its opposite edge is
   * held; otherwise a bicubic G3 match would silently keep that edge in both modes. */
  const int rows_needed = continuity + (preserve_opposite ? 2 : 1);
  const bool can_edit = clamped && cross_order >= continuity + 1 && cross_pts >= rows_needed &&
                        along_pts >= 2 && along_order >= 2;
  if (can_edit) {
    Nurb *nu = BKE_nurb_duplicate(src);
    if (nu == nullptr) {
      *r_err = "Could not duplicate the source surface";
      return nullptr;
    }
    nu->next = nu->prev = nullptr;
    clear_trims(nu);
    ed_surface_nurb_to_world(nu, src_ob);
    return nu;
  }

  int new_cross_order = max_ii(cross_order, continuity + 1);
  new_cross_order = min_ii(new_cross_order, NURBS_MAX_ORDER - 1);
  int new_cross_pts = max_ii(cross_pts, max_ii(new_cross_order, rows_needed));
  int new_along_order = min_ii(max_ii(along_order, 2), NURBS_MAX_ORDER - 1);
  int new_along_pts = max_ii(along_pts, new_along_order);
  if (new_cross_order < continuity + 1) {
    *r_err = "This continuity needs a higher order than the surface can store";
    return nullptr;
  }
  const short along_flag = along_cyclic ? short(CU_NURB_CYCLIC) : short(CU_NURB_ENDPOINT);
  const short cross_flag = CU_NURB_ENDPOINT;
  const int pntsu = cross_u ? new_cross_pts : new_along_pts;
  const int pntsv = cross_u ? new_along_pts : new_cross_pts;
  const short orderu = short(cross_u ? new_cross_order : new_along_order);
  const short orderv = short(cross_u ? new_along_order : new_cross_order);
  const short flagu = cross_u ? cross_flag : along_flag;
  const short flagv = cross_u ? along_flag : cross_flag;
  Nurb *nu = ed_nurb_new_surface(pntsu, pntsv, orderu, orderv, flagu, flagv);
  if (nu == nullptr) {
    *r_err = "Could not allocate the matched surface";
    return nullptr;
  }
  if (!fill_from_source(nu, src_ob, src)) {
    BKE_nurb_free(nu);
    *r_err = "Could not sample the source surface";
    return nullptr;
  }
  return nu;
}

Nurb *build_blend(Object *ob_a,
                  Nurb *nu_a,
                  const int side_a_in,
                  Object *ob_b,
                  Nurb *nu_b,
                  const int side_b_in,
                  const int cont_a,
                  const int cont_b,
                  const int resolution,
                  const float tangent_scale,
                  const bool user_flip,
                  const char **note,
                  const char **r_err,
                  const int spans,
                  const float bulge,
                  const float bias);

/* Drop the along-edge part of the cross derivative so the tangent plane matches,
 * then put the target normal curvature back onto that plane. G3 stays parametric. */
static void geometric_rows(Vec3 *pos, Vec3 *d1, Vec3 *d2, const int n, const int continuity)
{
  if (pos == nullptr || d1 == nullptr || n < 2 || continuity < 1 || continuity >= 3) {
    return;
  }
  for (int j = 0; j < n; j++) {
    const int j0 = max_ii(j - 1, 0);
    const int j1 = min_ii(j + 1, n - 1);
    float along[3];
    sub_v3_v3v3(along, pos[j1].v, pos[j0].v);
    if (normalize_v3(along) < 1.0e-8f) {
      continue;
    }
    const float dlen = len_v3(d1[j].v);
    float planar[3];
    copy_v3_v3(planar, d1[j].v);
    madd_v3_v3fl(planar, along, -dot_v3v3(planar, along));
    if (normalize_v3(planar) < 1.0e-8f) {
      continue;
    }
    float kappa = 0.0f;
    float normal[3];
    cross_v3_v3v3(normal, along, d1[j].v);
    const float nlen = normalize_v3(normal);
    const float d2len = (d2 != nullptr) ? len_v3(d2[j].v) : 0.0f;
    if (continuity >= 2 && d2 != nullptr && nlen > 1.0e-8f && dlen > 1.0e-8f) {
      kappa = dot_v3v3(d2[j].v, normal) / (dlen * dlen);
    }
    copy_v3_v3(d1[j].v, planar);
    mul_v3_fl(d1[j].v, dlen);
    if (continuity >= 2 && d2 != nullptr && nlen > 1.0e-8f) {
      float nnew[3];
      cross_v3_v3v3(nnew, along, d1[j].v);
      if (normalize_v3(nnew) > 1.0e-8f) {
        const float want = kappa * dlen * dlen;
        const float have = dot_v3v3(d2[j].v, nnew);
        madd_v3_v3fl(d2[j].v, nnew, want - have);
        (void)d2len;
      }
    }
  }
}

static float partial_weight(const float t, const float start, const float end)
{
  const bool partial = (end - start) < 0.999f || start > 0.001f;
  if (!partial) {
    return 1.0f;
  }
  if (t <= start || t >= end) {
    return 0.0f;
  }
  float w = 1.0f;
  if (start > 0.001f) {
    const float edge = min_ff(0.05f, (end - start) * 0.25f);
    const float u = clamp_f((t - start) / max_ff(edge, 1.0e-4f), 0.0f, 1.0f);
    w *= u * u * (3.0f - 2.0f * u);
  }
  if (end < 0.999f) {
    const float edge = min_ff(0.05f, (end - start) * 0.25f);
    const float u = clamp_f((end - t) / max_ff(edge, 1.0e-4f), 0.0f, 1.0f);
    w *= u * u * (3.0f - 2.0f * u);
  }
  return w;
}

/* End Greville samples sit on a repeated knot and can report a collapsed or
 * huge cross derivative. Copy the jet from the nearest sample whose tangent
 * length is near the median, so one bad corner cannot ring the whole row. */
static void borrow_healthy_tangents(EdgeSample *samples, const int n)
{
  if (samples == nullptr || n < 3) {
    return;
  }
  Vector<float> lens(n);
  Vector<float> sorted(n);
  int finite_n = 0;
  for (int i = 0; i < n; i++) {
    const float len = len_v3(samples[i].d1);
    const bool ok = std::isfinite(len) && len > 1.0e-8f && std::isfinite(samples[i].d2[0]) &&
                    std::isfinite(samples[i].d3[0]);
    lens[i] = ok ? len : 0.0f;
    if (ok) {
      sorted[finite_n++] = len;
    }
  }
  if (finite_n < 2) {
    return;
  }
  for (int i = 1; i < finite_n; i++) {
    const float v = sorted[i];
    int k = i;
    while (k > 0 && sorted[k - 1] > v) {
      sorted[k] = sorted[k - 1];
      k--;
    }
    sorted[k] = v;
  }
  const float median = sorted[finite_n / 2];
  const float lo = median * 0.25f;
  const float hi = median * 4.0f;
  for (int i = 0; i < n; i++) {
    if (lens[i] >= lo && lens[i] <= hi) {
      continue;
    }
    int best = -1;
    int best_dist = n + 1;
    for (int j = 0; j < n; j++) {
      if (lens[j] < lo || lens[j] > hi) {
        continue;
      }
      const int dist = (j > i) ? (j - i) : (i - j);
      if (dist < best_dist) {
        best_dist = dist;
        best = j;
      }
    }
    if (best < 0) {
      continue;
    }
    copy_v3_v3(samples[i].d1, samples[best].d1);
    copy_v3_v3(samples[i].d2, samples[best].d2);
    copy_v3_v3(samples[i].d3, samples[best].d3);
  }
}

Nurb *build_match(Object *ob_a,
                  Nurb *nu_a,
                  const int side_a_in,
                  Object *ob_b,
                  Nurb *nu_b,
                  const int side_b_in,
                  const int continuity,
                  const float tangent_scale,
                  const bool user_flip,
                  const float range_start,
                  const float range_end,
                  const bool preserve_opposite,
                  const bool geometric,
                  const char **note,
                  const char **r_err,
                  const TrimChain *boundary_a,
                  const TrimChain *boundary_b)
{
  TrimChain chain_a, chain_b;
  if (boundary_a) {
    chain_a = *boundary_a;
  }
  else {
    trim_chain_from_surface(nu_a, chain_a);
  }
  if (boundary_b) {
    chain_b = *boundary_b;
  }
  else {
    trim_chain_from_surface(nu_b, chain_b);
  }
  int side_a = SIDE_U0;
  int side_b = SIDE_U0;
  bool flip = false;
  if (!choose_sides(ob_a,
                    nu_a,
                    side_a_in,
                    &chain_a,
                    ob_b,
                    nu_b,
                    side_b_in,
                    &chain_b,
                    user_flip,
                    side_a,
                    side_b,
                    flip,
                    r_err))
  {
    return nullptr;
  }
  /* A trim cut is not a control row of the untrimmed net. Match it by building
   * the strip from that cut onto the other edge. */
  if (side_a == SIDE_TRIM) {
    *note = NOTE_TRIM;
    int nres = 16;
    if (chain_a.valid) {
      nres = max_ii(nres, int(chain_a.pts.size()));
    }
    if (chain_b.valid) {
      nres = max_ii(nres, int(chain_b.pts.size()));
    }
    return build_blend(ob_a,
                       nu_a,
                       side_a,
                       ob_b,
                       nu_b,
                       side_b,
                       continuity,
                       0,
                       nres,
                       tangent_scale,
                       user_flip,
                       note,
                       r_err,
                       1,
                       0.0f,
                       0.0f,
                       &chain_a,
                       &chain_b);
  }
  Nurb *nu = prepare_match_surface(ob_a, nu_a, side_a, continuity, preserve_opposite, r_err);
  if (nu == nullptr) {
    return nullptr;
  }
  bool cross_u = true;
  bool at_end = false;
  int cross_pts = 0, cross_order = 0, along_pts = 0, along_order = 0;
  axis_of(nu, side_a, cross_u, at_end, cross_pts, cross_order, along_pts, along_order);
  const float *along_k = cross_u ? nu->knotsv : nu->knotsu;
  const int along_kn = cross_u ? KNOTSV(nu) : KNOTSU(nu);
  const float *cross_k = cross_u ? nu->knotsu : nu->knotsv;
  const int cross_kn = cross_u ? KNOTSU(nu) : KNOTSV(nu);
  const int degree = cross_order - 1;
  float a0 = 0.0f, a1 = 1.0f;
  curve_domain(along_k, along_kn, along_order, a0, a1);
  Vector<float> rev_k;
  const float *Uk = cross_k;
  if (at_end) {
    reverse_knots(cross_k, cross_kn, rev_k);
    Uk = rev_k.data();
  }
  const float denom = Uk[degree + 1] - Uk[1];
  if (!(denom > 1.0e-8f)) {
    BKE_nurb_free(nu);
    *r_err = "The cross-boundary knot span is degenerate";
    return nullptr;
  }

  const int na = along_pts;
  Vector<Vec3> pos(na), d1s(na), d2s(na), d3s(na);
  Vector<EdgeSample> source_samples(na), target_samples(na);
  const bool want_d3 = continuity >= 3;
  float spacing_acc = 0.0f;
  int spacing_n = 0;
  for (int j = 0; j < na; j++) {
    const int cross0 = at_end ? (cross_pts - 1) : 0;
    const int cross1 = at_end ? (cross_pts - 2) : 1;
    if (cross1 >= 0 && cross1 < cross_pts) {
      const float sp = len_v3v3(cv_at(nu, cross_u, cross0, j)->vec,
                                cv_at(nu, cross_u, cross1, j)->vec);
      if (sp > 1.0e-8f) {
        spacing_acc += sp;
        spacing_n++;
      }
    }
  }
  const float spacing_avg = (spacing_n > 0) ? (spacing_acc / float(spacing_n)) : 0.1f;

  Vector<float> sample_t(na);
  Vector<float> sample_spacing(na);
  for (int j = 0; j < na; j++) {
    const int along_degree = max_ii(along_order - 1, 1);
    float t = greville_norm(along_k, j, along_degree, a0, a1);
    if (flip) {
      t = 1.0f - t;
    }
    sample_t[j] = t;
    if (!sample_visible(ob_b, nu_b, side_b, &chain_b, t, want_d3, target_samples[j]) ||
        !sample_visible(
            ob_a, nu_a, side_a, &chain_a, flip ? (1.0f - t) : t, want_d3, source_samples[j]))
    {
      BKE_nurb_free(nu);
      *r_err = "Could not evaluate the target edge";
      return nullptr;
    }
    const int cross0 = at_end ? (cross_pts - 1) : 0;
    const int cross1 = at_end ? (cross_pts - 2) : 1;
    float spacing = spacing_avg;
    if (cross1 >= 0 && cross1 < cross_pts) {
      const float sp = len_v3v3(cv_at(nu, cross_u, cross0, j)->vec,
                                cv_at(nu, cross_u, cross1, j)->vec);
      if (sp > 1.0e-8f) {
        spacing = sp;
      }
    }
    sample_spacing[j] = spacing;
  }
  borrow_healthy_tangents(source_samples.data(), na);
  borrow_healthy_tangents(target_samples.data(), na);
  /* G3 between two single segments: the target's cross derivatives along the edge are
   * polynomials the result's rows hold exactly, so take them from the double evaluator on the
   * edge and with one tangent scale for the whole edge (a scale per sample would make them
   * rational and the rows a fit again). Anything else keeps the sampled best effort. */
  const bool full_range = !((range_end - range_start) < 0.999f || range_start > 0.001f);
  bool exact = continuity >= 3 && full_range && side_a <= SIDE_V1 && side_b <= SIDE_V1 &&
               exact_rows_surface(nu) && exact_rows_surface(nu_b);
  if (exact) {
    bool b_cross_u = true, b_at_end = false;
    int b_cross_pts = 0, b_cross_order = 0, b_along_pts = 0, b_along_order = 0;
    axis_of(
        nu_b, side_b, b_cross_u, b_at_end, b_cross_pts, b_cross_order, b_along_pts, b_along_order);
    exact = along_order >= b_along_order;
  }
  float lambda_edge = 0.0f;
  if (exact) {
    Vector<EdgeSample> jets(na);
    double sum = 0.0;
    for (int j = 0; j < na && exact; j++) {
      exact = exact_edge_jet(ob_b, nu_b, side_b, sample_t[j], jets[j]);
      const float td = exact ? len_v3(jets[j].d1) : 0.0f;
      exact = exact && td > 1.0e-8f;
      sum += exact ? double(sample_spacing[j] * float(degree) / denom * tangent_scale / td) : 0.0;
    }
    if (exact) {
      target_samples = jets;
      lambda_edge = float(sum / double(na));
    }
  }
  for (int j = 0; j < na; j++) {
    const float t = sample_t[j];
    const float spacing = sample_spacing[j];
    const float w = partial_weight(t, range_start, range_end);
    auto scaled = [&](const EdgeSample &s, Vec3 &p, Vec3 &d1, Vec3 &d2, Vec3 &d3) {
      const float td = len_v3(s.d1);
      const float lambda = exact ? lambda_edge :
                           (td > 1.0e-8f) ?
                                   (spacing * float(degree) / denom * tangent_scale / td) :
                                   0.0f;
      copy_v3_v3(p.v, s.p);
      copy_v3_v3(d1.v, s.d1);
      mul_v3_fl(d1.v, lambda);
      copy_v3_v3(d2.v, s.d2);
      mul_v3_fl(d2.v, lambda * lambda);
      copy_v3_v3(d3.v, s.d3);
      mul_v3_fl(d3.v, lambda * lambda * lambda);
    };
    Vec3 sp, sd1, sd2, sd3, tp, td1, td2, td3;
    scaled(source_samples[j], sp, sd1, sd2, sd3);
    scaled(target_samples[j], tp, td1, td2, td3);
    interp_v3_v3v3(pos[j].v, sp.v, tp.v, w);
    interp_v3_v3v3(d1s[j].v, sd1.v, td1.v, w);
    interp_v3_v3v3(d2s[j].v, sd2.v, td2.v, w);
    interp_v3_v3v3(d3s[j].v, sd3.v, td3.v, w);
  }

  if (geometric) {
    geometric_rows(pos.data(), d1s.data(), d2s.data(), na, continuity);
  }

  Vector<Vec3> opposite;
  const int opp_cross = at_end ? 0 : (cross_pts - 1);
  const bool keep_opposite = preserve_opposite && side_a <= SIDE_V1 && cross_pts >= 2;
  if (keep_opposite && cross_pts <= continuity + 1 && *note == nullptr) {
    *note = "The opposite edge was held, so the match does not use every continuity row";
  }
  if (keep_opposite) {
    opposite.resize(na);
    for (int j = 0; j < na; j++) {
      copy_v3_v3(opposite[j].v, cv_at(nu, cross_u, opp_cross, j)->vec);
    }
  }

  bool approx = false;
  if (!write_cross_rows(nu,
                        cross_u,
                        at_end,
                        continuity,
                        pos.data(),
                        d1s.data(),
                        d2s.data(),
                        d3s.data(),
                        approx,
                        r_err))
  {
    BKE_nurb_free(nu);
    return nullptr;
  }
  if (keep_opposite) {
    for (int j = 0; j < na; j++) {
      BPoint *bp = cv_at(nu, cross_u, opp_cross, j);
      copy_v3_v3(bp->vec, opposite[j].v);
      bp->vec[3] = 1.0f;
    }
  }
  if (continuity >= 3) {
    *note = exact ? NOTE_G3_EXACT : NOTE_G3;
  }
  else if (approx && *note == nullptr) {
    *note = NOTE_APPROX;
  }
  return nu;
}

struct AlongEdge {
  int n = 0;
  int order = 0;
  int cross_order = 0;
  Vector<float> knots;
  /* rows[inward * n + along]. inward 0 is the boundary, 1 steps into the face. */
  Vector<Vec3> rows;
};

static bool cross_denoms(const float *knots,
                         const int knot_count,
                         const int degree,
                         const bool at_end,
                         float &den1,
                         float &den_a,
                         float &den_b)
{
  if (knots == nullptr || degree < 1 || knot_count < degree + 3) {
    return false;
  }
  Vector<float> reversed;
  const float *use = knots;
  if (at_end) {
    reverse_knots(knots, knot_count, reversed);
    use = reversed.data();
  }
  den1 = use[degree + 1] - use[1];
  den_a = use[degree + 1] - use[2];
  den_b = use[degree + 2] - use[2];
  return den1 > 1.0e-8f && den_a > 1.0e-8f && den_b > 1.0e-8f;
}

/* Polynomial edges with the same along-edge points, order, and knots can be
 * copied. A different count, order, knot vector, or a rational weight has to
 * be resampled onto one shared V. */
static bool load_along_edge(
    Object *ob, const Nurb *nu, const int side, const int rows_needed, AlongEdge &out)
{
  if (side > SIDE_V1 || nu == nullptr || nu->bp == nullptr || !side_is_boundary(nu, side)) {
    return false;
  }
  const bool cross_u = (side == SIDE_U0 || side == SIDE_U1);
  out.n = cross_u ? nu->pntsv : nu->pntsu;
  out.order = cross_u ? nu->orderv : nu->orderu;
  out.cross_order = cross_u ? nu->orderu : nu->orderv;
  const int cross_n = cross_u ? nu->pntsu : nu->pntsv;
  const bool endpoint = cross_u ? ((nu->flagv & CU_NURB_ENDPOINT) != 0) :
                                  ((nu->flagu & CU_NURB_ENDPOINT) != 0);
  if (!endpoint || out.n < 2 || out.order < 2 || out.order > out.n || cross_n < rows_needed ||
      out.cross_order < rows_needed)
  {
    return false;
  }
  const float *knots = cross_u ? nu->knotsv : nu->knotsu;
  const int knot_count = cross_u ? KNOTSV(nu) : KNOTSU(nu);
  if (knots == nullptr || knot_count != out.n + out.order) {
    return false;
  }
  out.knots.resize(knot_count);
  for (int i = 0; i < knot_count; i++) {
    out.knots[i] = knots[i];
  }
  float mat[4][4];
  BKE_object_to_mat4(ob, mat);
  out.rows.resize(int64_t(rows_needed) * out.n);
  for (int inward = 0; inward < rows_needed; inward++) {
    for (int along = 0; along < out.n; along++) {
      int u = 0;
      int v = 0;
      if (side == SIDE_U0) {
        u = inward;
        v = along;
      }
      else if (side == SIDE_U1) {
        u = nu->pntsu - 1 - inward;
        v = along;
      }
      else if (side == SIDE_V0) {
        u = along;
        v = inward;
      }
      else {
        u = along;
        v = nu->pntsv - 1 - inward;
      }
      const BPoint &bp = nu->bp[v * nu->pntsu + u];
      if (fabsf(bp.vec[3] - 1.0f) > 1.0e-4f) {
        return false;
      }
      Vec3 &dst = out.rows[int64_t(inward) * out.n + along];
      copy_v3_v3(dst.v, bp.vec);
      mul_m4_v3(mat, dst.v);
    }
  }
  return true;
}

static void reverse_along(AlongEdge &edge)
{
  Vector<float> reversed;
  reverse_knots(edge.knots.data(), int(edge.knots.size()), reversed);
  edge.knots = std::move(reversed);
  const int rows = int(edge.rows.size() / edge.n);
  for (int inward = 0; inward < rows; inward++) {
    Vec3 *row = &edge.rows[int64_t(inward) * edge.n];
    for (int a = 0, b = edge.n - 1; a < b; a++, b--) {
      std::swap(row[a], row[b]);
    }
  }
}

static bool place_continuity_rows(const AlongEdge &edge,
                                  const Nurb *src,
                                  const int side,
                                  const int cont,
                                  const float scale,
                                  const Nurb *blend,
                                  const bool at_blend_end,
                                  Vec3 *placed)
{
  const int n = edge.n;
  for (int j = 0; j < n; j++) {
    copy_v3_v3(placed[j].v, edge.rows[j].v);
  }
  if (cont < 1) {
    return true;
  }
  const int src_degree = edge.cross_order - 1;
  const bool src_end = (side == SIDE_U1 || side == SIDE_V1);
  const float *src_knots = (side == SIDE_U0 || side == SIDE_U1) ? src->knotsu : src->knotsv;
  const int src_kn = (side == SIDE_U0 || side == SIDE_U1) ? KNOTSU(src) : KNOTSV(src);
  float den1 = 0.0f, den_a = 0.0f, den_b = 0.0f;
  float bden1 = 0.0f, bden_a = 0.0f, bden_b = 0.0f;
  const int blend_degree = blend->orderu - 1;
  if (!cross_denoms(src_knots, src_kn, src_degree, src_end, den1, den_a, den_b) ||
      !cross_denoms(
          blend->knotsu, KNOTSU(blend), blend_degree, at_blend_end, bden1, bden_a, bden_b))
  {
    return false;
  }
  const float src_k1 = float(src_degree) / den1;
  const float place1 = bden1 / float(blend_degree);
  for (int j = 0; j < n; j++) {
    const float *q0 = edge.rows[j].v;
    const float *q1 = edge.rows[n + j].v;
    float outward[3];
    sub_v3_v3v3(outward, q0, q1);
    mul_v3_fl(outward, scale * src_k1 * place1);
    copy_v3_v3(placed[n + j].v, q0);
    add_v3_v3(placed[n + j].v, outward);
  }
  if (cont < 2) {
    return true;
  }
  if (src_degree < 2 || blend_degree < 2) {
    return false;
  }
  const float place_a = bden_a / float(blend_degree - 1);
  const float place_b = bden_b / float(blend_degree);
  for (int j = 0; j < n; j++) {
    const float *q0 = edge.rows[j].v;
    const float *q1 = edge.rows[n + j].v;
    const float *q2 = edge.rows[2 * n + j].v;
    float d1_in[3];
    sub_v3_v3v3(d1_in, q1, q0);
    mul_v3_fl(d1_in, src_k1);
    float p11[3];
    sub_v3_v3v3(p11, q2, q1);
    mul_v3_fl(p11, float(src_degree) / den_b);
    float d2[3];
    sub_v3_v3v3(d2, p11, d1_in);
    mul_v3_fl(d2, float(src_degree - 1) / den_a);
    float d1_blend[3];
    sub_v3_v3v3(d1_blend, q0, q1);
    mul_v3_fl(d1_blend, scale * src_k1);
    mul_v3_fl(d2, scale * scale);
    float p11_b[3];
    copy_v3_v3(p11_b, d1_blend);
    madd_v3_v3fl(p11_b, d2, place_a);
    copy_v3_v3(placed[2 * n + j].v, placed[n + j].v);
    madd_v3_v3fl(placed[2 * n + j].v, p11_b, place_b);
  }
  if (cont < 3) {
    return true;
  }
  /* Row 3 from the end derivative weights of both knot vectors: the blend's third derivative
   * into itself is (-scale)^3 times the source's third derivative into the source, the same
   * linear reparameterisation rows 1 and 2 follow. Rows are linear in the control points and
   * both edges share their along polygon, so this holds along the whole edge. */
  if (src_degree < 3 || blend_degree < 3) {
    return false;
  }
  double ws[4][4], wb[4][4];
  const int src_cross_pts = (side == SIDE_U0 || side == SIDE_U1) ? src->pntsu : src->pntsv;
  if (!bke::nurbs_deriv::end_derivative_weights(
          src_knots, src_cross_pts, src_degree + 1, false, src_end, ws) ||
      !bke::nurbs_deriv::end_derivative_weights(
          blend->knotsu, blend->pntsu, blend->orderu, false, at_blend_end, wb) ||
      !(std::fabs(wb[3][3]) > 1.0e-12))
  {
    return false;
  }
  /* Derivatives into the source and into the blend: an end's own parameter runs the other way. */
  const double sgn_src = src_end ? -1.0 : 1.0;
  const double sgn_blend = at_blend_end ? -1.0 : 1.0;
  const double sigma = double(scale);
  const double factor = sgn_blend * sgn_blend * sgn_blend * (-sigma * sigma * sigma) * sgn_src *
                        sgn_src * sgn_src;
  for (int j = 0; j < n; j++) {
    double3 d3(0.0), rest(0.0);
    for (int i = 0; i < 4; i++) {
      d3 += double3(float3(edge.rows[int64_t(i) * n + j].v)) * ws[3][i];
    }
    for (int i = 0; i < 3; i++) {
      rest += double3(float3(placed[int64_t(i) * n + j].v)) * wb[3][i];
    }
    const double3 p3 = (d3 * factor - rest) / wb[3][3];
    for (int c = 0; c < 3; c++) {
      placed[int64_t(3) * n + j].v[c] = float(p3[c]);
    }
  }
  return true;
}

static Nurb *blend_from_matching_edges(Object *ob_a,
                                       const Nurb *nu_a,
                                       const int side_a,
                                       const int cont_a,
                                       Object *ob_b,
                                       const Nurb *nu_b,
                                       const int side_b,
                                       const int cont_b,
                                       const bool flip,
                                       const int n_cross,
                                       const int degree,
                                       const float tangent_scale,
                                       const char **r_err)
{
  AlongEdge edge_a, edge_b;
  if (!load_along_edge(ob_a, nu_a, side_a, cont_a + 1, edge_a) ||
      !load_along_edge(ob_b, nu_b, side_b, cont_b + 1, edge_b))
  {
    return nullptr;
  }
  if (edge_a.n != edge_b.n || edge_a.order != edge_b.order ||
      edge_a.knots.size() != edge_b.knots.size())
  {
    return nullptr;
  }
  if (flip) {
    reverse_along(edge_b);
  }
  const float span = max_ff(fabsf(edge_a.knots[edge_a.knots.size() - 1] - edge_a.knots[0]), 1.0f);
  for (int i = 0; i < int(edge_a.knots.size()); i++) {
    if (fabsf(edge_a.knots[i] - edge_b.knots[i]) > 1.0e-4f * span) {
      return nullptr;
    }
  }
  /* One Bezier span across the gap. A lower order with the same point count
   * opens extra knot spans and pushes the curvature row past the opposite edge. */
  const int cross_order = min_ii(n_cross, NURBS_MAX_ORDER);
  (void)degree;
  Nurb *nu = ed_nurb_new_surface(n_cross,
                                 edge_a.n,
                                 short(cross_order),
                                 short(edge_a.order),
                                 CU_NURB_ENDPOINT,
                                 CU_NURB_ENDPOINT);
  if (nu == nullptr) {
    *r_err = "Could not allocate the blend surface";
    return nullptr;
  }
  if (nu->knotsv != nullptr && int(edge_a.knots.size()) == KNOTSV(nu)) {
    memcpy(nu->knotsv, edge_a.knots.data(), sizeof(float) * edge_a.knots.size());
    nu->flagv = eNurbKnotFlag(int(nu->flagv) | int(CU_NURB_CUSTOM));
  }
  float gap_sum = 0.0f;
  float hand_sum = 0.0f;
  int hands = 0;
  for (int j = 0; j < edge_a.n; j++) {
    gap_sum += len_v3v3(edge_a.rows[j].v, edge_b.rows[j].v);
    if (cont_a >= 1) {
      hand_sum += len_v3v3(edge_a.rows[j].v, edge_a.rows[edge_a.n + j].v);
      hands++;
    }
    if (cont_b >= 1) {
      hand_sum += len_v3v3(edge_b.rows[j].v, edge_b.rows[edge_b.n + j].v);
      hands++;
    }
  }
  const float avg_gap = gap_sum / float(edge_a.n);
  const float avg_hand = (hands > 0) ? hand_sum / float(hands) : avg_gap;
  const int src_degree = edge_a.cross_order - 1;
  float den1 = 1.0f, den_a = 1.0f, den_b = 1.0f;
  const float *src_knots = (side_a <= SIDE_U1) ? nu_a->knotsu : nu_a->knotsv;
  const int src_kn = (side_a <= SIDE_U1) ? KNOTSU(nu_a) : KNOTSV(nu_a);
  if (!cross_denoms(src_knots,
                    src_kn,
                    src_degree,
                    side_a == SIDE_U1 || side_a == SIDE_V1,
                    den1,
                    den_a,
                    den_b))
  {
    BKE_nurb_free(nu);
    return nullptr;
  }
  const float src_k1 = float(src_degree) / den1;
  const float deriv_len = avg_hand * src_k1;
  const float scale = (deriv_len > 1.0e-8f) ? (avg_gap * tangent_scale / deriv_len) : 0.0f;

  Vector<Vec3> grid(int64_t(n_cross) * edge_a.n);
  for (int u = 0; u < n_cross; u++) {
    const float t = (n_cross == 1) ? 0.0f : float(u) / float(n_cross - 1);
    for (int j = 0; j < edge_a.n; j++) {
      interp_v3_v3v3(grid[int64_t(u) * edge_a.n + j].v, edge_a.rows[j].v, edge_b.rows[j].v, t);
    }
  }
  Vector<Vec3> rows_a(int64_t(cont_a + 1) * edge_a.n);
  Vector<Vec3> rows_b(int64_t(cont_b + 1) * edge_b.n);
  if (!place_continuity_rows(edge_a, nu_a, side_a, cont_a, scale, nu, false, rows_a.data()) ||
      !place_continuity_rows(edge_b, nu_b, side_b, cont_b, scale, nu, true, rows_b.data()))
  {
    BKE_nurb_free(nu);
    return nullptr;
  }
  for (int k = 0; k <= cont_a; k++) {
    for (int j = 0; j < edge_a.n; j++) {
      copy_v3_v3(grid[int64_t(k) * edge_a.n + j].v, rows_a[int64_t(k) * edge_a.n + j].v);
    }
  }
  for (int k = 0; k <= cont_b; k++) {
    const int u = n_cross - 1 - k;
    for (int j = 0; j < edge_a.n; j++) {
      copy_v3_v3(grid[int64_t(u) * edge_a.n + j].v, rows_b[int64_t(k) * edge_a.n + j].v);
    }
  }
  const int u_a = cont_a;
  const int u_b = n_cross - 1 - cont_b;
  if (u_b > u_a + 1) {
    for (int u = u_a + 1; u < u_b; u++) {
      const float t = float(u - u_a) / float(u_b - u_a);
      for (int j = 0; j < edge_a.n; j++) {
        interp_v3_v3v3(grid[int64_t(u) * edge_a.n + j].v,
                       grid[int64_t(u_a) * edge_a.n + j].v,
                       grid[int64_t(u_b) * edge_a.n + j].v,
                       t);
      }
    }
  }
  for (int v = 0; v < edge_a.n; v++) {
    for (int u = 0; u < n_cross; u++) {
      BPoint *bp = &nu->bp[v * nu->pntsu + u];
      copy_v3_v3(bp->vec, grid[int64_t(u) * edge_a.n + v].v);
      bp->vec[3] = 1.0f;
    }
  }
  if (!BKE_nurb_check_valid_uv(nu)) {
    BKE_nurb_free(nu);
    *r_err = "The resulting surface is not a valid NURBS";
    return nullptr;
  }
  return nu;
}

Nurb *build_blend(Object *ob_a,
                  Nurb *nu_a,
                  const int side_a_in,
                  Object *ob_b,
                  Nurb *nu_b,
                  const int side_b_in,
                  const int cont_a,
                  const int cont_b,
                  const int resolution,
                  const float tangent_scale,
                  const bool user_flip,
                  const char **note,
                  const char **r_err,
                  const int spans,
                  const float bulge,
                  const float bias,
                  const TrimChain *boundary_a,
                  const TrimChain *boundary_b)
{
  TrimChain chain_a, chain_b;
  if (boundary_a) {
    chain_a = *boundary_a;
  }
  else {
    trim_chain_from_surface(nu_a, chain_a);
  }
  if (boundary_b) {
    chain_b = *boundary_b;
  }
  else {
    trim_chain_from_surface(nu_b, chain_b);
  }
  int side_a = SIDE_U0;
  int side_b = SIDE_U0;
  bool flip = false;
  if (!choose_sides(ob_a,
                    nu_a,
                    side_a_in,
                    &chain_a,
                    ob_b,
                    nu_b,
                    side_b_in,
                    &chain_b,
                    user_flip,
                    side_a,
                    side_b,
                    flip,
                    r_err))
  {
    return nullptr;
  }
  const int rows = (cont_a + 1) + (cont_b + 1);
  int degree = max_ii(3, max_ii(cont_a, cont_b));
  degree = min_ii(degree, NURBS_MAX_ORDER - 2);
  int n_cross = degree + max_ii(spans, 1);
  if (fabsf(bulge) > 1.0e-6f) {
    n_cross = max_ii(n_cross, rows + 1);
  }
  n_cross = max_ii(n_cross, max_ii(rows, degree + 1));
  if (n_cross > 32 || degree + 1 > NURBS_MAX_ORDER - 1 || rows > n_cross) {
    *r_err = "Those continuity levels need more control rows than the blend can store";
    return nullptr;
  }
  if (fabsf(bulge) <= 1.0e-6f && fabsf(bias) <= 1.0e-6f && side_a <= SIDE_V1 && side_b <= SIDE_V1)
  {
    const char *match_err = nullptr;
    Nurb *direct = blend_from_matching_edges(ob_a,
                                             nu_a,
                                             side_a,
                                             cont_a,
                                             ob_b,
                                             nu_b,
                                             side_b,
                                             cont_b,
                                             flip,
                                             n_cross,
                                             degree,
                                             tangent_scale,
                                             &match_err);
    if (direct != nullptr) {
      if (note != nullptr) {
        *note = (cont_a >= 3 || cont_b >= 3) ? NOTE_BLEND_G3_EXACT : NOTE_MATCH_ROWS;
      }
      return direct;
    }
    if (match_err != nullptr) {
      *r_err = match_err;
      return nullptr;
    }
  }
  /* Keep the user's sample count. The tangent rows written below scale with the
   * sample spacing, so raising it here moved them off guides that met before. */
  const int na = clamp_i(resolution, 4, 64);
  const bool trim_loop = side_a == SIDE_TRIM && side_b == SIDE_TRIM && chain_a.closed &&
                         chain_b.closed;
  const bool cyclic = trim_loop ||
                      ((side_a <= SIDE_U1) && (nu_a->flagv & CU_NURB_CYCLIC) &&
                       (side_b <= SIDE_U1) && (nu_b->flagv & CU_NURB_CYCLIC)) ||
                      ((side_a >= SIDE_V0 && side_a <= SIDE_V1) &&
                       (nu_a->flagu & CU_NURB_CYCLIC) &&
                       (side_b >= SIDE_V0 && side_b <= SIDE_V1) && (nu_b->flagu & CU_NURB_CYCLIC));
  const short vflag = cyclic ? short(CU_NURB_CYCLIC) : short(CU_NURB_ENDPOINT);
  Nurb *nu = ed_nurb_new_surface(n_cross, na, short(degree + 1), 2, CU_NURB_ENDPOINT, vflag);
  if (nu == nullptr) {
    *r_err = "Could not allocate the blend surface";
    return nullptr;
  }
  const float denom = nu->knotsu[degree + 1] - nu->knotsu[1];
  if (!(denom > 1.0e-8f)) {
    BKE_nurb_free(nu);
    *r_err = "The blend knot span is degenerate";
    return nullptr;
  }
  Vector<Vec3> pos_a(na), d1_a(na), d2_a(na), d3_a(na);
  Vector<Vec3> pos_b(na), d1_b(na), d2_b(na), d3_b(na);
  const bool want_a = cont_a >= 3;
  const bool want_b = cont_b >= 3;
  for (int j = 0; j < na; j++) {
    const float denom_n = trim_loop ? float(na) : float(std::max(na - 1, 1));
    const float t = (na == 1) ? 0.0f : float(j) / denom_n;
    const float tb = flip ? (1.0f - t) : t;
    EdgeSample sa, sb;
    if (!sample_visible(ob_a, nu_a, side_a, &chain_a, t, want_a, sa) ||
        !sample_visible(ob_b, nu_b, side_b, &chain_b, tb, want_b, sb))
    {
      BKE_nurb_free(nu);
      *r_err = "Could not evaluate a blend edge";
      return nullptr;
    }
    const float gap = max_ff(len_v3v3(sa.p, sb.p), 1.0e-6f);
    auto scale_side = [&](const EdgeSample &s, Vec3 &p, Vec3 &d1, Vec3 &d2, Vec3 &d3) {
      const float td = len_v3(s.d1);
      const float lambda = (td > 1.0e-8f) ? (gap * tangent_scale / td) : 0.0f;
      copy_v3_v3(p.v, s.p);
      copy_v3_v3(d1.v, s.d1);
      mul_v3_fl(d1.v, lambda);
      copy_v3_v3(d2.v, s.d2);
      mul_v3_fl(d2.v, lambda * lambda);
      copy_v3_v3(d3.v, s.d3);
      mul_v3_fl(d3.v, lambda * lambda * lambda);
    };
    scale_side(sa, pos_a[j], d1_a[j], d2_a[j], d3_a[j]);
    scale_side(sb, pos_b[j], d1_b[j], d2_b[j], d3_b[j]);
  }
  float b0 = 0.0f, b1 = 1.0f;
  curve_domain(nu->knotsu, KNOTSU(nu), nu->orderu, b0, b1);
  const float domain = max_ff(b1 - b0, 1.0e-6f);
  const float peak = clamp_f(0.5f + 0.5f * bias, 0.05f, 0.95f);
  for (int i = 0; i < n_cross; i++) {
    const float u = greville_norm(nu->knotsu, i, degree, b0, b1);
    const float uu = u * u;
    const float uuu = uu * u;
    const float h00 = 2.0f * uuu - 3.0f * uu + 1.0f;
    const float h10 = uuu - 2.0f * uu + u;
    const float h01 = -2.0f * uuu + 3.0f * uu;
    const float h11 = uuu - uu;
    const float dist = fabsf(u - peak);
    const float window = max_ff(max_ff(peak, 1.0f - peak), 1.0e-3f);
    const float bump = sinf(1.5707963f * clamp_f(1.0f - dist / window, 0.0f, 1.0f));
    for (int j = 0; j < na; j++) {
      float along[3];
      const int j0 = max_ii(j - 1, 0);
      const int j1 = min_ii(j + 1, na - 1);
      sub_v3_v3v3(along, pos_a[j1].v, pos_a[j0].v);
      float nrm[3];
      cross_v3_v3v3(nrm, along, d1_a[j].v);
      if (normalize_v3(nrm) < 1.0e-8f) {
        copy_v3_v3(nrm, d1_a[j].v);
        normalize_v3(nrm);
      }
      float p[3];
      zero_v3(p);
      madd_v3_v3fl(p, pos_a[j].v, h00);
      madd_v3_v3fl(p, d1_a[j].v, h10 * domain);
      madd_v3_v3fl(p, pos_b[j].v, h01);
      madd_v3_v3fl(p, d1_b[j].v, h11 * domain);
      const float gap = max_ff(len_v3v3(pos_a[j].v, pos_b[j].v), 1.0e-6f);
      madd_v3_v3fl(p, nrm, bulge * bump * gap * 0.25f);
      BPoint *bp = &nu->bp[j * nu->pntsu + i];
      copy_v3_v3(bp->vec, p);
      bp->vec[3] = 1.0f;
    }
  }
  bool approx = false;
  if (!write_cross_rows(nu,
                        true,
                        false,
                        cont_a,
                        pos_a.data(),
                        d1_a.data(),
                        d2_a.data(),
                        d3_a.data(),
                        approx,
                        r_err))
  {
    BKE_nurb_free(nu);
    return nullptr;
  }
  if (!write_cross_rows(nu,
                        true,
                        true,
                        cont_b,
                        pos_b.data(),
                        d1_b.data(),
                        d2_b.data(),
                        d3_b.data(),
                        approx,
                        r_err))
  {
    BKE_nurb_free(nu);
    return nullptr;
  }
  /* Each V row is the exact cross section at one edge sample. Fit them along the
   * edges as one cubic instead of a ruled strip between samples. */
  {
    Array<float> params(na);
    Vector<float3> pts;
    for (int j = 0; j < na; j++) {
      const float denom_n = trim_loop ? float(na) : float(std::max(na - 1, 1));
      params[j] = (na == 1) ? 0.0f : float(j) / denom_n;
    }
    for (int k = 0; k < nu->pntsu * nu->pntsv; k++) {
      pts.append(float3(nu->bp[k].vec));
    }
    bke::nurbs_fit::FitStats stats;
    Nurb *fit = bke::nurbs_fit::fit_rows_v(*nu,
                                           params,
                                           bke::nurbs_fit::default_order,
                                           bke::nurbs_fit::tolerance_from_points(pts),
                                           bke::nurbs_fit::max_fit_rows,
                                           &stats);
    if (fit != nullptr) {
      fit->resolv = short(bke::nurbs_fit::display_resolution(stats));
      BKE_nurb_free(nu);
      nu = fit;
    }
  }
  if (cont_a >= 3 || cont_b >= 3) {
    *note = NOTE_G3;
  }
  else if (approx) {
    *note = NOTE_APPROX;
  }
  return nu;
}

static int side_spans(const Nurb *nu, const int side)
{
  const bool along_v = side == SIDE_U0 || side == SIDE_U1;
  const float *knots = along_v ? nu->knotsv : nu->knotsu;
  const int order = along_v ? nu->orderv : nu->orderu;
  const int pnts = along_v ? nu->pntsv : nu->pntsu;
  int spans = 0;
  if (knots != nullptr) {
    for (int k = order - 1; k < pnts; k++) {
      if (knots[k + 1] > knots[k]) {
        spans++;
      }
    }
  }
  return max_ii(spans, 1);
}

/* 1 at 0 and 0 from 1 on. The first two derivatives are flat at both ends, so a
 * band built from it keeps the cross derivatives of its own edge up to G2 and
 * meets the rest of the patch smoothly. */
static double band_falloff(const double x)
{
  if (x <= 0.0) {
    return 1.0;
  }
  if (x >= 1.0) {
    return 0.0;
  }
  return 1.0 - x * x * x * (x * (x * 6.0 - 15.0) + 10.0);
}

/* First three derivatives of an edge at one end with respect to its 0-1 parameter,
 * one sided from samples a few stations apart. The wider step keeps float noise
 * of the samples out of the third derivative. */
static void edge_end_derivs(const Vector<double3> &pts, const bool at_end, double3 r_d[3])
{
  const int m = int(pts.size());
  const int q = max_ii((m - 1) / 32, 1);
  const double h = double(q) / double(max_ii(m - 1, 1));
  double3 f[5];
  for (int k = 0; k < 5; k++) {
    const int idx = at_end ? (m - 1 - k * q) : (k * q);
    f[k] = pts[clamp_i(idx, 0, m - 1)];
  }
  r_d[0] = (-25.0 * f[0] + 48.0 * f[1] - 36.0 * f[2] + 16.0 * f[3] - 3.0 * f[4]) / (12.0 * h);
  r_d[1] = (35.0 * f[0] - 104.0 * f[1] + 114.0 * f[2] - 56.0 * f[3] + 11.0 * f[4]) /
           (12.0 * h * h);
  r_d[2] = (-5.0 * f[0] + 18.0 * f[1] - 24.0 * f[2] + 14.0 * f[3] - 3.0 * f[4]) /
           (2.0 * h * h * h);
  if (at_end) {
    /* The stencil stepped backwards. */
    r_d[0] = -r_d[0];
    r_d[2] = -r_d[2];
  }
}

static float polyline_len(const Vector<EdgeSample> &edge)
{
  float len = 0.0f;
  for (int i = 1; i < edge.size(); i++) {
    len += len_v3v3(edge[i - 1].p, edge[i].p);
  }
  return max_ff(len, 1.0e-6f);
}

static bool sample_side(Object *ob,
                        const Nurb *nu,
                        const int side,
                        const int count,
                        const bool want_d3,
                        Vector<EdgeSample> &out,
                        const TrimChain *chain = nullptr)
{
  out.resize(count);
  for (int i = 0; i < count; i++) {
    const float t = float(i) / float(count - 1);
    if (!sample_visible(ob, nu, side, chain, t, want_d3, out[i])) {
      return false;
    }
  }
  return true;
}

/**
 * A Coons patch of the three edges plus, above G0, a band along each edge that
 * swaps the Coons cross derivatives for the source ones. The bands fade out at the
 * corners, where the three source tangent planes generally disagree. The patch is
 * sampled densely and fitted as a cubic.
 */
Nurb *build_corner(Object *obs[3],
                   Nurb *nus[3],
                   const int sides_in[3],
                   const int continuity,
                   const float tangent_scale,
                   const char **note,
                   const char **r_err,
                   const TrimChain *const *boundaries)
{
  const bool want_d3 = continuity >= 3;
  /* Pick the edges from their end points, then sample the picked ones densely. */
  Vector<EdgeSample> ends[3][6];
  bool ok[3][6] = {};
  for (int s = 0; s < 3; s++) {
    const TrimChain *chain = boundaries ? boundaries[s] : nullptr;
    for (int side = 0; side < 6; side++) {
      if (side == SIDE_AUTO) {
        continue;
      }
      if (sides_in[s] != SIDE_AUTO && side != sides_in[s]) {
        continue;
      }
      if (side == SIDE_TRIM ? (chain == nullptr || !chain->valid || chain->closed) :
                              !side_is_boundary(nus[s], side))
      {
        continue;
      }
      ok[s][side] = sample_side(obs[s], nus[s], side, 2, false, ends[s][side], chain);
    }
  }
  const int perm[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
  float best = 1.0e20f;
  int best_side[3] = {0, 0, 0};
  int best_flip = 0;
  int best_perm = 0;
  bool found = false;
  for (int p = 0; p < 6; p++) {
    for (int sa = 0; sa < 6; sa++) {
      for (int sb = 0; sb < 6; sb++) {
        for (int sc = 0; sc < 6; sc++) {
          const int sd[3] = {sa, sb, sc};
          if (!ok[0][sa] || !ok[1][sb] || !ok[2][sc]) {
            continue;
          }
          for (int flip = 0; flip < 8; flip++) {
            /* Start or end point of edge `k` in chain order. */
            auto end_p = [&](const int k, const bool tail) -> const float * {
              const int src = perm[p][k];
              const bool rev = (flip & (1 << k)) != 0;
              return ends[src][sd[src]][(rev != tail) ? 1 : 0].p;
            };
            const float gap = len_v3v3(end_p(0, true), end_p(1, false)) +
                              len_v3v3(end_p(1, true), end_p(2, false)) +
                              len_v3v3(end_p(2, true), end_p(0, false));
            if (gap < best) {
              best = gap;
              best_perm = p;
              best_flip = flip;
              best_side[0] = sa;
              best_side[1] = sb;
              best_side[2] = sc;
              found = true;
            }
          }
        }
      }
    }
  }
  if (!found) {
    *r_err = "Could not find three boundary edges";
    return nullptr;
  }
  /* The bands and their corner fades add four polynomial pieces in each direction. */
  int spans = 1;
  for (int s = 0; s < 3; s++) {
    spans = max_ii(spans,
                   best_side[s] == SIDE_TRIM ? int(boundaries[s]->pts.size()) :
                                               side_spans(nus[s], best_side[s]));
  }
  const int m = bke::nurbs_fit::dense_sample_count(spans + 4);
  Vector<EdgeSample> e[3];
  for (int k = 0; k < 3; k++) {
    const int src = perm[best_perm][k];
    if (!sample_side(obs[src],
                     nus[src],
                     best_side[src],
                     m,
                     want_d3,
                     e[k],
                     boundaries ? boundaries[src] : nullptr))
    {
      *r_err = "Could not evaluate a corner edge";
      return nullptr;
    }
    if ((best_flip & (1 << k)) != 0) {
      std::reverse(e[k].begin(), e[k].end());
    }
  }

  /* e0 runs up the u = 0 side, e1 along v = 1 and e2 down the u = 1 side. The v = 0
   * row collapses onto the corner where e2 ends and e0 starts. */
  Vector<double3> A(m), B(m), F(m);
  for (int j = 0; j < m; j++) {
    A[j] = double3(e[0][j].p);
    B[j] = double3(e[2][m - 1 - j].p);
    F[j] = double3(e[1][j].p);
  }
  const double3 A0 = A[0], A1 = A[m - 1], B0 = B[0], B1 = B[m - 1];
  double3 dF0[3], dF1[3], dA1[3], dB1[3];
  edge_end_derivs(F, false, dF0);
  edge_end_derivs(F, true, dF1);
  edge_end_derivs(A, true, dA1);
  edge_end_derivs(B, true, dB1);
  auto station = [&](const int i) { return double(i) / double(m - 1); };
  auto coons = [&](const int i, const int j) {
    const double u = station(i);
    const double v = station(j);
    return (1.0 - u) * A[j] + u * B[j] + (1.0 - v) * A0 + v * F[i] - (1.0 - u) * (1.0 - v) * A0 -
           u * (1.0 - v) * B0 - (1.0 - u) * v * A1 - u * v * B1;
  };

  /* Source cross derivatives minus the Coons ones, per edge sample. The source
   * derivatives are rescaled so the first one is `reach` long, as the old rows were. */
  const int used = clamp_i(continuity, 0, 3);
  const float edge_len = (polyline_len(e[0]) + polyline_len(e[1]) + polyline_len(e[2])) / 3.0f;
  const double reach = double(tangent_scale) * double(edge_len);
  Array<double3> delta[3];
  for (int k = 0; k < 3; k++) {
    delta[k].reinitialize(int64_t(m) * 3);
    delta[k].fill(double3(0.0));
  }
  auto set_delta = [&](const EdgeSample &s, const double3 coons_d[3], double3 *r_delta) {
    const double dlen = len_v3(s.d1);
    if (dlen < 1.0e-8) {
      return;
    }
    const double alpha = reach / dlen;
    const double3 target[3] = {double3(s.d1) * alpha,
                               double3(s.d2) * (alpha * alpha),
                               double3(s.d3) * (alpha * alpha * alpha)};
    for (int k = 0; k < used; k++) {
      if (k == 2 && !s.has_d3) {
        continue;
      }
      r_delta[k] = target[k] - coons_d[k];
    }
  };
  if (used > 0) {
    for (int j = 0; j < m; j++) {
      const double v = station(j);
      const double3 du_base = B[j] - A[j] + (1.0 - v) * (A0 - B0) + v * (A1 - B1);
      /* e0 at u = 0, inward is +u. */
      const double3 d0[3] = {du_base + v * dF0[0], v * dF0[1], v * dF0[2]};
      set_delta(e[0][j], d0, &delta[0][int64_t(j) * 3]);
      /* e2 at u = 1, inward is -u. */
      const double3 d2[3] = {-(du_base + v * dF1[0]), v * dF1[1], -(v * dF1[2])};
      set_delta(e[2][m - 1 - j], d2, &delta[2][int64_t(j) * 3]);
    }
    for (int i = 0; i < m; i++) {
      const double u = station(i);
      /* e1 at v = 1, inward is -v. */
      const double3 dv = (1.0 - u) * dA1[0] + u * dB1[0] + F[i] - (1.0 - u) * A1 - u * B1 -
                         u * (A0 - B0);
      const double3 d1[3] = {
          -dv, (1.0 - u) * dA1[1] + u * dB1[1], -((1.0 - u) * dA1[2] + u * dB1[2])};
      set_delta(e[1][i], d1, &delta[1][int64_t(i) * 3]);
    }
  }
  /* Cross reach of each band and the length over which it fades out at a corner, as
   * fractions of the patch. Opposite bands never overlap. */
  constexpr double band = 0.5;
  constexpr double fade = 0.25;
  auto band_term = [&](const double s, const double t, const double3 *d) {
    double3 r(0.0);
    if (used == 0 || s >= band) {
      return r;
    }
    const double w = band_falloff(s / band) *
                     (1.0 - band_falloff(t / fade) - band_falloff((1.0 - t) / fade));
    if (w == 0.0) {
      return r;
    }
    double sk = 1.0;
    double fact = 1.0;
    for (int k = 0; k < used; k++) {
      sk *= s;
      fact *= double(k + 1);
      r += d[k] * (sk / fact);
    }
    return r * w;
  };

  Nurb *grid = ed_nurb_new_surface(m, m, 2, 2, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (grid == nullptr) {
    *r_err = "Could not allocate the corner patch";
    return nullptr;
  }
  Array<float> params(m);
  for (int i = 0; i < m; i++) {
    params[i] = float(station(i));
  }
  Vector<float3> pts;
  pts.reserve(int64_t(m) * m);
  for (int j = 0; j < m; j++) {
    for (int i = 0; i < m; i++) {
      const double3 p = coons(i, j) +
                        band_term(station(i), station(j), &delta[0][int64_t(j) * 3]) +
                        band_term(station(m - 1 - i), station(j), &delta[2][int64_t(j) * 3]) +
                        band_term(station(m - 1 - j), station(i), &delta[1][int64_t(i) * 3]);
      BPoint *bp = &grid->bp[j * grid->pntsu + i];
      bp->vec[0] = float(p.x);
      bp->vec[1] = float(p.y);
      bp->vec[2] = float(p.z);
      bp->vec[3] = 1.0f;
      pts.append(float3(bp->vec));
    }
  }
  /* The exact sample grid stays when neither direction fits. */
  bke::nurbs_fit::FitStats stats_u, stats_v;
  Nurb *nu = bke::nurbs_fit::fit_surface(*grid,
                                         params,
                                         params,
                                         bke::nurbs_fit::default_order,
                                         bke::nurbs_fit::tolerance_from_points(pts),
                                         bke::nurbs_fit::max_fit_rows,
                                         &stats_u,
                                         &stats_v);
  if (nu != nullptr) {
    BKE_nurb_free(grid);
  }
  else {
    nu = grid;
  }
  nu->resolu = short((nu->orderu > 2) ? bke::nurbs_fit::display_resolution(stats_u) : 1);
  nu->resolv = short((nu->orderv > 2) ? bke::nurbs_fit::display_resolution(stats_v) : 1);
  if (!BKE_nurb_check_valid_uv(nu)) {
    BKE_nurb_free(nu);
    *r_err = "The corner patch is not a valid NURBS surface";
    return nullptr;
  }
  if (continuity >= 3) {
    *note = NOTE_CORNER_G3;
  }
  else if (continuity >= 2) {
    *note = NOTE_CORNER;
  }
  if (best > max_ff(1.0e-3f, 0.05f * edge_len)) {
    if (*note == nullptr) {
      *note = "The three edges do not meet; the corner patch bridges the gaps";
    }
  }
  return nu;
}

static void reverse_cap(CenterCap &cap)
{
  std::reverse(cap.pos.begin(), cap.pos.end());
  std::reverse(cap.into.begin(), cap.into.end());
  std::reverse(cap.row2.begin(), cap.row2.end());
  std::reverse(cap.knots.begin(), cap.knots.end());
  for (float &k : cap.knots) {
    k = 1.0f - k;
  }
}

/* Copy the U order and knots of `nu` onto the cap when they are clamped at both ends,
 * so the cap row is the source edge itself. */
static void cap_knots_from(const Nurb *nu, CenterCap &cap)
{
  cap.order = 0;
  cap.knots.clear();
  const int order = nu->orderu;
  const int n = nu->pntsu;
  if (nu->knotsu == nullptr || (nu->flagu & CU_NURB_CYCLIC) != 0 || order < 2 || order > n ||
      KNOTSU(nu) != n + order)
  {
    return;
  }
  const float *K = nu->knotsu;
  const float k0 = K[order - 1];
  const float k1 = K[n];
  if (!(k1 - k0 > 1.0e-8f)) {
    return;
  }
  const float eps = 1.0e-5f * (k1 - k0);
  for (int i = 0; i < order; i++) {
    if (fabsf(K[i] - k0) > eps || fabsf(K[n + i] - k1) > eps) {
      return;
    }
  }
  cap.order = order;
  cap.knots.resize(n + order);
  for (int i = 0; i < n + order; i++) {
    cap.knots[i] = clamp_f((K[i] - k0) / (k1 - k0), 0.0f, 1.0f);
  }
}

static void cap_knots_copy(const CenterCap &from, CenterCap &to)
{
  if (from.order >= 2 && int(from.knots.size()) == int(to.pos.size()) + from.order) {
    to.order = from.order;
    to.knots = from.knots;
  }
  else {
    to.order = 0;
    to.knots.clear();
  }
}

bool fill_cap(
    Object *ob, const Nurb *nu, const int v_bound, const int v_in, const int v_in2, CenterCap &cap)
{
  if (nu == nullptr || nu->bp == nullptr || nu->pntsu < 2 || v_bound < 0 || v_in < 0 ||
      v_in >= nu->pntsv)
  {
    return false;
  }
  float mat[4][4];
  BKE_object_to_mat4(ob, mat);
  cap.pos.resize(nu->pntsu);
  cap.into.resize(nu->pntsu);
  cap.row2.resize(nu->pntsu);
  for (int u = 0; u < nu->pntsu; u++) {
    float bound[3], inner[3];
    copy_v3_v3(bound, nu->bp[v_bound * nu->pntsu + u].vec);
    copy_v3_v3(inner, nu->bp[v_in * nu->pntsu + u].vec);
    mul_m4_v3(mat, bound);
    mul_m4_v3(mat, inner);
    copy_v3_v3(cap.pos[u].v, bound);
    sub_v3_v3v3(cap.into[u].v, bound, inner);
    if (v_in2 >= 0 && v_in2 < nu->pntsv) {
      float deeper[3];
      copy_v3_v3(deeper, nu->bp[v_in2 * nu->pntsu + u].vec);
      mul_m4_v3(mat, deeper);
      /* 4*B0 - 4*B1 + B2 keeps the second derivative when row 1 is B0 + into. */
      copy_v3_v3(cap.row2[u].v, bound);
      mul_v3_fl(cap.row2[u].v, 4.0f);
      madd_v3_v3fl(cap.row2[u].v, inner, -4.0f);
      add_v3_v3(cap.row2[u].v, deeper);
    }
    else {
      copy_v3_v3(cap.row2[u].v, bound);
    }
  }
  cap_knots_from(nu, cap);
  return true;
}

/* row2 = 4*B0 - 4*B1 + B2 = B2 - 4*B1 + 4*B0. The madd above does bound + deeper - 4*inner +
 * 3*bound. */
static const Vec3 &cap_end(const CenterCap &cap, const bool rev, const bool tail)
{
  const int index = (rev != tail) ? int(cap.pos.size()) - 1 : 0;
  return cap.pos[index];
}

/* `end_factor` is the cross derivative per unit of handle at that end of the knots:
 * the degree for one Bezier span, more when the first span is shorter. */
static float center_handle_scale(const CenterCap &here,
                                 const CenterCap &opposite,
                                 const float end_factor,
                                 const float tangent_scale)
{
  const int n = int(here.pos.size());
  if (n < 1 || !(end_factor > 0.0f)) {
    return 0.0f;
  }
  float width = 0.0f;
  float hand = 0.0f;
  for (int i = 0; i < n; i++) {
    const int k = min_ii(i, int(opposite.pos.size()) - 1);
    width += len_v3v3(here.pos[i].v, opposite.pos[k].v);
    hand += len_v3(here.into[i].v);
  }
  width /= float(n);
  hand /= float(n);
  if (!(hand > 1.0e-8f)) {
    return 0.0f;
  }
  /* Same fraction of the gap used by the blend handles. Longer rail tangents
   * fold a small center, so the direction is kept and the length is shortened. */
  const float target = width * tangent_scale / end_factor;
  return min_ff(1.0f, target / hand);
}

static Nurb *nurb_from_sides(CenterCap side[4],
                             const int continuity,
                             const int cross_order,
                             const float tangent_scale,
                             float &r_gap,
                             const char **r_err);

static Nurb *nurb_from_sides(CenterCap side[4],
                             const int continuity,
                             const int cross_order,
                             const float tangent_scale,
                             float &r_gap,
                             const char **r_err);

Nurb *build_center_surface(CenterCap caps[4][2],
                           const int continuity,
                           const int cross_order,
                           const float tangent_scale,
                           float &r_gap,
                           const char **r_err)
{
  float best = 1.0e30f;
  int best_mask = -1;
  int best_order[4] = {0, 1, 2, 3};
  int best_rev = 0;
  for (int mask = 0; mask < 16; mask++) {
    int count = caps[0][mask & 1].pos.size();
    bool same = count >= 2;
    for (int i = 1; i < 4; i++) {
      if (int(caps[i][(mask >> i) & 1].pos.size()) != count) {
        same = false;
      }
    }
    if (!same) {
      continue;
    }
    int order[4] = {0, 1, 2, 3};
    do {
      for (int rev = 0; rev < 16; rev++) {
        float gaps = 0.0f;
        float mid[4][3];
        for (int k = 0; k < 4; k++) {
          const CenterCap &cap = caps[order[k]][(mask >> order[k]) & 1];
          const bool rk = (rev & (1 << k)) != 0;
          const CenterCap &next = caps[order[(k + 1) % 4]][(mask >> order[(k + 1) % 4]) & 1];
          const bool rn = (rev & (1 << ((k + 1) % 4))) != 0;
          gaps += len_v3v3(cap_end(cap, rk, true).v, cap_end(next, rn, false).v);
          zero_v3(mid[k]);
          for (const Vec3 &p : cap.pos) {
            add_v3_v3(mid[k], p.v);
          }
          mul_v3_fl(mid[k], 1.0f / float(count));
        }
        float cen[3] = {0.0f, 0.0f, 0.0f};
        for (int k = 0; k < 4; k++) {
          add_v3_v3(cen, mid[k]);
        }
        mul_v3_fl(cen, 0.25f);
        float radius = 0.0f;
        for (int k = 0; k < 4; k++) {
          radius = max_ff(radius, len_v3v3(cen, mid[k]));
        }
        const float score = gaps * 10.0f + radius;
        if (score < best) {
          best = score;
          best_mask = mask;
          best_rev = rev;
          for (int k = 0; k < 4; k++) {
            best_order[k] = order[k];
          }
        }
      }
    } while (std::next_permutation(order, order + 4));
  }
  if (best_mask < 0) {
    *r_err = "The four blend ends do not form a center loop";
    return nullptr;
  }
  CenterCap side[4];
  for (int k = 0; k < 4; k++) {
    side[k] = caps[best_order[k]][(best_mask >> best_order[k]) & 1];
    if ((best_rev & (1 << k)) != 0) {
      reverse_cap(side[k]);
    }
  }
  /* Chain walks south, east, north, west. North and west need to run with U and V. */
  reverse_cap(side[2]);
  reverse_cap(side[3]);
  return nurb_from_sides(side, continuity, cross_order, tangent_scale, r_gap, r_err);
}

/* Polynomial spans of an open knot vector. */
static int knot_spans(const float *knots, const int pnts, const int order)
{
  int spans = 0;
  for (int k = order - 1; k < pnts; k++) {
    if (knots[k + 1] > knots[k]) {
      spans++;
    }
  }
  return max_ii(spans, 1);
}

/**
 * Dense exact samples of a center net refitted as a cubic in both directions.
 * Null unless both directions fit, so the caller keeps its exact net.
 */
static Nurb *center_cubic_fit(const Nurb *net)
{
  float u0 = 0.0f, u1 = 1.0f, v0 = 0.0f, v1 = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(net), &u0, &u1, &v0, &v1);
  const int mu = bke::nurbs_fit::dense_sample_count(
      knot_spans(net->knotsu, net->pntsu, net->orderu));
  const int mv = bke::nurbs_fit::dense_sample_count(
      knot_spans(net->knotsv, net->pntsv, net->orderv));
  Nurb *grid = ed_nurb_new_surface(mu, mv, 2, 2, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (grid == nullptr) {
    return nullptr;
  }
  Array<float> params_u(mu), params_v(mv);
  for (int i = 0; i < mu; i++) {
    params_u[i] = float(i) / float(mu - 1);
  }
  for (int j = 0; j < mv; j++) {
    params_v[j] = float(j) / float(mv - 1);
  }
  Vector<float3> pts;
  pts.reserve(int64_t(mu) * mv);
  for (int j = 0; j < mv; j++) {
    for (int i = 0; i < mu; i++) {
      EdNurbDeriv3 d;
      const float u = u0 + params_u[i] * (u1 - u0);
      const float v = v0 + params_v[j] * (v1 - v0);
      if (!ED_nurb_eval_surface_d3(net, u, v, &d)) {
        BKE_nurb_free(grid);
        return nullptr;
      }
      BPoint *bp = &grid->bp[j * mu + i];
      copy_v3_v3(bp->vec, d.point);
      bp->vec[3] = 1.0f;
      pts.append(float3(d.point));
    }
  }
  bke::nurbs_fit::FitStats stats_u, stats_v;
  Nurb *fit = bke::nurbs_fit::fit_surface(*grid,
                                          params_u,
                                          params_v,
                                          bke::nurbs_fit::default_order,
                                          bke::nurbs_fit::tolerance_from_points(pts),
                                          bke::nurbs_fit::max_fit_rows,
                                          &stats_u,
                                          &stats_v);
  BKE_nurb_free(grid);
  if (fit == nullptr) {
    return nullptr;
  }
  if (fit->orderu != bke::nurbs_fit::default_order ||
      fit->orderv != bke::nurbs_fit::default_order || !BKE_nurb_check_valid_uv(fit))
  {
    BKE_nurb_free(fit);
    return nullptr;
  }
  fit->resolu = short(bke::nurbs_fit::display_resolution(stats_u));
  fit->resolv = short(bke::nurbs_fit::display_resolution(stats_v));
  return fit;
}

static Nurb *nurb_from_sides(CenterCap side[4],
                             const int continuity,
                             const int cross_order,
                             const float tangent_scale,
                             float &r_gap,
                             const char **r_err)
{
  const int n = int(side[0].pos.size());
  if ((continuity >= 1 && n < 4) || (continuity >= 2 && n < 6)) {
    *r_err = "The blend edges do not have enough control points for this continuity";
    return nullptr;
  }
  r_gap = 0.0f;
  r_gap = max_ff(r_gap, len_v3v3(side[0].pos[0].v, side[3].pos[0].v));
  r_gap = max_ff(r_gap, len_v3v3(side[0].pos[n - 1].v, side[1].pos[0].v));
  r_gap = max_ff(r_gap, len_v3v3(side[2].pos[0].v, side[3].pos[n - 1].v));
  r_gap = max_ff(r_gap, len_v3v3(side[2].pos[n - 1].v, side[1].pos[n - 1].v));

  /* When the four caps share the order and knots of their source rows, the center
   * uses them too, so its boundary rows are the blend edges themselves. Otherwise the
   * caps are read as one Bezier span of their point count. */
  bool shared = side[0].order >= 2 && side[0].order <= min_ii(n, NURBS_MAX_ORDER) &&
                int(side[0].knots.size()) == n + side[0].order;
  for (int k = 1; k < 4 && shared; k++) {
    if (side[k].order != side[0].order || side[k].knots.size() != side[0].knots.size()) {
      shared = false;
      break;
    }
    for (int i = 0; i < int(side[0].knots.size()); i++) {
      if (fabsf(side[k].knots[i] - side[0].knots[i]) > 1.0e-4f) {
        shared = false;
        break;
      }
    }
  }
  const int order = shared ? side[0].order : clamp_i(cross_order, 2, min_ii(n, NURBS_MAX_ORDER));
  Nurb *nu = ed_nurb_new_surface(
      n, n, short(order), short(order), CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (nu == nullptr) {
    *r_err = "Could not allocate the center surface";
    return nullptr;
  }
  if (shared) {
    /* Uniform clamped knots already match; anything else is stored as custom knots. */
    auto apply_knots = [&](float *knots, eNurbKnotFlag &flag) {
      const float k0 = knots[order - 1];
      const float k1 = knots[n];
      bool same = k1 > k0;
      for (int i = 0; i < n + order && same; i++) {
        same = fabsf((knots[i] - k0) / (k1 - k0) - side[0].knots[i]) <= 1.0e-4f;
      }
      if (!same) {
        std::copy_n(side[0].knots.data(), n + order, knots);
        flag = eNurbKnotFlag(int(flag) | int(CU_NURB_CUSTOM));
      }
    };
    apply_knots(nu->knotsu, nu->flagu);
    apply_knots(nu->knotsv, nu->flagv);
  }
  Vector<Vec3> grid(int64_t(n) * n);
  auto at = [&](int u, int v) -> Vec3 & { return grid[int64_t(v) * n + u]; };
  for (int v = 0; v < n; v++) {
    const float fv = (n == 1) ? 0.0f : float(v) / float(n - 1);
    for (int u = 0; u < n; u++) {
      const float fu = (n == 1) ? 0.0f : float(u) / float(n - 1);
      float p[3];
      interp_v3_v3v3(p, side[0].pos[u].v, side[2].pos[u].v, fv);
      float q[3];
      interp_v3_v3v3(q, side[3].pos[v].v, side[1].pos[v].v, fu);
      add_v3_v3(p, q);
      float c00[3], c10[3];
      interp_v3_v3v3(c00, side[0].pos[0].v, side[2].pos[0].v, fv);
      interp_v3_v3v3(c10, side[0].pos[n - 1].v, side[2].pos[n - 1].v, fv);
      float corner[3];
      interp_v3_v3v3(corner, c00, c10, fu);
      sub_v3_v3(p, corner);
      copy_v3_v3(at(u, v).v, p);
    }
  }
  for (int u = 0; u < n; u++) {
    copy_v3_v3(at(u, 0).v, side[0].pos[u].v);
    copy_v3_v3(at(u, n - 1).v, side[2].pos[u].v);
  }
  for (int v = 0; v < n; v++) {
    copy_v3_v3(at(0, v).v, side[3].pos[v].v);
    copy_v3_v3(at(n - 1, v).v, side[1].pos[v].v);
  }
  auto row_locked = [&](int v) {
    if (continuity >= 1 && (v == 1 || v == n - 2)) {
      return true;
    }
    if (continuity >= 2 && (v == 2 || v == n - 3)) {
      return true;
    }
    return false;
  };
  auto col_locked = [&](int u) {
    if (continuity >= 1 && (u == 1 || u == n - 2)) {
      return true;
    }
    if (continuity >= 2 && (u == 2 || u == n - 3)) {
      return true;
    }
    return false;
  };
  /* Cross derivative per unit of row 1 offset at either end of the 0-1 domain. */
  auto end_factor = [&](const float *knots, const bool at_end) {
    const int p = max_ii(order - 1, 1);
    const float dom = knots[n] - knots[order - 1];
    const float span = at_end ? (knots[n + order - 2] - knots[n - 1]) : (knots[order] - knots[1]);
    return (span > 1.0e-8f && dom > 1.0e-8f) ? float(p) * dom / span : float(p);
  };
  const float scale_s = center_handle_scale(
      side[0], side[2], end_factor(nu->knotsv, false), tangent_scale);
  const float scale_n = center_handle_scale(
      side[2], side[0], end_factor(nu->knotsv, true), tangent_scale);
  const float scale_w = center_handle_scale(
      side[3], side[1], end_factor(nu->knotsu, false), tangent_scale);
  const float scale_e = center_handle_scale(
      side[1], side[3], end_factor(nu->knotsu, true), tangent_scale);
  auto place_row1 = [&](int u, int v, const CenterCap &cap, int index, float scale) {
    copy_v3_v3(at(u, v).v, cap.pos[index].v);
    madd_v3_v3fl(at(u, v).v, cap.into[index].v, scale);
  };
  auto place_row2 = [&](int u, int v, const CenterCap &cap, int index, float scale) {
    /* Stored row2 is the unscaled cubic 4*B0 - 4*B1 + B2. Rebuild it at this scale. */
    const float *b0 = cap.pos[index].v;
    const float *e1 = cap.into[index].v;
    float e2[3];
    sub_v3_v3v3(e2, cap.row2[index].v, b0);
    madd_v3_v3fl(e2, e1, -2.0f);
    float p[3];
    copy_v3_v3(p, b0);
    madd_v3_v3fl(p, e1, 2.0f * scale);
    madd_v3_v3fl(p, e2, scale * scale);
    copy_v3_v3(at(u, v).v, p);
  };
  if (continuity >= 1) {
    for (int u = 1; u < n - 1; u++) {
      place_row1(u, 1, side[0], u, scale_s);
      place_row1(u, n - 2, side[2], u, scale_n);
    }
    for (int v = 1; v < n - 1; v++) {
      if (row_locked(v)) {
        continue;
      }
      place_row1(1, v, side[3], v, scale_w);
      place_row1(n - 2, v, side[1], v, scale_e);
    }
  }
  if (continuity >= 2) {
    for (int u = 1; u < n - 1; u++) {
      place_row2(u, 2, side[0], u, scale_s);
      place_row2(u, n - 3, side[2], u, scale_n);
    }
    for (int v = 1; v < n - 1; v++) {
      if (row_locked(v)) {
        continue;
      }
      place_row2(2, v, side[3], v, scale_w);
      place_row2(n - 3, v, side[1], v, scale_e);
    }
  }
  for (int v = 1; v < n - 1; v++) {
    for (int u = 1; u < n - 1; u++) {
      if (row_locked(v) || col_locked(u)) {
        continue;
      }
      {
        /* Coons value was wiped. Rebuild from the boundary rows already stored. */
        const float fu = float(u) / float(n - 1);
        const float fv = float(v) / float(n - 1);
        float p[3];
        interp_v3_v3v3(p, at(u, 0).v, at(u, n - 1).v, fv);
        float q[3];
        interp_v3_v3v3(q, at(0, v).v, at(n - 1, v).v, fu);
        add_v3_v3(p, q);
        float c0[3], c1[3], corner[3];
        interp_v3_v3v3(c0, at(0, 0).v, at(0, n - 1).v, fv);
        interp_v3_v3v3(c1, at(n - 1, 0).v, at(n - 1, n - 1).v, fv);
        interp_v3_v3v3(corner, c0, c1, fu);
        sub_v3_v3(p, corner);
        copy_v3_v3(at(u, v).v, p);
      }
    }
  }
  for (int v = 0; v < n; v++) {
    for (int u = 0; u < n; u++) {
      BPoint *bp = &nu->bp[v * nu->pntsu + u];
      copy_v3_v3(bp->vec, at(u, v).v);
      bp->vec[3] = 1.0f;
    }
  }
  if (!BKE_nurb_check_valid_uv(nu)) {
    BKE_nurb_free(nu);
    *r_err = "The center surface is not a valid NURBS";
    return nullptr;
  }
  nu->resolu = 24;
  nu->resolv = 24;
  if (order != bke::nurbs_fit::default_order) {
    /* Bezier caps of a higher order: the exact net stays when the cubic misses. */
    if (Nurb *fit = center_cubic_fit(nu)) {
      BKE_nurb_free(nu);
      nu = fit;
    }
  }
  return nu;
}

static void diagonal_cap(const CenterCap &from_end,
                         const CenterCap &to_start,
                         const CenterCap *shape_a,
                         const CenterCap *shape_b,
                         const CenterCap *shape_c,
                         CenterCap &diag)
{
  const int n = int(from_end.pos.size());
  const float *a = from_end.pos[n - 1].v;
  const float *b = to_start.pos[0].v;
  diag.pos.resize(n);
  diag.into.resize(n);
  diag.row2.resize(n);
  float cen[3] = {0.0f, 0.0f, 0.0f};
  int count = 0;
  const CenterCap *shapes[3] = {shape_a, shape_b, shape_c};
  for (int s = 0; s < 3; s++) {
    for (const Vec3 &p : shapes[s]->pos) {
      add_v3_v3(cen, p.v);
      count++;
    }
  }
  if (count > 0) {
    mul_v3_fl(cen, 1.0f / float(count));
  }
  for (int i = 0; i < n; i++) {
    const float t = (n == 1) ? 0.0f : float(i) / float(n - 1);
    interp_v3_v3v3(diag.pos[i].v, a, b, t);
    sub_v3_v3v3(diag.into[i].v, cen, diag.pos[i].v);
    copy_v3_v3(diag.row2[i].v, diag.pos[i].v);
    madd_v3_v3fl(diag.row2[i].v, diag.into[i].v, 2.0f);
  }
  /* A straight row, so it takes the knots of the caps it closes. */
  cap_knots_copy(from_end, diag);
}

bool build_hex_centers(CenterCap caps[6][2],
                       const int continuity,
                       const int cross_order,
                       const float tangent_scale,
                       Nurb **r_a,
                       Nurb **r_b,
                       float &r_gap,
                       const char **r_err)
{
  float best = 1.0e30f;
  int best_mask = -1;
  int best_rev = 0;
  int best_rest[5] = {1, 2, 3, 4, 5};
  int rest[5] = {1, 2, 3, 4, 5};
  do {
    for (int mask = 0; mask < 64; mask++) {
      int count = int(caps[0][mask & 1].pos.size());
      bool same = count >= 2;
      for (int i = 1; i < 6; i++) {
        if (int(caps[i][(mask >> i) & 1].pos.size()) != count) {
          same = false;
        }
      }
      if (!same) {
        continue;
      }
      const int order[6] = {0, rest[0], rest[1], rest[2], rest[3], rest[4]};
      for (int rev = 0; rev < 64; rev++) {
        float gaps = 0.0f;
        float cen[3] = {0.0f, 0.0f, 0.0f};
        float mid[6][3];
        for (int k = 0; k < 6; k++) {
          const CenterCap &cap = caps[order[k]][(mask >> order[k]) & 1];
          const bool rk = (rev & (1 << k)) != 0;
          const int nk = (k + 1) % 6;
          const CenterCap &next = caps[order[nk]][(mask >> order[nk]) & 1];
          const bool rn = (rev & (1 << nk)) != 0;
          gaps += len_v3v3(cap_end(cap, rk, true).v, cap_end(next, rn, false).v);
          zero_v3(mid[k]);
          for (const Vec3 &p : cap.pos) {
            add_v3_v3(mid[k], p.v);
          }
          mul_v3_fl(mid[k], 1.0f / float(count));
          add_v3_v3(cen, mid[k]);
        }
        mul_v3_fl(cen, 1.0f / 6.0f);
        float radius = 0.0f;
        for (int k = 0; k < 6; k++) {
          radius = max_ff(radius, len_v3v3(cen, mid[k]));
        }
        const float score = gaps * 10.0f + radius;
        if (score < best) {
          best = score;
          best_mask = mask;
          best_rev = rev;
          for (int i = 0; i < 5; i++) {
            best_rest[i] = rest[i];
          }
        }
      }
    }
  } while (std::next_permutation(rest, rest + 5));
  if (best_mask < 0) {
    *r_err = "The six blend ends do not form a center loop";
    return false;
  }
  const int order[6] = {0, best_rest[0], best_rest[1], best_rest[2], best_rest[3], best_rest[4]};
  CenterCap chain[6];
  for (int k = 0; k < 6; k++) {
    chain[k] = caps[order[k]][(best_mask >> order[k]) & 1];
    if ((best_rev & (1 << k)) != 0) {
      reverse_cap(chain[k]);
    }
  }
  CenterCap diag_a;
  diagonal_cap(chain[2], chain[0], &chain[0], &chain[1], &chain[2], diag_a);
  CenterCap quad_a[4] = {chain[0], chain[1], chain[2], diag_a};
  reverse_cap(quad_a[2]);
  reverse_cap(quad_a[3]);
  float gap_a = 0.0f;
  Nurb *nu_a = nurb_from_sides(quad_a, continuity, cross_order, tangent_scale, gap_a, r_err);
  if (nu_a == nullptr) {
    return false;
  }
  CenterCap diag_b;
  diagonal_cap(chain[5], chain[3], &chain[3], &chain[4], &chain[5], diag_b);
  CenterCap quad_b[4] = {chain[3], chain[4], chain[5], diag_b};
  reverse_cap(quad_b[2]);
  reverse_cap(quad_b[3]);
  float gap_b = 0.0f;
  Nurb *nu_b = nurb_from_sides(quad_b, continuity, cross_order, tangent_scale, gap_b, r_err);
  if (nu_b == nullptr) {
    BKE_nurb_free(nu_a);
    return false;
  }
  *r_a = nu_a;
  *r_b = nu_b;
  r_gap = max_ff(gap_a, gap_b);
  return true;
}

static void elevate_curve(Vector<Vec3> &pts)
{
  const int degree = int(pts.size()) - 1;
  if (degree < 1) {
    return;
  }
  Vector<Vec3> out(pts.size() + 1);
  copy_v3_v3(out[0].v, pts[0].v);
  copy_v3_v3(out[degree + 1].v, pts[degree].v);
  for (int i = 1; i <= degree; i++) {
    const float t = float(i) / float(degree + 1);
    interp_v3_v3v3(out[i].v, pts[i].v, pts[i - 1].v, t);
  }
  pts = std::move(out);
}

static void elevate_cap(CenterCap &cap)
{
  elevate_curve(cap.pos);
  elevate_curve(cap.into);
  elevate_curve(cap.row2);
  /* Elevation reads the points as one Bezier span. */
  cap.order = 0;
  cap.knots.clear();
}

bool unify_cap_counts(CenterCap caps[][2], const int nsurf, const char **r_err)
{
  int target = 0;
  for (int i = 0; i < nsurf; i++) {
    for (int end = 0; end < 2; end++) {
      target = max_ii(target, int(caps[i][end].pos.size()));
    }
  }
  if (target != 4 && target != 6) {
    *r_err = "Center edges do not share a control count";
    return false;
  }
  for (int i = 0; i < nsurf; i++) {
    for (int end = 0; end < 2; end++) {
      while (int(caps[i][end].pos.size()) < target) {
        const int n = int(caps[i][end].pos.size());
        if (n != 4 && n != 5) {
          *r_err = "Center edges do not share a control count";
          return false;
        }
        elevate_cap(caps[i][end]);
      }
    }
  }
  return true;
}

static void diagonal_between(const float a[3],
                             const float b[3],
                             const int n,
                             const CenterCap *s0,
                             const CenterCap *s1,
                             const CenterCap *s2,
                             CenterCap &diag)
{
  diag.pos.resize(n);
  diag.into.resize(n);
  diag.row2.resize(n);
  float cen[3] = {0.0f, 0.0f, 0.0f};
  int count = 0;
  const CenterCap *shapes[3] = {s0, s1, s2};
  for (int s = 0; s < 3; s++) {
    if (shapes[s] == nullptr) {
      continue;
    }
    for (const Vec3 &p : shapes[s]->pos) {
      add_v3_v3(cen, p.v);
      count++;
    }
  }
  if (count > 0) {
    mul_v3_fl(cen, 1.0f / float(count));
  }
  for (int i = 0; i < n; i++) {
    const float t = (n == 1) ? 0.0f : float(i) / float(n - 1);
    interp_v3_v3v3(diag.pos[i].v, a, b, t);
    sub_v3_v3v3(diag.into[i].v, cen, diag.pos[i].v);
    copy_v3_v3(diag.row2[i].v, diag.pos[i].v);
    madd_v3_v3fl(diag.row2[i].v, diag.into[i].v, 2.0f);
  }
  /* A straight row, so it takes the knots of the caps it closes. */
  if (s0 != nullptr) {
    cap_knots_copy(*s0, diag);
  }
  else {
    diag.order = 0;
    diag.knots.clear();
  }
}

static Nurb *quad_chain(CenterCap c0,
                        CenterCap c1,
                        CenterCap c2,
                        CenterCap diag,
                        const int continuity,
                        const int cross_order,
                        const float tangent_scale,
                        float &gap,
                        const char **r_err)
{
  CenterCap side[4] = {c0, c1, c2, diag};
  reverse_cap(side[2]);
  reverse_cap(side[3]);
  return nurb_from_sides(side, continuity, cross_order, tangent_scale, gap, r_err);
}

static bool greedy_chain(CenterCap caps[][2], const int nsurf, CenterCap chain[8], float &r_gap)
{
  float best = 1.0e30f;
  CenterCap best_chain[8];
  for (int s = 0; s < nsurf; s++) {
    for (int send = 0; send < 2; send++) {
      for (int srev = 0; srev < 2; srev++) {
        bool used[8] = {false, false, false, false, false, false, false, false};
        used[s] = true;
        CenterCap cur[8];
        cur[0] = caps[s][send];
        if (srev != 0) {
          reverse_cap(cur[0]);
        }
        float gaps = 0.0f;
        bool ok = true;
        for (int k = 1; k < nsurf; k++) {
          float nearest = 1.0e30f;
          int pick = -1;
          int pick_end = 0;
          int pick_rev = 0;
          const float *tail = cur[k - 1].pos[cur[k - 1].pos.size() - 1].v;
          for (int i = 0; i < nsurf; i++) {
            if (used[i]) {
              continue;
            }
            for (int end = 0; end < 2; end++) {
              for (int rev = 0; rev < 2; rev++) {
                CenterCap tmp = caps[i][end];
                if (rev != 0) {
                  reverse_cap(tmp);
                }
                const float dist = len_v3v3(tail, tmp.pos[0].v);
                if (dist < nearest) {
                  nearest = dist;
                  pick = i;
                  pick_end = end;
                  pick_rev = rev;
                }
              }
            }
          }
          if (pick < 0) {
            ok = false;
            break;
          }
          used[pick] = true;
          cur[k] = caps[pick][pick_end];
          if (pick_rev != 0) {
            reverse_cap(cur[k]);
          }
          gaps += nearest;
        }
        if (!ok) {
          continue;
        }
        gaps += len_v3v3(cur[nsurf - 1].pos[cur[nsurf - 1].pos.size() - 1].v, cur[0].pos[0].v);
        if (gaps < best) {
          best = gaps;
          for (int k = 0; k < nsurf; k++) {
            best_chain[k] = cur[k];
          }
        }
      }
    }
  }
  if (!(best < 1.0e20f)) {
    return false;
  }
  for (int k = 0; k < nsurf; k++) {
    chain[k] = best_chain[k];
  }
  r_gap = best;
  return true;
}

bool build_oct_centers(CenterCap caps[8][2],
                       const int continuity,
                       const int cross_order,
                       const float tangent_scale,
                       Nurb **r_a,
                       Nurb **r_b,
                       Nurb **r_c,
                       float &r_gap,
                       const char **r_err)
{
  CenterCap chain[8];
  float chain_gap = 0.0f;
  if (!greedy_chain(caps, 8, chain, chain_gap)) {
    *r_err = "The blend ends do not form a center loop";
    return false;
  }
  const int n = int(chain[0].pos.size());
  CenterCap diag_a;
  diagonal_between(
      chain[2].pos[n - 1].v, chain[0].pos[0].v, n, &chain[0], &chain[1], &chain[2], diag_a);
  float gap_a = 0.0f;
  Nurb *nu_a = quad_chain(
      chain[0], chain[1], chain[2], diag_a, continuity, cross_order, tangent_scale, gap_a, r_err);
  if (nu_a == nullptr) {
    return false;
  }
  CenterCap chord;
  diagonal_between(
      chain[0].pos[0].v, chain[2].pos[n - 1].v, n, &chain[3], &chain[4], &chain[3], chord);
  CenterCap diag_b;
  diagonal_between(
      chain[4].pos[n - 1].v, chain[0].pos[0].v, n, &chain[3], &chain[4], &chord, diag_b);
  float gap_b = 0.0f;
  Nurb *nu_b = quad_chain(
      chord, chain[3], chain[4], diag_b, continuity, cross_order, tangent_scale, gap_b, r_err);
  if (nu_b == nullptr) {
    BKE_nurb_free(nu_a);
    return false;
  }
  CenterCap diag_c;
  diagonal_between(
      chain[7].pos[n - 1].v, chain[5].pos[0].v, n, &chain[5], &chain[6], &chain[7], diag_c);
  float gap_c = 0.0f;
  Nurb *nu_c = quad_chain(
      chain[5], chain[6], chain[7], diag_c, continuity, cross_order, tangent_scale, gap_c, r_err);
  if (nu_c == nullptr) {
    BKE_nurb_free(nu_a);
    BKE_nurb_free(nu_b);
    return false;
  }
  *r_a = nu_a;
  *r_b = nu_b;
  *r_c = nu_c;
  r_gap = max_ff(chain_gap, max_ff(gap_a, max_ff(gap_b, gap_c)));
  return true;
}

}  // namespace blender::surface_match
