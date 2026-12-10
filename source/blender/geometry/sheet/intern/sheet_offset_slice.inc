/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Where a moved carrier meets a free patch next to it, one point at a time (L3.1 of
 * memo/local_edit_core_plan.md). An offset knows the edge it moves: its samples are the seeds,
 * its tangents the directions, the stretch between its two ends the range. Each new point is the
 * meeting of the carrier and the patch in the plane through an old sample across the edge there:
 * two equations in the parameters of the patch, solved by Newton from the sample's stored UV.
 * There is no start to find and no branch to choose, so a tracer that marches on its own steps
 * is not needed, and the points are on both surfaces to the precision of the evaluator.
 *
 * Each point says how it went: Ready, NoMeet (the meeting lies off the patch, or nowhere near),
 * or Tangent (the carrier and the patch are tangent there, so the plane across the edge does not
 * pick one point), with the rank of the two equations and the residual.
 * Part of sheet_offset.inc; included there in the order the code runs.
 */

struct KSlice {
  KSliceState state = KSliceState::NoMeet;
  float3 point{0.0f};
  /** Normalized parameters on the patch. */
  float2 uv{0.0f};
  int rank = 0;
  float residual = 1.0e30f;
};

/** Signed distance from `p` to `law` and its gradient: a plane, or a cylinder or cone measured
 * along its normal away from the axis. */
static float k_law_signed(const KPlane &law, const float3 &p, float3 &r_grad)
{
  if (!law.cylinder) {
    r_grad = math::normalize(law.n);
    return math::dot(p - law.o, r_grad);
  }
  const float3 axis = math::normalize(law.axis);
  const float3 rel = p - law.o;
  const float h = math::dot(rel, axis);
  const float3 radial = rel - axis * h;
  const float rd = math::length(radial);
  const float norm = sqrtf(1.0f + law.slope * law.slope);
  if (rd < 1.0e-12f) {
    r_grad = float3(0.0f);
    return -law.radius_at(h) / norm;
  }
  r_grad = (radial / rd - axis * law.slope) / norm;
  return (rd - law.radius_at(h)) / norm;
}

/** #k_slice_meet from one start. */
static KSlice k_slice_newton(const KPlane &law,
                             const Nurb *nu,
                             const float3 &p,
                             const float3 &dir,
                             const float2 &seed,
                             const float tol)
{
  KSlice r;
  if (!is_face_nurb(nu) || math::length_squared(dir) < 1.0e-20f) {
    return r;
  }
  const float3 d = math::normalize(dir);
  const bool cyc[2] = {(nu->flagu & CU_NURB_CYCLIC) != 0, (nu->flagv & CU_NURB_CYCLIC) != 0};
  auto wrap = [&](float t, const int axis) {
    return cyc[axis] ? t - floorf(t) : std::clamp(t, 0.0f, 1.0f);
  };
  auto at = [&](const float u, const float v) {
    float q[3];
    sheet_face_point(nu, wrap(u, 0), wrap(v, 1), q);
    return float3(q);
  };
  constexpr float h = 1.0e-3f;
  float2 uv(wrap(seed.x, 0), wrap(seed.y, 1));
  float f1 = 0.0f, f2 = 0.0f;
  float3 s(0.0f), su(0.0f), sv(0.0f), g(0.0f);
  auto evaluate = [&]() {
    s = at(uv.x, uv.y);
    su = (at(uv.x + h, uv.y) - at(uv.x - h, uv.y)) / (2.0f * h);
    sv = (at(uv.x, uv.y + h) - at(uv.x, uv.y - h)) / (2.0f * h);
    f1 = k_law_signed(law, s, g);
    f2 = math::dot(d, s - p);
  };
  evaluate();
  bool pinned = false;
  for (int iter = 0; iter < 40; iter++) {
    const float a = math::dot(g, su), b = math::dot(g, sv);
    const float c = math::dot(d, su), e = math::dot(d, sv);
    const float det = a * e - b * c;
    const float scale = math::length(su) * math::length(sv);
    if (!(fabsf(det) > 1.0e-6f * scale)) {
      r.rank = (fabsf(a) + fabsf(b) > 1.0e-6f || fabsf(c) + fabsf(e) > 1.0e-6f) ? 1 : 0;
      break;
    }
    r.rank = 2;
    float du = (-f1 * e + f2 * b) / det;
    float dv = (-f2 * a + f1 * c) / det;
    /* Damp a step that would jump across the patch. */
    const float step = std::max(fabsf(du), fabsf(dv));
    if (step > 0.25f) {
      du *= 0.25f / step;
      dv *= 0.25f / step;
    }
    const float2 next(wrap(uv.x + du, 0), wrap(uv.y + dv, 1));
    pinned = (!cyc[0] && next.x != uv.x + du) || (!cyc[1] && next.y != uv.y + dv);
    uv = next;
    evaluate();
    if (std::max(fabsf(f1), fabsf(f2)) <= 1.0e-6f * (1.0f + math::length(s))) {
      break;
    }
  }
  r.point = s;
  r.uv = uv;
  r.residual = std::max(fabsf(f1), fabsf(f2));
  /* Touching where the two are tangent, or apart: the rank says the first, the residual the
   * second. */
  if (r.residual <= 0.1f * tol) {
    r.state = (r.rank < 2) ? KSliceState::Tangent : KSliceState::Ready;
  }
  else if (r.rank < 2 && !pinned && r.residual <= tol) {
    r.state = KSliceState::Tangent;
  }
  return r;
}

/**
 * The point where `law` meets the patch `nu` in the plane through `p` with normal `dir`, from the
 * normalized parameters `seed`. A parameter of an open direction stays in [0, 1]: a meeting past
 * the side of a free patch is no meeting on it.
 *
 * An edge between a moved carrier and a fillet that was tangent to it starts where the two are
 * tangent, and from there Newton cannot move. A few starts around the seed are tried too; of the
 * points that meet, the one nearest `p`.
 */
static KSlice k_slice_meet(const KPlane &law,
                           const Nurb *nu,
                           const float3 &p,
                           const float3 &dir,
                           const float2 &seed,
                           const float tol)
{
  KSlice best = k_slice_newton(law, nu, p, dir, seed, tol);
  if (best.state == KSliceState::Ready) {
    return best;
  }
  for (const float step : {0.05f, 0.15f, 0.3f}) {
    for (const float2 &shift :
         {float2(step, 0.0f), float2(-step, 0.0f), float2(0.0f, step), float2(0.0f, -step)})
    {
      const KSlice r = k_slice_newton(law, nu, p, dir, seed + shift, tol);
      const bool better = (r.state == KSliceState::Ready) ?
                              (best.state != KSliceState::Ready ||
                               math::distance(r.point, p) < math::distance(best.point, p)) :
                              (best.state != KSliceState::Ready && r.residual < best.residual);
      if (better) {
        best = r;
      }
    }
    if (best.state == KSliceState::Ready) {
      break;
    }
  }
  return best;
}

/** Where the line `p0 + t (p1 - p0)` meets the plane `law`, as `t`. */
static bool k_line_on_plane(const KPlane &law, const float3 &p0, const float3 &p1, float &r_t)
{
  const float3 n = math::normalize(law.n);
  const float den = math::dot(n, p1 - p0);
  if (fabsf(den) < 1.0e-12f) {
    return false;
  }
  r_t = math::dot(n, law.o - p0) / den;
  return true;
}

/**
 * Where the moved `law` meets the free face patch `nu`, near the old point `p` of the edge between
 * them that runs along `dir` there, with `seed` its UV on the patch. A ruled patch (the chamfer of
 * a rim) is met along its line through `p`, exactly, and also on the run-on past its side, which
 * the patch then grows to (#k_cover_ruled_face). Any other patch is met in the plane across the
 * edge (#k_slice_meet).
 */
static KSlice k_meet_free(const KPlane &law,
                          const Nurb *nu,
                          const float3 &p,
                          const float3 &dir,
                          const float2 &seed,
                          const float tol)
{
  KSlice r;
  if (!is_face_nurb(nu)) {
    return r;
  }
  if (const int axis = k_ruled_axis(nu); axis >= 0) {
    float2 uv;
    project_point(nu, p, nullptr, tol, uv);
    const float across = (axis == 1) ? uv.x : uv.y;
    float3 p0, p1;
    k_ruled_line(nu, axis, across, p0, p1);
    float t;
    const bool met = law.cylinder ? k_line_on_axial(law, p0, p1, (axis == 1) ? uv.y : uv.x, t) :
                                    k_line_on_plane(law, p0, p1, t);
    if (!met) {
      return r;
    }
    r.point = p0 + (p1 - p0) * t;
    r.uv = (axis == 1) ? float2(across, t) : float2(t, across);
    r.rank = 2;
    r.residual = k_law_distance(law, r.point);
    r.state = KSliceState::Ready;
    return r;
  }
  return k_slice_meet(law, nu, p, dir, seed, tol);
}

/** The UV of sample `i` of `curve` on the face of `edge`, or the middle of the patch. */
static float2 k_curve_uv_on(const CurveSheetCurve *curve, const CurveSheetEdge *edge, const int i)
{
  const int slot = (edge != nullptr) ? curve_slot_of(curve, edge->edge_id) : -1;
  const float *uv = (slot >= 0) ? curve_slot_uv(curve, slot) : nullptr;
  return (uv != nullptr) ? float2(&uv[size_t(i) * 2]) : float2(0.5f);
}

/** The direction of `curve` at sample `i`, from its neighbors. */
static float3 k_curve_tangent(const CurveSheetCurve *curve, const int i)
{
  const int n = curve->co_num;
  const bool closed = curve->vert_a_id == curve->vert_b_id && curve->vert_a_id != 0;
  int lo = i - 1, hi = i + 1;
  if (closed) {
    /* The last sample repeats the first. */
    lo = (i == 0) ? n - 2 : i - 1;
    hi = (i == n - 1) ? 1 : i + 1;
  }
  lo = std::clamp(lo, 0, n - 1);
  hi = std::clamp(hi, 0, n - 1);
  return curve_co(curve, hi) - curve_co(curve, lo);
}
