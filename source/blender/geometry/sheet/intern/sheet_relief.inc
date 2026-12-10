/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Relief: a pattern drawn flat, carried onto a face of another body (R2 of memo/relief_plan.md).
 * Part of sheet_kernel.cc; included last, after the kinds and the history.
 *
 * The pattern is a sheet body drawn with its base on the XY plane of its object and its height
 * along Z. Flow along a face puts X and Y on the face by arc length from an anchor, along the
 * two parameter lines of the face through it, and Z along the normal out of the target body:
 * `F(x, y, z) = S(phi(x, y)) + z N(phi(x, y))`. On a cylinder that is the isometric wrap; on a
 * face curved both ways it stretches away from the anchor, and says by how much.
 *
 * Each face of the pattern is sampled on its own parameter grid, mapped, and fitted again over
 * the same normalized parameters, so its trims and the sheet's topology stay what they were;
 * the sheet is then sewn again. The fit is held to a quarter of the sheet tolerance, so the two
 * faces along an edge, fitted apart, still meet within what the sew asks.
 */

/**
 * A length given in millimetres, in units of length `unit_scale` (#relief_unit_scale). Without
 * a unit system one unit is a millimetre.
 */
static float relief_mm(const float unit_scale, const float mm)
{
  if (!(unit_scale > 0.0f)) {
    return mm;
  }
  return float(bke::nurbs_seam::mm_to_units(double(mm), double(unit_scale)));
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name The face a pattern goes on
 * \{ */

static double3 relief_to_point(const float4x4 &m, const double3 &p)
{
  return double3(
      double(m[0][0]) * p.x + double(m[1][0]) * p.y + double(m[2][0]) * p.z + double(m[3][0]),
      double(m[0][1]) * p.x + double(m[1][1]) * p.y + double(m[2][1]) * p.z + double(m[3][1]),
      double(m[0][2]) * p.x + double(m[1][2]) * p.y + double(m[2][2]) * p.z + double(m[3][2]));
}

static double3 relief_to_dir(const float4x4 &m, const double3 &d)
{
  return double3(double(m[0][0]) * d.x + double(m[1][0]) * d.y + double(m[2][0]) * d.z,
                 double(m[0][1]) * d.x + double(m[1][1]) * d.y + double(m[2][1]) * d.z,
                 double(m[0][2]) * d.x + double(m[1][2]) * d.y + double(m[2][2]) * d.z);
}

/**
 * The jet of the target at normalized `uv`. A closed direction wraps; past the end of an open
 * one the point goes on along the tangent plane there, so the corner of a trimmed cap outside
 * its trim still lands somewhere near.
 */
void relief_jet(const ReliefTarget &target, const double2 &uv, ReliefJet &r)
{
  const Nurb *nu = target.nu;
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  const double ku = double(umax - umin), kv = double(vmax - vmin);
  double2 at = uv;
  for (int axis = 0; axis < 2; axis++) {
    at[axis] = target.cyclic[axis] ? at[axis] - floor(at[axis]) : std::clamp(at[axis], 0.0, 1.0);
  }
  double3 p, su, sv, suu, suv, svv;
  bke::nurbs_deriv::Deriv3<double> jet;
  if (bke::nurbs_deriv::eval_surface<double>(
          nu, double(umin) + ku * at.x, double(vmin) + kv * at.y, jet))
  {
    p = jet.point;
    su = jet.du * ku;
    sv = jet.dv * kv;
    suu = jet.duu * (ku * ku);
    suv = jet.duv * (ku * kv);
    svv = jet.dvv * (kv * kv);
  }
  else {
    float fp[3], fu[3], fv[3], fuu[3], fuv[3], fvv[3];
    BKE_nurb_eval_surface(const_cast<Nurb *>(nu),
                          float(double(umin) + ku * at.x),
                          float(double(vmin) + kv * at.y),
                          fp,
                          fu,
                          fv,
                          fuu,
                          fuv,
                          fvv);
    p = double3(float3(fp));
    su = double3(float3(fu)) * ku;
    sv = double3(float3(fv)) * kv;
    suu = double3(float3(fuu)) * (ku * ku);
    suv = double3(float3(fuv)) * (ku * kv);
    svv = double3(float3(fvv)) * (kv * kv);
  }
  if (!target.cyclic[0]) {
    p += su * (uv.x - at.x);
  }
  if (!target.cyclic[1]) {
    p += sv * (uv.y - at.y);
  }
  r.p = relief_to_point(target.to_world, p);
  r.su = relief_to_dir(target.to_world, su);
  r.sv = relief_to_dir(target.to_world, sv);
  r.suu = relief_to_dir(target.to_world, suu);
  r.suv = relief_to_dir(target.to_world, suv);
  r.svv = relief_to_dir(target.to_world, svv);
}

/**
 * Arc length along one parameter line of the target through the anchor: a length on the pattern
 * turned into a parameter of the face. On an open face it reaches the ends and goes on at the
 * speed there; on a closed one it reaches half way round either side.
 */
struct ReliefArc {
  Vector<double> t;
  Vector<double> s;
  double speed_lo = 1.0;
  double speed_hi = 1.0;
  bool cyclic = false;

  /** The parameter `len` from the anchor. False past half way round a closed face. */
  bool param(const double len, double &r_t) const
  {
    if (len < s.first()) {
      if (cyclic || speed_lo <= 0.0) {
        return false;
      }
      r_t = t.first() + (len - s.first()) / speed_lo;
      return true;
    }
    if (len > s.last()) {
      if (cyclic || speed_hi <= 0.0) {
        return false;
      }
      r_t = t.last() + (len - s.last()) / speed_hi;
      return true;
    }
    const int k = std::clamp(
        int(std::upper_bound(s.begin(), s.end(), len) - s.begin()) - 1, 0, int(s.size()) - 2);
    const double ds = s[k + 1] - s[k];
    r_t = (ds > 0.0) ? t[k] + (t[k + 1] - t[k]) * (len - s[k]) / ds : t[k];
    return true;
  }
};

static void relief_arc_build(const ReliefTarget &target,
                             const double2 &anchor,
                             const int axis,
                             ReliefArc &r)
{
  constexpr int n = 2048;
  r.cyclic = target.cyclic[axis];
  const double t0 = anchor[axis];
  const double lo = r.cyclic ? t0 - 0.5 : 0.0;
  const double hi = r.cyclic ? t0 + 0.5 : 1.0;
  r.t.resize(n + 1);
  r.s.resize(n + 1);
  double3 prev(0.0);
  double acc = 0.0;
  for (int k = 0; k <= n; k++) {
    double2 uv = anchor;
    uv[axis] = lo + (hi - lo) * double(k) / double(n);
    ReliefJet jet;
    relief_jet(target, uv, jet);
    if (k > 0) {
      acc += math::distance(jet.p, prev);
    }
    prev = jet.p;
    r.t[k] = uv[axis];
    r.s[k] = acc;
  }
  /* Measured from the anchor. */
  const double at = std::clamp((t0 - lo) / (hi - lo) * double(n), 0.0, double(n));
  const int k = std::min(int(at), n - 1);
  const double s0 = r.s[k] + (r.s[k + 1] - r.s[k]) * (at - double(k));
  for (double &s : r.s) {
    s -= s0;
  }
  ReliefJet end;
  double2 uv = anchor;
  uv[axis] = lo;
  relief_jet(target, uv, end);
  r.speed_lo = math::length(axis == 0 ? end.su : end.sv);
  uv[axis] = hi;
  relief_jet(target, uv, end);
  r.speed_hi = math::length(axis == 0 ? end.su : end.sv);
}

struct ReliefFlow {
  ReliefTarget target;
  ReliefArc arc[2];
  double2 anchor = double2(0.5);
  double2 center = double2(0.0);
  double cos_a = 1.0, sin_a = 0.0;
  double scale = 1.0;
  /** The heights: `scale`, or a scale of their own. */
  double zscale = 1.0;
  /** The way the pattern's X runs along the face's U, so the body keeps its handedness. */
  double flip_u = 1.0;
  /** Heights of the pattern, scaled, pushed into the body. */
  ReliefPush push;
  float4x4 to_pattern = float4x4::identity();
  /** Most the mapping stretched or shrank a length along the face, as a factor less one. */
  double stretch = 0.0;
  const char *why = nullptr;
};

static double relief_height(const ReliefFlow &f, const double z_in)
{
  return f.push.at(z_in * f.zscale);
}

static bool relief_uv(const ReliefFlow &f, const double2 &xy, double2 &r_uv)
{
  const double2 d = (xy - f.center) * f.scale;
  const double qx = f.cos_a * d.x - f.sin_a * d.y;
  const double qy = f.sin_a * d.x + f.cos_a * d.y;
  return f.arc[0].param(f.flip_u * qx, r_uv.x) && f.arc[1].param(qy, r_uv.y);
}

/**
 * Where the point `co` of the pattern (in its object's space) goes, in the same space. With
 * `check`, a pole, a fold of the offset and the stretch are looked at there.
 */
static bool relief_point(ReliefFlow &f, const float3 &co, const bool check, float3 &r_co)
{
  double2 uv;
  if (!relief_uv(f, double2(co.x, co.y), uv)) {
    f.why = "The pattern reaches more than half way round the face";
    return false;
  }
  ReliefJet jet;
  relief_jet(f.target, uv, jet);
  const double3 cross = math::cross(jet.su, jet.sv);
  const double area = math::length(cross);
  const double h = relief_height(f, double(co.z));
  if (area <=
      1.0e-9 * std::max(math::length_squared(jet.su) + math::length_squared(jet.sv), 1.0e-30))
  {
    f.why = "The pattern reaches a pole of the face, where it has no normal";
    return false;
  }
  const double3 n = cross / area * f.target.out;
  if (check) {
    /* The offset by h folds where 1 - h k reaches zero for a principal curvature k, measured
     * with the normal out of the body (a sphere seen from outside has k = -1 / R). */
    const double E = math::dot(jet.su, jet.su), F = math::dot(jet.su, jet.sv);
    const double G = math::dot(jet.sv, jet.sv);
    const double L = math::dot(jet.suu, n), M = math::dot(jet.suv, n), N = math::dot(jet.svv, n);
    const double det = std::max(E * G - F * F, 1.0e-30);
    const double mean = (E * N + G * L - 2.0 * F * M) / (2.0 * det);
    const double gauss = (L * N - M * M) / det;
    const double root = sqrt(std::max(mean * mean - gauss, 0.0));
    if (1.0 - h * (mean + root) < 0.05 || 1.0 - h * (mean - root) < 0.05) {
      f.why = "The relief is higher than the face is curved there: it would fold over itself";
      return false;
    }
    /* A length along U is laid down at the speed of the line through the anchor; here the face
     * moves at its own. Likewise along V. */
    ReliefJet on_u, on_v;
    relief_jet(f.target, double2(uv.x, f.anchor.y), on_u);
    relief_jet(f.target, double2(f.anchor.x, uv.y), on_v);
    const double su = math::length(jet.su) / std::max(math::length(on_u.su), 1.0e-30);
    const double sv = math::length(jet.sv) / std::max(math::length(on_v.sv), 1.0e-30);
    for (const double s : {su, sv}) {
      if (s > 0.0) {
        f.stretch = std::max(f.stretch, std::max(s, 1.0 / s) - 1.0);
      }
    }
  }
  r_co = float3(relief_to_point(f.to_pattern, jet.p + n * h));
  return true;
}

/** Normalized parameters to sample a direction of a pattern face at: every knot, and evenly
 * between them. A closed direction leaves out 1, which is 0 again. */
Vector<float> relief_params(const Nurb *nu, const int axis, const int per_span)
{
  const bool cyclic = ((axis == 0 ? nu->flagu : nu->flagv) & CU_NURB_CYCLIC) != 0;
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  const float lo = (axis == 0) ? umin : vmin;
  const float hi = (axis == 0) ? umax : vmax;
  const float *knots = (axis == 0) ? nu->knotsu : nu->knotsv;
  const int count = (axis == 0) ? KNOTSU(nu) : KNOTSV(nu);
  Vector<float> breaks = {0.0f, 1.0f};
  if (knots != nullptr && hi > lo) {
    for (int k = 0; k < count; k++) {
      const float t = (knots[k] - lo) / (hi - lo);
      if (t > 1.0e-6f && t < 1.0f - 1.0e-6f) {
        breaks.append(t);
      }
    }
  }
  std::sort(breaks.begin(), breaks.end());
  Vector<float> out;
  for (int b = 0; b + 1 < breaks.size(); b++) {
    if (breaks[b + 1] - breaks[b] < 1.0e-6f) {
      continue;
    }
    for (int i = 0; i < per_span; i++) {
      out.append(breaks[b] + (breaks[b + 1] - breaks[b]) * float(i) / float(per_span));
    }
  }
  if (!cyclic) {
    out.append(1.0f);
  }
  return out;
}

/** Swap the control net of `dst` for the one of `src`, which is freed. Trims, flags and the
 * place of `dst` in its curve stay. */
void relief_take_net(Nurb *dst, Nurb *src)
{
  MEM_SAFE_FREE(dst->bp);
  MEM_SAFE_FREE(dst->knotsu);
  MEM_SAFE_FREE(dst->knotsv);
  dst->bp = src->bp;
  dst->knotsu = src->knotsu;
  dst->knotsv = src->knotsv;
  src->bp = nullptr;
  src->knotsu = nullptr;
  src->knotsv = nullptr;
  dst->pntsu = src->pntsu;
  dst->pntsv = src->pntsv;
  dst->orderu = src->orderu;
  dst->orderv = src->orderv;
  dst->flagu = src->flagu;
  dst->flagv = src->flagv;
  dst->resolu = src->resolu;
  dst->resolv = src->resolv;
  BKE_nurb_free(src);
  BKE_nurbs_cached_UV_mesh_clear(dst, true);
}

/**
 * How close the faces of a relief are fitted. A sketch extrude keeps a loose tolerance of its
 * own (0.01), but what it is joined to sews at its tolerance: two faces fitted apart at the
 * looser one miss each other along their edge by more than that. So the finer of the two, and
 * never coarser than the default sheet tolerance; a quarter of it, as the fillets fit.
 */
float relief_fit_tol(const Curve *a, const Curve *b)
{
  const float fine = std::min(
      {sheet_tol_of(a), b != nullptr ? sheet_tol_of(b) : 1.0e30f, 1.0e-4f});
  return 0.25f * fine;
}

/** Least and greatest corner of what a sheet is: its edges where it has them, else its control
 * points. */
static void relief_extent(const Curve *cu, double3 &r_lo, double3 &r_hi)
{
  r_lo = double3(1.0e30);
  r_hi = double3(-1.0e30);
  bool any = false;
  for (const CurveSheetCurve &curve : cu->sheet_curves) {
    for (int i = 0; curve.co != nullptr && i < curve.co_num; i++) {
      const double3 p(float3(&curve.co[size_t(i) * 3]));
      r_lo = math::min(r_lo, p);
      r_hi = math::max(r_hi, p);
      any = true;
    }
  }
  if (any) {
    return;
  }
  for (const Nurb &it : cu->nurb) {
    for (int i = 0; it.bp != nullptr && i < it.pntsu * std::max(int(it.pntsv), 1); i++) {
      const double3 p(float3(it.bp[i].vec));
      r_lo = math::min(r_lo, p);
      r_hi = math::max(r_hi, p);
    }
  }
}

/** How far a layer goes into the body `host` it joins or cuts, so the Boolean meets a real
 * overlap: 0.02 mm, or a few tolerances of the body where it is coarser. Twenty tolerances of a
 * ring (0.01 each) was its whole wall, and the layer came through on the inside. */
float relief_overlap_of(const float unit_scale, const Curve *host)
{
  return std::max(relief_mm(unit_scale, 0.02f), 3.0f * sheet_tol_of(host));
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Flow along a face
 * \{ */

/**
 * Carry the sheet body `pattern` onto face `params.face_id` of `target`. The pattern is left as
 * it was on failure. \return 1 on success, -1 with `r_msg`; `r_stretch` is how far a length was
 * stretched or shrunk, as a factor less one.
 */
int sheet_flow_apply(const float unit_scale,
                            Object *pattern,
                            Object *target,
                            const ReliefFlowParams &params,
                            const char **r_msg,
                            float *r_stretch)
{
  if (pattern == nullptr || pattern->type != OB_SURF || pattern->data == nullptr ||
      target == nullptr || target->type != OB_SURF || target->data == nullptr || pattern == target)
  {
    *r_msg = "Flow needs a pattern body and another body to put it on";
    return -1;
  }
  Curve *pcu = id_cast<Curve *>(pattern->data);
  Curve *tcu = id_cast<Curve *>(target->data);
  if (BLI_listbase_is_empty(&pcu->sheet_faces)) {
    *r_msg = "The pattern is not a sheet body";
    return -1;
  }
  const CurveSheetFace *face = face_by_id(tcu, params.face_id);
  const Nurb *tnu = (face != nullptr) ? nurb_at(tcu, face->nu_index) : nullptr;
  if (tnu == nullptr || !is_face_nurb(tnu)) {
    *r_msg = "Pick a face of the body to put the pattern on";
    return -1;
  }
  if (!(params.scale > 0.0f)) {
    *r_msg = "The scale must be positive";
    return -1;
  }
  ReliefFlow f;
  f.target.nu = tnu;
  f.target.to_world = target->object_to_world();
  f.target.cyclic[0] = (tnu->flagu & CU_NURB_CYCLIC) != 0;
  f.target.cyclic[1] = (tnu->flagv & CU_NURB_CYCLIC) != 0;
  float2 anchor = params.anchor;
  if (anchor.x < 0.0f || anchor.y < 0.0f) {
    float co[3], normal[3];
    if (!ed_sheet_face_frame(target, params.face_id, co, normal)) {
      *r_msg = "Could not find the middle of the face";
      return -1;
    }
    const float3 local = math::transform_point(math::invert(target->object_to_world()),
                                               float3(co));
    project_point(tnu, local, nullptr, std::max(sheet_tol_of(tcu), sheet_sample_tol(tcu)), anchor);
  }
  f.anchor = double2(std::clamp(double(anchor.x), 0.0, 1.0),
                     std::clamp(double(anchor.y), 0.0, 1.0));
  /* The evaluator here and the one the sheet uses must agree on where a parameter is. */
  ReliefJet at;
  relief_jet(f.target, f.anchor, at);
  {
    float co[3];
    sheet_face_point(tnu, float(f.anchor.x), float(f.anchor.y), co);
    const double3 sheet_at = relief_to_point(f.target.to_world, double3(float3(co)));
    if (math::distance(sheet_at, at.p) > 10.0 * double(sheet_tol_of(tcu))) {
      *r_msg = "The face evaluates differently here than on the sheet";
      return -1;
    }
  }
  const double3 n0 = math::cross(at.su, at.sv);
  if (math::length(n0) <= 1.0e-12) {
    *r_msg = "The anchor is on a pole of the face";
    return -1;
  }
  {
    /* Which side is out of the body: just off the face along the normal, as the pull asks. */
    float3 lo(1.0e30f), hi(-1.0e30f);
    for (const Nurb &it : tcu->nurb) {
      for (int i = 0; it.bp != nullptr && i < it.pntsu * std::max(int(it.pntsv), 1); i++) {
        const float3 w = math::transform_point(target->object_to_world(), float3(it.bp[i].vec));
        lo = math::min(lo, w);
        hi = math::max(hi, w);
      }
    }
    const double h = std::max(4.0 * double(sheet_tol_of(tcu)),
                              1.0e-4 * double(math::distance(lo, hi)));
    const double3 probe = at.p + math::normalize(n0) * h;
    f.target.out = ed_sheet_contains_world(target, float3(probe)) ? -1.0 : 1.0;
  }
  relief_arc_build(f.target, f.anchor, 0, f.arc[0]);
  relief_arc_build(f.target, f.anchor, 1, f.arc[1]);
  const float4x4 &pmat = pattern->object_to_world();
  f.to_pattern = math::invert(pmat);
  const double hand = (math::determinant(float3x3(pmat)) < 0.0f) ? -1.0 : 1.0;
  f.flip_u = f.target.out * hand;
  f.cos_a = cos(double(params.angle));
  f.sin_a = sin(double(params.angle));
  f.scale = double(params.scale);
  f.zscale = (params.height > 0.0f) ? double(params.height) : f.scale;
  double3 lo, hi;
  relief_extent(pcu, lo, hi);
  f.center = (params.center == 1) ? double2(0.0) :
                                    double2(0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y));
  f.push.set(lo.z * f.zscale,
             hi.z * f.zscale,
             (params.overlap > 0.0f) ? double(params.overlap) :
                                       double(relief_overlap_of(unit_scale, tcu)));
  /* The outline of the pattern stays on an open face. */
  for (const CurveSheetCurve &curve : pcu->sheet_curves) {
    for (int i = 0; curve.co != nullptr && i < curve.co_num; i++) {
      const float3 p(&curve.co[size_t(i) * 3]);
      double2 uv;
      if (!relief_uv(f, double2(p.x, p.y), uv)) {
        *r_msg = "The pattern reaches more than half way round the face";
        return -1;
      }
      for (int axis = 0; axis < 2; axis++) {
        if (!f.target.cyclic[axis] && (uv[axis] < -1.0e-3 || uv[axis] > 1.0 + 1.0e-3)) {
          *r_msg = "The pattern runs off the face";
          return -1;
        }
      }
    }
  }
  const SheetLocalResult result = relief_map_body(
      pattern,
      [&](const float3 &co, const bool check, float3 &r_co, const char **r_why) {
        if (!relief_point(f, co, check, r_co)) {
          *r_why = f.why;
          return false;
        }
        return true;
      },
      [](Curve * /*cu*/) {},
      "flow",
      relief_fit_tol(pcu, tcu));
  if (!result.ok()) {
    *r_msg = result.why;
    return -1;
  }
  if (r_stretch != nullptr) {
    *r_stretch = float(f.stretch);
  }
  *r_msg = "Flowed the pattern onto the face";
  return 1;
}

namespace sheet_op {

/**
 * Carry the sheet body `pattern` onto the face `face` names of `target` (#sheet_flow_apply), the
 * face found by its tags. On failure the pattern is as it was.
 */
Result flow(Body &pattern,
                   const Tool &target,
                   const CurveHistRef &face,
                   ReliefFlowParams p,
                   const Context &ctx)
{
  if (pattern.owner != nullptr && pattern.owner == target.owner) {
    return Result::failed("Flow needs a pattern body and another body to put it on");
  }
  Call call(ctx);
  Object *pattern_ob = call.body(pattern);
  Object *target_ob = call.tool(target);
  Result r;
  Vector<int> ids;
  if (sheet_ref_resolve(id_cast<Curve *>(target_ob->data), face, ids) == SREF_LOST ||
      ids.is_empty())
  {
    r.lost_refs = 1;
    r.why = "the face the pattern flowed onto is gone";
    call.finish(r);
    return r;
  }
  p.face_id = ids.first();
  const char *msg = "Flow failed";
  r.ok = sheet_flow_apply(ctx.unit_scale, pattern_ob, target_ob, p, &msg, nullptr) >= 0;
  if (!r.ok) {
    r.why = msg;
  }
  call.finish(r);
  return r;
}

ReliefFlowParams flow_params_from_step(const CurveHistStep &step)
{
  ReliefFlowParams p;
  p.anchor = float2(step.sheet_anchor);
  p.angle = (step.flag & CU_HIST_DIM_ANGLE) ? step.dim_angle : step.param_angle;
  p.scale = (step.sheet_scale > 0.0f) ? step.sheet_scale : 1.0f;
  p.height = step.sheet_height;
  p.center = step.sheet_center;
  p.overlap = step.param_depth;
  return p;
}
}  // namespace sheet_op

/** \} */

/* -------------------------------------------------------------------- */
/** \name Wrap on a cylinder
 *
 * The flow onto a cylinder, kept on its own because rings use it and because it is exact: X
 * becomes arc length on the cylinder of `radius` about the object's Z axis, Y the axis, Z the
 * height above it. It goes through samples carried and fitted, as the flow does (R1 of
 * memo/relief_plan.md); it used to move the control points only, and a patch with two of them
 * across lay on the chord, as far in as `r (1 - cos(w / 2r))`.
 * \{ */

struct ReliefWrap {
  double radius = 1.0;
  ReliefPush push;
};

static bool relief_wrap_point(
    const ReliefWrap &w, const float3 &co, const bool check, float3 &r_co, const char **r_why)
{
  const double rad = w.radius + w.push.at(double(co.z));
  if (check && rad < 0.05 * w.radius) {
    *r_why = "The pattern reaches the axis of the cylinder";
    return false;
  }
  const double ang = double(co.x) / w.radius;
  r_co = float3(float(rad * cos(ang)), float(rad * sin(ang)), co.y);
  return true;
}

/** What the carriers of a sheet were, by their ids, before it is carried somewhere. */
Map<int, CurveSheetCarrier> relief_carriers_of(const Curve *cu)
{
  Map<int, CurveSheetCarrier> out;
  for (const CurveSheetCarrier &carrier : cu->sheet_carriers) {
    out.add(carrier.carrier_id, carrier);
  }
  return out;
}

/**
 * The carriers a wrap keeps exact. A plane across Z becomes a cylinder about the axis, one across
 * Y a plane across the axis, one across X a plane through the axis; any other is free.
 */
static void relief_wrap_kinds(Curve *cu,
                              const Map<int, CurveSheetCarrier> &was,
                              const ReliefWrap &w)
{
  constexpr float aligned = 1.0f - 1.0e-6f;
  for (CurveSheetCarrier &carrier : cu->sheet_carriers) {
    const CurveSheetCarrier *old = was.lookup_ptr(carrier.carrier_id);
    if (old == nullptr || old->kind != CU_SHEET_CARRIER_PLANE) {
      continue;
    }
    const float3 n = math::normalize(d3f(old->normal));
    const float3 o = d3f(old->origin);
    if (fabsf(n.z) >= aligned) {
      carrier_set_cylinder(cu,
                           &carrier,
                           float3(0.0f),
                           float3(0.0f, 0.0f, 1.0f),
                           float(w.radius + w.push.at(o.z)),
                           0);
    }
    else if (fabsf(n.y) >= aligned) {
      carrier_set_plane(cu, &carrier, float3(0.0f, 0.0f, o.y), float3(0.0f, 0.0f, n.y), 0);
    }
    else if (fabsf(n.x) >= aligned) {
      const float ang = float(double(o.x) / w.radius);
      carrier_set_plane(cu, &carrier, float3(0.0f), float3(-sinf(ang), cosf(ang), 0.0f) * n.x, 0);
    }
  }
}

int sheet_wrap_apply(Object *ob,
                            const float radius,
                            const float overlap,
                            const char **r_msg)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr || radius < 1.0e-4f) {
    *r_msg = "Wrap needs a sheet body and a cylinder radius";
    return -1;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (BLI_listbase_is_empty(&cu->sheet_faces)) {
    *r_msg = "Wrap needs a sheet body";
    return -1;
  }
  double3 lo, hi;
  relief_extent(cu, lo, hi);
  if ((hi.x - lo.x) / double(radius) >= 2.0 * M_PI - 1.0e-4) {
    *r_msg = "The pattern is longer than the cylinder is round";
    return -1;
  }
  ReliefWrap w;
  w.radius = double(radius);
  w.push.set(lo.z, hi.z, double(overlap));
  const Map<int, CurveSheetCarrier> was = relief_carriers_of(cu);
  const SheetLocalResult result = relief_map_body(
      ob,
      [&](const float3 &co, const bool check, float3 &r_co, const char **r_why) {
        return relief_wrap_point(w, co, check, r_co, r_why);
      },
      [&](Curve *cu_now) { relief_wrap_kinds(cu_now, was, w); },
      "wrap",
      relief_fit_tol(cu, nullptr));
  if (!result.ok()) {
    *r_msg = result.why;
    return -1;
  }
  *r_msg = "Wrapped the sheet onto the cylinder";
  return 1;
}

/* -------------------------------------------------------------------- */
/** \name Deform by a reference and target face
 * \{ */

static bool relief_deform_near_loop(const Vector<surface_trim::UV2> &loop,
                                    const double u,
                                    const double v,
                                    const double tolerance)
{
  for (int i = 0, j = int(loop.size()) - 1; i < loop.size(); j = i++) {
    const double ax = loop[j].x, ay = loop[j].y;
    const double dx = double(loop[i].x) - ax, dy = double(loop[i].y) - ay;
    const double length2 = dx * dx + dy * dy;
    const double t = (length2 > 1.0e-30) ?
                         std::clamp(((u - ax) * dx + (v - ay) * dy) / length2, 0.0, 1.0) :
                         0.0;
    if (hypot(u - (ax + t * dx), v - (ay + t * dy)) <= tolerance) {
      return true;
    }
  }
  return false;
}

/** Test UV against the native Nurb trim, including its exterior, holes, and additive islands. */
static bool relief_deform_trim_contains(const Nurb *nu,
                                        const double u,
                                        const double v,
                                        const double tolerance)
{
  bool have_exterior = false, in_exterior = false, in_island = false, in_hole = false;
  for (const NurbTrim &trim : listbase_typed<NurbTrim>(nu->trims)) {
    Vector<surface_trim::UV2> loop;
    if (!surface_trim::sample_trim_uv(&trim, loop)) {
      return false;
    }
    const bool inside = surface_trim::uv_inside(loop, float(u), float(v)) ||
                        relief_deform_near_loop(loop, u, v, tolerance);
    if (trim.type == CU_TRIM_EXTERIOR) {
      have_exterior = true;
      in_exterior |= inside;
    }
    else if (trim.type == CU_TRIM_INTERIOR) {
      in_hole |= inside;
    }
    else if (trim.type == CU_TRIM_ISLAND) {
      in_island |= inside;
    }
  }
  return (!have_exterior || in_exterior || in_island) && !in_hole;
}

/** World-metric Newton solve of (p - S) dot Su = (p - S) dot Sv = 0. */
static bool relief_deform_project_seed(const ReliefTarget &surface,
                                       const double3 &point,
                                       double2 seed,
                                       double2 &r_uv,
                                       double3 &r_normal,
                                       double &r_distance)
{
  seed = math::clamp(seed, double2(0.0), double2(1.0));
  ReliefJet jet;
  relief_jet(surface, seed, jet);
  double best = math::distance_squared(point, jet.p);
  double2 uv = seed;
  for (int iter = 0; iter < 24; iter++) {
    relief_jet(surface, uv, jet);
    const double3 q = point - jet.p;
    const double3 cross = math::cross(jet.su, jet.sv);
    const double area = math::length(cross);
    if (!(area > 1.0e-14)) {
      return false;
    }
    const double e = math::dot(jet.su, jet.su);
    const double f = math::dot(jet.su, jet.sv);
    const double g = math::dot(jet.sv, jet.sv);
    const double a = e - math::dot(q, jet.suu);
    const double b = f - math::dot(q, jet.suv);
    const double c = g - math::dot(q, jet.svv);
    const double det = a * c - b * b;
    if (!(fabs(det) > 1.0e-24 * std::max(a * c, 1.0e-30))) {
      break;
    }
    double du = (math::dot(q, jet.su) * c - math::dot(q, jet.sv) * b) / det;
    double dv = (math::dot(q, jet.sv) * a - math::dot(q, jet.su) * b) / det;
    const double step = std::max(fabs(du), fabs(dv));
    if (step > 0.25) {
      du *= 0.25 / step;
      dv *= 0.25 / step;
    }
    bool improved = false;
    for (int halve = 0; halve < 12; halve++) {
      const double2 candidate = uv + double2(du, dv);
      if (candidate.x >= 0.0 && candidate.x <= 1.0 && candidate.y >= 0.0 && candidate.y <= 1.0) {
        ReliefJet test;
        relief_jet(surface, candidate, test);
        const double distance = math::distance_squared(point, test.p);
        if (distance < best) {
          uv = candidate;
          best = distance;
          improved = true;
          break;
        }
      }
      du *= 0.5;
      dv *= 0.5;
    }
    if (!improved || fabs(du) + fabs(dv) < 1.0e-10) {
      break;
    }
  }
  relief_jet(surface, uv, jet);
  const double3 cross = math::cross(jet.su, jet.sv);
  const double area = math::length(cross);
  if (!(area > 1.0e-14)) {
    return false;
  }
  const double3 normal = cross / area * surface.out;
  const double3 delta = point - jet.p;
  const double signed_distance = math::dot(delta, normal);
  const double3 tangential = delta - signed_distance * normal;
  const double scale = std::max({math::length(jet.su), math::length(jet.sv), 1.0});
  if (math::length(tangential) > 2.0e-6 * scale) {
    return false;
  }
  r_uv = uv;
  r_normal = normal;
  r_distance = signed_distance;
  return true;
}

/** Project in world metric, retaining the object's non-uniform transform. */
static bool relief_deform_project(const ReliefTarget &surface,
                                  const float4x4 &to_local,
                                  const double3 &point,
                                  double2 &r_uv,
                                  double3 &r_normal,
                                  double &r_distance)
{
  const float3 local = float3(relief_to_point(to_local, point));
  float2 local_uv(0.5f);
  project_point(surface.nu, local, nullptr, 1.0e-5f, local_uv);
  if (local_uv.x < 0.0f || local_uv.x > 1.0f || local_uv.y < 0.0f || local_uv.y > 1.0f) {
    local_uv = float2(0.5f);
  }
  double2 uv;
  double3 normal;
  double distance;
  if (relief_deform_project_seed(
          surface, point, double2(local_uv.x, local_uv.y), uv, normal, distance))
  {
    r_uv = uv;
    r_normal = normal;
    r_distance = distance;
    return true;
  }
  /* A local-space closest point can be a poor seed under non-uniform object scale. */
  double best = 1.0e300;
  bool found = false;
  for (int j = 0; j <= 4; j++) {
    for (int i = 0; i <= 4; i++) {
      const double2 seed(double(i) / 4.0, double(j) / 4.0);
      if (!relief_deform_project_seed(surface, point, seed, uv, normal, distance)) {
        continue;
      }
      if (fabs(distance) < best) {
        best = fabs(distance);
        r_uv = uv;
        r_normal = normal;
        r_distance = distance;
        found = true;
      }
    }
  }
  return found;
}

/** Find the normalized parameter shift whose length along the reference iso-line is `length`. */
static double relief_deform_offset_param(const ReliefTarget &surface,
                                         const int axis,
                                         const double length)
{
  if (fabs(length) <= 1.0e-14) {
    return 0.0;
  }
  constexpr int samples = 256;
  const double direction = (length < 0.0) ? -1.0 : 1.0;
  double2 uv(0.5);
  ReliefJet previous;
  relief_jet(surface, uv, previous);
  double distance = 0.0;
  double last_t = 0.0;
  for (int i = 1; i <= samples; i++) {
    const double t = 0.5 * double(i) / samples;
    uv = double2(0.5);
    uv[axis] += direction * t;
    ReliefJet current;
    relief_jet(surface, uv, current);
    distance += math::distance(current.p, previous.p);
    if (distance >= fabs(length)) {
      const double segment = math::distance(current.p, previous.p);
      const double f = (segment > 1.0e-14) ? (fabs(length) - last_t) / segment : 0.0;
      /* `t` spans only half the normalized parameter range from the center to either end. */
      return direction * (0.5 * (double(i - 1) + std::clamp(f, 0.0, 1.0)) / samples);
    }
    last_t = distance;
    previous = current;
  }
  /* Permit the caller to give a useful out-of-domain diagnostic. */
  const double speed = math::length(axis == 0 ? previous.su : previous.sv);
  return direction * (0.5 + (fabs(length) - distance) / std::max(speed, 1.0e-30));
}

static bool relief_deform_not_folded(const ReliefJet &jet, const double3 &normal, const double h)
{
  const double e = math::dot(jet.su, jet.su), f = math::dot(jet.su, jet.sv),
               g = math::dot(jet.sv, jet.sv);
  const double l = math::dot(jet.suu, normal), m = math::dot(jet.suv, normal),
               n = math::dot(jet.svv, normal);
  const double det = e * g - f * f;
  if (!(det > 1.0e-24)) {
    return false;
  }
  const double mean = (e * n + g * l - 2.0 * f * m) / (2.0 * det);
  const double gauss = (l * n - m * m) / det;
  const double root = sqrt(std::max(mean * mean - gauss, 0.0));
  return 1.0 - h * (mean + root) >= 0.05 && 1.0 - h * (mean - root) >= 0.05;
}

int sheet_deform_apply(Object *body,
                       const Nurb *reference,
                       const float4x4 &reference_to_world,
                       const Nurb *target,
                       const float4x4 &target_to_world,
                       const ReliefDeformParams &params,
                       const float fit_tol,
                       const char **r_message)
{
  if (body == nullptr || body->type != OB_SURF || body->data == nullptr || reference == nullptr ||
      target == nullptr)
  {
    *r_message = "Deform needs a sheet body, a reference face, and a target face";
    return -1;
  }
  Curve *body_cu = id_cast<Curve *>(body->data);
  if (BLI_listbase_is_empty(&body_cu->sheet_faces)) {
    *r_message = "Deform needs a sheet body made of NURBS faces";
    return -1;
  }
  const Nurb *surfaces[2] = {reference, target};
  for (const Nurb *surface : surfaces) {
    if (!is_face_nurb(surface) || (surface->flagu & CU_NURB_CYCLIC) != 0 ||
        (surface->flagv & CU_NURB_CYCLIC) != 0)
    {
      *r_message = "Deform needs open, non-periodic reference and target faces";
      return -1;
    }
  }
  if (!(fit_tol > 0.0f)) {
    *r_message = "Deform could not choose a surface fitting tolerance";
    return -1;
  }
  ReliefTarget reference_surface;
  reference_surface.nu = reference;
  reference_surface.to_world = reference_to_world;
  reference_surface.out = params.reference_out;
  ReliefTarget target_surface;
  target_surface.nu = target;
  target_surface.to_world = target_to_world;
  target_surface.out = params.target_out;
  const float4x4 to_reference = math::invert(reference_to_world);
  const float4x4 to_body = math::invert(body->object_to_world());
  const float4x4 body_to_world = body->object_to_world();
  const double hand = math::determinant(float3x3(body_to_world)) < 0.0f ? -1.0 : 1.0;
  const double orientation_u = target_surface.out * hand;
  const double offset_u = relief_deform_offset_param(reference_surface, 0, double(params.offset[0]));
  const double offset_v = relief_deform_offset_param(reference_surface, 1, double(params.offset[1]));
  const double tolerance = std::max(double(fit_tol),
                                    double(std::max(sheet_tol_of(body_cu),
                                                    sheet_sample_tol(body_cu))));
  const char *why = "Deform failed";
  const SheetLocalResult result = relief_map_body(
      body,
      [&](const float3 &co, const bool check, float3 &r_co, const char ** /*r_why*/) {
        const double3 world = relief_to_point(body_to_world, double3(co));
        double2 uv;
        double3 normal;
        double n;
        if (!relief_deform_project(
                reference_surface, to_reference, world, uv, normal, n))
        {
          why = "The reference projection is singular or has no normal foot";
          return false;
        }
        if (!relief_deform_trim_contains(
                reference, uv.x, uv.y, tolerance / std::max({math::length(normal), 1.0})))
        {
          why = "The pattern reaches outside the reference face trim";
          return false;
        }
        ReliefJet reference_jet;
        relief_jet(reference_surface, uv, reference_jet);
        if (check && !relief_deform_not_folded(reference_jet, normal, n)) {
          why = "The pattern thickness folds at the reference face curvature";
          return false;
        }
        n *= params.flip_n ? -1.0 : 1.0;
        double du = uv.x - 0.5, dv = uv.y - 0.5;
        if (params.swap_uv) {
          std::swap(du, dv);
        }
        du *= orientation_u * (params.mirror_u ? -1.0 : 1.0);
        const double2 mapped_uv(0.5 + du * double(params.scale[0]) + offset_u,
                                0.5 + dv * double(params.scale[1]) + offset_v);
        const double mapped_n = n * double(params.scale[2]) + double(params.offset[2]);
        if (mapped_uv.x < 0.0 || mapped_uv.x > 1.0 || mapped_uv.y < 0.0 || mapped_uv.y > 1.0 ||
            !relief_deform_trim_contains(target, mapped_uv.x, mapped_uv.y, 1.0e-6))
        {
          why = "The deformed pattern runs outside the target face trim";
          return false;
        }
        ReliefJet jet;
        relief_jet(target_surface, mapped_uv, jet);
        const double3 cross = math::cross(jet.su, jet.sv);
        const double area = math::length(cross);
        if (!(area > 1.0e-12 * std::max(math::length(jet.su) * math::length(jet.sv), 1.0e-30))) {
          why = "The deformed pattern reaches a pole of the target face";
          return false;
        }
        const double3 target_normal = cross / area * target_surface.out;
        if (check) {
          if (!relief_deform_not_folded(jet, target_normal, mapped_n)) {
            why = "The normal offset folds at the target face curvature";
            return false;
          }
        }
        r_co = float3(relief_to_point(to_body, jet.p + mapped_n * target_normal));
        return true;
      },
      [](Curve * /*cu*/) {},
      "deform",
      fit_tol,
      true);
  if (!result.ok()) {
    *r_message = (why != nullptr && why != "Deform failed") ? why : result.why;
    return -1;
  }
  *r_message = "Deformed the sheet from the reference face onto the target face";
  return 1;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Deform along a reference and target curve
 * \{ */

struct ReliefCurveJet {
  double3 p = double3(0.0);
  double3 d1 = double3(0.0);
  double3 d2 = double3(0.0);
};

struct ReliefCurveMap {
  const Nurb *nu = nullptr;
  float4x4 to_world = float4x4::identity();
  Vector<double> t;
  Vector<double3> tangent;
  Vector<double3> x_axis;
  Vector<double3> y_axis;
  Vector<double> arc;
};

static bool relief_curve_jet(const ReliefCurveMap &curve,
                             const double t,
                             ReliefCurveJet &r)
{
  if (curve.nu == nullptr || curve.nu->type != CU_NURBS || curve.nu->pntsv > 1 ||
      curve.nu->pntsu < 2 || (curve.nu->flagu & CU_NURB_CYCLIC) != 0)
  {
    return false;
  }
  float lo_f = 0.0f, hi_f = 1.0f, unused_lo = 0.0f, unused_hi = 0.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(curve.nu), &lo_f, &hi_f, &unused_lo, &unused_hi);
  const double width = double(hi_f - lo_f);
  if (!(width > 0.0)) {
    return false;
  }
  bke::nurbs_deriv::CurveDeriv3<double> local;
  if (!bke::nurbs_deriv::eval_curve(curve.nu, double(lo_f) + std::clamp(t, 0.0, 1.0) * width, local)) {
    return false;
  }
  r.p = relief_to_point(curve.to_world, local.point);
  r.d1 = relief_to_dir(curve.to_world, local.d1 * width);
  r.d2 = relief_to_dir(curve.to_world, local.d2 * (width * width));
  return math::length_squared(r.d1) > 1.0e-24;
}

static double3 relief_curve_curvature(const ReliefCurveJet &jet)
{
  const double speed = math::length(jet.d1);
  if (!(speed > 1.0e-12)) {
    return double3(0.0);
  }
  const double3 tangent = jet.d1 / speed;
  return (jet.d2 - tangent * math::dot(tangent, jet.d2)) / (speed * speed);
}

/** Build a rotation-minimizing frame by transporting its first axis along tangent samples. */
static bool relief_curve_map_build(ReliefCurveMap &curve, const double3 &seed_axis)
{
  constexpr int samples = 512;
  curve.t.resize(samples + 1);
  curve.tangent.resize(samples + 1);
  curve.x_axis.resize(samples + 1);
  curve.y_axis.resize(samples + 1);
  curve.arc.resize(samples + 1);
  double3 previous_point(0.0);
  for (int i = 0; i <= samples; i++) {
    const double t = double(i) / samples;
    ReliefCurveJet jet;
    if (!relief_curve_jet(curve, t, jet)) {
      return false;
    }
    const double speed = math::length(jet.d1);
    const double3 tangent = jet.d1 / speed;
    curve.t[i] = t;
    curve.tangent[i] = tangent;
    if (i == 0) {
      double3 x = seed_axis - tangent * math::dot(seed_axis, tangent);
      if (math::length(x) < 1.0e-8) {
        const double3 fallback = (fabs(tangent.z) < 0.8) ? double3(0.0, 0.0, 1.0) :
                                                                  double3(0.0, 1.0, 0.0);
        x = fallback - tangent * math::dot(fallback, tangent);
      }
      if (math::length(x) < 1.0e-8) {
        return false;
      }
      curve.x_axis[i] = x / math::length(x);
    }
    else {
      /* Projection onto the new normal plane is the small-step parallel transport. */
      double3 x = curve.x_axis[i - 1] - tangent * math::dot(curve.x_axis[i - 1], tangent);
      if (math::length(x) < 1.0e-8) {
        const double3 old_tangent = curve.tangent[i - 1];
        const double3 rotation_axis = math::cross(old_tangent, tangent);
        if (math::length(rotation_axis) < 1.0e-8) {
          return false;
        }
        const double3 axis = rotation_axis / math::length(rotation_axis);
        const double angle = atan2(math::length(rotation_axis), math::dot(old_tangent, tangent));
        x = curve.x_axis[i - 1] * cos(angle) + math::cross(axis, curve.x_axis[i - 1]) * sin(angle) +
            axis * math::dot(axis, curve.x_axis[i - 1]) * (1.0 - cos(angle));
        x -= tangent * math::dot(x, tangent);
      }
      if (math::length(x) < 1.0e-8) {
        return false;
      }
      curve.x_axis[i] = x / math::length(x);
      curve.arc[i] = curve.arc[i - 1] + math::distance(jet.p, previous_point);
    }
    curve.y_axis[i] = math::cross(tangent, curve.x_axis[i]);
    if (math::length(curve.y_axis[i]) < 1.0e-8) {
      return false;
    }
    curve.y_axis[i] = curve.y_axis[i] / math::length(curve.y_axis[i]);
    previous_point = jet.p;
  }
  return curve.arc.last() > 1.0e-12;
}

static bool relief_curve_frame_at(const ReliefCurveMap &curve,
                                  const double t,
                                  double3 &r_x,
                                  double3 &r_y,
                                  double3 &r_tangent)
{
  ReliefCurveJet jet;
  if (!relief_curve_jet(curve, t, jet)) {
    return false;
  }
  r_tangent = jet.d1 / math::length(jet.d1);
  const int index = std::clamp(int(t * (curve.t.size() - 1)), 0, int(curve.t.size()) - 2);
  const double f = (t - curve.t[index]) / (curve.t[index + 1] - curve.t[index]);
  const double blend = std::clamp(f, 0.0, 1.0);
  double3 x = curve.x_axis[index] * (1.0 - blend) + curve.x_axis[index + 1] * blend;
  x -= r_tangent * math::dot(x, r_tangent);
  if (math::length(x) < 1.0e-8) {
    return false;
  }
  r_x = x / math::length(x);
  r_y = math::cross(r_tangent, r_x);
  r_y = r_y / math::length(r_y);
  return true;
}

static double relief_curve_arc_at(const ReliefCurveMap &curve, const double t)
{
  const double position = std::clamp(t, 0.0, 1.0) * (curve.t.size() - 1);
  const int index = std::clamp(int(position), 0, int(curve.t.size()) - 2);
  return math::interpolate(curve.arc[index], curve.arc[index + 1], position - index);
}

static bool relief_curve_param_at_arc(const ReliefCurveMap &curve, const double arc, double &r_t)
{
  if (arc < curve.arc.first() || arc > curve.arc.last()) {
    return false;
  }
  const auto it = std::lower_bound(curve.arc.begin(), curve.arc.end(), arc);
  const int index = std::clamp(int(it - curve.arc.begin()) - 1, 0, int(curve.arc.size()) - 2);
  const double span = curve.arc[index + 1] - curve.arc[index];
  const double f = (span > 1.0e-14) ? (arc - curve.arc[index]) / span : 0.0;
  r_t = math::interpolate(curve.t[index], curve.t[index + 1], f);
  return true;
}

/** Closest normal foot on an open curve, solved in world metric. */
static bool relief_curve_project(const ReliefCurveMap &curve,
                                 const double3 &point,
                                 double &r_t,
                                 double3 &r_delta)
{
  double best = 1.0e300;
  double t = 0.5;
  constexpr int seeds = 32;
  for (int i = 0; i <= seeds; i++) {
    ReliefCurveJet jet;
    const double seed = double(i) / seeds;
    if (!relief_curve_jet(curve, seed, jet)) {
      continue;
    }
    const double d2 = math::distance_squared(point, jet.p);
    if (d2 < best) {
      best = d2;
      t = seed;
    }
  }
  for (int iter = 0; iter < 32; iter++) {
    ReliefCurveJet jet;
    if (!relief_curve_jet(curve, t, jet)) {
      return false;
    }
    const double3 q = point - jet.p;
    const double h = math::dot(jet.d1, jet.d1) - math::dot(q, jet.d2);
    if (!(h > 1.0e-18)) {
      break;
    }
    double step = math::dot(q, jet.d1) / h;
    step = std::clamp(step, -0.1, 0.1);
    const double old = math::distance_squared(point, jet.p);
    bool improved = false;
    for (int halve = 0; halve < 12; halve++) {
      const double candidate = std::clamp(t + step, 0.0, 1.0);
      ReliefCurveJet next;
      if (relief_curve_jet(curve, candidate, next) &&
          math::distance_squared(point, next.p) < old)
      {
        t = candidate;
        improved = true;
        break;
      }
      step *= 0.5;
    }
    if (!improved || fabs(step) < 1.0e-10) {
      break;
    }
  }
  ReliefCurveJet jet;
  if (!relief_curve_jet(curve, t, jet)) {
    return false;
  }
  const double3 tangent = jet.d1 / math::length(jet.d1);
  const double3 delta = point - jet.p;
  if (fabs(math::dot(delta, tangent)) > 2.0e-5 * std::max(math::length(delta), 1.0)) {
    return false;
  }
  r_t = t;
  r_delta = delta - tangent * math::dot(delta, tangent);
  return true;
}

int sheet_deform_curve_apply(Object *body,
                             const Nurb *reference,
                             const float4x4 &reference_to_world,
                             const Nurb *target,
                             const float4x4 &target_to_world,
                             const ReliefDeformParams &params,
                             const float fit_tol,
                             const char **r_message)
{
  if (body == nullptr || body->type != OB_SURF || body->data == nullptr || reference == nullptr ||
      target == nullptr || reference->type != CU_NURBS || target->type != CU_NURBS ||
      reference->pntsv > 1 || target->pntsv > 1 || reference->pntsu < 2 || target->pntsu < 2 ||
      (reference->flagu & CU_NURB_CYCLIC) != 0 || (target->flagu & CU_NURB_CYCLIC) != 0)
  {
    *r_message = "Curve Deform needs two open, non-periodic NURBS lines";
    return -1;
  }
  Curve *body_cu = id_cast<Curve *>(body->data);
  if (BLI_listbase_is_empty(&body_cu->sheet_faces) || !(fit_tol > 0.0f)) {
    *r_message = "Curve Deform needs a Sheet body and a valid fitting tolerance";
    return -1;
  }
  ReliefCurveMap reference_curve, target_curve;
  reference_curve.nu = reference;
  reference_curve.to_world = reference_to_world;
  target_curve.nu = target;
  target_curve.to_world = target_to_world;
  ReliefCurveJet reference_start;
  if (!relief_curve_jet(reference_curve, 0.0, reference_start)) {
    *r_message = "The reference line is degenerate";
    return -1;
  }
  const double3 reference_tangent = reference_start.d1 / math::length(reference_start.d1);
  double3 seed_x = math::cross(reference_tangent,
                               (fabs(reference_tangent.z) < 0.8) ? double3(0.0, 0.0, 1.0) :
                                                                 double3(0.0, 1.0, 0.0));
  if (math::length(seed_x) < 1.0e-8) {
    *r_message = "Could not construct a frame for the reference line";
    return -1;
  }
  seed_x = seed_x / math::length(seed_x);
  if (!relief_curve_map_build(reference_curve, seed_x) ||
      !relief_curve_map_build(target_curve, seed_x))
  {
    *r_message = "The reference or target line has a singular tangent or reversal";
    return -1;
  }
  const float4x4 body_to_world = body->object_to_world();
  const float4x4 to_body = math::invert(body_to_world);
  const double hand = math::determinant(float3x3(body_to_world)) < 0.0f ? -1.0 : 1.0;
  const char *why = "Curve Deform failed";
  const SheetLocalResult result = relief_map_body(
      body,
      [&](const float3 &co, const bool check, float3 &r_co, const char **) {
        const double3 world = relief_to_point(body_to_world, double3(co));
        double source_t;
        double3 source_delta;
        if (!relief_curve_project(reference_curve, world, source_t, source_delta)) {
          why = "The pattern has no normal projection onto the reference line";
          return false;
        }
        double3 source_x, source_y, source_tangent;
        if (!relief_curve_frame_at(reference_curve,
                                   source_t,
                                   source_x,
                                   source_y,
                                   source_tangent))
        {
          why = "The reference line frame is singular";
          return false;
        }
        double x = math::dot(source_delta, source_x);
        double y = math::dot(source_delta, source_y);
        ReliefCurveJet source_jet;
        relief_curve_jet(reference_curve, source_t, source_jet);
        if (check && 1.0 - math::dot(x * source_x + y * source_y,
                                    relief_curve_curvature(source_jet)) < 0.05)
        {
          why = "The pattern thickness folds around the reference line curvature";
          return false;
        }
        double along = source_t - 0.5;
        if (params.mirror_u) {
          along = -along;
        }
        const double base_t = 0.5 + along * double(params.scale[0]) * hand;
        if (base_t < 0.0 || base_t > 1.0) {
          why = "The pattern runs past an end of the target line";
          return false;
        }
        const double shifted_arc = relief_curve_arc_at(reference_curve, base_t) +
                                   double(params.offset[0]);
        double target_t;
        if (!relief_curve_param_at_arc(reference_curve, shifted_arc, target_t)) {
          why = "The along-curve offset runs past an end of the reference line";
          return false;
        }
        if (params.swap_uv) {
          std::swap(x, y);
        }
        x *= double(params.scale[1]);
        y *= double(params.scale[2]) * (params.flip_n ? -1.0 : 1.0);
        x += double(params.offset[1]);
        y += double(params.offset[2]);
        double3 target_x, target_y, target_tangent;
        if (!relief_curve_frame_at(target_curve,
                                   target_t,
                                   target_x,
                                   target_y,
                                   target_tangent))
        {
          why = "The target line frame is singular";
          return false;
        }
        ReliefCurveJet target_jet;
        relief_curve_jet(target_curve, target_t, target_jet);
        const double3 offset = x * target_x + y * target_y;
        if (check && 1.0 - math::dot(offset, relief_curve_curvature(target_jet)) < 0.05) {
          why = "The pattern thickness folds around the target line curvature";
          return false;
        }
        r_co = float3(relief_to_point(to_body, target_jet.p + offset));
        return true;
      },
      [](Curve * /*cu*/) {},
      "deform-curve",
      fit_tol,
      true);
  if (!result.ok()) {
    *r_message = why != nullptr && why != "Curve Deform failed" ? why : result.why;
    return -1;
  }
  *r_message = "Deformed the sheet along the target line";
  return 1;
}

/** \} */

namespace sheet_op {

/**
 * Wrap `body` round the cylinder of `radius` about its Z axis (#sheet_wrap_apply), pushed
 * `overlap` into it. On failure the body is as it was.
 */
float wrap_overlap_from_step(const CurveHistStep &step)
{
  if (step.param_depth > 0.0f) {
    return step.param_depth;
  }
  return (step.param_operation != 0) ? step.patch_tol_g0 : 0.0f;
}

Result wrap(Body &body, const float radius, const float overlap, const Context &ctx)
{
  Call call(ctx);
  Object *host = call.body(body);
  Result r;
  const char *msg = "Wrap failed";
  r.ok = sheet_wrap_apply(host, radius, overlap, &msg) >= 0;
  if (!r.ok) {
    r.why = msg;
  }
  call.finish(r);
  return r;
}
}  // namespace sheet_op
