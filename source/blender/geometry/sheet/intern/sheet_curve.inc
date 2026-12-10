/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Shared 3D curves of sheet edges (#CurveSheetCurve). Included by sheet_kernel.cc.
 *
 * A curve is the edge of the B-rep. Its samples are the 3D boundary where the two
 * faces meet, and each coedge keeps the same samples in the UV of its own face, so
 * trims and tessellation on both sides go through one boundary. A coedge on a
 * parameter side gets its samples from its face. An imprint gets them from the
 * intersection that cut it, and the other side is projected onto that.
 */

static bool project_to_nurb(Nurb *nu, const float p[3], float &u, float &v, float &dist);
static void make_share(Curve *cu, Object *ob, CurveSheetEdge *a, CurveSheetEdge *b);
static void coedge_flip(CurveSheetEdge *edge);
/* The kinds of curves: sheet_kind.inc. */
static void curve_kind_copy(CurveSheetCurve *dst, const CurveSheetCurve *src);
static void curve_kind_range(CurveSheetCurve *curve);
static float circle_angle(const CurveSheetCurve *curve, const float3 &p);

/** #CurveSheetLoop.flag */
#define SHEET_LOOP_OPEN (1 << 0)

CurveSheetCurve *curve_by_id(Curve *cu, const int curve_id)
{
  if (curve_id == 0) {
    return nullptr;
  }
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    if (curve.curve_id == curve_id) {
      return &curve;
    }
  }
  return nullptr;
}

int curve_slot_of(const CurveSheetCurve *curve, const int edge_id)
{
  if (curve == nullptr || edge_id == 0) {
    return -1;
  }
  if (curve->coedge_a == edge_id) {
    return 0;
  }
  if (curve->coedge_b == edge_id) {
    return 1;
  }
  return -1;
}

float *curve_slot_uv(const CurveSheetCurve *curve, const int slot)
{
  return (slot == 0) ? curve->uv_a : curve->uv_b;
}

static int curve_slot_coedge(const CurveSheetCurve *curve, const int slot)
{
  return (slot == 0) ? curve->coedge_a : curve->coedge_b;
}

float3 curve_co(const CurveSheetCurve *curve, const int i)
{
  return float3(&curve->co[size_t(i) * 3]);
}

/** Point of a face at UV normalized to [0, 1], on the exact evaluator when it applies. */
void sheet_face_point(const Nurb *nu, const float s, const float t, float p[3])
{
  if (face_exact_ok(nu) && face_eval(nu, s, t, p, nullptr, nullptr)) {
    return;
  }
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  float du[3], dv[3], duu[3], duv[3], dvv[3];
  BKE_nurb_eval_surface(const_cast<Nurb *>(nu),
                        umin + (umax - umin) * s,
                        vmin + (vmax - vmin) * t,
                        p,
                        du,
                        dv,
                        duu,
                        duv,
                        dvv);
}

/** Chord error allowed between curve samples: a small fraction of the size of the faces. */
float sheet_sample_tol(Curve *cu)
{
  float mn[3] = {1.0e30f, 1.0e30f, 1.0e30f};
  float mx[3] = {-1.0e30f, -1.0e30f, -1.0e30f};
  bool any = false;
  for (Nurb &nu : cu->nurb) {
    if (!is_face_nurb(&nu)) {
      continue;
    }
    for (int i = 0; i < nu.pntsu * nu.pntsv; i++) {
      minmax_v3v3_v3(mn, mx, nu.bp[i].vec);
      any = true;
    }
  }
  if (!any) {
    return 1.0e-4f;
  }
  return std::max(len_v3v3(mn, mx) * 2.5e-4f, 1.0e-5f);
}

/** Coincident identities need a tighter bound than the tolerance of a modeling operation.
 * Distinct corners of a thin feature may legitimately lie within that larger tolerance. */
static float sheet_vertex_identity_tol(Curve *cu)
{
  return sheet_sample_tol(cu) * 0.1f;
}

static float wrap_or_clamp(const float x, const bool cyclic)
{
  if (cyclic) {
    return x - floorf(x);
  }
  return clamp_f(x, 0.0f, 1.0f);
}

/**
 * Closest point of the face to `p`, starting from `u`, `v` (normalized). Damped
 * Gauss-Newton on the evaluator with central differences, so it also works on the
 * faces #face_exact_ok rejects. Returns the distance.
 */
static float project_newton(const Nurb *nu, const float p[3], float &u, float &v)
{
  const bool cyc_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyc_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
  float q[3];
  sheet_face_point(nu, u, v, q);
  float best = len_v3v3(q, p);
  for (int iter = 0; iter < 16 && best > 1.0e-7f; iter++) {
    const float h = 1.0e-3f;
    const float u0 = cyc_u ? u - h : std::max(u - h, 0.0f);
    const float u1 = cyc_u ? u + h : std::min(u + h, 1.0f);
    const float v0 = cyc_v ? v - h : std::max(v - h, 0.0f);
    const float v1 = cyc_v ? v + h : std::min(v + h, 1.0f);
    float qa[3], qb[3], su[3], sv[3];
    sheet_face_point(nu, wrap_or_clamp(u0, cyc_u), v, qa);
    sheet_face_point(nu, wrap_or_clamp(u1, cyc_u), v, qb);
    sub_v3_v3v3(su, qb, qa);
    mul_v3_fl(su, 1.0f / (u1 - u0));
    sheet_face_point(nu, u, wrap_or_clamp(v0, cyc_v), qa);
    sheet_face_point(nu, u, wrap_or_clamp(v1, cyc_v), qb);
    sub_v3_v3v3(sv, qb, qa);
    mul_v3_fl(sv, 1.0f / (v1 - v0));
    float r[3];
    sub_v3_v3v3(r, p, q);
    const float a = dot_v3v3(su, su), b = dot_v3v3(su, sv), c = dot_v3v3(sv, sv);
    const float d = dot_v3v3(su, r), e = dot_v3v3(sv, r);
    const float det = a * c - b * b;
    if (!(fabsf(det) > 1.0e-14f)) {
      break;
    }
    float du = (d * c - e * b) / det;
    float dv = (a * e - b * d) / det;
    bool improved = false;
    for (int k = 0; k < 6; k++) {
      const float nu_u = wrap_or_clamp(u + du, cyc_u);
      const float nu_v = wrap_or_clamp(v + dv, cyc_v);
      float t[3];
      sheet_face_point(nu, nu_u, nu_v, t);
      const float dist = len_v3v3(t, p);
      if (dist < best) {
        u = nu_u;
        v = nu_v;
        copy_v3_v3(q, t);
        best = dist;
        improved = true;
        break;
      }
      du *= 0.5f;
      dv *= 0.5f;
    }
    if (!improved || fabsf(du) + fabsf(dv) < 1.0e-7f) {
      break;
    }
  }
  return best;
}

/**
 * Projection of `p` onto the face. A seed close to the answer (the previous sample of
 * the same curve) is tried first, the coarse global search only when it lands far.
 * `local_only` skips the global search: for a caller that only asks whether `p` is on the
 * face, a seed that lands far answers that, and the coarse search would only be paid for.
 */
float project_point(const Nurb *nu,
                           const float p[3],
                           const float2 *seed,
                           const float accept,
                           float2 &r_uv,
                           const bool local_only)
{
  float best = 1.0e30f;
  r_uv = (seed != nullptr) ? *seed : float2(0.5f);
  if (seed != nullptr) {
    float u = seed->x, v = seed->y;
    best = project_newton(nu, p, u, v);
    r_uv = float2(u, v);
    if (best <= accept || local_only) {
      return best;
    }
  }
  if (local_only) {
    return best;
  }
  float u = 0.5f, v = 0.5f, d = 1.0e30f;
  if (project_to_nurb(const_cast<Nurb *>(nu), p, u, v, d)) {
    const float dist = project_newton(nu, p, u, v);
    if (dist < best) {
      best = dist;
      r_uv = float2(u, v);
    }
  }
  return best;
}

/* -------------------------------------------------------------------- */
/** \name Curve storage
 * \{ */

static CurveSheetCurve *curve_new(Curve *cu, const Span<float3> co)
{
  CurveSheetCurve *curve = MEM_callocN<CurveSheetCurve>("CurveSheetCurve");
  curve->curve_id = sheet_id(cu);
  curve->co_num = int(co.size());
  curve->co = MEM_calloc_arrayN<float>(size_t(std::max(curve->co_num, 1)) * 3, __func__);
  if (!co.is_empty()) {
    memcpy(curve->co, co.data(), sizeof(float) * 3 * size_t(co.size()));
  }
  BLI_addtail(&cu->sheet_curves, curve);
  return curve;
}

static void curve_set_co(CurveSheetCurve *curve, const Span<float3> co)
{
  MEM_SAFE_FREE(curve->co);
  curve->co_num = int(co.size());
  curve->co = MEM_calloc_arrayN<float>(size_t(std::max(curve->co_num, 1)) * 3, __func__);
  if (!co.is_empty()) {
    memcpy(curve->co, co.data(), sizeof(float) * 3 * size_t(co.size()));
  }
}

static void curve_set_slot(CurveSheetCurve *curve,
                           const int slot,
                           CurveSheetEdge *edge,
                           const Span<float2> uv,
                           const bool reversed)
{
  float *&dst = (slot == 0) ? curve->uv_a : curve->uv_b;
  MEM_SAFE_FREE(dst);
  dst = MEM_calloc_arrayN<float>(size_t(std::max(curve->co_num, 1)) * 2, __func__);
  const int n = std::min(int(uv.size()), curve->co_num);
  if (n > 0) {
    memcpy(dst, uv.data(), sizeof(float) * 2 * size_t(n));
  }
  if (slot == 0) {
    curve->coedge_a = (edge != nullptr) ? edge->edge_id : 0;
  }
  else {
    curve->coedge_b = (edge != nullptr) ? edge->edge_id : 0;
  }
  if (edge != nullptr) {
    edge->curve_id = curve->curve_id;
    edge->reversed = reversed ? 1 : 0;
  }
}

static void curve_clear_slot(CurveSheetCurve *curve, const int slot)
{
  if (slot == 0) {
    MEM_SAFE_FREE(curve->uv_a);
    curve->coedge_a = 0;
  }
  else {
    MEM_SAFE_FREE(curve->uv_b);
    curve->coedge_b = 0;
  }
}

static void curve_free(Curve *cu, CurveSheetCurve *curve)
{
  for (int slot = 0; slot < 2; slot++) {
    if (CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(curve, slot))) {
      if (edge->curve_id == curve->curve_id) {
        edge->curve_id = 0;
      }
    }
  }
  sheet_unlink(cu, &cu->sheet_curves, curve);
  BKE_curve_sheet_curve_free(curve);
}

/** Take `edge` off its curve. A curve left without coedges is freed. */
static void curve_release(Curve *cu, CurveSheetEdge *edge)
{
  CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
  edge->curve_id = 0;
  if (curve == nullptr) {
    return;
  }
  const int slot = curve_slot_of(curve, edge->edge_id);
  if (slot >= 0) {
    curve_clear_slot(curve, slot);
  }
  if (curve->coedge_a == 0 && curve->coedge_b == 0) {
    curve_free(cu, curve);
  }
}

static float curve_length(const CurveSheetCurve *curve)
{
  float len = 0.0f;
  for (int i = 0; i + 1 < curve->co_num; i++) {
    len += math::distance(curve_co(curve, i), curve_co(curve, i + 1));
  }
  return len;
}

/** Closest point of the sample polyline: segment `r_seg` at `r_t`. Returns the distance. */
float curve_closest(const CurveSheetCurve *curve, const float3 &p, int &r_seg, float &r_t)
{
  float best = 1.0e30f;
  r_seg = 0;
  r_t = 0.0f;
  if (curve->co_num == 1) {
    return math::distance(curve_co(curve, 0), p);
  }
  for (int i = 0; i + 1 < curve->co_num; i++) {
    const float3 a = curve_co(curve, i);
    const float3 b = curve_co(curve, i + 1);
    const float3 ab = b - a;
    const float den = math::length_squared(ab);
    const float t = (den > 1.0e-20f) ? clamp_f(math::dot(p - a, ab) / den, 0.0f, 1.0f) : 0.0f;
    const float d = math::distance(a + ab * t, p);
    if (d < best) {
      best = d;
      r_seg = i;
      r_t = t;
    }
  }
  return best;
}

/** Largest distance between the samples and each coedge's face at its UV. */
static float curve_measure(Curve *cu, CurveSheetCurve *curve)
{
  float worst = 0.0f;
  for (int slot = 0; slot < 2; slot++) {
    const float *uv = curve_slot_uv(curve, slot);
    CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(curve, slot));
    Nurb *nu = (edge != nullptr) ? nurb_at(cu, edge->nu_index) : nullptr;
    if (uv == nullptr || nu == nullptr || !is_face_nurb(nu)) {
      continue;
    }
    for (int i = 0; i < curve->co_num; i++) {
      float p[3];
      sheet_face_point(nu, uv[i * 2], uv[i * 2 + 1], p);
      worst = std::max(worst, len_v3v3(p, &curve->co[size_t(i) * 3]));
    }
  }
  curve->tolerance = worst;
  return worst;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Coedge geometry
 * \{ */

/** The geometry a coedge has on its own: its parameter side, its pcurve, or its chord. */
struct CoedgeGeom {
  const CurveSheetEdge *edge = nullptr;
  const Nurb *nu = nullptr;
  enum { SIDE, PCURVE, CHORD } kind = CHORD;
  Vector<float2> pc;
  Vector<float> pc_at;
};

/**
 * Whether the parameters `edge` stores on its patch are on the line of the side that `side`
 * names. `side` is measured when an edit commits (D3 of memo/local_edit_core_plan.md), and the
 * edits that change patches measure it again (L5.3); where it is read as geometry (#6, #7 and #11
 * of the side audit) it is checked with this first, so a stale one, from an edit that changed a
 * patch without measuring, leaves the edge as it is instead of moving it onto the old side line.
 * The parameters are the patch's own and do not move with its net: an edit that moved the net
 * and is about to let the edge follow along its side passes.
 */
static bool coedge_side_uv_holds(Curve *cu, const CurveSheetEdge *edge)
{
  const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
  const int slot = (curve != nullptr) ? curve_slot_of(curve, edge->edge_id) : -1;
  const float *uv = (slot >= 0) ? curve_slot_uv(curve, slot) : nullptr;
  if (edge->side < 0 || uv == nullptr) {
    /* Nothing stored to check against: the side is all there is. */
    return edge->side >= 0;
  }
  float u0, v0, u1, v1;
  side_uv_at(edge->side, 0.0f, u0, v0);
  side_uv_at(edge->side, 1.0f, u1, v1);
  const int axis = (u0 == u1) ? 0 : 1;
  const float value = (axis == 0) ? u0 : v0;
  /* On a periodic direction the two ends are the same line, the seam. */
  const Nurb *nu = nurb_at(cu, edge->nu_index);
  const bool cyclic = nu != nullptr &&
                      (((axis == 0) ? nu->flagu : nu->flagv) & CU_NURB_CYCLIC) != 0;
  constexpr float on_line = 1.0e-4f;
  for (int i = 0; i < curve->co_num; i++) {
    float d = fabsf(uv[i * 2 + axis] - value);
    if (cyclic) {
      d = std::min(d, fabsf(1.0f - d));
    }
    if (d > on_line) {
      return false;
    }
  }
  return true;
}

static void coedge_geom_init(Curve *cu, const CurveSheetEdge *edge, CoedgeGeom &g)
{
  g.edge = edge;
  g.nu = nurb_at(cu, edge->nu_index);
  if (g.nu != nullptr && !is_face_nurb(g.nu)) {
    g.nu = nullptr;
  }
  if (g.nu != nullptr && edge->side >= 0 && coedge_side_uv_holds(cu, edge)) {
    g.kind = CoedgeGeom::SIDE;
    return;
  }
  g.kind = CoedgeGeom::CHORD;
  if (g.nu == nullptr || edge->surf_curve_id == 0) {
    return;
  }
  for (CurveOnSurf &cos : cu->curves_on_surf) {
    if (cos.curve_id != edge->surf_curve_id) {
      continue;
    }
    float *xy = nullptr;
    const int count = BKE_curve_on_surf_sample_uv(&cos, &xy);
    Vector<float2> pts;
    for (int i = 0; i < count; i++) {
      pts.append(float2(xy[i * 2], xy[i * 2 + 1]));
    }
    if (xy != nullptr) {
      MEM_freeN(xy);
    }
    if (pts.size() < 2) {
      break;
    }
    /* One pcurve can serve a whole closed imprint while each coedge is one step of
     * it. Only a pcurve that ends where this coedge ends describes the coedge. */
    float p0[3], p1[3];
    sheet_face_point(g.nu, pts.first().x, pts.first().y, p0);
    sheet_face_point(g.nu, pts.last().x, pts.last().y, p1);
    const float tol = std::max(sheet_tol_of(cu), 1.0e-4f);
    const float fwd = len_v3v3(p0, edge->a) + len_v3v3(p1, edge->b);
    const float rev = len_v3v3(p0, edge->b) + len_v3v3(p1, edge->a);
    if (std::min(fwd, rev) > 2.0f * tol) {
      break;
    }
    if (rev < fwd) {
      std::reverse(pts.begin(), pts.end());
    }
    float len = 0.0f;
    Vector<float> at;
    at.append(0.0f);
    float prev[3];
    sheet_face_point(g.nu, pts[0].x, pts[0].y, prev);
    for (int i = 1; i < pts.size(); i++) {
      float p[3];
      sheet_face_point(g.nu, pts[i].x, pts[i].y, p);
      len += len_v3v3(p, prev);
      copy_v3_v3(prev, p);
      at.append(len);
    }
    if (len <= 0.0f) {
      break;
    }
    for (float &x : at) {
      x /= len;
    }
    g.pc = std::move(pts);
    g.pc_at = std::move(at);
    g.kind = CoedgeGeom::PCURVE;
    break;
  }
}

/** Point at `t` in [0, 1] along the coedge. `r_has_uv` is false for a bare chord. */
static void coedge_geom_eval(const CoedgeGeom &g, const float t, float3 &r_co, float2 &r_uv, bool &r_has_uv)
{
  r_has_uv = true;
  switch (g.kind) {
    case CoedgeGeom::SIDE: {
      float t0 = 0.0f, t1 = 1.0f;
      edge_span(g.edge, &t0, &t1);
      float u = 0.0f, v = 0.0f;
      side_uv_at(g.edge->side, t0 + (t1 - t0) * t, u, v);
      r_uv = float2(u, v);
      sheet_face_point(g.nu, u, v, r_co);
      return;
    }
    case CoedgeGeom::PCURVE: {
      int i = 0;
      while (i + 2 < g.pc_at.size() && g.pc_at[i + 1] < t) {
        i++;
      }
      const float span = g.pc_at[i + 1] - g.pc_at[i];
      const float f = (span > 1.0e-12f) ? clamp_f((t - g.pc_at[i]) / span, 0.0f, 1.0f) : 0.0f;
      r_uv = math::interpolate(g.pc[i], g.pc[i + 1], f);
      sheet_face_point(g.nu, r_uv.x, r_uv.y, r_co);
      return;
    }
    case CoedgeGeom::CHORD:
      r_co = math::interpolate(float3(g.edge->a), float3(g.edge->b), t);
      r_has_uv = false;
      return;
  }
}

/**
 * Samples of the coedge's own geometry, refined until each chord is within `stol`
 * of the midpoint of its span.
 */
static void coedge_samples(Curve *cu,
                           const CurveSheetEdge *edge,
                           const float stol,
                           Vector<float3> &r_co,
                           Vector<float2> &r_uv)
{
  CoedgeGeom g;
  coedge_geom_init(cu, edge, g);
  r_co.clear();
  r_uv.clear();
  Vector<bool> has_uv;
  auto push = [&](const float t) {
    float3 co;
    float2 uv;
    bool ok;
    coedge_geom_eval(g, t, co, uv, ok);
    r_co.append(co);
    r_uv.append(uv);
    has_uv.append(ok);
  };
  auto refine = [&](auto &&self, const float ta, const float tb, const float3 pa, const float3 pb, const int depth) -> void {
    const float tm = 0.5f * (ta + tb);
    float3 pm;
    float2 uvm;
    bool ok;
    coedge_geom_eval(g, tm, pm, uvm, ok);
    if (depth >= 9 || math::distance(pm, (pa + pb) * 0.5f) <= stol) {
      return;
    }
    self(self, ta, tm, pa, pm, depth + 1);
    r_co.append(pm);
    r_uv.append(uvm);
    has_uv.append(ok);
    self(self, tm, tb, pm, pb, depth + 1);
  };
  if (g.kind == CoedgeGeom::CHORD) {
    push(0.0f);
    push(1.0f);
  }
  else {
    float3 co0, co1;
    float2 uv0;
    bool ok;
    coedge_geom_eval(g, 0.0f, co0, uv0, ok);
    coedge_geom_eval(g, 1.0f, co1, uv0, ok);
    const bool closed = math::distance(co0, co1) <= stol;
    int spans = closed ? 8 : 4;
    if (g.kind == CoedgeGeom::PCURVE) {
      spans = std::max(int(g.pc.size()) - 1, spans);
    }
    push(0.0f);
    for (int s = 0; s < spans; s++) {
      const float ta = float(s) / float(spans);
      const float tb = float(s + 1) / float(spans);
      const float3 pa = r_co.last();
      push(tb);
      const float3 pb = r_co.last();
      const float2 uvb = r_uv.last();
      const bool okb = has_uv.last();
      r_co.remove_last();
      r_uv.remove_last();
      has_uv.remove_last();
      refine(refine, ta, tb, pa, pb, 0);
      r_co.append(pb);
      r_uv.append(uvb);
      has_uv.append(okb);
    }
  }
  /* A chord has no UV of its own. Walk it onto the face. */
  if (g.nu != nullptr) {
    float2 seed(0.5f, 0.5f);
    bool have_seed = false;
    for (int i = 0; i < r_co.size(); i++) {
      if (has_uv[i]) {
        seed = r_uv[i];
        have_seed = true;
        continue;
      }
      float2 uv;
      project_point(g.nu, r_co[i], have_seed ? &seed : nullptr, stol, uv);
      r_uv[i] = uv;
      seed = uv;
      have_seed = true;
    }
  }
}

/** A curve made from the coedge's own geometry, with the coedge in slot A. */
static CurveSheetCurve *curve_from_coedge(Curve *cu, CurveSheetEdge *edge, const float stol)
{
  Vector<float3> co;
  Vector<float2> uv;
  coedge_samples(cu, edge, stol, co, uv);
  CurveSheetCurve *curve = curve_new(cu, co);
  curve_set_slot(curve, 0, edge, uv, false);
  const float tol = sheet_tol_of(cu);
  if (edge->vert_a_id == 0) {
    edge->vert_a_id = vert_find_or_add(cu, co.first(), tol);
  }
  if (edge->vert_b_id == 0) {
    edge->vert_b_id = vert_find_or_add(cu, co.last(), tol);
  }
  curve->vert_a_id = edge->vert_a_id;
  curve->vert_b_id = edge->vert_b_id;
  if (co.size() > 2 && math::distance(co.first(), co.last()) <= stol) {
    curve->flag |= CU_SHEET_CURVE_CLOSED;
  }
  curve_measure(cu, curve);
  return curve;
}

/** Replace every use of vertex `from` with `to` and drop `from`. */
static void vert_merge(Curve *cu, const int from, const int to)
{
  if (from == 0 || to == 0 || from == to) {
    return;
  }
  sheet_delta_link(cu, from, to, SREL_MERGED);
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.vert_a_id == from) {
      edge.vert_a_id = to;
    }
    if (edge.vert_b_id == from) {
      edge.vert_b_id = to;
    }
  }
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    if (curve.vert_a_id == from) {
      curve.vert_a_id = to;
    }
    if (curve.vert_b_id == from) {
      curve.vert_b_id = to;
    }
  }
  if (CurveSheetVertex *vert = vert_by_id(cu, from)) {
    sheet_unlink(cu, &cu->sheet_verts, vert);
    MEM_freeN(vert);
  }
}

/**
 * Which way `edge` runs along `curve`: compare its own direction near a quarter of
 * its length with the curve's direction at the closest sample.
 */
/** Point at `t` along the polyline of `curve`, by length. */
static float3 curve_point_at(const CurveSheetCurve *curve, float t)
{
  const float total = curve_length(curve);
  float want = clamp_f(t, 0.0f, 1.0f) * total;
  for (int i = 0; i + 1 < curve->co_num; i++) {
    const float3 a = curve_co(curve, i);
    const float3 b = curve_co(curve, i + 1);
    const float len = math::distance(a, b);
    if (want <= len || i + 2 == curve->co_num) {
      return math::interpolate(a, b, (len > 1.0e-12f) ? clamp_f(want / len, 0.0f, 1.0f) : 0.0f);
    }
    want -= len;
  }
  return curve_co(curve, 0);
}

static bool coedge_runs_backwards(Curve *cu, const CurveSheetEdge *edge, const CurveSheetCurve *curve)
{
  if (curve->co_num < 2) {
    return false;
  }
  /* A coedge that still has a curve of its own knows its direction from it, also when
   * it is closed and its ends tell nothing. */
  const CurveSheetCurve *own = curve_by_id(cu, edge->curve_id);
  if (own == curve || (own != nullptr && own->co_num < 2)) {
    own = nullptr;
  }
  CoedgeGeom g;
  coedge_geom_init(cu, edge, g);
  float dot_sum = 0.0f;
  for (const float t : {0.3f, 0.7f}) {
    float3 p0, p1;
    float2 uv;
    bool ok;
    if (own != nullptr) {
      const float s0 = edge->reversed ? 1.0f - (t - 0.02f) : t - 0.02f;
      const float s1 = edge->reversed ? 1.0f - (t + 0.02f) : t + 0.02f;
      p0 = curve_point_at(own, s0);
      p1 = curve_point_at(own, s1);
    }
    else {
      coedge_geom_eval(g, t - 0.02f, p0, uv, ok);
      coedge_geom_eval(g, t + 0.02f, p1, uv, ok);
    }
    if (math::distance(p0, p1) < 1.0e-9f) {
      continue;
    }
    int seg;
    float f;
    curve_closest(curve, (p0 + p1) * 0.5f, seg, f);
    const float3 tc = curve_co(curve, seg + 1) - curve_co(curve, seg);
    dot_sum += math::dot(math::normalize(p1 - p0), math::normalize(tc));
  }
  if (fabsf(dot_sum) > 1.0e-3f) {
    return dot_sum < 0.0f;
  }
  /* Too short or straight across: decide by the ends. */
  const float3 a(edge->a), b(edge->b);
  const float3 c0 = curve_co(curve, 0), c1 = curve_co(curve, curve->co_num - 1);
  return math::distance(a, c1) + math::distance(b, c0) < math::distance(a, c0) + math::distance(b, c1);
}

/**
 * Put `edge` on `curve` in `slot`: its UV are the curve samples projected onto its
 * face, seeded from its own geometry. Its end vertices become the curve's vertices.
 */
static void curve_attach(Curve *cu,
                         CurveSheetCurve *curve,
                         const int slot,
                         CurveSheetEdge *edge,
                         const float stol,
                         const int force_reversed = -1)
{
  Nurb *nu = nurb_at(cu, edge->nu_index);
  const float tol = sheet_tol_of(cu);
  /* An open curve: the ends say which way the coedge runs, when they are clear. */
  bool reversed = false;
  bool by_ends = false;
  if (force_reversed >= 0) {
    reversed = force_reversed != 0;
    by_ends = true;
  }
  else if ((curve->flag & CU_SHEET_CURVE_CLOSED) == 0 && curve->co_num >= 2) {
    const float3 a(edge->a), b(edge->b);
    const float3 c0 = curve_co(curve, 0), c1 = curve_co(curve, curve->co_num - 1);
    const float same = math::distance(a, c0) + math::distance(b, c1);
    const float cross = math::distance(a, c1) + math::distance(b, c0);
    if (std::min(same, cross) <= 4.0f * tol && fabsf(same - cross) > 2.0f * tol) {
      reversed = cross < same;
      by_ends = true;
    }
  }
  if (!by_ends) {
    reversed = coedge_runs_backwards(cu, edge, curve);
  }
  Vector<float2> uv(curve->co_num, float2(0.5f));
  if (nu != nullptr && is_face_nurb(nu)) {
    /* Seeds from the coedge's own samples: the closest of them starts the walk. */
    Vector<float3> own_co;
    Vector<float2> own_uv;
    coedge_samples(cu, edge, stol, own_co, own_uv);
    float2 seed(0.5f);
    bool have_seed = false;
    for (int i = 0; i < curve->co_num; i++) {
      const float3 p = curve_co(curve, i);
      if (!have_seed) {
        float best = 1.0e30f;
        for (int k = 0; k < own_co.size(); k++) {
          const float d = math::distance(own_co[k], p);
          if (d < best) {
            best = d;
            seed = own_uv[k];
          }
        }
        have_seed = !own_co.is_empty();
      }
      float2 r;
      project_point(nu, p, have_seed ? &seed : nullptr, stol, r);
      uv[i] = r;
      seed = r;
      have_seed = true;
    }
  }
  if (slot == 0) {
    curve->coedge_a = 0;
  }
  else {
    curve->coedge_b = 0;
  }
  curve_set_slot(curve, slot, edge, uv, reversed);
  if (curve->vert_a_id == 0) {
    curve->vert_a_id = reversed ? edge->vert_b_id : edge->vert_a_id;
  }
  if (curve->vert_b_id == 0) {
    curve->vert_b_id = reversed ? edge->vert_a_id : edge->vert_b_id;
  }
  /* Only vertices at the same place become one: a wrong guess of the direction
   * must not tie two corners of the sheet together. */
  auto merge_near = [&](const int from, const int to) {
    const CurveSheetVertex *vf = vert_by_id(cu, from);
    const CurveSheetVertex *vt = vert_by_id(cu, to);
    if (vf != nullptr && vt != nullptr && len_v3v3(vf->co, vt->co) <= 4.0f * tol) {
      vert_merge(cu, from, to);
    }
  };
  if (curve->flag & CU_SHEET_CURVE_CLOSED) {
    merge_near(edge->vert_a_id, curve->vert_a_id);
    merge_near(edge->vert_b_id, curve->vert_a_id);
    merge_near(curve->vert_b_id, curve->vert_a_id);
    curve->vert_b_id = curve->vert_a_id;
  }
  else {
    merge_near(reversed ? edge->vert_b_id : edge->vert_a_id, curve->vert_a_id);
    merge_near(reversed ? edge->vert_a_id : edge->vert_b_id, curve->vert_b_id);
  }
  curve_measure(cu, curve);
}

/** Make the samples follow the coedge's own face again after that face moved. */
static void curve_follow_face(Curve *cu, CurveSheetCurve *curve, const int slot, const float stol)
{
  CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(curve, slot));
  if (edge == nullptr) {
    return;
  }
  if (edge->side >= 0 && coedge_side_uv_holds(cu, edge)) {
    /* A parameter side is its face's boundary: sample it again. */
    Vector<float3> co;
    Vector<float2> uv;
    coedge_samples(cu, edge, stol, co, uv);
    if (edge->reversed) {
      std::reverse(co.begin(), co.end());
      std::reverse(uv.begin(), uv.end());
    }
    curve_set_co(curve, co);
    curve_set_slot(curve, slot, edge, uv, edge->reversed != 0);
  }
  else if (const float *uv = curve_slot_uv(curve, slot)) {
    Nurb *nu = nurb_at(cu, edge->nu_index);
    if (nu != nullptr && is_face_nurb(nu)) {
      for (int i = 0; i < curve->co_num; i++) {
        sheet_face_point(nu, uv[i * 2], uv[i * 2 + 1], &curve->co[size_t(i) * 3]);
      }
    }
  }
  curve_measure(cu, curve);
}

/**
 * Split a known sample interval on every use of a shared curve. A resolved intersection
 * vertex can be supplied so another support does not create a separate endpoint.
 */
static int curve_split_at(Curve *cu,
                          CurveSheetCurve *curve,
                          const int seg,
                          const float f,
                          const float3 &q,
                          const int resolved_vertex = 0)
{
  const int n = curve->co_num;
  if (seg < 0 || seg + 1 >= n || !std::isfinite(f) || f < 0.0f || f > 1.0f) {
    return 0;
  }
  const float sample_t = float(seg) + f;
  if (sample_t <= 0.0f) {
    return curve->vert_a_id;
  }
  if (sample_t >= float(n - 1)) {
    return curve->vert_b_id;
  }
  if (resolved_vertex != 0 && vert_by_id(cu, resolved_vertex) == nullptr) {
    return 0;
  }
  const int vert = resolved_vertex != 0 ? resolved_vertex : vert_new(cu, q)->vert_id;
  if (resolved_vertex == 0) {
    sheet_delta_link(cu, curve->curve_id, vert, SREL_GENERATED);
  }
  /* Do not duplicate a sample when the split falls exactly at that sample. */
  const int before = int(std::ceil(sample_t));
  const int after = int(std::floor(sample_t)) + 1;
  Vector<float3> co1, co2;
  for (int i = 0; i < before; i++) {
    co1.append(curve_co(curve, i));
  }
  co1.append(q);
  co2.append(q);
  for (int i = after; i < n; i++) {
    co2.append(curve_co(curve, i));
  }
  CurveSheetCurve *second = curve_new(cu, co2);
  sheet_delta_link(cu, curve->curve_id, second->curve_id, SREL_SPLIT);
  second->vert_a_id = vert;
  second->vert_b_id = curve->vert_b_id;
  curve->vert_b_id = vert;
  curve->flag &= ~CU_SHEET_CURVE_CLOSED;
  CurveSheetEdge *halves[2][2] = {{nullptr, nullptr}, {nullptr, nullptr}};
  for (int slot = 0; slot < 2; slot++) {
    const float *uv = curve_slot_uv(curve, slot);
    CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(curve, slot));
    if (uv == nullptr || edge == nullptr) {
      if (edge != nullptr && getenv("FILLET_WHY") != nullptr) {
        fprintf(stderr,
                "FILLET_WHY split-drops-slot curve=%d slot=%d coedge=%d face=%d: no UV samples\n",
                curve->curve_id,
                slot,
                edge->edge_id,
                edge->face_id);
      }
      curve_clear_slot(curve, slot);
      continue;
    }
    Vector<float2> uv1, uv2;
    for (int i = 0; i < before; i++) {
      uv1.append(float2(&uv[i * 2]));
    }
    /* Across the seam of a closed carrier the two samples are almost a turn apart in UV; the
     * point between them is a short step past one of them, not half way round. */
    const float2 uv_a(&uv[seg * 2]);
    float2 step = float2(&uv[(seg + 1) * 2]) - uv_a;
    float2 uvq = uv_a;
    if (const Nurb *nu = nurb_at(cu, edge->nu_index)) {
      const bool cyclic[2] = {(nu->flagu & CU_NURB_CYCLIC) != 0, (nu->flagv & CU_NURB_CYCLIC) != 0};
      for (int axis = 0; axis < 2; axis++) {
        if (cyclic[axis]) {
          step[axis] -= roundf(step[axis]);
        }
      }
      uvq = uv_a + step * f;
      for (int axis = 0; axis < 2; axis++) {
        if (cyclic[axis]) {
          uvq[axis] -= floorf(uvq[axis]);
        }
      }
    }
    else {
      uvq = uv_a + step * f;
    }
    /* A LINE/CIRCLE split lies on its exact geometry, not its sample chord. Keep
     * both support pcurves on that same point, using the interpolated UV as seed. */
    if (const Nurb *nu = nurb_at(cu, edge->nu_index)) {
      float2 projected;
      if (project_point(nu, q, &uvq, sheet_sample_tol(cu), projected) <= sheet_tol_of(cu)) {
        uvq = projected;
      }
    }
    uv1.append(uvq);
    uv2.append(uvq);
    for (int i = after; i < n; i++) {
      uv2.append(float2(&uv[i * 2]));
    }
    const bool rev = edge->reversed != 0;
    /* The edge keeps the half it starts on, the new coedge takes the other. */
    CurveSheetEdge *neu = MEM_callocN<CurveSheetEdge>("CurveSheetSplit");
    *neu = *edge;
    neu->next = neu->prev = nullptr;
    neu->edge_id = sheet_id(cu);
    sheet_delta_link(cu, edge->edge_id, neu->edge_id, SREL_SPLIT);
    neu->partner_edge_id = 0;
    neu->shared_edge_id = 0;
    BLI_insertlinkafter(&cu->sheet_edges, edge, neu);
    float t0 = 0.0f, t1 = 1.0f;
    edge_span(edge, &t0, &t1);
    float tm = 0.5f * (t0 + t1);
    if (edge->side >= 0) {
      switch (edge->side) {
        case CU_SHEET_SIDE_U1:
          tm = uvq.y;
          break;
        case CU_SHEET_SIDE_V1:
          tm = 1.0f - uvq.x;
          break;
        case CU_SHEET_SIDE_U0:
          tm = 1.0f - uvq.y;
          break;
        default:
          tm = uvq.x;
          break;
      }
    }
    edge->t0 = t0;
    edge->t1 = tm;
    neu->t0 = tm;
    neu->t1 = t1;
    const int old_b = edge->vert_b_id;
    edge->vert_b_id = vert;
    neu->vert_a_id = vert;
    neu->vert_b_id = old_b;
    copy_v3_v3(edge->b, q);
    copy_v3_v3(neu->a, q);
    curve_clear_slot(curve, slot);
    if (!rev) {
      curve_set_slot(curve, slot, edge, uv1, false);
      curve_set_slot(second, slot, neu, uv2, false);
      halves[0][slot] = edge;
      halves[1][slot] = neu;
    }
    else {
      curve_set_slot(second, slot, edge, uv2, true);
      curve_set_slot(curve, slot, neu, uv1, true);
      halves[0][slot] = neu;
      halves[1][slot] = edge;
    }
  }
  curve_set_co(curve, co1);
  /* Both halves lie on the exact curve of the whole, over their part of its range. */
  curve_kind_copy(second, curve);
  curve_kind_range(curve);
  for (int part = 0; part < 2; part++) {
    CurveSheetEdge *a = halves[part][0];
    CurveSheetEdge *b = halves[part][1];
    if (a != nullptr && b != nullptr) {
      a->partner_edge_id = b->edge_id;
      b->partner_edge_id = a->edge_id;
      a->flag = short(a->flag & ~CU_SHEET_EDGE_LAMINAR);
      b->flag = short(b->flag & ~CU_SHEET_EDGE_LAMINAR);
    }
    else if (a != nullptr || b != nullptr) {
      CurveSheetEdge *only = (a != nullptr) ? a : b;
      only->partner_edge_id = 0;
      only->flag = short(only->flag | CU_SHEET_EDGE_LAMINAR);
    }
  }
  curve_measure(cu, curve);
  curve_measure(cu, second);
  return vert;
}

/** Point on a known sample interval, retaining analytic geometry where available. */
float3 curve_sample_point(const CurveSheetCurve *curve, const int seg, const float f)
{
  const float3 a = curve_co(curve, seg), b = curve_co(curve, seg + 1);
  if (curve->curve_kind == CU_SHEET_CURVE_KIND_CIRCLE) {
    const float t0 = circle_angle(curve, a);
    float dt = circle_angle(curve, b) - t0;
    dt -= 2.0f * float(M_PI) * roundf(dt / (2.0f * float(M_PI)));
    return curve_kind_point(curve, double(t0 + dt * f));
  }
  return math::interpolate(a, b, f);
}

/** Split at the closest sample interval, synchronizing both coedges and their pcurves. */
static int curve_split(Curve *cu,
                       CurveSheetCurve *curve,
                       const float p[3],
                       const float snap,
                       const int resolved_vertex = 0)
{
  int seg;
  float f;
  curve_closest(curve, float3(p), seg, f);
  const float3 q = curve_sample_point(curve, seg, f);
  if (math::distance(q, curve_co(curve, 0)) <= snap) {
    return curve->vert_a_id;
  }
  if (math::distance(q, curve_co(curve, curve->co_num - 1)) <= snap) {
    return curve->vert_b_id;
  }
  if (resolved_vertex != 0) {
    const CurveSheetVertex *vertex = vert_by_id(cu, resolved_vertex);
    if (vertex == nullptr || math::distance(float3(vertex->co), q) > sheet_tol_of(cu)) {
      return 0;
    }
    return curve_split_at(cu, curve, seg, f, float3(vertex->co), resolved_vertex);
  }
  return curve_split_at(cu, curve, seg, f, q);
}

/** Distance from `p` to the coedge's curve, or to its chord when it has none. */
static float coedge_distance(Curve *cu, const CurveSheetEdge *edge, const float p[3])
{
  if (const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id)) {
    if (curve->co_num >= 2) {
      int seg;
      float f;
      return curve_closest(curve, float3(p), seg, f);
    }
  }
  float t = 0.0f;
  return seg_param(edge->a, edge->b, p, &t);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Keeping curves, pairs and loops consistent
 * \{ */

/** Every coedge on a curve of its own or shared, and every curve on live coedges. */
static void sheet_curves_ensure(Curve *cu, const float stol)
{
  const float tol = sheet_tol_of(cu);
  for (CurveSheetCurve &curve_ref : listbase_typed<CurveSheetCurve>(cu->sheet_curves).items_mutable()) {
    CurveSheetCurve *curve = &curve_ref;
    for (int slot = 0; slot < 2; slot++) {
      const int id = curve_slot_coedge(curve, slot);
      CurveSheetEdge *edge = edge_by_id(cu, id);
      if (id != 0 && (edge == nullptr || edge->curve_id != curve->curve_id ||
                      curve_slot_uv(curve, slot) == nullptr))
      {
        curve_clear_slot(curve, slot);
      }
    }
    if (curve->coedge_a == 0 && curve->coedge_b == 0) {
      curve_free(cu, curve);
    }
  }
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    if (curve == nullptr || curve_slot_of(curve, edge.edge_id) < 0) {
      edge.curve_id = 0;
      curve_from_coedge(cu, &edge, stol);
    }
  }
  /* A curve on one face only must lie on that face. One that no longer does belongs
   * to a face that moved. */
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    const bool one = (curve.coedge_a == 0) != (curve.coedge_b == 0);
    if (one && curve_measure(cu, &curve) > tol * 0.5f) {
      curve_follow_face(cu, &curve, curve.coedge_a != 0 ? 0 : 1, stol);
    }
  }
}

/** Break a pair. A curve they shared stays with `keep`; `other` gets a copy on its own face. */
static void sheet_unpair(Curve *cu, CurveSheetEdge *keep, CurveSheetEdge *other, const float stol)
{
  keep->partner_edge_id = 0;
  keep->shared_edge_id = 0;
  keep->flag = short(keep->flag | CU_SHEET_EDGE_LAMINAR);
  if (other == nullptr) {
    return;
  }
  if (other->partner_edge_id == keep->edge_id) {
    other->partner_edge_id = 0;
    other->shared_edge_id = 0;
    other->flag = short(other->flag | CU_SHEET_EDGE_LAMINAR);
  }
  CurveSheetCurve *curve = curve_by_id(cu, keep->curve_id);
  if (curve == nullptr || other->curve_id != curve->curve_id) {
    return;
  }
  const int slot = curve_slot_of(curve, other->edge_id);
  const float *uv = curve_slot_uv(curve, slot);
  if (slot < 0 || uv == nullptr) {
    return;
  }
  Vector<float3> co;
  Vector<float2> own;
  for (int i = 0; i < curve->co_num; i++) {
    co.append(curve_co(curve, i));
    own.append(float2(&uv[i * 2]));
  }
  const bool rev = other->reversed != 0;
  curve_clear_slot(curve, slot);
  CurveSheetCurve *copy = curve_new(cu, co);
  copy->vert_a_id = curve->vert_a_id;
  copy->vert_b_id = curve->vert_b_id;
  copy->flag = curve->flag;
  curve_kind_copy(copy, curve);
  curve_set_slot(copy, 0, other, own, rev);
  curve_follow_face(cu, copy, 0, stol);
  const int keep_slot = curve_slot_of(curve, keep->edge_id);
  if (keep_slot >= 0) {
    curve_follow_face(cu, curve, keep_slot, stol);
  }
}

/** The largest distance from a sample of one curve to the other, both ways: how far from being
 * the same boundary two curves within `tol` are. Zero when they are the same curve. */
static float curve_shape_gap(const CurveSheetCurve *a, const CurveSheetCurve *b)
{
  if (a->co_num < 2 || b->co_num < 2) {
    return 1.0e30f;
  }
  int seg;
  float f;
  float worst = 0.0f;
  for (int i = 0; i < b->co_num; i++) {
    worst = std::max(worst, curve_closest(a, curve_co(b, i), seg, f));
  }
  for (int i = 0; i < a->co_num; i++) {
    const float d = curve_closest(b, curve_co(a, i), seg, f);
    if (d > worst) {
      worst = d;
    }
  }
  return worst;
}

/** Two laminar curves along the same 3D boundary, within `tol` everywhere. */
static bool curve_shape_match(const CurveSheetCurve *a, const CurveSheetCurve *b, const float tol)
{
  if (a->co_num < 2 || b->co_num < 2) {
    return false;
  }
  const bool closed_a = (a->flag & CU_SHEET_CURVE_CLOSED) != 0;
  const bool closed_b = (b->flag & CU_SHEET_CURVE_CLOSED) != 0;
  const float len_a = curve_length(a);
  const float len_b = curve_length(b);
  const bool deg_a = len_a <= tol * 0.5f;
  const bool deg_b = len_b <= tol * 0.5f;
  if (deg_a || deg_b) {
    /* A pole of a fan: two degenerate sides at the same point. */
    return deg_a && deg_b && math::distance(curve_co(a, 0), curve_co(b, 0)) <= tol;
  }
  if (closed_a != closed_b || fabsf(len_a - len_b) > 4.0f * tol + 0.02f * std::max(len_a, len_b)) {
    return false;
  }
  if (!closed_a) {
    const float3 a0 = curve_co(a, 0), a1 = curve_co(a, a->co_num - 1);
    const float3 b0 = curve_co(b, 0), b1 = curve_co(b, b->co_num - 1);
    const float same = math::distance(a0, b0) + math::distance(a1, b1);
    const float cross = math::distance(a0, b1) + math::distance(a1, b0);
    if (std::min(same, cross) > tol * 2.0f) {
      return false;
    }
  }
  int seg;
  float f;
  for (int i = 0; i < b->co_num; i++) {
    if (curve_closest(a, curve_co(b, i), seg, f) > tol) {
      return false;
    }
  }
  for (int i = 0; i < a->co_num; i++) {
    if (curve_closest(b, curve_co(a, i), seg, f) > tol) {
      return false;
    }
  }
  return true;
}

/** Join two laminar coedges on the finer of their curves. */
static void sheet_join(Curve *cu, Object *ob, CurveSheetEdge *a, CurveSheetEdge *b, const float stol)
{
  CurveSheetCurve *ca = curve_by_id(cu, a->curve_id);
  CurveSheetCurve *cb = curve_by_id(cu, b->curve_id);
  if (ca != nullptr && cb != nullptr && ca != cb) {
    /* Keep the curve of a parameter side: its UV is exact. Projecting a closed side
     * onto a closed face instead wraps around the seam halfway along. Otherwise keep
     * the finer one. */
    const bool side_a = a->side >= 0;
    const bool side_b = b->side >= 0;
    const bool keep_a = (side_a != side_b) ? side_a : ca->co_num >= cb->co_num;
    CurveSheetCurve *keep = keep_a ? ca : cb;
    CurveSheetEdge *moved = keep_a ? b : a;
    /* The direction comes from the curve the coedge leaves, before it is gone. So does a
     * kind the kept curve does not have. */
    const bool rev = coedge_runs_backwards(cu, moved, keep);
    CurveSheetCurve left = keep_a ? *cb : *ca;
    const ListBaseT<Nurb> left_geometry = left.geometry;
    left.geometry = {nullptr, nullptr};
    BKE_nurbList_duplicate(&left.geometry, &left_geometry);
    curve_release(cu, moved);
    const int slot = (keep->coedge_a == 0) ? 0 : 1;
    curve_attach(cu, keep, slot, moved, stol, rev ? 1 : 0);
    if (keep->curve_kind == CU_SHEET_CURVE_KIND_UNKNOWN &&
        left.curve_kind != CU_SHEET_CURVE_KIND_UNKNOWN)
    {
      curve_kind_copy(keep, &left);
    }
    BKE_nurbList_free(&left.geometry);
  }
  make_share(cu, ob, a, b);
  /* The two boundary edges are one seam: each keeps the other's source. */
  sheet_delta_link(cu, b->edge_id, a->edge_id, SREL_MERGED);
  sheet_delta_link(cu, a->edge_id, b->edge_id, SREL_MERGED);
}

/** Bounding box test of two curves, grown by `tol`. */
static bool curve_bounds_touch(const CurveSheetCurve *a, const CurveSheetCurve *b, const float tol)
{
  float amn[3] = {1.0e30f, 1.0e30f, 1.0e30f}, amx[3] = {-1.0e30f, -1.0e30f, -1.0e30f};
  float bmn[3] = {1.0e30f, 1.0e30f, 1.0e30f}, bmx[3] = {-1.0e30f, -1.0e30f, -1.0e30f};
  for (int i = 0; i < a->co_num; i++) {
    minmax_v3v3_v3(amn, amx, &a->co[size_t(i) * 3]);
  }
  for (int i = 0; i < b->co_num; i++) {
    minmax_v3v3_v3(bmn, bmx, &b->co[size_t(i) * 3]);
  }
  for (int k = 0; k < 3; k++) {
    if (amx[k] + tol < bmn[k] || bmx[k] + tol < amn[k]) {
      return false;
    }
  }
  return true;
}

/**
 * A closed curve has one seam vertex. The two faces that share it can pick different
 * vertices at that seam: each face imprints the ring from its own sample, and on a freeform
 * carrier the two samples are not exactly the same point (a torus rim gives about 0.05 of
 * arc between them, well past the sheet tolerance). The curve then records one of them and
 * the other coedge's endpoint is far from its own curve, which every later step reads as a
 * broken pairing.
 *
 * Move both coedges onto the curve's own seam vertex. The moved vertex stays as it is: the
 * ring is closed, so its identity is what matters, not where its sample starts. Two coedges
 * that end up running the same way round are turned against each other, which is what a
 * partner pair on a closed curve must be.
 */
static void sheet_closed_seams(Curve *cu)
{
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    if ((curve.flag & CU_SHEET_CURVE_CLOSED) == 0 || curve.co_num < 2 ||
        curve.vert_a_id == 0 || curve.vert_a_id != curve.vert_b_id)
    {
      continue;
    }
    const CurveSheetVertex *seam = vert_by_id(cu, curve.vert_a_id);
    if (seam == nullptr) {
      continue;
    }
    Vector<CurveSheetEdge *> coedges;
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.curve_id == curve.curve_id) {
        coedges.append(&edge);
      }
    }
    /* Only a seam the two sides disagree on is moved. A rim both sides already sample at
     * the same vertex is left exactly as it is, direction included. */
    bool needs_move = false;
    for (const CurveSheetEdge *edge : coedges) {
      needs_move |= edge->vert_a_id != curve.vert_a_id || edge->vert_b_id != curve.vert_a_id;
    }
    bool needs_turn = false;
    for (int i = 0; i < coedges.size(); i++) {
      for (int j = i + 1; j < coedges.size(); j++) {
        needs_turn |= coedges[i]->partner_edge_id == coedges[j]->edge_id &&
                      coedges[i]->reversed == coedges[j]->reversed;
      }
    }
    if (!needs_move && !needs_turn) {
      continue;
    }
    if (std::getenv("SHEET_CLOSED_SEAM_DEBUG") != nullptr) {
      fprintf(stderr,
              "CLOSED_SEAM_DEBUG curve=%d seam=%d move=%d turn=%d coedges=%d\n",
              curve.curve_id,
              curve.vert_a_id,
              int(needs_move),
              int(needs_turn),
              int(coedges.size()));
      for (const CurveSheetEdge *edge : coedges) {
        fprintf(stderr,
                "CLOSED_SEAM_EDGE curve=%d edge=%d face=%d verts=(%d,%d) reversed=%d "
                "partner=%d\n",
                curve.curve_id,
                edge->edge_id,
                edge->face_id,
                edge->vert_a_id,
                edge->vert_b_id,
                edge->reversed,
                edge->partner_edge_id);
      }
    }
    for (CurveSheetEdge *edge : coedges) {
      edge->vert_a_id = curve.vert_a_id;
      edge->vert_b_id = curve.vert_a_id;
      copy_v3_v3(edge->a, seam->co);
      copy_v3_v3(edge->b, seam->co);
    }
    for (int i = 0; i < coedges.size(); i++) {
      for (int j = i + 1; j < coedges.size(); j++) {
        if (coedges[i]->partner_edge_id == coedges[j]->edge_id &&
            coedges[i]->reversed == coedges[j]->reversed)
        {
          coedge_flip(coedges[j]);
        }
      }
    }
  }
}

/** Put vertices on the curve ends and coedge ends on their vertices. */
static void sheet_curves_sync(Curve *cu)
{
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    if (curve.co_num < 1) {
      continue;
    }
    vert_move(cu, curve.vert_a_id, &curve.co[0]);
    vert_move(cu, curve.vert_b_id, &curve.co[size_t(curve.co_num - 1) * 3]);
    for (int slot = 0; slot < 2; slot++) {
      CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(&curve, slot));
      if (edge == nullptr) {
        continue;
      }
      const float *first = &curve.co[0];
      const float *last = &curve.co[size_t(curve.co_num - 1) * 3];
      copy_v3_v3(edge->a, edge->reversed ? last : first);
      copy_v3_v3(edge->b, edge->reversed ? first : last);
    }
  }
}

/** UV of a coedge in its own direction: its curve slot, or nothing. */
bool coedge_uv(Curve *cu, const CurveSheetEdge *edge, Vector<float2> &r_uv)
{
  r_uv.clear();
  const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
  const int slot = curve_slot_of(curve, edge->edge_id);
  const float *uv = (slot >= 0) ? curve_slot_uv(curve, slot) : nullptr;
  if (uv == nullptr) {
    return false;
  }
  for (int i = 0; i < curve->co_num; i++) {
    r_uv.append(float2(&uv[i * 2]));
  }
  if (edge->reversed) {
    std::reverse(r_uv.begin(), r_uv.end());
  }
  return true;
}

/* -------------------------------------------------------------------- */
/** \name Redundant seam vertices on one exact circle
 * \{ */

/** Two curve records describe the same exact circle when kind, origin, axis and radius
 * agree. Cutting a closed circle produces separate records for its pieces, so identity
 * cannot be read from `curve_id`. The axis may point either way. */
static bool curves_same_circle(const CurveSheetCurve *a, const CurveSheetCurve *b)
{
  if (a == nullptr || b == nullptr || a == b ||
      a->curve_kind != CU_SHEET_CURVE_KIND_CIRCLE ||
      b->curve_kind != CU_SHEET_CURVE_KIND_CIRCLE)
  {
    return false;
  }
  const double scale = std::max(1.0, std::max(a->curve_radius, b->curve_radius));
  const double tol = std::max(std::max(a->curve_tol, b->curve_tol), 1.0e-6) * 8.0 * scale;
  if (std::fabs(a->curve_radius - b->curve_radius) > tol) {
    return false;
  }
  for (int i = 0; i < 3; i++) {
    if (std::fabs(a->curve_origin[i] - b->curve_origin[i]) > tol) {
      return false;
    }
  }
  /* The axis is a direction, so an opposite sign describes the same plane and circle. */
  double dot = 0.0, la = 0.0, lb = 0.0;
  for (int i = 0; i < 3; i++) {
    dot += a->curve_dir[i] * b->curve_dir[i];
    la += a->curve_dir[i] * a->curve_dir[i];
    lb += b->curve_dir[i] * b->curve_dir[i];
  }
  if (la <= 0.0 || lb <= 0.0) {
    return false;
  }
  return std::fabs(dot) >= (1.0 - 1.0e-4) * std::sqrt(la * lb);
}

/** The two coedges of one face at `vert_id` that lie on this circle, in loop order.
 * Returns false unless exactly two exist and they are distinct records. */
static bool circle_face_arcs_at(Curve *cu,
                                const int vert_id,
                                const int face_id,
                                const CurveSheetCurve *ref,
                                CurveSheetEdge **r_a,
                                CurveSheetEdge **r_b)
{
  Vector<CurveSheetEdge *> found;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id) {
      continue;
    }
    if (edge.vert_a_id != vert_id && edge.vert_b_id != vert_id) {
      continue;
    }
    const CurveSheetCurve *own = curve_by_id(cu, edge.curve_id);
    if (own == ref || curves_same_circle(own, ref)) {
      found.append(&edge);
    }
  }
  if (found.size() != 2) {
    return false;
  }
  *r_a = found[0];
  *r_b = found[1];
  return true;
}

/** List the vertices that a closed-circle seam merge would remove: a vertex on one
 * exact circle whose two coedges on one face lie on separate records of that same
 * circle. A real crossing is shared with a different curve, so `circle_face_arcs_at`
 * finds fewer than two there and it is left alone. Never mutates the sheet. */
static void circle_seam_candidates(Curve *cu, Vector<int> &r_order)
{
  r_order.clear();
  for (const CurveSheetVertex &vert : cu->sheet_verts) {
    Vector<int> shared;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.vert_a_id != vert.vert_id && edge.vert_b_id != vert.vert_id) {
        continue;
      }
      const int key = edge.partner_edge_id != 0 ? std::min(edge.edge_id, edge.partner_edge_id) :
                                                  edge.edge_id;
      if (!shared.contains(key)) {
        shared.append(key);
      }
    }
    if (shared.size() != 2) {
      continue;
    }
    const CurveSheetEdge *first = nullptr;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.edge_id == shared[0] || edge.partner_edge_id == shared[0]) {
        first = &edge;
        break;
      }
    }
    if (first == nullptr) {
      continue;
    }
    const CurveSheetCurve *ref = curve_by_id(cu, first->curve_id);
    CurveSheetEdge *arc_a = nullptr;
    CurveSheetEdge *arc_b = nullptr;
    if (!circle_face_arcs_at(cu, vert.vert_id, first->face_id, ref, &arc_a, &arc_b)) {
      continue;
    }
    /* One record whose both ends are here is a whole circle that already closes. */
    if (arc_a->curve_id == arc_b->curve_id) {
      continue;
    }
    r_order.append(vert.vert_id);
  }
}

static bool uv_in_polygon(const Vector<float2> &poly, const float2 &p)
{
  bool inside = false;
  for (int i = 0, j = int(poly.size()) - 1; i < poly.size(); j = i++) {
    const float2 &a = poly[i];
    const float2 &b = poly[j];
    if (((a.y > p.y) != (b.y > p.y)) && (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x)) {
      inside = !inside;
    }
  }
  return inside;
}

bool region_contains(const NurbRegion &region, const float2 &uv)
{
  if (region.whole) {
    return true;
  }
  for (const NurbRegion::Face &face : region.faces) {
    if (face.band_axis >= 0) {
      const int across = 1 - face.band_axis;
      if (face.cyclic[across]) {
        float width = face.band_hole - face.band_outer;
        width -= floorf(width);
        float offset = uv[across] - face.band_outer;
        offset -= floorf(offset);
        if (offset <= width + 1.0e-6f) {
          return true;
        }
      }
      else {
        /* The loops of a band are not lines of constant parameter once a cut runs into
         * them, so count where all their chains cross the line from `uv` to the far end
         * across. Each step goes the short way around, which closes a chain that winds once. */
        const int around = face.band_axis;
        int crossings = 0;
        auto count = [&](const Vector<float2> &poly) {
          for (int i = 0; i < poly.size(); i++) {
            const float2 a = poly[i];
            float2 b = poly[(i + 1) % poly.size()];
            b[around] -= roundf(b[around] - a[around]);
            if (a[around] == b[around]) {
              continue;
            }
            const float lo = std::min(a[around], b[around]);
            const float q = uv[around] - floorf(uv[around] - lo);
            if (!((a[around] <= q && q < b[around]) || (b[around] <= q && q < a[around]))) {
              continue;
            }
            const float t = (q - a[around]) / (b[around] - a[around]);
            if (a[across] + (b[across] - a[across]) * t > uv[across]) {
              crossings++;
            }
          }
        };
        for (const Vector<float2> &poly : face.rings) {
          count(poly);
        }
        if (crossings % 2 == 1) {
          return true;
        }
      }
      continue;
    }
    /* A polygon unwrapped across the seam of a closed carrier can reach past [0, 1]. */
    auto in_poly = [&](const Vector<float2> &poly) {
      if (poly.size() < 3) {
        return false;
      }
      for (int du = -1; du <= 1; du++) {
        for (int dv = -1; dv <= 1; dv++) {
          if ((du != 0 && !face.cyclic[0]) || (dv != 0 && !face.cyclic[1])) {
            continue;
          }
          if (uv_in_polygon(poly, uv + float2(float(du), float(dv)))) {
            return true;
          }
        }
      }
      /* The polygon may have been unwrapped more than one turn from the raw parameter. */
      float2 c{0.0f, 0.0f};
      for (const float2 &p : poly) {
        c.x += p.x;
        c.y += p.y;
      }
      c.x /= float(poly.size());
      c.y /= float(poly.size());
      float2 q = uv;
      bool shifted = false;
      for (int axis = 0; axis < 2; axis++) {
        if (!face.cyclic[axis]) {
          continue;
        }
        const float shift = roundf(c[axis] - uv[axis]);
        if (shift != 0.0f) {
          q[axis] += shift;
          shifted = true;
        }
      }
      return shifted && uv_in_polygon(poly, q);
    };
    bool inside = false;
    for (const Vector<float2> &poly : face.outer) {
      if (in_poly(poly)) {
        inside = true;
        break;
      }
    }
    for (const Vector<float2> &poly : face.holes) {
      if (inside && in_poly(poly)) {
        inside = false;
      }
    }
    if (inside) {
      return true;
    }
  }
  return false;
}

/** Turn a coedge around. Only imprints: a parameter side runs the way its `t` runs. */
static void coedge_flip(CurveSheetEdge *edge)
{
  std::swap(edge->vert_a_id, edge->vert_b_id);
  float tmp[3];
  copy_v3_v3(tmp, edge->a);
  copy_v3_v3(edge->a, edge->b);
  copy_v3_v3(edge->b, tmp);
  edge->reversed = edge->reversed ? 0 : 1;
}

/** Two opposite uses of a cut joining the rims of one periodic face. */
static bool sheet_same_face_seam(Curve *cu,
                                 const CurveSheetEdge *edge,
                                 const CurveSheetEdge *partner)
{
  if (edge == nullptr || partner == nullptr || edge == partner ||
      edge->face_id != partner->face_id || edge->loop_id != partner->loop_id || edge->side >= 0 ||
      partner->side >= 0 || edge->reversed == partner->reversed ||
      edge->vert_a_id != partner->vert_b_id || edge->vert_b_id != partner->vert_a_id)
  {
    return false;
  }
  const Nurb *nu = nurb_at(cu, edge->nu_index);
  return nu != nullptr && ((nu->flagu | nu->flagv) & CU_NURB_CYCLIC) != 0;
}

/**
 * Walk each loop from vertex to vertex and number its coedges in that order. An
 * imprint that points the wrong way is turned around. A loop that does not close is
 * flagged open.
 *
 * A loop with a parameter side runs the way its sides run. A loop of imprints only
 * takes its way from the faces on the other side: each shared edge runs against its
 * partner. That spreads from the loops with sides through every loop they reach, so a
 * face whose sides all became imprints still agrees with its neighbors. Only a loop
 * that no oriented loop reaches falls back to its area in UV: an outer loop
 * counterclockwise, a hole clockwise.
 */
static void sheet_order_loops(Curve *cu)
{
  struct LoopWalk {
    CurveSheetLoop *loop;
    Vector<CurveSheetEdge *> walk;
    bool any_side = false;
    bool resolved = false;
  };
  Vector<LoopWalk> walks;
  for (CurveSheetLoop &loop : cu->sheet_loops) {
    Vector<CurveSheetEdge *> members;
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.loop_id == loop.loop_id) {
        members.append(&edge);
      }
    }
    loop.flag = short(loop.flag & ~SHEET_LOOP_OPEN);
    if (members.is_empty()) {
      continue;
    }
    Vector<bool> used(members.size(), false);
    Vector<CurveSheetEdge *> walk;
    bool any_side = false;
    bool open = false;
    while (walk.size() < members.size()) {
      int start = -1;
      for (int i = 0; i < members.size(); i++) {
        if (!used[i] && members[i]->side >= 0 &&
            (start < 0 || members[start]->vert_a_id == members[start]->vert_b_id))
        {
          start = i;
        }
      }
      if (start < 0) {
        for (int i = 0; i < members.size(); i++) {
          if (!used[i]) {
            start = i;
            break;
          }
        }
      }
      used[start] = true;
      walk.append(members[start]);
      any_side |= members[start]->side >= 0;
      const int first = members[start]->vert_a_id;
      int end = members[start]->vert_b_id;
      bool rim_seam = false;
      for (const CurveSheetEdge *edge : members) {
        rim_seam |= sheet_same_face_seam(cu, edge, edge_by_id(cu, edge->partner_edge_id));
      }
      while (rim_seam || end != first || end == 0) {
        int next = -1;
        bool flip = false;
        int best_rank = 4;
        const CurveSheetEdge *incoming = walk.last();
        for (int i = 0; i < members.size(); i++) {
          if (!used[i] && members[i]->vert_a_id == end && end != 0) {
            const CurveSheetEdge *partner = edge_by_id(cu, members[i]->partner_edge_id);
            const bool seam = partner != nullptr && partner->face_id == members[i]->face_id;
            /* A seam joins boundary cycles. Enter the other rim before returning along
             * its reverse use, then finish the original rim. */
            const int rank = seam ? (incoming->partner_edge_id == members[i]->edge_id ? 3 : 0) : 1;
            if (rank < best_rank) {
              next = i;
              best_rank = rank;
            }
          }
        }
        for (int i = 0; i < members.size() && next < 0; i++) {
          if (!used[i] && members[i]->side < 0 && members[i]->vert_b_id == end && end != 0) {
            next = i;
            flip = true;
          }
        }
        if (next < 0) {
          open |= end != first || end == 0;
          break;
        }
        if (flip) {
          coedge_flip(members[next]);
        }
        used[next] = true;
        walk.append(members[next]);
        any_side |= members[next]->side >= 0;
        end = members[next]->vert_b_id;
      }
    }
    if (open) {
      loop.flag = short(loop.flag | SHEET_LOOP_OPEN);
    }
    walks.append({&loop, std::move(walk), any_side, any_side});
  }

  Map<int, int> walk_of_loop;
  for (const int i : walks.index_range()) {
    walk_of_loop.add(walks[i].loop->loop_id, i);
  }
  auto turn = [](LoopWalk &lw) {
    std::reverse(lw.walk.begin(), lw.walk.end());
    for (CurveSheetEdge *edge : lw.walk) {
      coedge_flip(edge);
    }
  };
  auto uv_area = [&](const LoopWalk &lw) {
    /* A loop of parameter sides runs counterclockwise by construction. Its samples can say
     * otherwise: the two closed rails of a cylinder wall have no area between them in UV, and
     * a rail sampled across the seam turns the sum around. #carrier_loop_area takes such a
     * loop the same way. */
    bool sides_only = !lw.walk.is_empty();
    for (const CurveSheetEdge *edge : lw.walk) {
      sides_only &= edge->side >= 0;
    }
    if (sides_only) {
      return 1.0;
    }
    double area = 0.0;
    Vector<float2> poly;
    for (CurveSheetEdge *edge : lw.walk) {
      Vector<float2> uv;
      if (coedge_uv(cu, edge, uv)) {
        poly.extend(uv);
      }
    }
    for (int i = 0; i < poly.size(); i++) {
      const float2 &p = poly[i];
      const float2 &q = poly[(i + 1) % poly.size()];
      area += double(p.x) * q.y - double(q.x) * p.y;
    }
    return (poly.size() >= 3) ? area : 0.0;
  };
  /* Spread the way round from oriented loops until nothing changes: across shared edges
   * first, and only where those say nothing, within a face, where a hole winds against
   * the outer loop in UV. */
  auto by_partners = [&](LoopWalk &lw) {
    int against = 0, along = 0;
    for (CurveSheetEdge *edge : lw.walk) {
      const CurveSheetEdge *partner = (edge->partner_edge_id != 0) ?
                                          edge_by_id(cu, edge->partner_edge_id) :
                                          nullptr;
      if (partner == nullptr || partner->curve_id != edge->curve_id ||
          partner->loop_id == lw.loop->loop_id)
      {
        continue;
      }
      const int other = walk_of_loop.lookup_default(partner->loop_id, -1);
      if (other < 0 || !walks[other].resolved) {
        continue;
      }
      if (partner->reversed != edge->reversed) {
        against++;
      }
      else {
        along++;
      }
    }
    if (against == 0 && along == 0) {
      return false;
    }
    if (along > against) {
      turn(lw);
    }
    return true;
  };
  auto by_siblings = [&](LoopWalk &lw) {
    for (const LoopWalk &sibling : walks) {
      if (!sibling.resolved || sibling.loop->face_id != lw.loop->face_id ||
          sibling.loop->kind == lw.loop->kind)
      {
        continue;
      }
      const double other = uv_area(sibling);
      const double own = uv_area(lw);
      if (other == 0.0 || own == 0.0) {
        continue;
      }
      if ((own > 0.0) == (other > 0.0)) {
        turn(lw);
      }
      return true;
    }
    return false;
  };
  /* The loops of one face turn together: once one of them has its way, the others of that
   * face take theirs from it before any partner across an edge is asked. A partner reached
   * along a longer path through other faces can otherwise turn a hole against the outer loop
   * of its own face, and the face then points one way by its outer loop and the other way by
   * its hole, with no edge left over to show it. */
  auto grow = [&]() {
    bool grew = true;
    while (grew) {
      grew = false;
      for (LoopWalk &lw : walks) {
        if (!lw.resolved && by_siblings(lw)) {
          lw.resolved = grew = true;
        }
      }
      if (grew) {
        continue;
      }
      for (LoopWalk &lw : walks) {
        if (!lw.resolved && by_partners(lw)) {
          lw.resolved = grew = true;
          /* One at a time, so its siblings follow it before its partners do. */
          break;
        }
      }
    }
  };
  grow();
  /* A part of the sheet that no loop with a side reaches, as a box with every edge rounded:
   * one loop of it takes its way from its area in UV and the rest from that loop. Each loop
   * by its own area would turn a fillet, whose surface normal points into the body, against
   * the faces around it. */
  auto by_area = [&](LoopWalk &lw) {
    const double area = uv_area(lw);
    const bool want_ccw = lw.loop->kind == CU_SHEET_LOOP_OUTER;
    if (area != 0.0 && (area > 0.0) != want_ccw) {
      turn(lw);
    }
    lw.resolved = true;
  };
  for (LoopWalk &lw : walks) {
    if (!lw.resolved && lw.loop->kind == CU_SHEET_LOOP_OUTER && uv_area(lw) != 0.0) {
      by_area(lw);
      grow();
    }
  }
  for (LoopWalk &lw : walks) {
    if (!lw.resolved) {
      by_area(lw);
    }
  }
  /* Every pair of partners must run against each other. #by_partners gets most of them
   * while it spreads, but it resolves a loop once and cannot revisit it: a loop of imprints
   * with no parameter side is oriented by its UV area alone, which says nothing about its
   * partner across an edge, and the loop on the other side may already have been resolved
   * from its sides. Reconcile here, where every loop has a direction, and where turning a
   * whole loop keeps its coedges connected. A loop with a parameter side is the face's own
   * boundary and keeps the way it runs, so it anchors its component; only imprint-only
   * loops turn. A component with no side at all keeps what #by_area gave it. */
  {
    auto side_pinned = [&](const LoopWalk &lw) {
      for (const CurveSheetEdge *edge : lw.walk) {
        if (edge->side >= 0) {
          return true;
        }
      }
      return false;
    };
    Vector<int> parity(walks.size(), -1);
    for (const int i : walks.index_range()) {
      if (side_pinned(walks[i])) {
        parity[i] = 0;
      }
    }
    Vector<int> stack;
    for (const int seed : walks.index_range()) {
      if (parity[seed] < 0) {
        continue;
      }
      stack.append(seed);
      while (!stack.is_empty()) {
        const int index = stack.pop_last();
        for (const CurveSheetEdge *edge : walks[index].walk) {
          const CurveSheetEdge *partner = (edge->partner_edge_id != 0) ?
                                              edge_by_id(cu, edge->partner_edge_id) :
                                              nullptr;
          if (partner == nullptr || partner->curve_id != edge->curve_id) {
            continue;
          }
          const int other = walk_of_loop.lookup_default(partner->loop_id, -1);
          if (other < 0 || other == index || side_pinned(walks[other])) {
            continue;
          }
          /* Turning a loop flips the direction of all its coedges, so the two loops
           * differ afterwards exactly when exactly one of them turns. They already
           * differ when the pair is correct and neither should: the parity is read
           * from the state the loop is in now. */
          const int want = parity[index] ^ ((partner->reversed == edge->reversed) ? 1 : 0);
          if (parity[other] < 0) {
            parity[other] = want;
            stack.append(other);
          }
          else if (parity[other] != want && std::getenv("SHEET_PARTNER_DEBUG") != nullptr) {
            fprintf(stderr,
                    "SHEET_PARTNER_CONFLICT loop=%d other=%d edge=%d\n",
                    walks[index].loop->loop_id,
                    walks[other].loop->loop_id,
                    edge->edge_id);
          }
        }
      }
    }
    for (const int i : walks.index_range()) {
      if (parity[i] == 1) {
        turn(walks[i]);
      }
    }
  }
  for (LoopWalk &lw : walks) {
    for (int i = 0; i < lw.walk.size(); i++) {
      lw.walk[i]->loop_order = i;
    }
  }
}

/** \} */
