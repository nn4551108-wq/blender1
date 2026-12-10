/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * When a chain fillet cannot meet an existing fillet, stop short of that corner, cut the
 * rounds back by the largest radius, and sew a thin-plate patch into the hole. The cut,
 * the new face and the pairing are the same operations the chain fillet already uses.
 */

static bool corner_debug()
{
  const char *env = getenv("CORNER_DEBUG");
  return env != nullptr && env[0] != '\0' && env[0] != '0';
}

static void kill_edge(Curve *cu, CurveSheetEdge *edge)
{
  if (edge == nullptr) {
    return;
  }
  curve_release(cu, edge);
  sheet_unlink(cu, &cu->sheet_edges, edge);
  MEM_freeN(edge);
}

static float fillet_radius_of(Curve *cu, const CurveSheetFace *face)
{
  if (face == nullptr || (face->flag & CU_SHEET_FACE_FILLET) == 0) {
    return 0.0f;
  }
  if (const CurveSheetCarrier *carrier = face_carrier(cu, face)) {
    if ((carrier->kind == CU_SHEET_CARRIER_CYLINDER || carrier->kind == CU_SHEET_CARRIER_SPHERE ||
         carrier->kind == CU_SHEET_CARRIER_CONE) &&
        carrier->radius > 1.0e-8)
    {
      return float(carrier->radius);
    }
    if (carrier->kind == CU_SHEET_CARRIER_TORUS && carrier->radius2 > 1.0e-8) {
      return float(carrier->radius2);
    }
  }
  const Nurb *nu = nurb_at(cu, face->nu_index);
  if (nu == nullptr) {
    return 0.0f;
  }
  float3 a, m, b;
  sheet_face_point(nu, 0.5f, 0.0f, a);
  sheet_face_point(nu, 0.5f, 0.5f, m);
  sheet_face_point(nu, 0.5f, 1.0f, b);
  const float3 ab = b - a;
  const float3 am = m - a;
  const float area2 = math::length(math::cross(ab, am));
  const float denom = std::max(math::length(ab) * math::length(am), 1.0e-12f);
  if (area2 < 1.0e-4f * denom) {
    return 0.0f;
  }
  return math::length(ab) * math::length(am) * math::length(b - m) / (2.0f * area2);
}

/** Largest radius among the fillets that meet `vert`, and at least the new fillet's radius. */
static float corner_setback(Curve *cu, const int vert, const int end_face, const float radius)
{
  float setback = std::max(radius, fillet_radius_of(cu, face_by_id(cu, end_face)));
  const float limit = std::max(0.25f, 4.0f * radius);
  Map<int, float> dist;
  dist.add(vert, 0.0f);
  for (int iter = 0; iter < 32; iter++) {
    bool changed = false;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
      float len = (curve != nullptr && curve->co_num >= 2) ? curve_length(curve) : 0.0f;
      if (!(len > 0.0f)) {
        const CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id);
        const CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id);
        if (va == nullptr || vb == nullptr) {
          continue;
        }
        len = math::distance(float3(va->co), float3(vb->co));
      }
      auto relax = [&](const int from, const int to) {
        const float *src = dist.lookup_ptr(from);
        if (src == nullptr) {
          return;
        }
        const float next = *src + len;
        if (next > limit) {
          return;
        }
        float *dst = dist.lookup_ptr(to);
        if (dst == nullptr) {
          dist.add(to, next);
          changed = true;
        }
        else if (next < *dst - 1.0e-6f) {
          *dst = next;
          changed = true;
        }
      };
      relax(edge.vert_a_id, edge.vert_b_id);
      relax(edge.vert_b_id, edge.vert_a_id);
    }
    if (!changed) {
      break;
    }
  }
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    const float *da = dist.lookup_ptr(edge.vert_a_id);
    const float *db = dist.lookup_ptr(edge.vert_b_id);
    if ((da == nullptr || *da > limit) && (db == nullptr || *db > limit)) {
      continue;
    }
    setback = std::max(setback, fillet_radius_of(cu, face_by_id(cu, edge.face_id)));
    if (const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id)) {
      setback = std::max(setback, fillet_radius_of(cu, face_by_id(cu, partner->face_id)));
    }
  }
  return setback;
}

/** Station `dist` in arc length in from one end of `seg`. */
static float inset_station(const ChainSeg &seg, const bool at_start, const float dist)
{
  const float sign = (seg.s1 >= seg.s0) ? 1.0f : -1.0f;
  float delta = dist;
  if (seg.roll == nullptr && seg.sw.turn) {
    delta = dist / std::max(seg.sw.axis_distance(seg.sw.origin), 1.0e-6f);
  }
  return at_start ? (seg.s0 + sign * delta) : (seg.s1 - sign * delta);
}

static bool station_inside(const ChainSeg &seg, const float s)
{
  const float lo = std::min(seg.s0, seg.s1);
  const float hi = std::max(seg.s0, seg.s1);
  return s > lo + 1.0e-5f && s < hi - 1.0e-5f;
}

static bool point_along_edge(
    Curve *cu, const CurveSheetEdge *edge, const int from_vert, const float dist, float3 &r_p)
{
  Vector<float3> pts;
  if (const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id)) {
    if (curve->co_num >= 2) {
      for (int i = 0; i < curve->co_num; i++) {
        pts.append(curve_co(curve, i));
      }
      if (edge->reversed) {
        std::reverse(pts.begin(), pts.end());
      }
    }
  }
  if (pts.size() < 2) {
    const CurveSheetVertex *va = vert_by_id(cu, edge->vert_a_id);
    const CurveSheetVertex *vb = vert_by_id(cu, edge->vert_b_id);
    if (va == nullptr || vb == nullptr) {
      return false;
    }
    pts.clear();
    pts.append(float3(va->co));
    pts.append(float3(vb->co));
  }
  if (from_vert == edge->vert_b_id) {
    std::reverse(pts.begin(), pts.end());
  }
  else if (from_vert != edge->vert_a_id) {
    return false;
  }
  float acc = 0.0f;
  for (int i = 0; i + 1 < pts.size(); i++) {
    const float seg = math::distance(pts[i], pts[i + 1]);
    if (acc + seg >= dist || i + 2 == pts.size()) {
      const float t = (seg > 1.0e-12f) ? clamp_f((dist - acc) / seg, 0.0f, 1.0f) : 0.0f;
      r_p = math::interpolate(pts[i], pts[i + 1], t);
      return true;
    }
    acc += seg;
  }
  return false;
}

static Vector<float> flat_uv(const Span<float2> uv)
{
  Vector<float> out;
  for (const float2 &p : uv) {
    out.append(p.x);
    out.append(p.y);
  }
  return out;
}

static void sample_on_face(Curve *cu,
                           const Nurb *nu,
                           const float3 &a,
                           const float3 &b,
                           const int count,
                           Vector<float3> &co,
                           Vector<float2> &uv)
{
  co.clear();
  uv.clear();
  const float stol = sheet_sample_tol(cu);
  float2 ua(0.5f), ub(0.5f);
  const bool have_a = nu != nullptr && project_point(nu, a, nullptr, stol, ua) < 1.0f;
  const bool have_b = nu != nullptr &&
                      project_point(nu, b, have_a ? &ua : nullptr, stol, ub) < 1.0f;
  if (have_a && have_b && nu != nullptr) {
    if ((nu->flagu & CU_NURB_CYCLIC) != 0) {
      ub.x -= floorf(ub.x - ua.x + 0.5f);
    }
    if ((nu->flagv & CU_NURB_CYCLIC) != 0) {
      ub.y -= floorf(ub.y - ua.y + 0.5f);
    }
  }
  const int n = std::max(count, 2);
  for (int k = 0; k < n; k++) {
    const float t = float(k) / float(n - 1);
    float3 p = math::interpolate(a, b, t);
    float2 q = math::interpolate(ua, ub, t);
    if (have_a && have_b && nu != nullptr) {
      float u = q.x;
      float v = q.y;
      if ((nu->flagu & CU_NURB_CYCLIC) != 0) {
        u -= floorf(u);
      }
      if ((nu->flagv & CU_NURB_CYCLIC) != 0) {
        v -= floorf(v);
      }
      sheet_face_point(nu, u, v, p);
      q = float2(u, v);
    }
    if (k == 0) {
      p = a;
    }
    if (k == n - 1) {
      p = b;
    }
    co.append(p);
    uv.append(q);
  }
}

/**
 * Samples of a new boundary on `nu` from `a` to `b` that bows around `corner` instead of
 * crossing it. Where the two ends lie on either side of the corner, the line between them
 * runs through the corner itself, and the patch has to fold there from the face onto the
 * rounds. The bow goes to the side the face is on: inside `loop_uv`, or outside it when
 * the loop is a hole. False where the line keeps clear of the corner, or the side is not
 * clear.
 */
static bool sample_around_corner(Curve *cu,
                                 const Nurb *nu,
                                 const Vector<float> &loop_uv,
                                 const bool loop_is_hole,
                                 const float3 &corner,
                                 const float3 &a,
                                 const float3 &b,
                                 const int count,
                                 Vector<float3> &co,
                                 Vector<float2> &uv)
{
  const float r = std::min(math::distance(a, corner), math::distance(b, corner));
  if (nu == nullptr || loop_uv.size() < 6 || count < 3 || !(r > 1.0e-6f)) {
    return false;
  }
  const float3 ab = b - a;
  const float len2 = math::length_squared(ab);
  if (!(len2 > 1.0e-14f)) {
    return false;
  }
  const float3 mid = (a + b) * 0.5f;
  const float t_near = clamp_f(math::dot(corner - a, ab) / len2, 0.0f, 1.0f);
  if (math::distance(a + ab * t_near, corner) > 0.5f * r) {
    return false;
  }
  const float stol = sheet_sample_tol(cu);
  float3 n;
  if (!carrier_normal_at(nu, corner, stol, n)) {
    return false;
  }
  float3 side = math::cross(n, ab);
  if (math::length(side) < 1.0e-8f) {
    return false;
  }
  side = math::normalize(side);
  const bool cyc_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  auto on_face = [&](const float2 &q) {
    bool in = false;
    for (int shift = cyc_u ? -1 : 0; shift <= (cyc_u ? 1 : 0); shift++) {
      in |= uv_point_in_loop(loop_uv, q.x + float(shift), q.y);
    }
    return loop_is_hole ? !in : in;
  };
  /* Half an ellipse over the line, its far point 0.6 of the setback out from the corner:
   * room for the patch to turn, still short of the next edges of the face. */
  const float bow = 0.6f * r + math::dot(corner - mid, side);
  const float bow_back = 0.6f * r - math::dot(corner - mid, side);
  Vector<float3> cand_co[2];
  Vector<float2> cand_uv[2];
  bool ok[2] = {false, false};
  for (int c = 0; c < 2; c++) {
    const float3 v = (c == 0) ? side * bow : -side * bow_back;
    float2 seed(0.5f);
    bool seeded = false;
    for (int k = 0; k < count; k++) {
      const float t = float(k) / float(count - 1);
      const float ang = float(M_PI) * t;
      const float3 p = mid + (a - mid) * cosf(ang) + v * sinf(ang);
      float2 q;
      project_point(nu, p, seeded ? &seed : nullptr, stol, q);
      seed = q;
      seeded = true;
      float3 on;
      sheet_face_point(nu, q.x, q.y, on);
      if (k == 0) {
        on = a;
      }
      else if (k + 1 == count) {
        on = b;
      }
      cand_co[c].append(on);
      cand_uv[c].append(q);
    }
    ok[c] = on_face(cand_uv[c][count / 2]) && on_face(cand_uv[c][count / 4]) &&
            on_face(cand_uv[c][(3 * count) / 4]);
  }
  if (ok[0] == ok[1]) {
    return false;
  }
  const int pick = ok[0] ? 0 : 1;
  co = cand_co[pick];
  uv = cand_uv[pick];
  return true;
}

static CurveSheetCurve *laminar_span(Curve *cu,
                                     Object *ob,
                                     CurveSheetFace *face,
                                     const int loop_id,
                                     const int v_from,
                                     const int v_to,
                                     Vector<float3> co,
                                     const Vector<float2> *uv_known,
                                     const char continuity)
{
  const CurveSheetVertex *va = vert_by_id(cu, v_from);
  const CurveSheetVertex *vb = vert_by_id(cu, v_to);
  if (va == nullptr || vb == nullptr || co.size() < 2 || face == nullptr) {
    return nullptr;
  }
  co.first() = float3(va->co);
  co.last() = float3(vb->co);
  Nurb *nu = nurb_at(cu, face->nu_index);
  const float stol = sheet_sample_tol(cu);
  Vector<float2> uv(co.size());
  if (uv_known != nullptr && uv_known->size() == co.size()) {
    uv = *uv_known;
  }
  else if (nu != nullptr) {
    for (int i = 0; i < co.size(); i++) {
      const float2 seed = (i > 0) ? uv[i - 1] : float2(0.5f);
      project_point(nu, co[i], (i > 0) ? &seed : nullptr, stol, uv[i]);
    }
  }
  CurveSheetEdge *edge = make_span_edge(
      cu, loop_id, face->face_id, face->nu_index, v_from, v_to, 0);
  edge->continuity = continuity;
  CurveSheetCurve *curve = curve_new(cu, co);
  curve_set_slot(curve, 0, edge, uv, false);
  curve->vert_a_id = v_from;
  curve->vert_b_id = v_to;
  curve_measure(cu, curve);
  if (nu != nullptr) {
    edge->surf_curve_id = sheet_pcurve(cu, ob, nu, flat_uv(uv));
  }
  return curve;
}

static CurveSheetCurve *pair_span(Curve *cu,
                                  Object *ob,
                                  CurveSheetFace *face_a,
                                  const int loop_a,
                                  CurveSheetFace *face_b,
                                  const int loop_b,
                                  const int v_from,
                                  const int v_to,
                                  Vector<float3> co,
                                  const Vector<float2> *uv_b,
                                  const char continuity)
{
  const CurveSheetVertex *va = vert_by_id(cu, v_from);
  const CurveSheetVertex *vb = vert_by_id(cu, v_to);
  if (va == nullptr || vb == nullptr || co.size() < 2 || face_a == nullptr || face_b == nullptr) {
    return nullptr;
  }
  co.first() = float3(va->co);
  co.last() = float3(vb->co);
  const float stol = sheet_sample_tol(cu);
  auto project = [&](Nurb *nu) {
    Vector<float2> uv(co.size(), float2(0.5f));
    if (nu == nullptr) {
      return uv;
    }
    for (int i = 0; i < co.size(); i++) {
      const float2 seed = (i > 0) ? uv[i - 1] : float2(0.5f);
      project_point(nu, co[i], (i > 0) ? &seed : nullptr, stol, uv[i]);
    }
    return uv;
  };
  Nurb *nu_a = nurb_at(cu, face_a->nu_index);
  Nurb *nu_b = nurb_at(cu, face_b->nu_index);
  const Vector<float2> ua = project(nu_a);
  const Vector<float2> ub = (uv_b != nullptr && uv_b->size() == co.size()) ? *uv_b : project(nu_b);
  CurveSheetEdge *own = make_span_edge(
      cu, loop_a, face_a->face_id, face_a->nu_index, v_from, v_to, 0);
  CurveSheetEdge *rev = make_span_edge(
      cu, loop_b, face_b->face_id, face_b->nu_index, v_to, v_from, 0);
  own->continuity = continuity;
  rev->continuity = continuity;
  CurveSheetCurve *curve = curve_new(cu, co);
  curve_set_slot(curve, 0, own, ua, false);
  curve_set_slot(curve, 1, rev, ub, true);
  curve->vert_a_id = v_from;
  curve->vert_b_id = v_to;
  curve_measure(cu, curve);
  make_share(cu, ob, own, rev);
  if (nu_a != nullptr) {
    own->surf_curve_id = sheet_pcurve(cu, ob, nu_a, flat_uv(ua));
  }
  if (nu_b != nullptr) {
    rev->surf_curve_id = sheet_pcurve(cu, ob, nu_b, flat_uv(ub));
  }
  return curve;
}

static bool loop_cycle(Curve *cu, const int loop_id, Vector<CurveSheetEdge *> &cycle)
{
  Vector<CurveSheetEdge *> members;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.loop_id == loop_id) {
      members.append(&edge);
    }
  }
  cycle.clear();
  if (members.is_empty()) {
    return false;
  }
  const int first = members[0]->vert_a_id;
  int v = first;
  for (int guard = 0; guard < members.size(); guard++) {
    CurveSheetEdge *next = nullptr;
    bool flip = false;
    for (CurveSheetEdge *edge : members) {
      if (!cycle.contains(edge) && edge->vert_a_id == v && v != 0) {
        next = edge;
        break;
      }
    }
    if (next == nullptr) {
      for (CurveSheetEdge *edge : members) {
        if (!cycle.contains(edge) && edge->side < 0 && edge->vert_b_id == v && v != 0) {
          next = edge;
          flip = true;
          break;
        }
      }
    }
    if (next == nullptr) {
      return false;
    }
    if (flip) {
      coedge_flip(next);
    }
    cycle.append(next);
    v = next->vert_b_id;
    if (v == first) {
      return cycle.size() == members.size();
    }
  }
  return false;
}

static int cut_corner_edge(Curve *cu, CurveSheetEdge *edge, const float3 &p, const int corner)
{
  if (edge == nullptr) {
    return 0;
  }
  if (CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id)) {
    curve_insert_sample(cu, curve, p);
  }
  /* The point is where the fillet section meets the edge, already placed: snapping to an
   * end of the curve is only right when the point is on it, not within the sheet tolerance. */
  const int vert = split_edge_at_point(cu, edge, p);
  if (vert == 0) {
    return 0;
  }
  /* The section meets the end vertex itself: the neighbouring edge is not cut, and the
   * fillet closes on that vertex the way a vanished end does. `FILLET_EDGE_END=0` takes this
   * back to the older answer, that a section landing on the corner did not cut, so the two
   * can be measured against each other. It is a diagnostic, not a setting. */
  static const bool edge_end_closes = []() {
    const char *env = getenv("FILLET_EDGE_END");
    return env == nullptr || env[0] != '0';
  }();
  if (vert == corner) {
    return edge_end_closes ? corner : 0;
  }
  CurveSheetEdge *stub = nullptr;
  for (CurveSheetEdge &it : cu->sheet_edges) {
    const bool touch = (it.vert_a_id == corner && it.vert_b_id == vert) ||
                       (it.vert_b_id == corner && it.vert_a_id == vert);
    if (touch) {
      stub = &it;
      break;
    }
  }
  if (stub != nullptr) {
    CurveSheetEdge *partner = edge_by_id(cu, stub->partner_edge_id);
    kill_edge(cu, stub);
    if (partner != nullptr && partner != stub) {
      kill_edge(cu, partner);
    }
  }
  return vert;
}

/**
 * Put `sub - 1` more samples between each two samples of `curve`, on the face of `edge`
 * along the parameter line its trim follows. A round bows away from the chord between
 * two samples, and the seam weld puts the corner patch onto those chords: the thin
 * triangles of its trimmed edge tip over by more than they are wide.
 */
static void curve_densify_on_face(
    Curve *cu, CurveSheetCurve *curve, CurveSheetEdge *edge, const Nurb *nu, const int sub)
{
  const int slot = (curve->coedge_a == edge->edge_id) ? 0 :
                   (curve->coedge_b == edge->edge_id) ? 1 :
                                                        -1;
  const float *uv = (slot >= 0) ? curve_slot_uv(curve, slot) : nullptr;
  if (uv == nullptr || curve->co_num < 2 || sub < 2) {
    return;
  }
  const float stol = sheet_sample_tol(cu);
  const bool cyc_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyc_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
  Vector<float3> co;
  Vector<float2> on;
  for (int i = 0; i < curve->co_num; i++) {
    const float3 a = curve_co(curve, i);
    const float2 ua(&uv[2 * i]);
    co.append(a);
    on.append(ua);
    if (i + 1 == curve->co_num) {
      break;
    }
    const float3 b = curve_co(curve, i + 1);
    float2 ub(&uv[2 * i + 2]);
    if (cyc_u) {
      ub.x -= floorf(ub.x - ua.x + 0.5f);
    }
    if (cyc_v) {
      ub.y -= floorf(ub.y - ua.y + 0.5f);
    }
    for (int k = 1; k < sub; k++) {
      const float t = float(k) / float(sub);
      float2 q = math::interpolate(ua, ub, t);
      q.x = cyc_u ? q.x - floorf(q.x) : clamp_f(q.x, 0.0f, 1.0f);
      q.y = cyc_v ? q.y - floorf(q.y) : clamp_f(q.y, 0.0f, 1.0f);
      float3 p;
      sheet_face_point(nu, q.x, q.y, p);
      /* A slot that does not follow this curve leaves the curve as it is. */
      if (math::distance(p, math::interpolate(a, b, t)) > 0.25f * math::distance(a, b) + stol) {
        return;
      }
      co.append(p);
      on.append(q);
    }
  }
  curve_set_co(curve, co);
  curve_set_slot(curve, slot, edge, on, edge->reversed != 0);
  if (curve_slot_uv(curve, 1 - slot) != nullptr) {
    curve_clear_slot(curve, 1 - slot);
  }
  curve_measure(cu, curve);
}

/** How the sense of a face follows the sign of its loop area on this sheet. */
static int sheet_orient_global(Curve *cu)
{
  for (const CurveSheetFace &f : cu->sheet_faces) {
    if (f.sense == 0) {
      continue;
    }
    const float area = carrier_loop_area(cu, f.nu_index);
    if (fabsf(area) < 1.0e-8f) {
      continue;
    }
    const int area_sign = (area < 0.0f) ? -1 : 1;
    return int(f.sense) / area_sign;
  }
  return 1;
}

/**
 * The fillet loops are ordered now and their sense is still unset. Give them the sense the
 * rebuild will, so the ribbon follows the normal the mesh actually draws.
 */
static void keep_sense_set(Curve *cu, const Span<int> keep, const int orient_global)
{
  for (CurveSheetFace &f : cu->sheet_faces) {
    if (f.sense != 0 || !keep.contains(f.face_id)) {
      continue;
    }
    const float area = carrier_loop_area(cu, f.nu_index);
    const int area_sign = (area < 0.0f) ? -1 : 1;
    f.sense = short(area_sign * orient_global);
  }
}

/** Parameter of angle `alpha` from the first end of a rational quarter circle. */
static float corner_quarter_t(const float alpha)
{
  const float phi = alpha - float(M_PI_4);
  const float t = 0.5f + 0.5f * tanf(phi * 0.5f) / tanf(float(M_PI) * 0.125f);
  return std::clamp(t, 0.0f, 1.0f);
}

/**
 * Exact rational octant of the sphere of radius `radius` about `centre`.
 * `e_pole`, `e_b` and `e_c` are orthonormal and `e_b` cross `e_c` points along `e_pole`,
 * so the patch is the spherical triangle they bound: pole at `e_pole`, equator from
 * `e_b` to `e_c`. Weights are Euclidean (not premultiplied).
 */
static Nurb *corner_octant_nurb(const float3 &centre,
                                const float radius,
                                const float3 &e_pole,
                                const float3 &e_b,
                                const float3 &e_c)
{
  Nurb *nu = ed_nurb_new_surface(3, 3, 3, 3, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (nu == nullptr) {
    return nullptr;
  }
  nu->resolu = 16;
  nu->resolv = 16;
  const float s = 1.0f / sqrtf(2.0f);
  const float w[3][3] = {
      {1.0f, s, 1.0f},
      {s, 0.5f, s},
      {1.0f, s, 1.0f},
  };
  const float3 dir[3][3] = {
      {e_pole, e_pole, e_pole},
      {e_b + e_pole, e_b + e_c + e_pole, e_c + e_pole},
      {e_b, e_b + e_c, e_c},
  };
  for (int v = 0; v < 3; v++) {
    for (int u = 0; u < 3; u++) {
      BPoint &bp = nu->bp[v * 3 + u];
      copy_v3_v3(bp.vec, centre + radius * dir[v][u]);
      bp.vec[3] = w[v][u];
    }
  }
  return nu;
}

/**
 * The hole is an orthogonal equal-radius spherical triangle when its three vertices, seen
 * from `centre`, are orthonormal. Build that octant and the UV of each boundary in curve
 * order: meridians are u = 0 and u = 1, the opposite edge is the equator v = 1.
 */
static bool corner_hole_octant(const Span<CurveSheetEdge *> hole,
                               Curve *cu,
                               const float3 &centre,
                               const float radius,
                               Nurb **r_nu,
                               Vector<Vector<float2>> *r_uv)
{
  *r_nu = nullptr;
  r_uv->clear();
  if (hole.size() != 3) {
    return false;
  }
  struct Vtx {
    int id;
    float3 dir;
  };
  Vector<Vtx> cvs;
  for (const CurveSheetEdge *edge : hole) {
    const int ends[2] = {edge->vert_a_id, edge->vert_b_id};
    for (const int vid : ends) {
      bool seen = false;
      for (const Vtx &v : cvs) {
        seen |= v.id == vid;
      }
      if (seen) {
        continue;
      }
      const CurveSheetVertex *hv = vert_by_id(cu, vid);
      if (hv == nullptr) {
        return false;
      }
      float3 dir = float3(hv->co) - centre;
      const float len = math::length(dir);
      if (fabsf(len - radius) > 1.0e-4f * radius + 1.0e-6f) {
        return false;
      }
      Vtx v;
      v.id = vid;
      v.dir = dir / len;
      cvs.append(v);
    }
  }
  if (cvs.size() != 3) {
    return false;
  }
  for (int i = 0; i < 3; i++) {
    if (fabsf(math::dot(cvs[i].dir, cvs[(i + 1) % 3].dir)) > 1.0e-2f) {
      return false;
    }
  }
  if (fabsf(math::dot(cvs[0].dir, math::cross(cvs[1].dir, cvs[2].dir))) < 0.99f) {
    return false;
  }
  const int pole = cvs[0].id;
  const float3 e_pole = cvs[0].dir;
  int equator = -1;
  for (int h = 0; h < 3; h++) {
    if (hole[h]->vert_a_id != pole && hole[h]->vert_b_id != pole) {
      equator = h;
    }
  }
  if (equator < 0) {
    return false;
  }
  int id_b = hole[equator]->vert_a_id;
  int id_c = hole[equator]->vert_b_id;
  auto dir_of = [&](const int id) {
    for (const Vtx &v : cvs) {
      if (v.id == id) {
        return v.dir;
      }
    }
    return float3(0.0f);
  };
  float3 e_b = dir_of(id_b);
  float3 e_c = dir_of(id_c);
  if (math::dot(math::cross(e_b, e_c), e_pole) < 0.0f) {
    std::swap(e_b, e_c);
    std::swap(id_b, id_c);
  }
  Nurb *nu = corner_octant_nurb(centre, radius, e_pole, e_b, e_c);
  if (nu == nullptr) {
    return false;
  }
  auto angle_from = [&](const float3 &p, const float3 &axis) {
    const float3 d = p - centre;
    const float len = math::length(d);
    if (len < 1.0e-12f) {
      return 0.0f;
    }
    return acosf(clamp_f(math::dot(d / len, axis), -1.0f, 1.0f));
  };
  for (int h = 0; h < 3; h++) {
    const CurveSheetCurve *curve = curve_by_id(cu, hole[h]->curve_id);
    if (curve == nullptr || curve->co_num < 2) {
      BKE_nurb_free(nu);
      return false;
    }
    Vector<float2> uv(curve->co_num);
    const bool on_equator = h == equator;
    const bool toward_b = hole[h]->vert_a_id == id_b || hole[h]->vert_b_id == id_b;
    for (int i = 0; i < curve->co_num; i++) {
      const float3 p = curve_co(curve, i);
      if (on_equator) {
        uv[i] = float2(corner_quarter_t(angle_from(p, e_b)), 1.0f);
      }
      else {
        uv[i] = float2(toward_b ? 0.0f : 1.0f, corner_quarter_t(angle_from(p, e_pole)));
      }
    }
    r_uv->append(std::move(uv));
  }
  *r_nu = nu;
  return true;
}

static bool corner_fill(Object *ob,
                        Curve *cu,
                        int vert,
                        const float3 &corner,
                        float setback,
                        Vector<int> &keep,
                        bool g0,
                        const char **r_err);

/**
 * Cut every edge that leaves `vert` back to distance `D`, replace each face's deleted run
 * with one boundary, and fill the hole with a thin-plate patch sewn to those boundaries.
 */
static bool corner_close(Object *ob,
                         Curve *cu,
                         const int vert,
                         const float setback,
                         Vector<int> &keep,
                         const char **r_err)
{
  const CurveSheetVertex *corner_v = vert_by_id(cu, vert);
  if (corner_v == nullptr || !(setback > 1.0e-6f)) {
    *r_err = "Could not make the corner patch";
    return false;
  }
  const float3 corner = float3(corner_v->co);
  const float inside_at = setback - std::max(1.0e-4f, 1.0e-3f * setback);
  const float stol = sheet_sample_tol(cu);
  const int orient_global = sheet_orient_global(cu);
  auto blocked = [&](const CurveSheetEdge *edge) {
    if (edge == nullptr) {
      return true;
    }
    if (keep.contains(edge->face_id)) {
      return true;
    }
    if (const CurveSheetEdge *partner = edge_by_id(cu, edge->partner_edge_id)) {
      if (keep.contains(partner->face_id)) {
        return true;
      }
    }
    return false;
  };
  auto edge_len = [&](const CurveSheetEdge *edge) {
    if (const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id)) {
      if (curve->co_num >= 2) {
        const float len = curve_length(curve);
        if (len > 0.0f) {
          return len;
        }
      }
    }
    const CurveSheetVertex *va = vert_by_id(cu, edge->vert_a_id);
    const CurveSheetVertex *vb = vert_by_id(cu, edge->vert_b_id);
    if (va == nullptr || vb == nullptr) {
      return 0.0f;
    }
    return math::distance(float3(va->co), float3(vb->co));
  };
  Map<int, float> dist;
  auto compute_dist = [&]() {
    dist.clear();
    dist.add(vert, 0.0f);
    for (int iter = 0; iter < 64; iter++) {
      bool changed = false;
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (blocked(&edge)) {
          continue;
        }
        const float len = edge_len(&edge);
        auto relax = [&](const int from, const int to) {
          const float *src = dist.lookup_ptr(from);
          if (src == nullptr || to == 0) {
            return;
          }
          const float next = *src + len;
          float *dst = dist.lookup_ptr(to);
          if (dst == nullptr) {
            dist.add(to, next);
            changed = true;
          }
          else if (next < *dst - 1.0e-7f) {
            *dst = next;
            changed = true;
          }
        };
        relax(edge.vert_a_id, edge.vert_b_id);
        relax(edge.vert_b_id, edge.vert_a_id);
      }
      if (!changed) {
        break;
      }
    }
  };
  auto is_inside = [&](const int id) {
    const float *d = dist.lookup_ptr(id);
    return d != nullptr && *d < inside_at;
  };
  Vector<int> tried;
  /* Vertices this setback cut. An edge from one of them away from the corner is what is left
   * of an edge outside the setback, not the leftover of a crease. */
  Vector<int> cuts;
  for (int pass = 0; pass < 32; pass++) {
    compute_dist();
    CurveSheetEdge *cross = nullptr;
    float3 at = corner;
    int from = 0;
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      if (blocked(&edge) || tried.contains(edge.edge_id)) {
        continue;
      }
      const bool ia = is_inside(edge.vert_a_id);
      const bool ib = is_inside(edge.vert_b_id);
      if (ia == ib) {
        continue;
      }
      from = ia ? edge.vert_a_id : edge.vert_b_id;
      const float src = *dist.lookup_ptr(from);
      const float len = edge_len(&edge);
      /* A short edge that only pokes a little past the setback is the remainder of a
       * crease. Leave it whole so the run below can delete it with the tip. */
      if (src + len <= setback + 0.03f) {
        continue;
      }
      const float travel = setback - src;
      if (travel < 1.0e-5f || !point_along_edge(cu, &edge, from, travel, at)) {
        continue;
      }
      cross = &edge;
      break;
    }
    if (cross == nullptr) {
      break;
    }
    if (CurveSheetCurve *curve = curve_by_id(cu, cross->curve_id)) {
      curve_insert_sample(cu, curve, at);
    }
    const int old_a = cross->vert_a_id;
    const int old_b = cross->vert_b_id;
    const int split = split_edge_at_point(cu, cross, at);
    if (split == 0 || split == old_a || split == old_b) {
      tried.append(cross->edge_id);
    }
    else {
      cuts.append(split);
    }
  }
  compute_dist();
  /* The faces of `edge` meet at an angle at its middle. */
  auto edge_is_sharp = [&](const CurveSheetEdge *edge) {
    const CurveSheetEdge *partner = edge_by_id(cu, edge->partner_edge_id);
    const CurveSheetFace *fa = face_by_id(cu, edge->face_id);
    const CurveSheetFace *fb = (partner != nullptr) ? face_by_id(cu, partner->face_id) : nullptr;
    const Nurb *na = (fa != nullptr) ? nurb_at(cu, fa->nu_index) : nullptr;
    const Nurb *nb = (fb != nullptr) ? nurb_at(cu, fb->nu_index) : nullptr;
    Vector<float3> pts;
    if (na == nullptr || nb == nullptr || !coedge_points(cu, edge, pts) || pts.is_empty()) {
      return false;
    }
    const float3 mid = pts[pts.size() / 2];
    float3 n_a, n_b;
    if (!carrier_normal_at(na, mid, stol, n_a) || !carrier_normal_at(nb, mid, stol, n_b)) {
      return false;
    }
    return fabsf(math::dot(n_a, n_b)) < cosf(DEG2RADF(20.0f));
  };
  auto interior = [&](const CurveSheetEdge *edge) {
    if (blocked(edge)) {
      return false;
    }
    const bool ia = is_inside(edge->vert_a_id);
    const bool ib = is_inside(edge->vert_b_id);
    /* The leftover of a crease, shorter than the setback and still in the corner.
     * A longer edge is the fillet itself and stays. */
    const float *da = dist.lookup_ptr(edge->vert_a_id);
    const float *db = dist.lookup_ptr(edge->vert_b_id);
    /* Past a cut, a sharp edge stays: deleting it moves the crease into a corner where more
     * faces meet. A seam where the faces are tangent can go with the tip. */
    const bool from_cut = cuts.contains(edge->vert_a_id) || cuts.contains(edge->vert_b_id);
    if (da != nullptr && db != nullptr && edge_len(edge) <= 0.055f &&
        std::max(*da, *db) <= setback + 0.06f && !(from_cut && edge_is_sharp(edge)))
    {
      return true;
    }
    if (ia && ib) {
      return true;
    }
    if (!ia && !ib) {
      return false;
    }
    const int src = ia ? edge->vert_a_id : edge->vert_b_id;
    return *dist.lookup_ptr(src) + edge_len(edge) <= setback + 0.03f;
  };

  sheet_order_loops(cu);
  keep_sense_set(cu, keep, orient_global);
  Vector<int> kill;
  for (CurveSheetLoop &loop : cu->sheet_loops) {
    if (keep.contains(loop.face_id)) {
      continue;
    }
    Vector<CurveSheetEdge *> cycle;
    if (!loop_cycle(cu, loop.loop_id, cycle)) {
      continue;
    }
    const int n = int(cycle.size());
    int origin = -1;
    for (int i = 0; i < n; i++) {
      if (!interior(cycle[i])) {
        origin = i;
        break;
      }
    }
    if (origin < 0) {
      continue;
    }
    CurveSheetFace *face = face_by_id(cu, loop.face_id);
    Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
    /* The loop as it was, to tell which side of the corner the face is on. */
    Vector<float> loop_uv;
    if (nu != nullptr) {
      loop_to_uv(cu, nu, loop.loop_id, loop_uv);
    }
    for (int i = 0; i < n;) {
      if (!interior(cycle[(origin + i) % n])) {
        i++;
        continue;
      }
      const int start = i;
      while (i < n && interior(cycle[(origin + i) % n])) {
        i++;
      }
      CurveSheetEdge *first = cycle[(origin + start) % n];
      CurveSheetEdge *last = cycle[(origin + i - 1) % n];
      const int v_from = first->vert_a_id;
      const int v_to = last->vert_b_id;
      for (int k = start; k < i; k++) {
        CurveSheetEdge *edge = cycle[(origin + k) % n];
        if (!kill.contains(edge->edge_id)) {
          kill.append(edge->edge_id);
        }
        if (edge->partner_edge_id != 0 && !kill.contains(edge->partner_edge_id)) {
          kill.append(edge->partner_edge_id);
        }
      }
      if (v_from == 0 || v_to == 0 || v_from == v_to || face == nullptr) {
        continue;
      }
      const CurveSheetVertex *va = vert_by_id(cu, v_from);
      const CurveSheetVertex *vb = vert_by_id(cu, v_to);
      if (va == nullptr || vb == nullptr) {
        continue;
      }
      Vector<float3> co;
      Vector<float2> uv;
      const bool bowed = sample_around_corner(cu,
                                              nu,
                                              loop_uv,
                                              loop.kind == CU_SHEET_LOOP_HOLE,
                                              corner,
                                              float3(va->co),
                                              float3(vb->co),
                                              17,
                                              co,
                                              uv);
      if (!bowed) {
        sample_on_face(cu, nu, float3(va->co), float3(vb->co), 8, co, uv);
      }
      if (corner_debug()) {
        fprintf(stderr, "CORNER span face=%d bowed=%d\n", loop.face_id, int(bowed));
      }
      if (laminar_span(cu, ob, face, loop.loop_id, v_from, v_to, co, &uv, 1) == nullptr) {
        *r_err = "Could not make the corner patch";
        return false;
      }
    }
  }
  for (const int id : kill) {
    kill_edge(cu, edge_by_id(cu, id));
  }
  /* A face whose whole loop fell inside the setback has no edges left. It is not
   * part of the shell; leaving it splits the body into an extra island. */
  Vector<int> empty_faces;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    bool any = false;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id == face.face_id) {
        any = true;
        break;
      }
    }
    if (!any) {
      empty_faces.append(face.face_id);
    }
  }
  for (const int id : empty_faces) {
    CurveSheetFace *face = face_by_id(cu, id);
    if (face == nullptr) {
      continue;
    }
    const int nu_index = face->nu_index;
    bool sole = nu_index >= 0;
    if (sole) {
      for (const CurveSheetFace &other : cu->sheet_faces) {
        if (other.nu_index != nu_index || other.face_id == id) {
          continue;
        }
        bool other_empty = false;
        for (const int empty_id : empty_faces) {
          if (empty_id == other.face_id) {
            other_empty = true;
            break;
          }
        }
        if (!other_empty) {
          sole = false;
          break;
        }
      }
    }
    /* The rebuild gives every surface that no longer has a face a new laminar
     * boundary. Drop the surface with the face when nothing else still uses it. */
    if (sole) {
      ed_sheet_drop_nurb(ob, nu_index);
    }
    else {
      sheet_kef_face(cu, id);
    }
  }
  return corner_fill(ob, cu, vert, corner, setback, keep, false, r_err);
}

/**
 * Fill the open hole next to `corner` that the boundaries of `keep` start, and sew the patch
 * in. `g0`: the patch only meets the faces around it, as at the corner of chamfers, which
 * meet their faces at an angle; otherwise it is tangent to them.
 */
static bool corner_fill(Object *ob,
                        Curve *cu,
                        const int vert,
                        const float3 &corner,
                        const float setback,
                        Vector<int> &keep,
                        const bool g0,
                        const char **r_err)
{
  const float stol = sheet_sample_tol(cu);
  const int orient_global = sheet_orient_global(cu);
  /* Each constructor tried here leaves a line in the corner trace; whatever fails without a
   * line of its own is recorded with the reason the corner gives up on. */
  const int trace = corner_trace_begin(vert, corner);
  bool trace_built = false;
  BLI_SCOPED_DEFER([&]() {
    if (!trace_built) {
      corner_trace_step(trace, "corner", *r_err);
    }
  });
  auto draw_sense = [&](const CurveSheetFace *f) {
    if (f == nullptr) {
      return 1;
    }
    if (f->sense != 0) {
      return int(f->sense);
    }
    const float area = carrier_loop_area(cu, f->nu_index);
    const int area_sign = (area < 0.0f) ? -1 : 1;
    return area_sign * orient_global;
  };
  CurveSheetEdge *section = nullptr;
  float section_d = 1.0e30f;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.partner_edge_id != 0 || !keep.contains(edge.face_id)) {
      continue;
    }
    const CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id);
    const CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id);
    if (va == nullptr || vb == nullptr) {
      continue;
    }
    const float d = std::max(math::distance(float3(va->co), corner),
                             math::distance(float3(vb->co), corner));
    if (d < 4.0f * setback && d < section_d) {
      section = &edge;
      section_d = d;
    }
  }
  if (section == nullptr) {
    *r_err = "Could not make the corner patch";
    return false;
  }
  Vector<CurveSheetEdge *> hole;
  CurveSheetEdge *cur = section;
  for (int guard = 0; guard < 64; guard++) {
    hole.append(cur);
    const int next_v = cur->vert_b_id;
    /* Back at the section's start vertex: the boundary is closed. The section is already in
     * the walk, so it is not a candidate for the next step. */
    if (hole.size() >= 2 && next_v == section->vert_a_id) {
      cur = section;
      break;
    }
    CurveSheetEdge *nxt = nullptr;
    float best = 1.0e30f;
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.partner_edge_id != 0 || hole.contains(&edge)) {
        continue;
      }
      const bool forward = edge.vert_a_id == next_v;
      const bool backward = edge.side < 0 && edge.vert_b_id == next_v;
      if (!forward && !backward) {
        continue;
      }
      const int far = forward ? edge.vert_b_id : edge.vert_a_id;
      const CurveSheetVertex *fv = vert_by_id(cu, far);
      const float d = (fv != nullptr) ? math::distance(float3(fv->co), corner) : 1.0e30f;
      if (d < best) {
        best = d;
        nxt = &edge;
      }
    }
    if (nxt == nullptr) {
      break;
    }
    if (nxt->vert_b_id == next_v && nxt->vert_a_id != next_v) {
      coedge_flip(nxt);
    }
    cur = nxt;
  }
  if (hole.size() < 3 || cur != section) {
    if (corner_debug()) {
      const CurveSheetVertex *va = vert_by_id(cu, section->vert_a_id);
      const CurveSheetVertex *vb = vert_by_id(cu, cur->vert_b_id);
      fprintf(stderr,
              "CORNER hole walk size=%d closed=%d stuck_vert=%d at=(%.4f,%.4f,%.4f) "
              "section=%d->%d\n",
              int(hole.size()),
              int(cur == section),
              cur->vert_b_id,
              vb ? vb->co[0] : 0.0f,
              vb ? vb->co[1] : 0.0f,
              vb ? vb->co[2] : 0.0f,
              section->vert_a_id,
              section->vert_b_id);
      (void)va;
      for (const CurveSheetEdge *edge : hole) {
        fprintf(stderr,
                "  hole e=%d face=%d %d->%d\n",
                edge->edge_id,
                edge->face_id,
                edge->vert_a_id,
                edge->vert_b_id);
      }
    }
    *r_err = "Could not make the corner patch";
    return false;
  }
  if (hole.size() >= 2 && hole.last() == section) {
    hole.remove_last();
  }
  /* A side of no length is a fillet whose end section closed to a point: its rails meet
   * there and the hole has no side to fill along. Left in, the patch gets a boundary of zero
   * length and folds over it - the fillet of an intersection between two overlapping bores,
   * whose faces are near tangent, ends with a section 0.004 wide, its rail ends joined, and a
   * loop of 0.008 out from the vertex and back. Take it out and join its ends.
   * `FILLET_HOLE_POINT=0` keeps it, to measure what this is worth. It is a diagnostic, not a
   * setting. */
  static const bool drop_point_sides = []() {
    const char *env = getenv("FILLET_HOLE_POINT");
    return env == nullptr || env[0] != '0';
  }();
  if (drop_point_sides && hole.size() > 3) {
    for (int i = 0; i < hole.size() && hole.size() > 3;) {
      CurveSheetEdge *edge = hole[i];
      const CurveSheetVertex *va = vert_by_id(cu, edge->vert_a_id);
      const CurveSheetVertex *vb = vert_by_id(cu, edge->vert_b_id);
      const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
      const float len = (curve != nullptr && curve->co_num >= 2) ?
                            curve_length(curve) :
                            ((va && vb) ? math::distance(float3(va->co), float3(vb->co)) :
                                          1.0e30f);
      /* No length, or a little loop out from a vertex and back to it that is shorter than the
       * sheet tolerance: a section narrower than the tolerance whose two rail ends were
       * already joined. */
      const bool ends_meet = va && vb &&
                             math::distance(float3(va->co), float3(vb->co)) <= stol;
      const bool point_side = len <= stol || (ends_meet && len <= sheet_tol_of(cu));
      if (edge->partner_edge_id != 0 || !point_side) {
        if (corner_debug() && va && vb &&
            math::distance(float3(va->co), float3(vb->co)) <= stol)
        {
          fprintf(stderr,
                  "CORNER point-side kept e=%d len=%.6g samples=%d stol=%.6g partner=%d\n",
                  edge->edge_id,
                  double(len),
                  curve ? curve->co_num : 0,
                  double(stol),
                  edge->partner_edge_id);
        }
        i++;
        continue;
      }
      const int keep_v = edge->vert_a_id;
      const int drop_v = edge->vert_b_id;
      if (section == edge) {
        section = hole[(i + 1) % hole.size()];
      }
      hole.remove(i);
      kill_edge(cu, edge);
      vert_merge(cu, drop_v, keep_v);
      corner_trace_step(trace, "hole", "dropped a side of no length");
    }
  }
  if (hole.size() < 3 || hole.size() > 16) {
    *r_err = "Could not make the corner patch";
    return false;
  }
  if (corner_debug()) {
    fprintf(stderr, "CORNER hole vert=%d sides=%d\n", vert, int(hole.size()));
    for (const CurveSheetEdge *edge : hole) {
      const CurveSheetFace *f = face_by_id(cu, edge->face_id);
      const CurveSheetCarrier *car = (f != nullptr) ? face_carrier(cu, f) : nullptr;
      const CurveSheetVertex *va = vert_by_id(cu, edge->vert_a_id);
      const CurveSheetVertex *vb = vert_by_id(cu, edge->vert_b_id);
      const Nurb *fnu = (f != nullptr) ? nurb_at(cu, f->nu_index) : nullptr;
      float3 na(0.0f), nb(0.0f);
      if (fnu != nullptr && va != nullptr && vb != nullptr) {
        carrier_normal_at(fnu, float3(va->co), stol, na);
        carrier_normal_at(fnu, float3(vb->co), stol, nb);
      }
      fprintf(stderr,
              "  side e=%d face=%d fillet=%d corner=%d carrier=%d r=%.4f "
              "a=(%.4f,%.4f,%.4f) b=(%.4f,%.4f,%.4f) na=(%.3f,%.3f,%.3f) nb=(%.3f,%.3f,%.3f)\n",
              edge->edge_id,
              edge->face_id,
              int(f != nullptr && (f->flag & CU_SHEET_FACE_FILLET) != 0),
              int(f != nullptr && (f->flag & CU_SHEET_FACE_CORNER) != 0),
              (car != nullptr) ? int(car->kind) : -1,
              (car != nullptr) ? double(car->radius) : 0.0,
              va ? va->co[0] : 0.0f,
              va ? va->co[1] : 0.0f,
              va ? va->co[2] : 0.0f,
              vb ? vb->co[0] : 0.0f,
              vb ? vb->co[1] : 0.0f,
              vb ? vb->co[2] : 0.0f,
              na.x,
              na.y,
              na.z,
              nb.x,
              nb.y,
              nb.z);
    }
  }

  /* One boundary of a part to fill: points, and the normal of the face across it at each. */
  struct Bound {
    Vector<float3> pts;
    Vector<float3> nrm;
  };
  /* The hole edges get their extra samples once, when the hole is first read. A split hole
   * reads them again, and the pieces of a split edge are new curves with those samples. */
  bool densify = true;
  auto bound_of = [&](CurveSheetEdge *edge, Bound &r) {
    r.pts.clear();
    r.nrm.clear();
    CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
    const CurveSheetFace *face = face_by_id(cu, edge->face_id);
    const Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
    if (curve != nullptr && curve->co_num >= 2) {
      if (nu != nullptr && densify) {
        curve_densify_on_face(cu, curve, edge, nu, 4);
      }
      for (int i = 0; i < curve->co_num; i++) {
        r.pts.append(curve_co(curve, i));
      }
      if (edge->reversed) {
        std::reverse(r.pts.begin(), r.pts.end());
      }
    }
    else {
      const CurveSheetVertex *va = vert_by_id(cu, edge->vert_a_id);
      const CurveSheetVertex *vb = vert_by_id(cu, edge->vert_b_id);
      if (va == nullptr || vb == nullptr) {
        return false;
      }
      r.pts.append(float3(va->co));
      r.pts.append(float3(vb->co));
    }
    for (const float3 &p : r.pts) {
      float3 n(0.0f, 0.0f, 1.0f);
      if (nu != nullptr) {
        carrier_normal_at(nu, p, stol, n);
      }
      if (draw_sense(face) < 0) {
        n = -n;
      }
      r.nrm.append(n);
    }
    return true;
  };
  /* The loop as the fill takes it: per point, a tangent of the face across the seam that
   * crosses the boundary, pointing into the hole. */
  auto fill_part = [&](const Span<Bound> part, float r_dev[2], const char **r_part_err) -> Nurb * {
    float3 center(0.0f);
    int count = 0;
    for (const Bound &b : part) {
      center += b.pts.first();
      count++;
    }
    center /= float(std::max(count, 1));
    /* A G0 patch leaves the boundary in the mean plane of the hole: a flat hole is filled
     * flat. Newell's normal of the whole loop. */
    float3 plane_n(0.0f);
    if (g0) {
      Vector<float3> loop;
      for (const Bound &b : part) {
        loop.extend(b.pts.as_span().drop_back(1));
      }
      for (int i = 0; i < loop.size(); i++) {
        plane_n += math::cross(loop[i], loop[(i + 1) % loop.size()]);
      }
      if (math::length(plane_n) < 1.0e-12f) {
        *r_part_err = "Could not make the corner patch";
        return nullptr;
      }
      plane_n = math::normalize(plane_n);
    }
    Vector<Vector<float>> pos(part.size()), crs(part.size());
    Vector<int> counts(part.size());
    Vector<const float *> pos_ptr(part.size()), crs_ptr(part.size());
    for (int h = 0; h < part.size(); h++) {
      const Bound &b = part[h];
      const int n = int(b.pts.size());
      for (int i = 0; i < n; i++) {
        const float3 &p = b.pts[i];
        float3 tang = b.pts[std::min(i + 1, n - 1)] - b.pts[std::max(i - 1, 0)];
        if (math::length(tang) < 1.0e-8f) {
          tang = b.pts.last() - b.pts.first();
        }
        const float3 nrm = g0 ? plane_n : b.nrm[i];
        float3 side = math::cross(nrm, tang);
        const float3 into = center - p;
        const float3 into_plane = into - nrm * math::dot(into, nrm);
        if (math::length(side) < 1.0e-8f) {
          side = into_plane;
        }
        else if (math::dot(side, into_plane) < 0.0f) {
          side = -side;
        }
        pos[h].extend({p.x, p.y, p.z});
        crs[h].extend({side.x, side.y, side.z});
      }
      counts[h] = n;
      pos_ptr[h] = pos[h].data();
      crs_ptr[h] = crs[h].data();
    }
    Nurb *patch = ED_patch_fill_loop(
        counts.data(), pos_ptr.data(), crs_ptr.data(), int(part.size()), r_part_err, r_dev);
    if (corner_debug()) {
      fprintf(stderr,
              "CORNER fill sides=%d g0=%g g1=%.3fdeg ok=%d %s\n",
              int(part.size()),
              r_dev[0],
              r_dev[1] * (180.0f / 3.14159265f),
              int(patch != nullptr),
              (*r_part_err != nullptr) ? *r_part_err : "");
    }
    /* The seam weld closes a gap up to the sample tolerance. A wider one, or a patch that
     * leaves the faces at an angle, would show as a crack or a crease. */
    if (patch != nullptr && (r_dev[0] > 4.0f * stol || (!g0 && r_dev[1] > DEG2RADF(2.0f)))) {
      BKE_nurb_free(patch);
      patch = nullptr;
      *r_part_err = "The corner patch does not meet the faces around it";
    }
    return patch;
  };
  /* A patch on the sheet: its face, its loop, and a coedge on each of `edges`, the coedges of
   * the faces around it. `edges` that are still open are paired with the patch; the shared
   * curve of an edge between two patches gets both coedges here. */
  auto sew_patch = [&](Nurb *patch,
                       const Span<CurveSheetEdge *> edges,
                       const Vector<Vector<float2>> *given_uv = nullptr) -> CurveSheetFace * {
    /* The ribbon points into the hole, so the raw normal can face the other way from the
     * support. The mesh flag follows this sense; a later rebuild must not replace it. */
    short patch_sense = 1;
    int agree = 0;
    int oppose = 0;
    for (const CurveSheetEdge *edge : edges) {
      const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
      const CurveSheetFace *owner = face_by_id(cu, edge->face_id);
      const Nurb *owner_nu = (owner != nullptr) ? nurb_at(cu, owner->nu_index) : nullptr;
      if (curve == nullptr || owner_nu == nullptr || curve->co_num < 2) {
        continue;
      }
      const float3 p = curve_co(curve, curve->co_num / 2);
      float3 n_owner(0.0f);
      float3 n_here(0.0f);
      if (!carrier_normal_at(owner_nu, p, stol, n_owner) ||
          !carrier_normal_at(patch, p, stol, n_here))
      {
        continue;
      }
      if (draw_sense(owner) < 0) {
        n_owner = -n_owner;
      }
      (math::dot(n_owner, n_here) < 0.0f) ? oppose++ : agree++;
    }
    if (oppose > agree) {
      patch_sense = -1;
    }
    BLI_addtail(&cu->nurb, patch);
    CurveSheetFace *face = MEM_callocN<CurveSheetFace>("CurveSheetCorner");
    face->face_id = sheet_id(cu);
    sheet_delta_link(cu, vert, face->face_id, SREL_GENERATED, SROLE_CORNER);
    face->nu_index = nurb_index(cu, patch);
    face->tolerance = sheet_tol_of(cu);
    face->sense = patch_sense;
    face->flag = short(face->flag | CU_SHEET_FACE_CORNER);
    /* A corner patch closes the hole between fillets: it meets them as they meet the walls. */
    face->role = CU_SURF_ROLE_FILLET;
    BLI_addtail(&cu->sheet_faces, face);
    carrier_set_free(cu, face_carrier(cu, face), sheet_tol_of(cu));
    if (CurveSheetCarrier *carrier = face_carrier(cu, face)) {
      carrier->flag = short(carrier->flag | CU_SHEET_CARRIER_CORNER);
    }
    CurveSheetLoop *loop = MEM_callocN<CurveSheetLoop>("CurveSheetCornerLoop");
    loop->loop_id = sheet_id(cu);
    loop->face_id = face->face_id;
    loop->kind = CU_SHEET_LOOP_OUTER;
    BLI_addtail(&cu->sheet_loops, loop);
    int edge_i = 0;
    for (CurveSheetEdge *edge : edges) {
      CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
      if (curve == nullptr) {
        return nullptr;
      }
      CurveSheetEdge *rev = make_span_edge(
          cu, loop->loop_id, face->face_id, face->nu_index, edge->vert_b_id, edge->vert_a_id, 0);
      edge->continuity = g0 ? 0 : 1;
      rev->continuity = g0 ? 0 : 1;
      Vector<float2> uv(curve->co_num, float2(0.5f));
      if (given_uv != nullptr && edge_i < given_uv->size() &&
          (*given_uv)[edge_i].size() == curve->co_num)
      {
        uv = (*given_uv)[edge_i];
      }
      else {
        float2 seed(0.5f);
        for (int i = 0; i < curve->co_num; i++) {
          project_point(patch, curve_co(curve, i), (i > 0) ? &seed : nullptr, stol, uv[i]);
          seed = uv[i];
        }
      }
      edge_i++;
      const int slot = (curve->coedge_a == 0) ? 0 : 1;
      curve_set_slot(curve, slot, rev, uv, edge->reversed == 0);
      make_share(cu, ob, edge, rev);
      rev->surf_curve_id = sheet_pcurve(cu, ob, patch, flat_uv(uv));
      curve_set_between(cu, curve);
    }
    keep.append(face->face_id);
    return face;
  };

  Vector<Bound> bounds(hole.size());
  for (int h = 0; h < hole.size(); h++) {
    if (!bound_of(hole[h], bounds[h])) {
      *r_err = "Could not make the corner patch";
      return false;
    }
  }
  /* Does this hole lie on the rolling-ball sphere? The centre is the point at distance
   * `r` inside every support plane, not a sphere fitted to the samples: three arcs of a small
   * corner sit close to many wrong spheres. An orthogonal triangle of that sphere is built
   * below; anything else still goes to the thin-plate fill. */
  bool sphere_done = false;
  {
    float3 centroid(0.0f);
    int samples = 0;
    for (const Bound &bd : bounds) {
      for (const float3 &p : bd.pts) {
        centroid += p;
        samples++;
      }
    }
    centroid /= float(std::max(samples, 1));
    struct Support {
      int face_id = 0;
      int kind = 0;
      float3 p = float3(0.0f);
      float3 n = float3(0.0f);
      bool planar = false;
    };
    Vector<Support> support;
    Vector<int> hole_verts;
    for (const CurveSheetEdge *edge : hole) {
      if (!hole_verts.contains(edge->vert_a_id)) {
        hole_verts.append(edge->vert_a_id);
      }
      if (!hole_verts.contains(edge->vert_b_id)) {
        hole_verts.append(edge->vert_b_id);
      }
    }
    for (const int vid : hole_verts) {
      const CurveSheetVertex *hv = vert_by_id(cu, vid);
      if (hv == nullptr) {
        continue;
      }
      const float3 at(hv->co);
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.vert_a_id != vid && edge.vert_b_id != vid) {
          continue;
        }
        CurveSheetFace *face = face_by_id(cu, edge.face_id);
        if (face == nullptr || (face->flag & CU_SHEET_FACE_FILLET) != 0 ||
            keep.contains(face->face_id))
        {
          continue;
        }
        bool seen = false;
        for (const Support &s : support) {
          seen |= s.face_id == face->face_id;
        }
        if (seen) {
          continue;
        }
        const Nurb *nu = nurb_at(cu, face->nu_index);
        float3 n(0.0f, 0.0f, 1.0f);
        if (nu == nullptr || !carrier_normal_at(nu, at, stol, n)) {
          continue;
        }
        if (draw_sense(face) < 0) {
          n = -n;
        }
        /* The hole sits in the material. Point the normal out of that side, so the ball
         * centre is `p - r n`. */
        if (math::dot(centroid - at, n) > 0.0f) {
          n = -n;
        }
        const CurveSheetCarrier *carrier = face_carrier(cu, face);
        Support s;
        s.face_id = face->face_id;
        s.kind = (carrier != nullptr) ? carrier->kind : 0;
        s.p = at;
        s.n = n;
        s.planar = s.kind == CU_SHEET_CARRIER_PLANE;
        support.append(s);
      }
    }
    float r_sum = 0.0f;
    float r_min = 0.0f;
    float r_max = 0.0f;
    int r_count = 0;
    for (const int id : keep) {
      const float r = fillet_radius_of(cu, face_by_id(cu, id));
      if (!(r > 1.0e-8f)) {
        continue;
      }
      r_sum += r;
      r_min = (r_count == 0) ? r : std::min(r_min, r);
      r_max = (r_count == 0) ? r : std::max(r_max, r);
      r_count++;
    }
    const float r_fillet = (r_count > 0) ? (r_sum / float(r_count)) : setback;
    const float r_span = (r_count > 0) ? (r_max - r_min) : -1.0f;
    Vector<int> planar;
    for (int i = 0; i < support.size(); i++) {
      if (support[i].planar) {
        planar.append(i);
      }
    }
    int pick[3] = {0, 0, 0};
    float best_vol = 0.0f;
    for (int i = 0; i < planar.size(); i++) {
      for (int j = i + 1; j < planar.size(); j++) {
        for (int k = j + 1; k < planar.size(); k++) {
          const float vol = fabsf(math::dot(
              support[planar[i]].n, math::cross(support[planar[j]].n, support[planar[k]].n)));
          if (vol > best_vol) {
            best_vol = vol;
            pick[0] = planar[i];
            pick[1] = planar[j];
            pick[2] = planar[k];
          }
        }
      }
    }
    float3 centre(0.0f);
    bool solved = false;
    float sd[3] = {0.0f, 0.0f, 0.0f};
    if (best_vol > 1.0e-3f && r_fillet > 1.0e-8f) {
      double m[4][4] = {};
      double rhs[4] = {};
      double sol[4] = {};
      for (int i = 0; i < 3; i++) {
        const Support &s = support[pick[i]];
        m[i][0] = s.n.x;
        m[i][1] = s.n.y;
        m[i][2] = s.n.z;
        rhs[i] = double(math::dot(s.p, s.n) - r_fillet);
      }
      solved = roll_solve(3, m, rhs, sol);
      if (solved) {
        centre = float3(float(sol[0]), float(sol[1]), float(sol[2]));
        for (int i = 0; i < 3; i++) {
          const Support &s = support[pick[i]];
          sd[i] = math::dot(centre - s.p, s.n);
        }
      }
    }
    float sec_spread = -1.0f;
    float span_spread = -1.0f;
    if (solved) {
      for (int h = 0; h < hole.size(); h++) {
        const CurveSheetFace *face = face_by_id(cu, hole[h]->face_id);
        const bool section = face != nullptr && ((face->flag & CU_SHEET_FACE_FILLET) != 0 ||
                                                 keep.contains(face->face_id));
        for (const float3 &p : bounds[h].pts) {
          const float err = fabsf(math::distance(p, centre) - r_fillet);
          float &slot = section ? sec_spread : span_spread;
          slot = (slot < 0.0f) ? err : std::max(slot, err);
        }
      }
    }
    if (corner_debug()) {
      int kind_of[6] = {-1, -1, -1, -1, -1, -1};
      for (int i = 0; i < support.size() && i < 6; i++) {
        kind_of[i] = support[i].kind;
      }
      fprintf(stderr,
              "CORNER_SPHERE vert=%d hole=%d bounds=%d support=%d planar=%d "
              "r_setback=%.6g r_fillet=%.6g r_span=%.3g solved=%d "
              "sec_spread=%.3g span_spread=%.3g centre_to_corner=%.6g "
              "sd=%.4g,%.4g,%.4g kinds=%d,%d,%d,%d,%d,%d\n",
              vert,
              int(hole.size()),
              int(bounds.size()),
              int(support.size()),
              int(planar.size()),
              double(setback),
              double(r_fillet),
              double(r_span),
              int(solved),
              double(sec_spread),
              double(span_spread),
              solved ? double(math::distance(centre, corner)) : 0.0,
              double(sd[0]),
              double(sd[1]),
              double(sd[2]),
              kind_of[0],
              kind_of[1],
              kind_of[2],
              kind_of[3],
              kind_of[4],
              kind_of[5]);
      for (int h = 0; h < hole.size(); h++) {
        const Bound &bd = bounds[h];
        const CurveSheetFace *face = face_by_id(cu, hole[h]->face_id);
        const CurveSheetCarrier *carrier = (face != nullptr) ? face_carrier(cu, face) : nullptr;
        const bool section = face != nullptr && ((face->flag & CU_SHEET_FACE_FILLET) != 0 ||
                                                 keep.contains(face->face_id));
        const float3 a = bd.pts.first();
        const float3 b = bd.pts.last();
        const float chord = math::distance(a, b);
        const float3 ab = b - a;
        float bow = 0.0f;
        float3 area(0.0f);
        for (int i = 0; i < bd.pts.size(); i++) {
          if (i + 1 < bd.pts.size()) {
            area += math::cross(bd.pts[i] - a, bd.pts[i + 1] - a);
          }
          if (chord > 1.0e-8f) {
            bow = std::max(bow, math::length(math::cross(bd.pts[i] - a, ab)) / chord);
          }
        }
        const float arc_r = (bow > 1.0e-6f) ?
                                ((chord * chord * 0.25f + bow * bow) / (2.0f * bow)) :
                                0.0f;
        float plane_d = -1.0f;
        if (math::length(area) > 1.0e-12f && bow > 1.0e-5f) {
          plane_d = fabsf(math::dot(corner - a, math::normalize(area)));
        }
        fprintf(stderr,
                "CORNER_BOUND vert=%d i=%d face=%d fillet=%d kind=%d pts=%d "
                "chord=%.6g bow=%.3g arc_r=%.6g plane_d=%.6g\n",
                vert,
                h,
                hole[h]->face_id,
                int(section),
                (carrier != nullptr) ? carrier->kind : -1,
                int(bd.pts.size()),
                double(chord),
                double(bow),
                double(arc_r),
                double(plane_d));
      }
    }
    /* Equal-radius orthogonal trihedral: the hole is one octant of the rolling ball.
     * A slanted or unequal corner stays on the plate. */
    const bool octant = hole.size() == 3 && solved && span_spread < 0.0f && sec_spread >= 0.0f &&
                        sec_spread <= 1.0e-4f * r_fillet + 1.0e-6f && r_span >= 0.0f &&
                        r_span <= 1.0e-4f * std::max(r_fillet, 1.0e-6f) + 1.0e-6f &&
                        best_vol > 0.5f;
    if (!octant) {
      char why[160];
      if (hole.size() != 3) {
        SNPRINTF(why, "skipped, the hole has %d sides", int(hole.size()));
      }
      else if (!solved) {
        STRNCPY(why, "skipped, no ball touches the three faces");
      }
      else if (r_span > 1.0e-4f * std::max(r_fillet, 1.0e-6f) + 1.0e-6f) {
        SNPRINTF(why, "skipped, unequal radii (spread %.3g)", double(r_span));
      }
      else {
        SNPRINTF(why,
                 "skipped, not orthogonal (section spread %.3g, volume %.3g)",
                 double(sec_spread),
                 double(best_vol));
      }
      corner_trace_step(trace, "octant", why);
    }
    if (octant) {
      Nurb *nu = nullptr;
      Vector<Vector<float2>> uvs;
      if (!corner_hole_octant(hole, cu, centre, r_fillet, &nu, &uvs)) {
        corner_trace_step(trace, "octant", "the octant does not fit the hole");
      }
      else {
        if (CurveSheetFace *face = sew_patch(nu, hole, &uvs)) {
          if (CurveSheetCarrier *carrier = face_carrier(cu, face)) {
            carrier_set_sphere(cu, carrier, centre, r_fillet, CU_SHEET_CARRIER_CORNER);
          }
          sphere_done = true;
          corner_trace_built(trace, "octant");
          trace_built = true;
          if (corner_debug()) {
            fprintf(stderr, "CORNER_OCTANT vert=%d r=%.6g\n", vert, double(r_fillet));
          }
        }
        else {
          *r_err = "Could not make the corner patch";
          return false;
        }
      }
    }
  }
  densify = false;
  float dev[2] = {0.0f, 0.0f};
  const char *one_err = nullptr;
  int patch_faces = sphere_done ? 1 : 0;
  if (!sphere_done) {
    Nurb *patch = fill_part(bounds, dev, &one_err);
    if (patch != nullptr) {
      if (sew_patch(patch, hole) == nullptr) {
        *r_err = "Could not make the corner patch";
        return false;
      }
      patch_faces = 1;
      corner_trace_built(trace, "plate");
      trace_built = true;
    }
    else if (g0) {
      corner_trace_step(trace, "plate", one_err);
      /* The split follows a crease into a tangent patch; a G0 patch has nothing to split. */
      *r_err = (one_err != nullptr) ? one_err : "Could not make the corner patch";
      return false;
    }
    else {
      corner_trace_step(trace, "plate", one_err);
      /* One patch does not fit: the faces round the hole turn too far, or a crease runs into
       * it. Split the hole where a sharp edge meets it, along the line that edge carries on into
       * the hole, to the middle of the boundary across. Each part is tangent to its own faces,
       * and the crease fades out along the line. */
      const int nb = int(hole.size());
      struct Plan {
        int k = -1;
        int b = -1;
        float score = -1.0e30f;
      } best;
      for (int k = 0; k < nb; k++) {
        const Bound &prev = bounds[(k + nb - 1) % nb];
        const Bound &next = bounds[k];
        const float3 nL = prev.nrm.last();
        const float3 nR = next.nrm.first();
        if (fabsf(math::dot(nL, nR)) > cosf(DEG2RADF(20.0f))) {
          continue;
        }
        const float3 C = next.pts.first();
        float3 tC = math::cross(nL, nR);
        if (math::length(tC) < 1.0e-6f) {
          continue;
        }
        tC = math::normalize(tC);
        const float3 inward = math::normalize(next.pts[1] - C) +
                              math::normalize(prev.pts[prev.pts.size() - 2] - C);
        if (math::dot(tC, inward) < 0.0f) {
          tC = -tC;
        }
        for (int b = 0; b < nb; b++) {
          /* Not on the boundaries that meet at the crease, nor where a part would have two
           * sides. */
          if (b == k || b == (k + nb - 1) % nb) {
            continue;
          }
          const int sides_after = ((b - k + nb) % nb) + 2;
          const int sides_before = ((k - b + nb) % nb) + 1;
          if (sides_after < 3 || sides_before < 3) {
            continue;
          }
          const float3 E = bounds[b].pts[bounds[b].pts.size() / 2];
          const float score = math::dot(tC, math::normalize(E - C));
          if (score > best.score) {
            best = {k, b, score};
          }
        }
        break;
      }
      if (best.k < 0) {
        corner_trace_step(trace, "plate-split", "no sharp edge runs into the hole");
        *r_err = (one_err != nullptr) ? one_err : "Could not make the corner patch";
        return false;
      }
      const int k = best.k;
      const int b = best.b;
      const Bound &prev = bounds[(k + nb - 1) % nb];
      const float3 nL = prev.nrm.last();
      const float3 nR = bounds[k].nrm.first();
      const float3 C = bounds[k].pts.first();
      float3 tC = math::normalize(math::cross(nL, nR));
      {
        const float3 inward = math::normalize(bounds[k].pts[1] - C) +
                              math::normalize(prev.pts[prev.pts.size() - 2] - C);
        if (math::dot(tC, inward) < 0.0f) {
          tC = -tC;
        }
      }
      /* The far end: a vertex in the middle of hole edge `b`. */
      const float3 E_at = bounds[b].pts[bounds[b].pts.size() / 2];
      CurveSheetEdge *far_edge = hole[b];
      const int far_a = far_edge->vert_a_id;
      const int far_b = far_edge->vert_b_id;
      const int vE = split_edge_at_point(cu, far_edge, E_at);
      if (vE == 0 || vE == far_a || vE == far_b) {
        *r_err = "Could not split the corner hole";
        return false;
      }
      /* The two pieces of the split edge, in hole order. */
      CurveSheetEdge *far_1 = nullptr;
      CurveSheetEdge *far_2 = nullptr;
      for (CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.partner_edge_id != 0 || edge.face_id != far_edge->face_id) {
          continue;
        }
        if (edge.vert_a_id == far_a && edge.vert_b_id == vE) {
          far_1 = &edge;
        }
        else if (edge.vert_a_id == vE && edge.vert_b_id == far_b) {
          far_2 = &edge;
        }
      }
      if (far_1 == nullptr || far_2 == nullptr) {
        *r_err = "Could not split the corner hole";
        return false;
      }
      Vector<CurveSheetEdge *> ring = hole;
      ring[b] = far_1;
      ring.insert(b + 1, far_2);
      /* The crease edge moved one along if it came after the split one. */
      const int kr = (k > b) ? k + 1 : k;
      /* The chord: leaves C along the sharp edge, arrives at E in the tangent plane there. */
      const CurveSheetVertex *vE_v = vert_by_id(cu, vE);
      const float3 E = float3(vE_v->co);
      Bound e1, e2;
      if (!bound_of(far_1, e1) || !bound_of(far_2, e2)) {
        *r_err = "Could not split the corner hole";
        return false;
      }
      const float3 nE = e2.nrm.first();
      const float3 d = E - C;
      const float L = math::length(d);
      float3 tE = d - nE * math::dot(d, nE);
      tE = (math::length(tE) > 1.0e-8f) ? math::normalize(tE) : math::normalize(d);
      constexpr int chord_n = 33;
      Vector<float3> cpts;
      for (int i = 0; i < chord_n; i++) {
        const float t = float(i) / float(chord_n - 1);
        const float h00 = 2 * t * t * t - 3 * t * t + 1, h10 = t * t * t - 2 * t * t + t;
        const float h01 = -2 * t * t * t + 3 * t * t, h11 = t * t * t - t * t;
        cpts.append(C * h00 + tC * (L * h10) + E * h01 + tE * (L * h11));
      }
      cpts.first() = C;
      cpts.last() = E;
      /* The normal field a part takes along the chord: from its own face at C to the face at E,
       * held square to the chord. */
      auto field = [&](float3 n0) {
        float3 n1 = nE;
        if (math::dot(n0, n1) < 0.0f) {
          n1 = -n1;
        }
        Vector<float3> out;
        for (int i = 0; i < chord_n; i++) {
          const float t = float(i) / float(chord_n - 1);
          const float s = t * t * (3.0f - 2.0f * t);
          const float3 tang = math::normalize(cpts[std::min(i + 1, chord_n - 1)] -
                                              cpts[std::max(i - 1, 0)]);
          float3 n = n0 * (1.0f - s) + n1 * s;
          n = math::normalize(n - tang * math::dot(n, tang));
          out.append(n);
        }
        return out;
      };
      /* Part after the crease: ring[kr .. b] (far_1 last), then the chord from E back to C. Part
       * before it: far_2, ring[b+2 .. kr-1], then the chord from C to E. */
      const int nr = int(ring.size());
      Vector<CurveSheetEdge *> after_edges, before_edges;
      for (int i = kr; i != (b + 1) % nr; i = (i + 1) % nr) {
        after_edges.append(ring[i]);
      }
      for (int i = (b + 1) % nr; i != kr; i = (i + 1) % nr) {
        before_edges.append(ring[i]);
      }
      Vector<Bound> after_b, before_b;
      for (CurveSheetEdge *edge : after_edges) {
        after_b.append({});
        bound_of(edge, after_b.last());
      }
      for (CurveSheetEdge *edge : before_edges) {
        before_b.append({});
        bound_of(edge, before_b.last());
      }
      Bound chord_after, chord_before;
      chord_before.pts = cpts;
      chord_before.nrm = field(nL);
      chord_after.pts = Vector<float3>(cpts.rbegin(), cpts.rend());
      {
        Vector<float3> f = field(nR);
        chord_after.nrm = Vector<float3>(f.rbegin(), f.rend());
      }
      after_b.append(chord_after);
      before_b.append(chord_before);
      float dev_a[2] = {0.0f, 0.0f}, dev_b[2] = {0.0f, 0.0f};
      const char *err_a = nullptr, *err_b = nullptr;
      Nurb *patch_a = fill_part(after_b, dev_a, &err_a);
      Nurb *patch_b = (patch_a != nullptr) ? fill_part(before_b, dev_b, &err_b) : nullptr;
      if (patch_a == nullptr || patch_b == nullptr) {
        if (patch_a != nullptr) {
          BKE_nurb_free(patch_a);
        }
        *r_err = (err_a != nullptr) ? err_a : (err_b != nullptr) ? err_b : one_err;
        if (*r_err == nullptr) {
          *r_err = "Could not make the corner patch";
        }
        return false;
      }
      /* The chord is an edge of the patch before the crease, open until the second patch takes
       * it. Its curve carries both. */
      CurveSheetCurve *chord_curve = curve_new(cu, cpts);
      /* C is the vertex where ring[kr] starts. */
      chord_curve->vert_a_id = ring[kr]->vert_a_id;
      chord_curve->vert_b_id = vE;
      CurveSheetFace *face_b = sew_patch(patch_b, before_edges);
      if (face_b == nullptr) {
        *r_err = "Could not make the corner patch";
        return false;
      }
      int loop_b = 0;
      for (const CurveSheetLoop &l : cu->sheet_loops) {
        if (l.face_id == face_b->face_id) {
          loop_b = l.loop_id;
        }
      }
      CurveSheetEdge *chord_edge = make_span_edge(
          cu, loop_b, face_b->face_id, face_b->nu_index, ring[kr]->vert_a_id, vE, 0);
      {
        Vector<float2> uv(chord_n, float2(0.5f));
        float2 seed(0.5f);
        for (int i = 0; i < chord_n; i++) {
          project_point(patch_b, cpts[i], (i > 0) ? &seed : nullptr, stol, uv[i]);
          seed = uv[i];
        }
        curve_set_slot(chord_curve, 0, chord_edge, uv, false);
        chord_edge->surf_curve_id = sheet_pcurve(cu, ob, patch_b, flat_uv(uv));
      }
      curve_measure(cu, chord_curve);
      /* The crease fades along the chord: G1 at E, none at C. */
      after_edges.append(chord_edge);
      if (sew_patch(patch_a, after_edges) == nullptr) {
        *r_err = "Could not make the corner patch";
        return false;
      }
      chord_edge->continuity = 0;
      if (CurveSheetEdge *p = edge_by_id(cu, chord_edge->partner_edge_id)) {
        p->continuity = 0;
      }
      patch_faces = 2;
      corner_trace_built(trace, "plate-split");
      trace_built = true;
      dev[0] = std::max(dev_a[0], dev_b[0]);
      dev[1] = std::max(dev_a[1], dev_b[1]);
    }
  }
  Vector<CurveSheetVertex *> unused;
  for (CurveSheetVertex &it : cu->sheet_verts) {
    bool used = false;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      used |= edge.vert_a_id == it.vert_id || edge.vert_b_id == it.vert_id;
    }
    const bool near = math::distance(float3(it.co), corner) <= 3.0f * setback;
    if (!used && (it.vert_id == vert || near)) {
      unused.append(&it);
    }
  }
  for (CurveSheetVertex *it : unused) {
    sheet_unlink(cu, &cu->sheet_verts, it);
    MEM_freeN(it);
  }
  if (vert_by_id(cu, vert) != nullptr) {
    sheet_dissolve_vertex(cu, vert);
  }
  sheet_order_loops(cu);
  /* A tally of the corners closed on this sheet, as the patch fill keeps one: how many, how
   * many took two patches, and how far the worst patch misses the faces around it (distance,
   * and normal angle in radians). Remove the properties to start a new tally. */
  {
    IDProperty *group = IDP_EnsureProperties(&cu->id);
    auto get_int = [&](const char *name) {
      const IDProperty *p = IDP_GetPropertyFromGroup(group, name);
      return (p != nullptr && p->type == IDP_INT) ? IDP_int_get(p) : 0;
    };
    auto get_float = [&](const char *name) {
      const IDProperty *p = IDP_GetPropertyFromGroup(group, name);
      return (p != nullptr && p->type == IDP_FLOAT) ? IDP_float_get(p) : 0.0f;
    };
    IDPropertyTemplate val{};
    val.i = get_int("corner_count") + 1;
    const int split_count = get_int("corner_split_count") + int(patch_faces > 1);
    IDP_ReplaceInGroup(group, IDP_New(IDP_INT, &val, "corner_count"));
    val.i = split_count;
    IDP_ReplaceInGroup(group, IDP_New(IDP_INT, &val, "corner_split_count"));
    const float g0 = std::max(get_float("corner_g0"), dev[0]);
    const float g1 = std::max(get_float("corner_g1"), dev[1]);
    val.f = g0;
    IDP_ReplaceInGroup(group, IDP_New(IDP_FLOAT, &val, "corner_g0"));
    val.f = g1;
    IDP_ReplaceInGroup(group, IDP_New(IDP_FLOAT, &val, "corner_g1"));
  }
  if (corner_debug()) {
    fprintf(stderr,
            "CORNER vert=%d D=%g hole=%d patches=%d g0=%g g1=%.3fdeg\n",
            vert,
            setback,
            int(hole.size()),
            patch_faces,
            dev[0],
            dev[1] * (180.0f / 3.14159265f));
  }
  return true;
}

static void tag_section(
    Curve *cu, CurveSheetCurve *curve, const ChainSeg &seg, const float s, const bool chamfer)
{
  if (curve == nullptr) {
    return;
  }
  if (seg.roll) {
    RollSection rs;
    if (seg.roll->section(double(s), rs)) {
      curve_set_roll_section(cu, curve, rs, chamfer);
    }
    else {
      curve_set_free(curve, seg.fit_error, 0);
    }
    return;
  }
  curve_set_section(cu, curve, seg.sw, seg.sec, s);
}

static void setback_finish(Object *ob, Span<int> keep);

static bool sheet_fillet_setback(Object *ob,
                                 Vector<ChainSeg> &segs,
                                 FilletEndArg end[2],
                                 const float radius,
                                 const bool chamfer,
                                 const char **r_err,
                                 FilletBlend *blend)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const int n = int(segs.size());
  if (n < 1 || end == nullptr) {
    *r_err = "Could not make the fillet face";
    return false;
  }
  for (int i = 0; i + 1 < n; i++) {
    if (segs[i].fa != segs[i + 1].fa || segs[i].fb != segs[i + 1].fb) {
      *r_err = "The fillet end runs over the chain in a way that is not supported yet";
      return false;
    }
  }
  float setback[2] = {0.0f, 0.0f};
  for (int e = 0; e < 2; e++) {
    if (!end[e].setback) {
      continue;
    }
    const ChainSeg &seg = segs[(e == 0) ? 0 : n - 1];
    /* The chains at a vertex blend all stop as far short of it as the first one did. */
    const bool at_blend = blend != nullptr && blend->verts.contains(end[e].vert);
    const float *shared = at_blend ? blend->setback.lookup_ptr(end[e].vert) : nullptr;
    const float plain = corner_setback(cu, end[e].vert, end[e].face_id, radius);
    /* A setback asked for (K5) is how far every chain stops short of a vertex blend; it can
     * leave the corner more room than the plain one, not less. */
    if (at_blend && blend->setback_fixed > 0.0f && blend->setback_fixed < plain - 1.0e-6f) {
      *r_err = "The setback is shorter than the corner needs";
      return false;
    }
    setback[e] = (shared != nullptr) ? *shared :
                 (at_blend && blend->setback_fixed > 0.0f) ?
                                       blend->setback_fixed :
                                       plain * (at_blend ? blend->scale : 1.0f);
    if (n > 1 && setback[e] > 0.45f * seg.len) {
      setback[e] = 0.45f * seg.len;
    }
  }
  if (n == 1 && setback[0] + setback[1] > 0.9f * segs[0].len) {
    const float k = (0.9f * segs[0].len) / std::max(setback[0] + setback[1], 1.0e-8f);
    setback[0] *= k;
    setback[1] *= k;
  }
  if (blend != nullptr) {
    for (int e = 0; e < 2; e++) {
      if (end[e].setback && blend->verts.contains(end[e].vert)) {
        float &d = blend->setback.lookup_or_add(end[e].vert, setback[e]);
        d = std::min(d, setback[e]);
      }
    }
  }
  for (int e = 0; e < 2; e++) {
    if (end[e].setback && setback[e] < 0.5f * radius) {
      *r_err = "The radius is too large for the faces next to the chain";
      if (fillet_why_on()) {
        fprintf(stderr,
                "FILLET_WHY setback-short e=%d setback=%.6g radius=%.6g\n",
                e,
                double(setback[e]),
                double(radius));
      }
      return false;
    }
  }

  struct SpanS {
    float a0, a1, b0, b1;
  };
  Vector<SpanS> span(n);
  for (int i = 0; i < n; i++) {
    SpanS &s = span[i];
    s.a0 = segs[i].s0;
    s.a1 = segs[i].s1;
    s.b0 = segs[i].s0;
    s.b1 = segs[i].s1;
    if (i == 0 && end[0].setback) {
      s.a0 = s.b0 = inset_station(segs[0], true, setback[0]);
      if (!station_inside(segs[0], s.a0)) {
        *r_err = "The radius is too large for the faces next to the chain";
        if (fillet_why_on()) {
          fprintf(stderr,
                  "FILLET_WHY setback-station e=0 setback=%.6g s0=%.6g s1=%.6g at=%.6g\n",
                  double(setback[0]),
                  double(segs[0].s0),
                  double(segs[0].s1),
                  double(s.a0));
        }
        return false;
      }
    }
    else if (i == 0) {
      if (end[0].section_s.size() < 2) {
        *r_err = "The fillet end runs over the chain in a way that is not supported yet";
        return false;
      }
      s.a0 = end[0].section_s.first();
      s.b0 = end[0].section_s.last();
    }
    if (i == n - 1 && end[1].setback) {
      s.a1 = s.b1 = inset_station(segs[n - 1], false, setback[1]);
      if (!station_inside(segs[n - 1], s.a1)) {
        *r_err = "The radius is too large for the faces next to the chain";
        if (fillet_why_on()) {
          fprintf(stderr,
                  "FILLET_WHY setback-station e=1 setback=%.6g s0=%.6g s1=%.6g at=%.6g\n",
                  double(setback[1]),
                  double(segs[n - 1].s0),
                  double(segs[n - 1].s1),
                  double(s.a1));
        }
        return false;
      }
    }
    else if (i == n - 1) {
      if (end[1].section_s.size() < 2) {
        *r_err = "The fillet end runs over the chain in a way that is not supported yet";
        return false;
      }
      s.a1 = end[1].section_s.first();
      s.b1 = end[1].section_s.last();
    }
  }

  Vector<int> loop_a(n), loop_b(n);
  for (int i = 0; i < n; i++) {
    loop_a[i] = segs[i].ea->loop_id;
    loop_b[i] = segs[i].eb->loop_id;
    float lo = std::min(std::min(span[i].a0, span[i].a1), std::min(span[i].b0, span[i].b1));
    float hi = std::max(std::max(span[i].a0, span[i].a1), std::max(span[i].b0, span[i].b1));
    const float inner = 0.05f * std::max(hi - lo, 1.0e-6f);
    float outer = std::max(radius, 0.05f * segs[i].len);
    if (segs[i].roll == nullptr && segs[i].sw.turn) {
      outer = std::min(outer / std::max(segs[i].sw.axis_distance(segs[i].sw.origin), 1.0e-6f),
                       0.5f);
    }
    segs[i].lo = lo - inner - outer;
    segs[i].hi = hi + inner + outer;
    if (!(segs[i].hi > segs[i].lo + 1.0e-8f)) {
      *r_err = "Could not make the fillet face";
      return false;
    }
    Nurb *fnu = chain_fillet_nurb(segs[i]);
    if (fnu == nullptr) {
      *r_err = "Could not make the fillet face";
      return false;
    }
    BLI_addtail(&cu->nurb, fnu);
    segs[i].ff = MEM_callocN<CurveSheetFace>("CurveSheetFillet");
    segs[i].ff->face_id = sheet_id(cu);
    sheet_delta_link_edge(cu, segs[i].ea->edge_id, segs[i].ea->partner_edge_id, segs[i].ff->face_id, chamfer ? SROLE_CHAMFER : SROLE_FILLET);
    sheet_delta_link(cu, segs[i].ea->curve_id, segs[i].ff->face_id, SREL_GENERATED, chamfer ? SROLE_CHAMFER : SROLE_FILLET);
    segs[i].ff->nu_index = nurb_index(cu, fnu);
    segs[i].ff->tolerance = sheet_tol_of(cu);
    segs[i].ff->flag = CU_SHEET_FACE_FILLET;
    segs[i].ff->role = CU_SURF_ROLE_FILLET;
    BLI_addtail(&cu->sheet_faces, segs[i].ff);
    if (segs[i].roll) {
      carrier_set_free(cu, face_carrier(cu, segs[i].ff), segs[i].fit_error);
    }
    else {
      carrier_set_fillet(cu, face_carrier(cu, segs[i].ff), segs[i].sw, segs[i].sec);
    }
    segs[i].fl = MEM_callocN<CurveSheetLoop>("CurveSheetFilletLoop");
    segs[i].fl->loop_id = sheet_id(cu);
    segs[i].fl->face_id = segs[i].ff->face_id;
    segs[i].fl->kind = CU_SHEET_LOOP_OUTER;
    BLI_addtail(&cu->sheet_loops, segs[i].fl);
  }

  Vector<int> vA(n + 1, 0), vB(n + 1, 0);
  auto make_end_vert = [&](const int e, const int side, const float s, const int seg_i) {
    if (!end[e].setback) {
      const float3 p = (side == 0) ? float3(end[e].section_co.first()) :
                                     float3(end[e].section_co.last());
      const int cut = cut_corner_edge(cu, (side == 0) ? end[e].on_a : end[e].on_b, p, end[e].vert);
      if (cut == 0) {
        return 0;
      }
      return cut;
    }
    return vert_new(cu, segs[seg_i].at(float(side), s))->vert_id;
  };
  vA[0] = make_end_vert(0, 0, span[0].a0, 0);
  vB[0] = make_end_vert(0, 1, span[0].b0, 0);
  vA[n] = make_end_vert(1, 0, span[n - 1].a1, n - 1);
  vB[n] = make_end_vert(1, 1, span[n - 1].b1, n - 1);
  if (vA[0] == 0 || vB[0] == 0 || vA[n] == 0 || vB[n] == 0) {
    *r_err = "Could not cut the faces next to the chain";
    if (fillet_why_on()) {
      fprintf(stderr,
              "FILLET_WHY setback-cut v=%d,%d,%d,%d setback=%d,%d\n",
              vA[0],
              vB[0],
              vA[n],
              vB[n],
              int(end[0].setback),
              int(end[1].setback));
    }
    return false;
  }
  for (int k = 1; k < n; k++) {
    vA[k] = vert_new(cu, segs[k - 1].at(0.0f, segs[k - 1].s1))->vert_id;
    vB[k] = vert_new(cu, segs[k - 1].at(1.0f, segs[k - 1].s1))->vert_id;
  }

  const char g = chamfer ? 0 : 1;
  auto samples_between = [&](const ChainSeg &seg, const float a, const float b) {
    if (seg.roll) {
      return std::max(9, roll_samples(*seg.roll, a, b));
    }
    if (seg.sw.turn) {
      return std::max(9, 1 + int(ceilf(fabsf(b - a) / DEG2RADF(4.0f))));
    }
    return 9;
  };
  for (int i = 0; i < n; i++) {
    const ChainSeg &seg = segs[i];
    for (int side = 0; side < 2; side++) {
      const float a = (side == 0) ? span[i].a0 : span[i].b1;
      const float b = (side == 0) ? span[i].a1 : span[i].b0;
      const int count = samples_between(seg, a, b);
      Vector<float3> co;
      Vector<float2> on_f;
      for (int k = 0; k < count; k++) {
        const float t = float(k) / float(count - 1);
        const float s = a + (b - a) * t;
        co.append(seg.at(float(side), s));
        on_f.append(float2(seg.u_of(s), float(side)));
      }
      const int from = (side == 0) ? vA[i] : vB[i + 1];
      const int to = (side == 0) ? vA[i + 1] : vB[i];
      CurveSheetFace *support = (side == 0) ? seg.fa : seg.fb;
      const int support_loop = (side == 0) ? loop_a[i] : loop_b[i];
      CurveSheetCurve *curve = pair_span(
          cu, ob, support, support_loop, seg.ff, seg.fl->loop_id, from, to, co, &on_f, g);
      if (curve == nullptr) {
        *r_err = "Could not make the fillet face";
        return false;
      }
      if (seg.roll) {
        curve_set_free(curve, seg.fit_error, 0);
      }
      else {
        curve_set_spring(cu, curve, seg.sw, seg.sec, float(side));
      }
    }
  }
  for (int k = 1; k < n; k++) {
    const ChainSeg &prev = segs[k - 1];
    const ChainSeg &next = segs[k];
    const int count = chamfer ? 2 : 9;
    Vector<float3> co;
    Vector<float2> on_prev;
    for (int j = 0; j < count; j++) {
      const float v = float(j) / float(count - 1);
      co.append(prev.at(v, prev.s1));
      on_prev.append(float2(prev.u_of(prev.s1), v));
    }
    CurveSheetCurve *curve = pair_span(cu,
                                       ob,
                                       next.ff,
                                       next.fl->loop_id,
                                       prev.ff,
                                       prev.fl->loop_id,
                                       vA[k],
                                       vB[k],
                                       co,
                                       &on_prev,
                                       1);
    if (curve == nullptr) {
      *r_err = "Could not make the fillet face";
      return false;
    }
    tag_section(cu, curve, prev, prev.s1, chamfer);
  }

  auto end_section = [&](const int e) {
    const int seg_i = (e == 0) ? 0 : n - 1;
    const ChainSeg &seg = segs[seg_i];
    const int count = chamfer ? 2 : 9;
    if (end[e].setback) {
      const float s = (e == 0) ? span[seg_i].a0 : span[seg_i].a1;
      Vector<float3> co;
      Vector<float2> uv;
      if (e == 0) {
        for (int j = 0; j < count; j++) {
          const float v = float(j) / float(count - 1);
          co.append(seg.at(v, s));
          uv.append(float2(seg.u_of(s), v));
        }
        CurveSheetCurve *curve = laminar_span(
            cu, ob, seg.ff, seg.fl->loop_id, vA[0], vB[0], co, &uv, g);
        tag_section(cu, curve, seg, s, chamfer);
        return curve != nullptr;
      }
      for (int j = 0; j < count; j++) {
        const float v = 1.0f - float(j) / float(count - 1);
        co.append(seg.at(v, s));
        uv.append(float2(seg.u_of(s), v));
      }
      CurveSheetCurve *curve = laminar_span(
          cu, ob, seg.ff, seg.fl->loop_id, vB[n], vA[n], co, &uv, g);
      tag_section(cu, curve, seg, s, chamfer);
      return curve != nullptr;
    }
    const int end_a = (e == 0) ? vA[0] : vA[n];
    const int end_b = (e == 0) ? vB[0] : vB[n];
    /* Both rails landed on the end vertex. There is no section edge to sew. `FILLET_RAIL_MERGE=0`
     * takes this back to making the section edge anyway, to measure what it is worth. It is a
     * diagnostic, not a setting. */
    static const bool rail_merge = []() {
      const char *env = getenv("FILLET_RAIL_MERGE");
      return env == nullptr || env[0] != '0';
    }();
    if (rail_merge && end_a != 0 && end_a == end_b) {
      return true;
    }
    Vector<float3> co = end[e].section_co;
    Vector<float2> on_f;
    for (int c = 0; c < end[e].section_v.size(); c++) {
      const float s = (c < end[e].section_s.size()) ? end[e].section_s[c] : span[seg_i].a0;
      const float v = end[e].section_v[c];
      on_f.append(float2(seg.u_of(s), v));
    }
    CurveSheetFace *cap = face_by_id(cu, end[e].face_id);
    CurveSheetCurve *curve = nullptr;
    if (e == 0) {
      std::reverse(co.begin(), co.end());
      std::reverse(on_f.begin(), on_f.end());
      curve = pair_span(
          cu, ob, cap, end[e].loop_id, seg.ff, seg.fl->loop_id, vB[0], vA[0], co, &on_f, 0);
    }
    else {
      curve = pair_span(
          cu, ob, cap, end[e].loop_id, seg.ff, seg.fl->loop_id, vA[n], vB[n], co, &on_f, 0);
    }
    if (curve != nullptr && !end[e].section_s.is_empty()) {
      tag_section(cu, curve, seg, end[e].section_s[end[e].section_s.size() / 2], chamfer);
    }
    return curve != nullptr;
  };
  if (!end_section(0) || !end_section(1)) {
    *r_err = "Could not make the fillet face";
    return false;
  }

  auto connector = [&](CurveSheetFace *face, const int loop_id, const int from, const int to) {
    const CurveSheetVertex *va = vert_by_id(cu, from);
    const CurveSheetVertex *vb = vert_by_id(cu, to);
    if (face == nullptr || va == nullptr || vb == nullptr) {
      return false;
    }
    Vector<float3> co;
    Vector<float2> uv;
    sample_on_face(cu, nurb_at(cu, face->nu_index), float3(va->co), float3(vb->co), 5, co, uv);
    return laminar_span(cu, ob, face, loop_id, from, to, co, &uv, 0) != nullptr;
  };
  if (end[0].setback) {
    if (!connector(segs[0].fa, loop_a[0], end[0].vert, vA[0]) ||
        !connector(segs[0].fb, loop_b[0], vB[0], end[0].vert))
    {
      *r_err = "Could not make the fillet face";
      return false;
    }
  }
  if (end[1].setback) {
    if (!connector(segs[n - 1].fa, loop_a[n - 1], vA[n], end[1].vert) ||
        !connector(segs[n - 1].fb, loop_b[n - 1], end[1].vert, vB[n]))
    {
      *r_err = "Could not make the fillet face";
      return false;
    }
  }

  Vector<CurveSheetEdge *> gone;
  for (const ChainSeg &seg : segs) {
    if (!gone.contains(seg.ea)) {
      gone.append(seg.ea);
    }
    if (!gone.contains(seg.eb)) {
      gone.append(seg.eb);
    }
  }
  for (CurveSheetEdge *edge : gone) {
    kill_edge(cu, edge);
  }

  Vector<int> keep;
  for (const ChainSeg &seg : segs) {
    if (seg.ff != nullptr) {
      keep.append(seg.ff->face_id);
    }
  }
  if (corner_debug()) {
    fprintf(stderr, "SETBACK n=%d D0=%g D1=%g\n", n, setback[0], setback[1]);
  }
  for (int e = 0; e < 2; e++) {
    if (!end[e].setback) {
      continue;
    }
    /* A vertex blend is closed once all its fillets are made. */
    if (blend != nullptr && blend->verts.contains(end[e].vert)) {
      continue;
    }
    if (!corner_close(ob, cu, end[e].vert, setback[e], keep, r_err)) {
      return false;
    }
  }
  if (blend != nullptr) {
    for (const int id : keep) {
      if (!blend->faces.contains(id)) {
        blend->faces.append(id);
      }
    }
  }
  setback_finish(ob, keep);
  return true;
}

/**
 * Every chain at the vertex blend `vert` stopped short of it, so only the connectors the
 * setback fillets left reach it: no other edge, and none of the fillets.
 */
static bool blend_is_simple(Curve *cu, const int vert, const Span<int> keep)
{
  int touch = 0;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.vert_a_id != vert && edge.vert_b_id != vert) {
      continue;
    }
    if (edge.partner_edge_id != 0 || keep.contains(edge.face_id)) {
      return false;
    }
    touch++;
  }
  return touch >= 6;
}

/**
 * Each face around the vertex blend reaches `vert` by two connectors, from the rail of one
 * fillet and on to the rail of the next. Put one boundary between the rails instead, or join
 * the rails where they meet: equal fillets on square faces end on the same point of each
 * face, and the hole is then bounded by their end sections alone.
 */
static bool blend_cut(Object *ob, Curve *cu, const int vert, const Span<int> keep)
{
  /* Two rails that end closer than the sheet tolerance are one point: the audit counts two
   * vertices that close as one duplicated, so a boundary between them is a crack it reports,
   * not a side of the hole. The rails of three fillets on bores cut through a plate end
   * 0.003 to 0.006 apart at r=0.02; joined at the sample tolerance only, they left a hole of
   * six sides, three of them shorter than the sheet tolerance, and a committed solid with
   * three duplicate vertices. `FILLET_BLEND_MERGE=0` joins at the sample tolerance again, to
   * measure what this is worth. It is a diagnostic, not a setting. */
  static const bool merge_at_sheet_tol = []() {
    const char *env = getenv("FILLET_BLEND_MERGE");
    return env == nullptr || env[0] != '0';
  }();
  const float merge_tol = merge_at_sheet_tol ? sheet_tol_of(cu) :
                                               std::max(sheet_sample_tol(cu), 1.0e-5f);
  sheet_order_loops(cu);
  keep_sense_set(cu, keep, sheet_orient_global(cu));
  struct Join {
    CurveSheetFace *face = nullptr;
    int loop_id = 0;
    CurveSheetEdge *in = nullptr;
    CurveSheetEdge *out = nullptr;
  };
  Vector<Join> joins;
  for (CurveSheetLoop &loop : cu->sheet_loops) {
    if (keep.contains(loop.face_id)) {
      continue;
    }
    bool touches = false;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      touches |= edge.loop_id == loop.loop_id &&
                 (edge.vert_a_id == vert || edge.vert_b_id == vert);
    }
    if (!touches) {
      continue;
    }
    Vector<CurveSheetEdge *> cycle;
    if (!loop_cycle(cu, loop.loop_id, cycle)) {
      return false;
    }
    const int n = int(cycle.size());
    int found = 0;
    for (int i = 0; i < n; i++) {
      CurveSheetEdge *in = cycle[i];
      CurveSheetEdge *out = cycle[(i + 1) % n];
      if (in->vert_b_id == vert && out->vert_a_id == vert) {
        joins.append({face_by_id(cu, loop.face_id), loop.loop_id, in, out});
        found++;
      }
    }
    if (found != 1) {
      return false;
    }
  }
  if (joins.size() < 3) {
    return false;
  }
  for (const Join &j : joins) {
    const int p = j.in->vert_a_id;
    const int q = j.out->vert_b_id;
    kill_edge(cu, j.in);
    kill_edge(cu, j.out);
    const CurveSheetVertex *vp = vert_by_id(cu, p);
    const CurveSheetVertex *vq = vert_by_id(cu, q);
    if (vp == nullptr || vq == nullptr || j.face == nullptr || p == q) {
      return false;
    }
    const float3 a(vp->co);
    const float3 b(vq->co);
    if (corner_debug()) {
      fprintf(stderr, "BLEND face=%d gap=%g\n", j.face->face_id, math::distance(a, b));
    }
    if (math::distance(a, b) <= merge_tol) {
      vert_merge(cu, q, p);
      continue;
    }
    Vector<float3> co;
    Vector<float2> uv;
    sample_on_face(cu, nurb_at(cu, j.face->nu_index), a, b, 8, co, uv);
    if (laminar_span(cu, ob, j.face, j.loop_id, p, q, co, &uv, 1) == nullptr) {
      return false;
    }
  }
  return true;
}

static bool sheet_fillet_blend_close(Object *ob, FilletBlend &blend, const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  /* Faces of the group that a later fillet cut away are gone. */
  Vector<int> keep;
  for (const int id : blend.faces) {
    if (face_by_id(cu, id) != nullptr) {
      keep.append(id);
    }
  }
  for (const int vert : blend.verts) {
    const float *setback = blend.setback.lookup_ptr(vert);
    const CurveSheetVertex *v = vert_by_id(cu, vert);
    if (setback == nullptr || v == nullptr) {
      *r_err = "Could not close the corner where the fillets meet";
      return false;
    }
    const float3 corner(v->co);
    const bool simple = blend_is_simple(cu, vert, keep);
    if (corner_debug()) {
      fprintf(stderr,
              "BLEND vert=%d D=%g faces=%d simple=%d\n",
              vert,
              *setback,
              int(keep.size()),
              int(simple));
    }
    if (!simple) {
      /* Another edge runs into the corner: cut the faces back around it as at any corner. */
      corner_trace_step(corner_trace_begin(vert, corner),
                        "close",
                        blend.chamfer ? "chamfers are not closed round an edge" :
                                        "cut back round the edge that runs in");
      if (blend.chamfer || !corner_close(ob, cu, vert, *setback, keep, r_err)) {
        if (blend.chamfer) {
          *r_err = "Could not close the corner where the chamfers meet";
        }
        return false;
      }
      continue;
    }
    if (!blend_cut(ob, cu, vert, keep)) {
      *r_err = "Could not close the corner where the fillets meet";
      return false;
    }
    if (!corner_fill(ob, cu, vert, corner, *setback, keep, blend.chamfer, r_err)) {
      return false;
    }
  }
  setback_finish(ob, keep);
  return true;
}

/** Drop what the setback left unused, and rebuild the sheet. */
static void setback_finish(Object *ob, const Span<int> keep)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  /* Chain-edge pointers are dead. Drop vertices the deleted edges were the last to use. */
  for (CurveSheetVertex &it : listbase_typed<CurveSheetVertex>(cu->sheet_verts).items_mutable()) {
    bool used = false;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      used |= edge.vert_a_id == it.vert_id || edge.vert_b_id == it.vert_id;
    }
    for (const CurveSheetCurve &curve : cu->sheet_curves) {
      used |= curve.vert_a_id == it.vert_id || curve.vert_b_id == it.vert_id;
    }
    if (!used) {
      sheet_unlink(cu, &cu->sheet_verts, &it);
      MEM_freeN(&it);
    }
  }
  /* One preview step across the fillet section is wide enough that its triangle normal
   * sits past the crease test. Sample the new fillet more finely; the patch stays. */
  for (const int id : keep) {
    CurveSheetFace *f = face_by_id(cu, id);
    if (f == nullptr || (f->flag & CU_SHEET_FACE_FILLET) == 0) {
      continue;
    }
    if (Nurb *nu = nurb_at(cu, f->nu_index)) {
      nu->resolu = std::max<short>(nu->resolu, 16);
      nu->resolv = std::max<short>(nu->resolv, 16);
    }
  }
  sheet_order_loops(cu);
  sheet_rebuild(ob);
}
