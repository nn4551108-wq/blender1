/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Helpers the offset shares with the other kernel operators: the outward side of a face, the tangent chain, moving control points with their corners, and rewriting an edge.
 * Part of sheet_offset.inc; included there in the order the code runs.
 */

static float3 k_outward(Curve *cu, const CurveSheetFace *face, float3 normal)
{
  if (face->sense < 0) {
    normal = -normal;
  }
  else if (face->sense == 0) {
    float inside[3];
    face_inside_point(cu, face->face_id, inside);
    const Vector<int> carriers = sheet_carrier_nurbs(cu);
    const float h = std::max(2.0f * sheet_tol_of(cu), 1.0e-4f);
    if (body_contains(cu, carriers, float3(inside) + normal * h)) {
      normal = -normal;
    }
  }
  return math::normalize(normal);
}

static float k_axial_outward(Curve *cu, const CurveSheetFace *face, const KPlane &law)
{
  const Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
  if (!is_face_nurb(nu)) {
    return 1.0f;
  }
  float co[3];
  face_inside_point(cu, face->face_id, co);
  float2 uv;
  project_point(nu, co, nullptr, sheet_sample_tol(cu), uv);
  /* The normal of the patch there, by differences: a closed wall has no exact evaluator. */
  const bool cyc_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyc_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
  const float h = 1.0e-3f;
  auto at = [&](float u, float v) {
    u = cyc_u ? u - floorf(u) : std::clamp(u, 0.0f, 1.0f);
    v = cyc_v ? v - floorf(v) : std::clamp(v, 0.0f, 1.0f);
    float p[3];
    sheet_face_point(nu, u, v, p);
    return float3(p);
  };
  const float3 du = at(uv.x + h, uv.y) - at(uv.x - h, uv.y);
  const float3 dv = at(uv.x, uv.y + h) - at(uv.x, uv.y - h);
  const float3 n = math::cross(du, dv);
  const float3 p = at(uv.x, uv.y);
  const float3 away = k_law_axial_normal(law, p);
  if (math::length_squared(n) < 1.0e-20f || math::length_squared(away) < 1.0e-12f) {
    return 1.0f;
  }
  return (math::dot(k_outward(cu, face, n), away) < 0.0f) ? -1.0f : 1.0f;
}

static bool k_faces_tangent(Curve *cu, const CurveSheetEdge *edge, const float tol)
{
  const CurveSheetEdge *partner = edge_by_id(cu, edge->partner_edge_id);
  if (partner == nullptr) {
    return false;
  }
  const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
  if (curve == nullptr || curve->co_num < 2) {
    return false;
  }
  const float3 mid = curve_co(curve, curve->co_num / 2);
  const CurveSheetFace *fa = face_by_id(cu, edge->face_id);
  const CurveSheetFace *fb = face_by_id(cu, partner->face_id);
  const CurveSheetCarrier *ca = (fa != nullptr) ? face_carrier(cu, fa) : nullptr;
  const CurveSheetCarrier *cb = (fb != nullptr) ? face_carrier(cu, fb) : nullptr;
  if (ca == nullptr || cb == nullptr) {
    return false;
  }
  if (carrier_distance(ca, mid) > tol || carrier_distance(cb, mid) > tol) {
    return false;
  }
  float3 na, nb;
  if (ca->kind == CU_SHEET_CARRIER_PLANE) {
    na = d3f(ca->normal);
  }
  else if (ca->kind == CU_SHEET_CARRIER_CYLINDER) {
    const float3 axis = math::normalize(d3f(ca->axis));
    const float3 rel = mid - d3f(ca->origin);
    na = rel - axis * math::dot(rel, axis);
  }
  else {
    return false;
  }
  if (cb->kind == CU_SHEET_CARRIER_PLANE) {
    nb = d3f(cb->normal);
  }
  else if (cb->kind == CU_SHEET_CARRIER_CYLINDER) {
    const float3 axis = math::normalize(d3f(cb->axis));
    const float3 rel = mid - d3f(cb->origin);
    nb = rel - axis * math::dot(rel, axis);
  }
  else {
    return false;
  }
  if (math::length_squared(na) < 1.0e-12f || math::length_squared(nb) < 1.0e-12f) {
    return false;
  }
  return fabsf(math::dot(math::normalize(na), math::normalize(nb))) > 0.999f;
}

void k_gather_offset_faces(Curve *cu, const Span<int> seeds, const bool with_tangent, const float tol, Vector<int> &r_faces)
{
  r_faces.clear();
  Vector<int> wave;
  for (const int id : seeds) {
    if (face_by_id(cu, id) != nullptr && !r_faces.contains(id)) {
      r_faces.append(id);
      wave.append(id);
    }
  }
  if (!with_tangent) {
    return;
  }
  while (!wave.is_empty()) {
    const int id = wave.pop_last();
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id != id || edge.partner_edge_id == 0 || !k_faces_tangent(cu, &edge, tol)) {
        continue;
      }
      const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
      if (partner == nullptr || r_faces.contains(partner->face_id)) {
        continue;
      }
      r_faces.append(partner->face_id);
      wave.append(partner->face_id);
    }
  }
}

static bool k_neighbors_run_along(Curve *cu, const CurveSheetFace *face, const float3 &dir, const float tol)
{
  bool any = false;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face->face_id) {
      continue;
    }
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    const CurveSheetFace *other = (partner != nullptr) ? face_by_id(cu, partner->face_id) : nullptr;
    if (other == nullptr) {
      return false;
    }
    any = true;
    if (!face_runs_along(cu, other, dir, tol)) {
      return false;
    }
  }
  return any;
}

static void k_shift_nurbs(Curve *cu, const Span<KMoved> moves)
{
  if (moves.is_empty()) {
    return;
  }
  for (Nurb &nu : cu->nurb) {
    if (!is_face_nurb(&nu) || nu.bp == nullptr) {
      continue;
    }
    const int count = nu.pntsu * nu.pntsv;
    for (int i = 0; i < count; i++) {
      float3 p(nu.bp[i].vec);
      const KMoved *best = nullptr;
      float best_d = 1.0e-6f;
      for (const KMoved &mv : moves) {
        const float d = math::distance_squared(p, mv.from);
        if (d < best_d) {
          best_d = d;
          best = &mv;
        }
      }
      if (best != nullptr) {
        copy_v3_v3(nu.bp[i].vec, p + (best->to - best->from));
        BKE_nurbs_cached_UV_mesh_clear(&nu, true);
      }
    }
  }
}

/** Put each sample's UV back on the face it belongs to, after the samples moved in space. */
static void k_reproject_curve(Curve *cu, CurveSheetCurve *curve)
{
  if (curve == nullptr || curve->co == nullptr || curve->co_num < 2) {
    return;
  }
  const float stol = std::max(sheet_sample_tol(cu), 1.0e-3f);
  for (int slot = 0; slot < 2; slot++) {
    CurveSheetEdge *edge = edge_by_id(cu, slot == 0 ? curve->coedge_a : curve->coedge_b);
    Nurb *nu = (edge != nullptr) ? nurb_at(cu, edge->nu_index) : nullptr;
    if (edge == nullptr || nu == nullptr || !is_face_nurb(nu)) {
      continue;
    }
    Vector<float2> uv(curve->co_num);
    const float *old = curve_slot_uv(curve, slot);
    bool have = old != nullptr;
    float2 seed(0.5f);
    for (int i = 0; i < curve->co_num; i++) {
      const float2 s = have ? float2(&old[i * 2]) : seed;
      project_point(nu, &curve->co[size_t(i) * 3], have ? &s : nullptr, stol, uv[i]);
      seed = uv[i];
      have = true;
    }
    curve_set_slot(curve, slot, edge, uv, edge->reversed != 0);
  }
  curve_measure(cu, curve);
}

static void k_write_intersection(CurveSheetCurve *curve,
                                 const CurveSheetCarrier *a,
                                 const CurveSheetCarrier *b,
                                 const float3 &p0,
                                 const float3 &p1)
{
  const int n = std::max(curve->co_num, 2);
  Vector<float3> co;
  co.reserve(n);
  for (int i = 0; i < n; i++) {
    const float t = (n == 1) ? 0.0f : float(i) / float(n - 1);
    co.append(math::interpolate(p0, p1, t));
  }
  curve_set_co(curve, co);
  curve->curve_kind = CU_SHEET_CURVE_KIND_INTERSECTION;
  curve->support_a = (a != nullptr) ? a->carrier_id : 0;
  curve->support_b = (b != nullptr) ? b->carrier_id : 0;
  const float3 mid = math::interpolate(p0, p1, 0.5f);
  copy_v3db_v3fl(curve->seed, mid);
  copy_v3db_v3fl(curve->curve_origin, p0);
  float3 dir = p1 - p0;
  const float len = math::length(dir);
  if (len > 1.0e-12f) {
    dir /= len;
  }
  copy_v3db_v3fl(curve->curve_dir, dir);
  curve->curve_t0 = 0.0;
  curve->curve_t1 = double(len);
}
