/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 * Preserve a Boolean tool's native boundary topology when copying its surfaces.
 */

static bool body_has_tangent_trim_junctions(Curve *cu)
{
  for (const CurveSheetEdge &a : cu->sheet_edges) {
    const CurveSheetCarrier *carrier = nurb_carrier(cu, a.nu_index);
    const CurveSheetCurve *ca = curve_by_id(cu, a.curve_id);
    if (carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_PLANE || ca == nullptr ||
        ca->curve_kind != CU_SHEET_CURVE_KIND_LINE)
    {
      continue;
    }
    for (const CurveSheetEdge &b : cu->sheet_edges) {
      const CurveSheetCurve *cb = curve_by_id(cu, b.curve_id);
      if (b.loop_id != a.loop_id || a.vert_b_id != b.vert_a_id || cb == nullptr ||
          cb->curve_kind != CU_SHEET_CURVE_KIND_CIRCLE)
      {
        continue;
      }
      Vector<float3> pa, pb;
      if (coedge_points(cu, &a, pa) && coedge_points(cu, &b, pb) && pa.size() >= 2 &&
          pb.size() >= 2 &&
          math::dot(math::normalize(pa.last() - pa[pa.size() - 2]),
                    math::normalize(pb[1] - pb[0])) > 0.98f)
      {
        return true;
      }
    }
  }
  return false;
}

/**
 * Copy the faces, loops, edges, vertices and curves of `from` into `cu`, moved by `xform`; the
 * surfaces `source_of` of `from` are the surfaces `new_indices` of `cu`. `r_ids` gets the id of
 * each copy by the id of what it copies.
 */
static bool copy_body_topology(Curve *cu,
                               Curve *from,
                               const Span<int> source_of,
                               const Span<int> new_indices,
                               const float xform[4][4],
                               Map<int, int> *r_ids = nullptr)
{
  /* An affine map preserves the surface UVs and all trim loops. Circles that become
   * ellipses retain the exact rational curve instead of rebuilding their boundary. */
  if (source_of.size() != new_indices.size() || BLI_listbase_is_empty(&from->sheet_faces)) {
    return false;
  }
  float inverse[4][4];
  if (!invert_m4_m4(inverse, xform)) {
    return false;
  }
  const float scale = std::max({len_v3(xform[0]), len_v3(xform[1]), len_v3(xform[2])});
  const bool similar = is_uniform_scaled_m4(xform) &&
                       fabsf(dot_v3v3(xform[0], xform[1])) <= 1.0e-6f * scale * scale &&
                       fabsf(dot_v3v3(xform[0], xform[2])) <= 1.0e-6f * scale * scale &&
                       fabsf(dot_v3v3(xform[1], xform[2])) <= 1.0e-6f * scale * scale;
  Map<int, Nurb *> rational;
  BLI_SCOPED_DEFER([&]() {
    for (Nurb *nu : rational.values()) {
      BKE_nurb_free(nu);
    }
  });
  Map<int, int> nus, carriers;
  for (int i = 0; i < source_of.size(); i++) {
    nus.add(source_of[i], new_indices[i]);
    const CurveSheetCarrier *src = nurb_carrier(from, source_of[i]);
    const CurveSheetCarrier *dst = nurb_carrier(cu, new_indices[i]);
    if (src != nullptr && dst != nullptr) {
      carriers.add(src->carrier_id, dst->carrier_id);
    }
  }
  for (const CurveSheetFace &face : from->sheet_faces) {
    if (!nus.contains(face.nu_index)) {
      return false;
    }
  }
  Map<int, int> loop_faces;
  for (const CurveSheetLoop &loop : from->sheet_loops) {
    if (face_by_id(from, loop.face_id) == nullptr) {
      return false;
    }
    loop_faces.add(loop.loop_id, loop.face_id);
  }
  for (const CurveSheetEdge &edge : from->sheet_edges) {
    const CurveSheetCurve *curve = curve_by_id(from, edge.curve_id);
    if (!nus.contains(edge.nu_index) || face_by_id(from, edge.face_id) == nullptr ||
        loop_faces.lookup_default(edge.loop_id, 0) != edge.face_id ||
        vert_by_id(from, edge.vert_a_id) == nullptr ||
        vert_by_id(from, edge.vert_b_id) == nullptr || curve == nullptr || curve->co == nullptr ||
        curve->co_num < 2 || curve_slot_of(curve, edge.edge_id) < 0 ||
        curve_slot_uv(curve, curve_slot_of(curve, edge.edge_id)) == nullptr)
    {
      return false;
    }
    if (!similar && curve->curve_kind == CU_SHEET_CURVE_KIND_CIRCLE &&
        !rational.contains(curve->curve_id))
    {
      int kind;
      bool sampled;
      Nurb *exact = sheet_query::edge_curve(*from, edge.edge_id, kind, sampled);
      if (exact == nullptr || sampled) {
        if (exact != nullptr) {
          BKE_nurb_free(exact);
        }
        return false;
      }
      if (edge.reversed) {
        BKE_nurb_direction_switch(exact);
      }
      rational.add(curve->curve_id, exact);
    }
  }
  Map<int, int> ids;
  ids.add(0, 0);
  for (const CurveSheetFace &face : from->sheet_faces) {
    ids.add(face.face_id, sheet_id(cu));
  }
  for (const CurveSheetLoop &loop : from->sheet_loops) {
    ids.add(loop.loop_id, sheet_id(cu));
  }
  for (const CurveSheetEdge &edge : from->sheet_edges) {
    ids.add(edge.edge_id, sheet_id(cu));
  }
  for (const CurveSheetCurve &curve : from->sheet_curves) {
    ids.add(curve.curve_id, sheet_id(cu));
  }
  for (const CurveSheetVertex &vertex : from->sheet_verts) {
    float3 p;
    mul_v3_m4v3(p, xform, vertex.co);
    CurveSheetVertex *copy = vert_new(cu, p);
    copy->tol = vertex.tol * double(scale);
    ids.add(vertex.vert_id, copy->vert_id);
  }
  for (const CurveSheetFace &face : from->sheet_faces) {
    CurveSheetFace *copy = MEM_new<CurveSheetFace>(__func__, face);
    copy->face_id = ids.lookup(face.face_id);
    copy->nu_index = nus.lookup(face.nu_index);
    copy->carrier_id = carriers.lookup_default(face.carrier_id, 0);
    if (is_negative_m4(xform)) {
      /* Match face evaluation in the source frame: an affine reflection reverses
       * the surface tangents, while the material-side normal keeps its sense. */
      copy->sense = -copy->sense;
    }
    copy->tolerance *= scale;
    BLI_addtail(&cu->sheet_faces, copy);
    sheet_delta_root(cu, copy->face_id);
  }
  for (const CurveSheetLoop &loop : from->sheet_loops) {
    CurveSheetLoop *copy = MEM_new<CurveSheetLoop>(__func__, loop);
    copy->loop_id = ids.lookup(loop.loop_id);
    copy->face_id = ids.lookup(loop.face_id);
    BLI_addtail(&cu->sheet_loops, copy);
  }
  for (const CurveSheetEdge &edge : from->sheet_edges) {
    CurveSheetEdge *copy = MEM_new<CurveSheetEdge>(__func__, edge);
    copy->edge_id = ids.lookup(edge.edge_id);
    copy->face_id = ids.lookup(edge.face_id);
    copy->loop_id = ids.lookup(edge.loop_id);
    copy->nu_index = nus.lookup(edge.nu_index);
    copy->partner_edge_id = ids.lookup_default(edge.partner_edge_id, 0);
    copy->curve_id = ids.lookup(edge.curve_id);
    copy->vert_a_id = ids.lookup(edge.vert_a_id);
    copy->vert_b_id = ids.lookup(edge.vert_b_id);
    copy->shared_edge_id = copy->surf_curve_id = 0;
    copy->tolerance *= scale;
    mul_m4_v3(xform, copy->a);
    mul_m4_v3(xform, copy->b);
    BLI_addtail(&cu->sheet_edges, copy);
  }
  for (const CurveSheetCurve &curve : from->sheet_curves) {
    CurveSheetCurve *copy = MEM_new<CurveSheetCurve>(__func__, curve);
    copy->geometry = {nullptr, nullptr};
    BKE_nurbList_duplicate(&copy->geometry, &curve.geometry);
    for (Nurb &nu : copy->geometry) {
      for (int i = 0; i < nu.pntsu; i++) {
        mul_m4_v3(xform, nu.bp[i].vec);
      }
    }
    copy->curve_id = ids.lookup(curve.curve_id);
    copy->vert_a_id = ids.lookup_default(curve.vert_a_id, 0);
    copy->vert_b_id = ids.lookup_default(curve.vert_b_id, 0);
    copy->coedge_a = ids.lookup_default(curve.coedge_a, 0);
    copy->coedge_b = ids.lookup_default(curve.coedge_b, 0);
    copy->co = static_cast<float *>(MEM_dupallocN(curve.co));
    copy->uv_a = curve.uv_a ? static_cast<float *>(MEM_dupallocN(curve.uv_a)) : nullptr;
    copy->uv_b = curve.uv_b ? static_cast<float *>(MEM_dupallocN(curve.uv_b)) : nullptr;
    for (int i = 0; i < copy->co_num; i++) {
      mul_m4_v3(xform, &copy->co[3 * i]);
    }
    if (rational.contains(curve.curve_id)) {
      BKE_nurbList_free(&copy->geometry);
      Nurb *exact = BKE_nurb_duplicate(rational.lookup(curve.curve_id));
      for (int i = 0; i < exact->pntsu; i++) {
        mul_m4_v3(xform, exact->bp[i].vec);
      }
      BLI_addtail(&copy->geometry, exact);
      copy->curve_kind = CU_SHEET_CURVE_KIND_NURBS;
    }
    float3 origin = d3f(curve.curve_origin), direction = d3f(curve.curve_dir);
    float3 seed = d3f(curve.seed);
    mul_m4_v3(xform, origin);
    mul_mat3_m4_v3(xform, direction);
    if (curve.curve_kind == CU_SHEET_CURVE_KIND_CIRCLE && is_negative_m4(xform)) {
      direction = -direction;
    }
    mul_m4_v3(xform, seed);
    direction = math::normalize(direction);
    for (int axis = 0; axis < 3; axis++) {
      copy->curve_origin[axis] = double(origin[axis]);
      copy->curve_dir[axis] = double(direction[axis]);
      copy->seed[axis] = double(seed[axis]);
    }
    copy->curve_radius *= double(scale);
    copy->curve_tol *= double(scale);
    copy->tolerance *= scale;
    copy->support_a = carriers.lookup_default(curve.support_a, 0);
    copy->support_b = carriers.lookup_default(curve.support_b, 0);
    if (copy->curve_kind == CU_SHEET_CURVE_KIND_INTERSECTION && !similar) {
      curve_kind_clear(copy);
    }
    curve_kind_range(copy);
    BLI_addtail(&cu->sheet_curves, copy);
  }
  if (r_ids != nullptr) {
    *r_ids = std::move(ids);
  }
  return true;
}
