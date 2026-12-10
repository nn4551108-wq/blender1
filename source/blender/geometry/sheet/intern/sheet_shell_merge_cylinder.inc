/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 * Unify adjacent retained patches of one cylindrical wall after a Boolean.
 */

/** Prepare all geometry and boundary walks before removing the common coedges. */
static bool merge_cylinder_pair(Curve *cu, CurveSheetFace *keep, CurveSheetFace *gone)
{
  const float tol = sheet_tol_of(cu);
  if ((keep->flag | gone->flag) & CU_SHEET_FACE_FILLET ||
      !same_cylinder(cu, keep->nu_index, gone->nu_index, tol))
  {
    return false;
  }
  const int sign = cylinder_outward_sign(cu, keep->nu_index);
  if (sign == 0 || sign != cylinder_outward_sign(cu, gone->nu_index)) {
    return false;
  }
  auto full_wall = [](const Nurb *nu) {
    return is_face_nurb(nu) && (nu->flagu & CU_NURB_CYCLIC) != 0 &&
           (nu->flagv & CU_NURB_CYCLIC) == 0 && nu->pntsv == 2 && nu->orderv == 2;
  };
  /* Reuse a full circular extrusion's parameterization, including its seam. An open arc
   * alone is not enough to safely parameterize a union which might cross its seam. */
  const Nurb *keep_nu = nurb_at(cu, keep->nu_index);
  const Nurb *gone_nu = nurb_at(cu, gone->nu_index);
  int target = full_wall(keep_nu) ? keep->nu_index : gone->nu_index;
  if (full_wall(keep_nu) && full_wall(gone_nu) &&
      len_v3v3(gone_nu->bp[0].vec, gone_nu->bp[gone_nu->pntsu].vec) >
          len_v3v3(keep_nu->bp[0].vec, keep_nu->bp[keep_nu->pntsu].vec))
  {
    target = gone->nu_index;
  }
  Nurb *nu = nurb_at(cu, target);
  if (!full_wall(nu) || nurb_at(cu, keep->nu_index)->mat_nr != nurb_at(cu, gone->nu_index)->mat_nr)
  {
    return false;
  }
  const short sense = target == keep->nu_index ? keep->sense : gone->sense;
  const CurveSheetCarrier *carrier = nurb_carrier(cu, target);
  const float3 axis = math::normalize(d3f(carrier->axis));
  const float h0 = math::dot(float3(nu->bp[0].vec), axis);
  const float h1 = math::dot(float3(nu->bp[nu->pntsu].vec), axis);
  if (fabsf(h1 - h0) <= tol) {
    return false;
  }
  for (int j = 0; j < 2; j++) {
    for (int i = 0; i < nu->pntsu; i++) {
      if (fabsf(math::dot(float3(nu->bp[j * nu->pntsu + i].vec), axis) - (j ? h1 : h0)) > tol) {
        return false;
      }
    }
  }
  Vector<CurveSheetEdge *> between, boundary, moving;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    const bool ours = ELEM(edge.face_id, keep->face_id, gone->face_id);
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    if (ours && partner != nullptr && partner->face_id != edge.face_id &&
        ELEM(partner->face_id, keep->face_id, gone->face_id))
    {
      between.append(&edge);
      continue;
    }
    if (ours) {
      boundary.append(&edge);
    }
    if (ours || edge.nu_index == target) {
      moving.append(&edge);
    }
  }
  if (between.is_empty() || boundary.is_empty()) {
    return false;
  }
  Vector<Vector<CurveSheetEdge *>> walks;
  Set<int> visited;
  for (CurveSheetEdge *start : boundary) {
    if (visited.contains(start->edge_id)) {
      continue;
    }
    Vector<CurveSheetEdge *> walk;
    CurveSheetEdge *edge = start;
    do {
      if (edge == nullptr || !visited.add(edge->edge_id)) {
        return false;
      }
      walk.append(edge);
      const int at = edge->vert_b_id;
      if (at == start->vert_a_id) {
        break;
      }
      edge = nullptr;
      for (CurveSheetEdge *candidate : boundary) {
        if (candidate->vert_a_id == at && !visited.contains(candidate->edge_id)) {
          if (edge != nullptr) {
            return false;
          }
          edge = candidate;
        }
      }
    } while (true);
    walks.append(std::move(walk));
  }
  float lo = std::min(h0, h1), hi = std::max(h0, h1);
  for (const CurveSheetEdge *edge : moving) {
    const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
    if (curve == nullptr || curve->co_num < 2 || curve_slot_of(curve, edge->edge_id) < 0) {
      return false;
    }
    for (int i = 0; i < curve->co_num; i++) {
      const float h = math::dot(curve_co(curve, i), axis);
      lo = std::min(lo, h);
      hi = std::max(hi, h);
    }
  }
  Nurb *patch = BKE_nurb_duplicate(nu);
  BLI_SCOPED_DEFER([&]() { BKE_nurb_free(patch); });
  for (int j = 0; j < 2; j++) {
    const float old_h = j ? h1 : h0;
    const float new_h = (j == 0) == (h0 < h1) ? lo : hi;
    for (int i = 0; i < patch->pntsu; i++) {
      add_v3_v3(patch->bp[j * patch->pntsu + i].vec, axis * (new_h - old_h));
    }
  }
  Map<int, Vector<float2>> projected;
  for (const CurveSheetEdge *edge : moving) {
    const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
    Vector<float2> uv;
    float2 seed(0.5f);
    for (int i = 0; i < curve->co_num; i++) {
      float2 at;
      if (project_point(patch, curve_co(curve, i), i ? &seed : nullptr, sheet_sample_tol(cu), at) >
          tol)
      {
        return false;
      }
      uv.append(at);
      seed = at;
    }
    projected.add(edge->edge_id, std::move(uv));
  }
  Vector<int> winding;
  int outer = 0;
  float largest = -1.0f;
  for (int w = 0; w < walks.size(); w++) {
    Vector<float> uv;
    for (const CurveSheetEdge *edge : walks[w]) {
      const Vector<float2> &samples = projected.lookup(edge->edge_id);
      for (int i = 0; i + 1 < samples.size(); i++) {
        const float2 p = samples[edge->reversed ? samples.size() - 1 - i : i];
        uv.extend({p.x, p.y});
      }
    }
    if (ring_winding_axis(patch, uv) >= 0) {
      winding.append(w);
    }
    for (int i = 2; i < uv.size(); i += 2) {
      uv[i] -= roundf(uv[i] - uv[i - 2]);
    }
    const float area = fabsf(uv_loop_area(uv));
    if (area > largest) {
      largest = area;
      outer = w;
    }
  }
  if (!winding.is_empty()) {
    if (winding.size() != 2) {
      return false;
    }
    outer = winding.first();
  }
  /* No mutation above: failed projection or an ambiguous boundary leaves the faces intact. */
  std::swap(nu->bp, patch->bp);
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  for (CurveSheetEdge *edge : moving) {
    CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
    /* An unchanged parameter rim anchors the orientation of the shell. In particular,
     * a cylinder rail has no planar UV area from which its orientation could be inferred. */
    const bool keep_side = edge->nu_index == target && edge->side >= 0 &&
                           fabsf(lo - std::min(h0, h1)) <= tol &&
                           fabsf(hi - std::max(h0, h1)) <= tol;
    edge->nu_index = target;
    if (!keep_side) {
      edge->side = -1;
    }
    edge->surf_curve_id = 0;
    curve_set_slot(curve,
                   curve_slot_of(curve, edge->edge_id),
                   edge,
                   projected.lookup(edge->edge_id),
                   edge->reversed != 0);
  }
  for (CurveSheetEdge *edge : between) {
    curve_release(cu, edge);
    sheet_unlink(cu, &cu->sheet_edges, edge);
    MEM_freeN(edge);
  }
  const SheetDeltaState *epoch = sheet_delta_of(cu);
  for (CurveSheetEdge *edge : boundary) {
    if (edge->face_id == gone->face_id && epoch != nullptr &&
        !epoch->baseline.contains(edge->edge_id))
    {
      sheet_delta_link(cu, gone->face_id, edge->edge_id, SREL_GENERATED);
    }
    edge->face_id = keep->face_id;
  }
  for (CurveSheetLoop &loop : listbase_typed<CurveSheetLoop>(cu->sheet_loops).items_mutable()) {
    if (ELEM(loop.face_id, keep->face_id, gone->face_id)) {
      sheet_unlink(cu, &cu->sheet_loops, &loop);
      MEM_freeN(&loop);
    }
  }
  for (int w = 0; w < walks.size(); w++) {
    CurveSheetLoop *loop = MEM_callocN<CurveSheetLoop>(__func__);
    loop->loop_id = sheet_id(cu);
    loop->face_id = keep->face_id;
    loop->kind = w == outer ? CU_SHEET_LOOP_OUTER : CU_SHEET_LOOP_HOLE;
    BLI_addtail(&cu->sheet_loops, loop);
    int order = 0;
    for (CurveSheetEdge *edge : walks[w]) {
      edge->loop_id = loop->loop_id;
      edge->loop_order = order++;
    }
  }
  keep->nu_index = target;
  keep->carrier_id = carrier->carrier_id;
  keep->sense = sense;
  sheet_delta_link(cu, gone->face_id, keep->face_id, SREL_MERGED);
  sheet_unlink(cu, &cu->sheet_faces, gone);
  MEM_freeN(gone);
  return true;
}

static int merge_cylindrical_faces(Object *ob)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  int merged = 0;
  bool again = true;
  while (again) {
    again = false;
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
      CurveSheetFace *a = face_by_id(cu, edge.face_id);
      CurveSheetFace *b = partner ? face_by_id(cu, partner->face_id) : nullptr;
      if (a != nullptr && b != nullptr && a != b && merge_cylinder_pair(cu, a, b)) {
        merged++;
        again = true;
        break;
      }
    }
  }
  if (merged != 0) {
    Set<int> used;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      used.add(edge.vert_a_id);
      used.add(edge.vert_b_id);
    }
    for (CurveSheetVertex &vert :
         listbase_typed<CurveSheetVertex>(cu->sheet_verts).items_mutable())
    {
      if (!used.contains(vert.vert_id)) {
        sheet_unlink(cu, &cu->sheet_verts, &vert);
        MEM_freeN(&vert);
      }
    }
    bool dissolved = true;
    while (dissolved) {
      dissolved = false;
      for (const CurveSheetVertex &vert : cu->sheet_verts) {
        if (sheet_dissolve_vertex(cu, vert.vert_id)) {
          dissolved = true;
          break;
        }
      }
    }
  }
  return merged;
}
