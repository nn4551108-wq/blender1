/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_body_ray.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

bool ed_sheet_edge_frame(Object *sheet,
                         const int edge_id,
                         float r_co[3],
                         float r_dir[3],
                         const float parameter,
                         Curve *source)
{
  if (sheet == nullptr || sheet->type != OB_SURF || sheet->data == nullptr) {
    return false;
  }
  Curve *cu = source ? source : id_cast<Curve *>(sheet->data);
  const CurveSheetEdge *edge = edge_by_id(cu, edge_id);
  const CurveSheetEdge *partner = edge ? edge_by_id(cu, edge->partner_edge_id) : nullptr;
  if (partner == nullptr || partner->face_id == edge->face_id) {
    return false;
  }
  Vector<float3> pts;
  if (!coedge_points(cu, edge, pts) || pts.size() < 2) {
    return false;
  }
  float total = 0.0f;
  for (int i = 0; i + 1 < pts.size(); i++) {
    total += math::distance(pts[i], pts[i + 1]);
  }
  if (total <= 1.0e-8f) {
    return false;
  }
  const float target = std::clamp(parameter, 0.0f, 1.0f) * total;
  float3 mid = pts.last(), tangent(0.0f);
  float walked = 0.0f;
  for (int i = 0; i + 1 < pts.size(); i++) {
    const float l = math::distance(pts[i], pts[i + 1]);
    if (l > 1.0e-8f && walked + l >= target) {
      mid = math::interpolate(pts[i], pts[i + 1], (target - walked) / l);
      tangent = (pts[i + 1] - pts[i]) / l;
      break;
    }
    walked += l;
  }
  /* Evaluate each face at the same point of the edge, including its sense. In particular,
   * a face-center normal is not a frame for a curved edge. */
  float3 normals[2];
  const CurveSheetEdge *sides[2] = {edge, partner};
  for (int side = 0; side < 2; side++) {
    Vector<float3> side_pts;
    Vector<float2> uv;
    if (!coedge_points(cu, sides[side], side_pts) || !coedge_uv(cu, sides[side], uv) ||
        uv.size() != side_pts.size() || uv.size() < 2)
    {
      return false;
    }
    float best = FLT_MAX;
    float2 at(0.0f);
    for (int i = 0; i + 1 < side_pts.size(); i++) {
      const float3 delta = side_pts[i + 1] - side_pts[i];
      const float factor = std::clamp(math::dot(mid - side_pts[i], delta) /
                                          std::max(math::length_squared(delta), 1.0e-20f),
                                      0.0f,
                                      1.0f);
      const float d = math::distance_squared(mid, side_pts[i] + factor * delta);
      if (d < best) {
        best = d;
        at = math::interpolate(uv[i], uv[i + 1], factor);
      }
    }
    const auto sample = sheet_query::evaluate_face(
        *cu, sides[side]->face_id, float4x4::identity(), double2(at));
    if (!sample.carrier_valid) {
      return false;
    }
    normals[side] = float3(sample.normal);
  }
  /* Neither a coplanar imprint nor a folded-back/degenerate edge can be rounded. */
  if (std::abs(math::dot(normals[0], normals[1])) > 0.9999f) {
    return false;
  }
  float3 dir = normals[0] + normals[1];
  dir -= tangent * math::dot(dir, tangent);
  if (math::length_squared(dir) < 1.0e-12f || math::length_squared(tangent) < 0.5f) {
    return false;
  }
  const float4x4 &to_world = sheet->object_to_world();
  copy_v3_v3(r_co, math::transform_point(to_world, mid));
  /* Keep the transformed length: one parameter unit is one kernel/object unit even under
   * nonuniform scaling or reflection. Both input and drawing use this very same axis. */
  const float3 axis = math::transform_direction(to_world, math::normalize(dir));
  if (math::length_squared(axis) < 1.0e-12f) {
    return false;
  }
  copy_v3_v3(r_dir, axis);
  return true;
}

bool ed_sheet_fillet_selection_frame(
    const bContext *C, Object *sheet, int &r_edge, float r_co[3], float r_dir[3])
{
  r_edge = 0;
  if (sheet == nullptr || sheet->data == nullptr || ID_IS_LINKED(sheet) ||
      ID_IS_LINKED(sheet->data) || ed_sheet_node_driven(sheet))
  {
    return false;
  }
  const Scene *scene = CTX_data_scene(C);
  const auto &active = *scene->runtime;
  Curve *cu = id_cast<Curve *>(sheet->data);
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if ((edge.flag & CU_SHEET_EDGE_SELECT) == 0) {
      continue;
    }
    float co[3], dir[3];
    if (!ed_sheet_edge_frame(sheet, edge.edge_id, co, dir)) {
      return false;
    }
    r_edge = edge.edge_id;
  }
  const CurveSheetEdge *picked = edge_by_id(cu, active.sheet_active_edge);
  const bool has_pick = active.sheet_selection_owner == sheet->id.session_uid &&
                        active.sheet_selection_data == cu->id.session_uid && picked != nullptr &&
                        (picked->flag & CU_SHEET_EDGE_SELECT) != 0;
  if (has_pick) {
    r_edge = picked->edge_id;
  }
  return r_edge != 0 &&
         ed_sheet_edge_frame(
             sheet, r_edge, r_co, r_dir, has_pick ? active.sheet_active_edge_parameter : 0.5f);
}
