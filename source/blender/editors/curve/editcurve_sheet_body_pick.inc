/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Picking an edge under the cursor.
 * Part of editcurve_sheet.cc; included there in the order the bodies ran in.
 */

static int sheet_edge_polyline(Curve *cu, const CurveSheetEdge *edge, float (*out)[3], int cap)
{
  if (cu == nullptr || edge == nullptr || out == nullptr || cap < 2) {
    return 0;
  }
  /* An imprint has no parameter side. Pick along its intersection curve, not the chord. */
  const CurveSheetCurve *sc = (edge->side < 0 && edge->curve_id != 0) ?
                                  curve_by_id(cu, edge->curve_id) :
                                  nullptr;
  if (sc != nullptr && sc->co != nullptr && sc->co_num >= 2) {
    const int n = std::min(cap, sc->co_num);
    for (int i = 0; i < n; i++) {
      const int k = (n == sc->co_num) ? i : (i * (sc->co_num - 1)) / (n - 1);
      copy_v3_v3(out[i], &sc->co[k * 3]);
    }
    return n;
  }
  Nurb *nu = nurb_at(cu, edge->nu_index);
  const bool v_side = edge->side == CU_SHEET_SIDE_V0 || edge->side == CU_SHEET_SIDE_V1;
  const bool curved = nu != nullptr && is_face_nurb(nu) && v_side &&
                      ((nu->flagu & CU_NURB_CYCLIC) != 0 || nu->orderu > 2);
  if (!curved) {
    copy_v3_v3(out[0], edge->a);
    copy_v3_v3(out[1], edge->b);
    return (len_squared_v3v3(edge->a, edge->b) < 1.0e-12f) ? 0 : 2;
  }
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
  const float v = (edge->side == CU_SHEET_SIDE_V1) ? vmax : vmin;
  const int n = std::min(cap, (nu->flagu & CU_NURB_CYCLIC) ? 48 : 16);
  /* Fitted fillet and wall rails are cubic along U. Open faces use the exact evaluator. */
  const bool exact = face_exact_ok(nu);
  const float t = (edge->side == CU_SHEET_SIDE_V1) ? 1.0f : 0.0f;
  for (int i = 0; i < n; i++) {
    const float s = float(i) / float(std::max(n - 1, 1));
    if (exact && face_eval(nu, s, t, out[i], nullptr, nullptr)) {
      continue;
    }
    const float u = umin + (umax - umin) * s;
    float du[3], dv[3], duu[3], duv[3], dvv[3];
    BKE_nurb_eval_surface(nu, u, v, out[i], du, dv, duu, duv, dvv);
  }
  return n;
}

/**
 * The shared edge drawn closest to `mval`, within `max_px`, or 0. The view matrices of the
 * object must be set up (#ED_view3d_init_mats_rv3d).
 */
static int sheet_pick_edge(ARegion *region, Curve *cu, const float mval[2], const float max_px)
{
  int best_id = 0;
  float best = max_px;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.partner_edge_id == 0) {
      continue;
    }
    float pts[48][3];
    const int n = sheet_edge_polyline(cu, &edge, pts, 48);
    float screen[48][2];
    int sn = 0;
    for (int i = 0; i < n; i++) {
      if (ED_view3d_project_float_object(region, pts[i], screen[sn], V3D_PROJ_TEST_NOP) ==
          V3D_PROJ_RET_OK)
      {
        sn++;
      }
    }
    for (int i = 0; i + 1 < sn; i++) {
      const float dist = dist_to_line_segment_v2(mval, screen[i], screen[i + 1]);
      if (dist < best) {
        best = dist;
        best_id = std::min(edge.edge_id, edge.partner_edge_id);
      }
    }
  }
  return best_id;
}

/** Arc fraction for the picked coedge, shared by the ready point and modal handoff. */
static float sheet_pick_edge_parameter(ARegion *region,
                                       Curve *cu,
                                       const int edge_id,
                                       const float mval[2])
{
  Vector<float3> pts;
  const CurveSheetEdge *edge = edge_by_id(cu, edge_id);
  if (edge == nullptr || !coedge_points(cu, edge, pts) || pts.size() < 2) {
    return 0.5f;
  }
  float total = 0.0f, walked = 0.0f, best = FLT_MAX, at = 0.0f;
  for (int i = 0; i + 1 < pts.size(); i++) {
    total += math::distance(pts[i], pts[i + 1]);
  }
  for (int i = 0; i + 1 < pts.size(); i++) {
    float2 a, b;
    const float length = math::distance(pts[i], pts[i + 1]);
    if (ED_view3d_project_float_object(region, pts[i], a, V3D_PROJ_TEST_NOP) == V3D_PROJ_RET_OK &&
        ED_view3d_project_float_object(region, pts[i + 1], b, V3D_PROJ_TEST_NOP) ==
            V3D_PROJ_RET_OK)
    {
      const float2 delta = b - a;
      const float factor = std::clamp(math::dot(float2(mval) - a, delta) /
                                          std::max(math::length_squared(delta), 1.0e-20f),
                                      0.0f,
                                      1.0f);
      const float d = math::distance_squared(float2(mval), a + factor * delta);
      if (d < best) {
        best = d;
        at = walked + length * factor;
      }
    }
    walked += length;
  }
  return total > 1.0e-8f ? at / total : 0.5f;
}
