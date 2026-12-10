/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_kind.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

/* -------------------------------------------------------------------- */
/** \name Checking the kinds
 * \{ */

/**
 * For every edge whose kind is known: the coedges on it chain into their loops, they are each
 * other's partners, and the exact curve lies on both carriers within `curve_tol` (on the
 * surface of a non-analytic carrier). Changes nothing.
 */
static void sheet_check_kinds(Curve *cu, SheetKindCheck &r)
{
  r = SheetKindCheck();
  const float stol = sheet_sample_tol(cu);
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    if (curve.curve_kind == CU_SHEET_CURVE_KIND_UNKNOWN || curve.co_num < 2) {
      continue;
    }
    CurveSheetEdge *coedges[2] = {edge_by_id(cu, curve.coedge_a), edge_by_id(cu, curve.coedge_b)};
    for (int slot = 0; slot < 2; slot++) {
      CurveSheetEdge *edge = coedges[slot];
      if (edge == nullptr) {
        continue;
      }
      /* A coedge around a whole closed curve runs on into itself, also in a loop with other
       * rims, as the two rims of a closed wall. */
      const bool alone = edge->vert_a_id == edge->vert_b_id ||
                         edges_of_loop(cu, edge->loop_id).size() == 1;
      const CurveSheetEdge *next = alone ? edge : loop_step(cu, edge, 1);
      if (next == nullptr || next->vert_a_id != edge->vert_b_id) {
        r.loop_breaks++;
      }
      const CurveSheetEdge *partner = edge_by_id(cu, edge->partner_edge_id);
      if (edge->partner_edge_id != 0 &&
          (partner == nullptr || partner->partner_edge_id != edge->edge_id ||
           partner != coedges[1 - slot]))
      {
        r.bad_partners++;
      }
    }
    /* Points of the exact curve: evaluated for a line or a circle, the samples otherwise. */
    Vector<float3> pts;
    if (curve.curve_kind == CU_SHEET_CURVE_KIND_LINE ||
        curve.curve_kind == CU_SHEET_CURVE_KIND_CIRCLE)
    {
      constexpr int N = 16;
      for (int k = 0; k <= N; k++) {
        const double t = curve.curve_t0 + (curve.curve_t1 - curve.curve_t0) * double(k) / N;
        pts.append(curve_kind_point(&curve, t));
      }
    }
    else {
      for (int i = 0; i < curve.co_num; i++) {
        pts.append(curve_co(&curve, i));
      }
    }
    const float tol = std::max(float(curve.curve_tol), sheet_tol_of(cu));
    float dev = 0.0f;
    float3 at(0.0f);
    for (const CurveSheetEdge *edge : coedges) {
      if (edge == nullptr) {
        continue;
      }
      const CurveSheetFace *face = face_by_id(cu, edge->face_id);
      const CurveSheetCarrier *carrier = face_carrier(cu, face);
      const Nurb *nu = nurb_at(cu, edge->nu_index);
      for (const float3 &p : pts) {
        float d = (carrier != nullptr) ? carrier_distance(carrier, p) : -1.0f;
        if (d < 0.0f && is_face_nurb(nu)) {
          float2 uv;
          d = project_point(nu, p, nullptr, stol, uv);
        }
        if (d > dev) {
          dev = d;
          at = p;
        }
      }
    }
    if (dev > tol) {
      r.off_carrier++;
    }
    if (dev > r.worst) {
      r.worst = dev;
      r.worst_at = at;
    }
  }
}

/** \} */
