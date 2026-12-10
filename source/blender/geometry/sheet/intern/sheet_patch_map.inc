/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The patch a face is evaluated on can change while the face stays the same (L1 of the
 * local-edit plan, memo/local_edit_core_plan.md). The loops of a face bound its region on the
 * carrier; the patch only has to cover that region. What is stored in the parameters of a patch
 * changes with it, all in one place: the UV samples of the shared curves, the pcurves, the trims
 * of the patch, and the parameter spans of the coedges. Whether a coedge lies on a parameter
 * side of its patch is measured again afterwards, not kept from before.
 * Part of sheet_shell.inc; included there after the trim sync, before the fillets.
 */

/** Where a coedge lies on a parameter side of its patch, as measured. */
struct SheetParamSide {
  /** #CU_SHEET_SIDE_V0 and so on, or -1 when the coedge is on no side. */
  int side = -1;
  /** Along the side the way #side_uv_at walks it, from the start of the coedge to its end. */
  float t0 = 0.0f;
  float t1 = 0.0f;
};

/** The parameter along `side` of a point at `uv` on it: the inverse of #side_uv_at. */
static float side_t_of(const int side, const float2 &uv)
{
  switch (side) {
    case CU_SHEET_SIDE_U1:
      return uv.y;
    case CU_SHEET_SIDE_V1:
      return 1.0f - uv.x;
    case CU_SHEET_SIDE_U0:
      return 1.0f - uv.y;
    default:
      return uv.x;
  }
}

/**
 * Measure whether `edge` lies on a parameter side of its patch: every UV sample of its curve is
 * at that side's parameter, and the patch there is where the curve is. False when there is
 * nothing to measure (no curve, or no samples on this face); `r` then says nothing.
 */
static bool sheet_coedge_param_side(Curve *cu, const CurveSheetEdge *edge, SheetParamSide &r)
{
  r = SheetParamSide();
  const Nurb *nu = nurb_at(cu, edge->nu_index);
  const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
  Vector<float2> uv;
  if (!is_face_nurb(nu) || curve == nullptr || curve->co == nullptr ||
      !coedge_uv(cu, edge, uv) || uv.size() < 2 || int(uv.size()) != curve->co_num)
  {
    return false;
  }
  const int n = int(uv.size());
  const float accept = std::max(sheet_tol_of(cu), 2.0f * curve->tolerance);
  constexpr float param_eps = 1.0e-3f;
  for (const int side : {CU_SHEET_SIDE_V0, CU_SHEET_SIDE_U1, CU_SHEET_SIDE_V1, CU_SHEET_SIDE_U0}) {
    /* A V side holds v, a U side holds u. On a closed direction 0 and 1 are the seam. */
    const int held = ELEM(side, CU_SHEET_SIDE_V0, CU_SHEET_SIDE_V1) ? 1 : 0;
    const float value = ELEM(side, CU_SHEET_SIDE_U1, CU_SHEET_SIDE_V1) ? 1.0f : 0.0f;
    if (((held == 0 ? nu->flagu : nu->flagv) & CU_NURB_CYCLIC) != 0) {
      continue;
    }
    bool on = true;
    for (int i = 0; i < n && on; i++) {
      if (fabsf(uv[i][held] - value) > param_eps) {
        on = false;
        break;
      }
      float2 at = uv[i];
      at[held] = value;
      float p[3];
      sheet_face_point(nu, at.x, at.y, p);
      const float3 co = curve_co(curve, edge->reversed ? n - 1 - i : i);
      on = math::distance(float3(p), co) <= accept;
    }
    if (on) {
      r.side = side;
      r.t0 = side_t_of(side, uv.first());
      r.t1 = side_t_of(side, uv.last());
      return true;
    }
  }
  return true;
}

/**
 * Write the measured side of `edge` back into it. An edge whose side and span already agree with
 * the measure is left as it is, so nothing changes where the patch did not.
 */
static void sheet_coedge_resync_side(Curve *cu, CurveSheetEdge *edge)
{
  SheetParamSide m;
  if (!sheet_coedge_param_side(cu, edge, m)) {
    return;
  }
  if (m.side < 0) {
    if (edge->side >= 0) {
      edge->side = -1;
      edge->t0 = 0.0f;
      edge->t1 = 1.0f;
    }
    return;
  }
  constexpr float eps = 1.0e-4f;
  const bool closed = edge->vert_a_id != 0 && edge->vert_a_id == edge->vert_b_id;
  /* (0, 0) is the whole side, walked the way the side runs. */
  const bool full = m.t0 <= eps && m.t1 >= 1.0f - eps;
  float t0 = 0.0f, t1 = 1.0f;
  edge_span(edge, &t0, &t1);
  if (edge->side == m.side &&
      ((closed && full) || (fabsf(t0 - m.t0) <= eps && fabsf(t1 - m.t1) <= eps)))
  {
    return;
  }
  edge->side = short(m.side);
  edge->t0 = full ? 0.0f : m.t0;
  edge->t1 = full ? 0.0f : m.t1;
}

/**
 * The patch at `nu_index` was changed into one whose normalized UV is `map` of the old one, and
 * the surface it evaluates is the same. Rewrite everything stored in its parameters: the UV
 * samples of the curves of every face on it, the pcurves it hosts, its trims, and the sides of
 * its coedges. A map that turns the patch over (`det < 0`) turns over the faces on it too, so they
 * keep pointing the way they did. A closed direction can only be shifted along itself.
 */
bool sheet_patch_remap(Curve *cu,
                              const int nu_index,
                              const SheetPatchMap &map,
                              const SheetSideRule rule)
{
  Nurb *nu = nurb_at(cu, nu_index);
  if (!is_face_nurb(nu)) {
    return false;
  }
  if (((nu->flagu & CU_NURB_CYCLIC) != 0 &&
       (map.col_u != float2(1.0f, 0.0f) || map.col_v.x != 0.0f)) ||
      ((nu->flagv & CU_NURB_CYCLIC) != 0 &&
       (map.col_v != float2(0.0f, 1.0f) || map.col_u.y != 0.0f)))
  {
    return false;
  }
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    for (int slot = 0; slot < 2; slot++) {
      float *uv = curve_slot_uv(&curve, slot);
      const CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(&curve, slot));
      if (uv == nullptr || edge == nullptr || edge->nu_index != nu_index) {
        continue;
      }
      for (int i = 0; i < curve.co_num; i++) {
        const float2 moved = map.apply(float2(&uv[i * 2]));
        uv[i * 2] = moved.x;
        uv[i * 2 + 1] = moved.y;
      }
    }
  }
  auto remap_xy = [&](float *xy) {
    const float2 moved = map.apply(float2(xy[0], xy[1]));
    xy[0] = moved.x;
    xy[1] = moved.y;
  };
  auto remap_nurb = [&](Nurb &cnu) {
    if (cnu.bp != nullptr) {
      for (int i = 0; i < cnu.pntsu * std::max(int(cnu.pntsv), 1); i++) {
        remap_xy(cnu.bp[i].vec);
      }
    }
    if (cnu.bezt != nullptr) {
      for (int i = 0; i < cnu.pntsu; i++) {
        for (int k = 0; k < 3; k++) {
          remap_xy(cnu.bezt[i].vec[k]);
        }
      }
    }
  };
  for (CurveOnSurf &cos : cu->curves_on_surf) {
    if (cos.host_nu_index == nu_index) {
      for (Nurb &cnu : cos.nurb_list) {
        remap_nurb(cnu);
      }
    }
  }
  for (NurbTrim &nt : nu->trims) {
    for (Nurb &cnu : nt.nurb_list) {
      remap_nurb(cnu);
    }
  }
  if (map.det() < 0.0f) {
    for (CurveSheetFace &face : cu->sheet_faces) {
      if (face.nu_index == nu_index) {
        face.sense = short(-face.sense);
      }
    }
    /* The normal of a plane points the way the normal of its #Nurb does. */
    for (CurveSheetCarrier &carrier : cu->sheet_carriers) {
      if (carrier.nu_index == nu_index && carrier.kind == CU_SHEET_CARRIER_PLANE) {
        negate_v3_db(carrier.normal);
      }
    }
  }
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.nu_index != nu_index) {
      continue;
    }
    if (rule == SheetSideRule::Measure) {
      sheet_coedge_resync_side(cu, &edge);
    }
    else if (edge.side >= 0) {
      edge.side = -1;
      edge.t0 = 0.0f;
      edge.t1 = 1.0f;
    }
  }
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  return true;
}

/**
 * The patch of a plane whose points are an affine image of its parameters, of any size or order,
 * made the 2x2 patch with the same corners. That is the same surface at the same parameters, so
 * nothing stored on the patch changes; code written for the 2x2 patch of a plane then takes it.
 * False when the patch is not of a plane, is closed, or is not affine in its parameters.
 */
static bool sheet_plane_patch_as_quad(Curve *cu, const int nu_index)
{
  Nurb *nu = nurb_at(cu, nu_index);
  if (!is_face_nurb(nu) || nu->bp == nullptr || (nu->flagu & CU_NURB_CYCLIC) != 0 ||
      (nu->flagv & CU_NURB_CYCLIC) != 0)
  {
    return false;
  }
  bool plane = false;
  for (const CurveSheetCarrier &carrier : cu->sheet_carriers) {
    plane |= carrier.nu_index == nu_index && carrier.kind == CU_SHEET_CARRIER_PLANE;
  }
  if (!plane) {
    return false;
  }
  if (nu->pntsu == 2 && nu->pntsv == 2 && nu->orderu == 2 && nu->orderv == 2) {
    return true;
  }
  float p00[3], p10[3], p01[3];
  sheet_face_point(nu, 0.0f, 0.0f, p00);
  sheet_face_point(nu, 1.0f, 0.0f, p10);
  sheet_face_point(nu, 0.0f, 1.0f, p01);
  const float3 o(p00), eu = float3(p10) - o, ev = float3(p01) - o;
  const float tol = sheet_tol_of(cu);
  constexpr int N = 4;
  for (int j = 0; j <= N; j++) {
    for (int i = 0; i <= N; i++) {
      const float u = float(i) / N, v = float(j) / N;
      float p[3];
      sheet_face_point(nu, u, v, p);
      if (math::distance(float3(p), o + eu * u + ev * v) > tol) {
        return false;
      }
    }
  }
  BPoint *bp = MEM_calloc_arrayN<BPoint>(4, "PlaneQuad");
  const float3 corners[4] = {o, o + eu, o + ev, o + eu + ev};
  for (int i = 0; i < 4; i++) {
    bp[i] = nu->bp[0];
    copy_v3_v3(bp[i].vec, corners[i]);
    bp[i].vec[3] = 1.0f;
  }
  MEM_freeN(nu->bp);
  nu->bp = bp;
  nu->pntsu = nu->pntsv = 2;
  nu->orderu = nu->orderv = 2;
  auto unit_knots = [](float *&knots) {
    MEM_SAFE_FREE(knots);
    knots = MEM_calloc_arrayN<float>(5, "PlaneQuadKnots");
    knots[2] = knots[3] = 1.0f;
  };
  unit_knots(nu->knotsu);
  unit_knots(nu->knotsv);
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  return true;
}

/** Measure again the sides of every coedge on the patch at `nu_index`. */
void sheet_patch_resync_sides(Curve *cu, const int nu_index)
{
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.nu_index == nu_index) {
      sheet_coedge_resync_side(cu, &edge);
    }
  }
}
