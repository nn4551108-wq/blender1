/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * What every operator that changes patches does before it commits (L5.3 of
 * memo/local_edit_core_plan.md): the offset, the pull and the draft.
 * - Before: a plane's patch that is any affine image of its parameters (refined, a frame of its
 *   own) is taken as the 2x2 patch with the same corners (#sheet_plane_patch_as_quad), the patch
 *   the operators were written for. Exact: nothing stored on it changes.
 * - After: a plane is its carrier (R2). A patch the operator left off its carrier, which happens
 *   when its corners were not on the vertices that moved, is made again on the carrier around its
 *   faces; one that no longer holds its faces grows (#k_cover_plane_patch).
 * - Then every patch whose net changed has every curve on it put on it again, and which of their
 *   coedges lie on a side of it is measured (R3). An edge that moved on a patch that did not is
 *   measured too.
 * Part of sheet_offset.inc; included after the fragments whose helpers it uses and
 * before the offset's own settle step (sheet_offset_cover.inc), which calls it.
 */

/** Whether two curves have the same samples. */
static bool k_curve_same_samples(const CurveSheetCurve *a, const CurveSheetCurve *b)
{
  if (a->co_num != b->co_num || (a->co == nullptr) != (b->co == nullptr)) {
    return false;
  }
  for (int i = 0; a->co != nullptr && i < a->co_num; i++) {
    if (math::distance_squared(curve_co(a, i), curve_co(b, i)) > 1.0e-12f) {
      return false;
    }
  }
  return true;
}

/** Every face patch next to one of `face_ids`, and theirs: the patches an edit of them moves. */
static Set<int> sheet_patches_around(Curve *cu, const Span<int> face_ids)
{
  Set<int> nus;
  for (const int face_id : face_ids) {
    if (const CurveSheetFace *face = face_by_id(cu, face_id)) {
      nus.add(face->nu_index);
    }
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id != face_id) {
        continue;
      }
      if (const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id)) {
        nus.add(partner->nu_index);
      }
    }
  }
  return nus;
}

/** Take every plane patch around `face_ids` as its 2x2 patch, before an edit. */
static void sheet_patches_as_quads(Curve *cu, const Span<int> face_ids)
{
  for (const int nu_index : sheet_patches_around(cu, face_ids)) {
    sheet_plane_patch_as_quad(cu, nu_index);
  }
}

/** Every sample of every curve on a face of the patch `nu_index`, and the vertices there. */
static Vector<float3> sheet_patch_face_points(Curve *cu, const int nu_index)
{
  Vector<float3> points;
  Set<int> curves;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.nu_index != nu_index) {
      continue;
    }
    const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    if (curve != nullptr && curve->co != nullptr && curves.add(curve->curve_id)) {
      for (int i = 0; i < curve->co_num; i++) {
        points.append(curve_co(curve, i));
      }
    }
    for (const int vert_id : {edge.vert_a_id, edge.vert_b_id}) {
      if (const CurveSheetVertex *vert = vert_by_id(cu, vert_id)) {
        points.append(float3(vert->co));
      }
    }
  }
  return points;
}

/**
 * Make the patch at `nu_index` again as a 2x2 patch on its PLANE carrier, around the faces on it
 * with a 2% margin, its normal dU x dV on the side the old patch's was. The faces keep their
 * sense. What is stored in its parameters is stale afterwards; the caller puts it back.
 */
static bool sheet_plane_patch_rebuild(Curve *cu, const int nu_index)
{
  Nurb *nu = nurb_at(cu, nu_index);
  const CurveSheetCarrier *carrier = nurb_carrier(cu, nu_index);
  if (!is_face_nurb(nu) || carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_PLANE ||
      (carrier->flag & CU_SHEET_CARRIER_GUESSED) != 0 || (nu->flagu & CU_NURB_CYCLIC) != 0 ||
      (nu->flagv & CU_NURB_CYCLIC) != 0)
  {
    return false;
  }
  const Vector<float3> points = sheet_patch_face_points(cu, nu_index);
  if (points.size() < 3) {
    return false;
  }
  float p00[3], p10[3], p01[3];
  sheet_face_point(nu, 0.0f, 0.0f, p00);
  sheet_face_point(nu, 1.0f, 0.0f, p10);
  sheet_face_point(nu, 0.0f, 1.0f, p01);
  const float3 du_old = float3(p10) - float3(p00);
  const float3 n_old = math::cross(du_old, float3(p01) - float3(p00));
  float3 n = math::normalize(d3f(carrier->normal));
  if (math::dot(n, n_old) < 0.0f) {
    n = -n;
  }
  float3 e1 = du_old - n * math::dot(du_old, n);
  if (math::length_squared(e1) < 1.0e-16f) {
    e1 = math::cross(n, (fabsf(n.z) < 0.9f) ? float3(0.0f, 0.0f, 1.0f) : float3(1.0f, 0.0f, 0.0f));
  }
  e1 = math::normalize(e1);
  const float3 e2 = math::cross(n, e1);
  const float3 o = d3f(carrier->origin);
  float x0 = 1.0e30f, x1 = -1.0e30f, y0 = 1.0e30f, y1 = -1.0e30f;
  for (const float3 &p : points) {
    x0 = std::min(x0, math::dot(p - o, e1));
    x1 = std::max(x1, math::dot(p - o, e1));
    y0 = std::min(y0, math::dot(p - o, e2));
    y1 = std::max(y1, math::dot(p - o, e2));
  }
  const float pad = std::max(0.02f * std::max(x1 - x0, y1 - y0), 1.0e-4f);
  x0 -= pad;
  x1 += pad;
  y0 -= pad;
  y1 += pad;
  BPoint *bp = MEM_calloc_arrayN<BPoint>(4, "PlanePatchRebuild");
  const float3 corners[4] = {o + e1 * x0 + e2 * y0,
                             o + e1 * x1 + e2 * y0,
                             o + e1 * x0 + e2 * y1,
                             o + e1 * x1 + e2 * y1};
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
    knots = MEM_calloc_arrayN<float>(5, "PlanePatchRebuildKnots");
    knots[2] = knots[3] = 1.0f;
  };
  unit_knots(nu->knotsu);
  unit_knots(nu->knotsv);
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  return true;
}

/** The largest distance of the patch `nu` from its analytic `carrier` on a coarse grid. */
static float sheet_patch_off_carrier(const Nurb *nu, const CurveSheetCarrier *carrier)
{
  float off = 0.0f;
  constexpr int N = 4;
  for (int j = 0; j <= N; j++) {
    for (int i = 0; i <= N; i++) {
      float p[3];
      sheet_face_point(nu, float(i) / N, float(j) / N, p);
      off = std::max(off, carrier_distance(carrier, float3(p)));
    }
  }
  return off;
}

/**
 * Put every curve on a patch again where the patch changed since `before`, and measure the sides
 * of their coedges; measure the sides of a coedge whose curve moved on a patch that did not. The
 * offset's step (#k_offset_settle_pcurves) and the end of #sheet_patches_settle.
 */
static void sheet_settle_pcurves(Curve *cu, Curve *before)
{
  Set<int> changed;
  int index = 0;
  for (Nurb &nu : cu->nurb) {
    if (is_face_nurb(&nu) && !k_net_same(nurb_at(before, index), &nu)) {
      changed.add(index);
    }
    index++;
  }
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    bool on = false;
    for (int slot = 0; slot < 2; slot++) {
      const CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(&curve, slot));
      on |= edge != nullptr && changed.contains(edge->nu_index);
    }
    if (on) {
      k_reproject_curve(cu, &curve);
    }
  }
  for (const int nu_index : changed) {
    sheet_patch_resync_sides(cu, nu_index);
  }
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    const CurveSheetCurve *was = curve_by_id(before, curve.curve_id);
    if (was == nullptr || k_curve_same_samples(was, &curve)) {
      continue;
    }
    for (int slot = 0; slot < 2; slot++) {
      CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(&curve, slot));
      if (edge != nullptr && !changed.contains(edge->nu_index)) {
        sheet_coedge_resync_side(cu, edge);
      }
    }
  }
}

/**
 * After an edit that moved faces and edges, compared with the sheet `before` it: a plane patch
 * off its carrier is made again on it, one that no longer holds its faces grows, and every curve
 * on a changed patch goes onto it again (#sheet_settle_pcurves).
 */
static void sheet_patches_settle(Object *ob, Curve *before)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = sheet_tol_of(cu);
  for (const CurveSheetFace &face : cu->sheet_faces) {
    const Nurb *nu = nurb_at(cu, face.nu_index);
    const CurveSheetCarrier *carrier = face_carrier(cu, &face);
    if (!is_face_nurb(nu) || carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_PLANE) {
      continue;
    }
    if (sheet_patch_off_carrier(nu, carrier) > tol) {
      sheet_plane_patch_rebuild(cu, face.nu_index);
      continue;
    }
    k_cover_plane_patch(cu, &face, sheet_patch_face_points(cu, face.nu_index));
  }
  sheet_settle_pcurves(cu, before);
  /* The trims the edit wrote were from the parameters before they were put back. */
  sheet_sync_trims(ob, cu);
}
