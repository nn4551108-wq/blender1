/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Coedges made from parameters and trims, shared edge pairing, and the fillet-face test.
 * Part of sheet_kernel.cc; included there in the order the bodies ran in.
 */

static void add_param_edges(Curve *cu, CurveSheetFace *face, Nurb *nu)
{
  CurveSheetLoop *loop = MEM_callocN<CurveSheetLoop>("CurveSheetLoop");
  loop->loop_id = sheet_id(cu);
  loop->face_id = face->face_id;
  loop->kind = CU_SHEET_LOOP_OUTER;
  BLI_addtail(&cu->sheet_loops, loop);
  const float tol = sheet_tol_of(cu);
  int corner[4];
  for (int side = 0; side < 4; side++) {
    float co[3], inward[3];
    side_point(nu, side, 0.0f, co, inward);
    corner[side] = vert_find_or_add(cu, co, tol);
  }
  /* A closed direction has no boundary across it: its two sides are one seam of the
   * same face, not edges. The sides along it are closed rails, each from one vertex
   * back to it. */
  const bool cyclic_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyclic_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
  for (int side = 0; side < 4; side++) {
    const bool along_u = side == CU_SHEET_SIDE_V0 || side == CU_SHEET_SIDE_V1;
    if ((along_u && cyclic_v) || (!along_u && cyclic_u)) {
      continue;
    }
    const bool closed = along_u ? cyclic_u : cyclic_v;
    CurveSheetEdge *edge = MEM_callocN<CurveSheetEdge>("CurveSheetEdge");
    edge->edge_id = sheet_id(cu);
    edge->loop_id = loop->loop_id;
    edge->face_id = face->face_id;
    edge->nu_index = face->nu_index;
    edge->side = short(side);
    edge->flag = CU_SHEET_EDGE_LAMINAR;
    edge->tolerance = tol;
    edge->continuity = 1;
    edge->t0 = 0.0f;
    edge->t1 = 1.0f;
    edge->vert_a_id = corner[side];
    edge->vert_b_id = closed ? corner[side] : corner[(side + 1) % 4];
    edge->loop_order = side;
    float inward[3];
    side_point(nu, side, 0.0f, edge->a, inward);
    side_point(nu, side, 1.0f, edge->b, inward);
    BLI_addtail(&cu->sheet_edges, edge);
  }
}

/**
 * Loops of a new face from the trims its surface came with. Each trim loop becomes
 * coedges split at its corners, on curves sampled from the trim, so the boundary of
 * the face is the trimmed one and can sew to its neighbors. The trims themselves are
 * dropped: #sheet_sync_trims writes them back from the loops. Trims that a fillet
 * owns stay as they are. Returns false when there was nothing to take.
 */
static bool add_trim_edges(Curve *cu, CurveSheetFace *face, Nurb *nu)
{
  Vector<NurbTrim *> take;
  bool has_outer = false;
  for (NurbTrim &nt : nu->trims) {
    if (nt.owner_id == 0) {
      take.append(&nt);
      has_outer |= nt.type == CU_TRIM_EXTERIOR;
    }
  }
  if (take.is_empty()) {
    return false;
  }
  const float tol = sheet_tol_of(cu);
  int made = 0;
  for (NurbTrim *nt : take) {
    float (*xy)[2] = nullptr;
    const int count = BKE_nurbTrim_tess(nt, &xy);
    Vector<float2> uv;
    for (int i = 0; i < count; i++) {
      const float2 p(xy[i][0], xy[i][1]);
      if (uv.is_empty() || math::distance(uv.last(), p) > 1.0e-7f) {
        uv.append(p);
      }
    }
    if (xy != nullptr) {
      MEM_freeN(xy);
    }
    if (uv.size() > 1 && math::distance(uv.first(), uv.last()) <= 1.0e-6f) {
      uv.remove_last();
    }
    if (uv.size() < 3) {
      continue;
    }
    const int n = int(uv.size());
    Vector<float3> co(n);
    for (int i = 0; i < n; i++) {
      sheet_face_point(nu, uv[i].x, uv[i].y, co[i]);
    }
    /* Corners split the loop so each straight or curved run can meet one neighbor. */
    Vector<int> corners;
    for (int i = 0; i < n; i++) {
      const float3 d0 = co[i] - co[(i + n - 1) % n];
      const float3 d1 = co[(i + 1) % n] - co[i];
      if (math::length(d0) < 1.0e-9f || math::length(d1) < 1.0e-9f) {
        continue;
      }
      if (math::dot(math::normalize(d0), math::normalize(d1)) < cosf(DEG2RADF(30.0f))) {
        corners.append(i);
      }
    }
    if (corners.is_empty()) {
      corners.append(0);
    }
    CurveSheetLoop *loop = MEM_callocN<CurveSheetLoop>("CurveSheetTrimLoop");
    loop->loop_id = sheet_id(cu);
    loop->face_id = face->face_id;
    loop->kind = (nt->type == CU_TRIM_EXTERIOR) ? CU_SHEET_LOOP_OUTER : CU_SHEET_LOOP_HOLE;
    BLI_addtail(&cu->sheet_loops, loop);
    /* A band around a closed carrier is written as one loop that runs up and down its seam.
     * Those runs are no edge: in 3D they lie on each other in the middle of the face. */
    const bool cyclic[2] = {(nu->flagu & CU_NURB_CYCLIC) != 0, (nu->flagv & CU_NURB_CYCLIC) != 0};
    auto on_seam = [&](const Span<float2> piece) {
      for (int axis = 0; axis < 2; axis++) {
        if (!cyclic[axis]) {
          continue;
        }
        for (const float seam : {0.0f, 1.0f}) {
          bool all = true;
          for (const float2 &p : piece) {
            all &= std::fabs(p[axis] - seam) < 1.0e-4f;
          }
          if (all) {
            return true;
          }
        }
      }
      return false;
    };
    int order = 0;
    for (int c = 0; c < corners.size(); c++) {
      const int i0 = corners[c];
      const int i1 = corners[(c + 1) % corners.size()];
      Vector<float3> piece_co;
      Vector<float2> piece_uv;
      for (int i = i0;; i = (i + 1) % n) {
        piece_co.append(co[i]);
        piece_uv.append(uv[i]);
        if (i == i1 && piece_co.size() > 1) {
          break;
        }
      }
      if (corners.size() > 1 && on_seam(piece_uv)) {
        continue;
      }
      CurveSheetEdge *edge = MEM_callocN<CurveSheetEdge>("CurveSheetTrimEdge");
      edge->edge_id = sheet_id(cu);
      edge->loop_id = loop->loop_id;
      edge->face_id = face->face_id;
      edge->nu_index = face->nu_index;
      edge->side = -1;
      edge->flag = CU_SHEET_EDGE_LAMINAR;
      edge->tolerance = tol;
      edge->continuity = 1;
      edge->vert_a_id = vert_find_or_add(cu, piece_co.first(), tol);
      edge->vert_b_id = vert_find_or_add(cu, piece_co.last(), tol);
      copy_v3_v3(edge->a, piece_co.first());
      copy_v3_v3(edge->b, piece_co.last());
      edge->loop_order = order++;
      BLI_addtail(&cu->sheet_edges, edge);
      CurveSheetCurve *curve = curve_new(cu, piece_co);
      curve_set_slot(curve, 0, edge, piece_uv, false);
      curve->vert_a_id = edge->vert_a_id;
      curve->vert_b_id = edge->vert_b_id;
      /* A ring across the seam of a closed carrier ends where it starts. */
      if (corners.size() == 1 || edge->vert_a_id == edge->vert_b_id) {
        curve->flag |= CU_SHEET_CURVE_CLOSED;
      }
      curve_measure(cu, curve);
      made++;
    }
  }
  if (made == 0) {
    return false;
  }
  if (!has_outer) {
    add_param_edges(cu, face, nu);
  }
  for (NurbTrim *nt : take) {
    BLI_remlink(&nu->trims, nt);
    BKE_nurbTrim_free(nt);
  }
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  return true;
}

static void make_share(Curve *cu, Object *ob, CurveSheetEdge *a, CurveSheetEdge *b)
{
  const int share_id = sheet_id(cu);
  a->partner_edge_id = b->edge_id;
  b->partner_edge_id = a->edge_id;
  a->shared_edge_id = share_id;
  b->shared_edge_id = share_id;
  a->flag = short(a->flag & ~CU_SHEET_EDGE_LAMINAR);
  b->flag = short(b->flag & ~CU_SHEET_EDGE_LAMINAR);
  CurveSharedEdge *share = MEM_callocN<CurveSharedEdge>("CurveSharedEdge");
  share->edge_id = share_id;
  share->flag = CU_SHARED_EDGE_SHEET;
  share->ob_a = ob;
  share->ob_b = ob;
  share->nu_index_a = a->nu_index;
  share->nu_index_b = b->nu_index;
  share->face_id_a = a->face_id;
  share->face_id_b = b->face_id;
  share->tolerance = sheet_tol_of(cu);
  share->radius = 0.0f;
  BLI_strncpy(share->name, "sheet", sizeof(share->name));
  BLI_addtail(&cu->shared_edges, share);
}

static bool face_is_fillet(const Curve *cu, int face_id)
{
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.face_id == face_id) {
      return (face.flag & CU_SHEET_FACE_FILLET) != 0;
    }
  }
  return false;
}
