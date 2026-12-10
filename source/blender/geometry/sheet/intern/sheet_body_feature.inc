/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Building the feature edges of a sheet for drawing.
 * Part of sheet_kernel.cc; included there in the order the bodies ran in.
 */

static bool feature_boundary_point(Nurb *nu, int side, float t, float p[3])
{
  if (nu == nullptr || nu->bp == nullptr) {
    return false;
  }
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
  /* Same walk as #side_uv_at, so the loop runs counterclockwise in UV: V1 and U0 go
   * backwards along their parameter. */
  float s = 0.0f, w = 0.0f;
  side_uv_at(side, clamp_f(t, 0.0f, 1.0f), s, w);
  const float u = umin + (umax - umin) * s;
  const float v = vmin + (vmax - vmin) * w;
  float du[3], dv[3], duu[3], duv[3], dvv[3];
  BKE_nurb_eval_surface(nu, u, v, p, du, dv, duu, duv, dvv);
  return true;
}

static CurveSheetFace *feature_face_new(Curve *cu, int nu_index, CurveSheetLoop **r_loop)
{
  CurveSheetFace *face = MEM_callocN<CurveSheetFace>(__func__);
  face->face_id = sheet_id(cu);
  sheet_delta_root(cu, face->face_id);
  face->nu_index = nu_index;
  face->tolerance = sheet_tol_of(cu);
  BLI_addtail(&cu->sheet_faces, face);
  CurveSheetLoop *loop = MEM_callocN<CurveSheetLoop>(__func__);
  loop->loop_id = sheet_id(cu);
  loop->face_id = face->face_id;
  loop->kind = CU_SHEET_LOOP_OUTER;
  BLI_addtail(&cu->sheet_loops, loop);
  *r_loop = loop;
  return face;
}

static CurveSheetEdge *feature_edge_new(Curve *cu,
                                        CurveSheetFace *face,
                                        CurveSheetLoop *loop,
                                        Nurb *nu,
                                        int nu_index,
                                        int side,
                                        float t_a,
                                        float t_b)
{
  float a[3], b[3];
  if (!feature_boundary_point(nu, side, t_a, a) || !feature_boundary_point(nu, side, t_b, b)) {
    return nullptr;
  }
  const float tol = sheet_tol_of(cu);
  CurveSheetEdge *edge = MEM_callocN<CurveSheetEdge>(__func__);
  edge->edge_id = sheet_id(cu);
  edge->loop_id = loop->loop_id;
  edge->face_id = face->face_id;
  edge->nu_index = nu_index;
  edge->side = short(side);
  edge->flag = CU_SHEET_EDGE_LAMINAR;
  edge->tolerance = tol;
  edge->continuity = 1;
  copy_v3_v3(edge->a, a);
  copy_v3_v3(edge->b, b);
  edge->vert_a_id = vert_find_or_add(cu, a, tol);
  edge->vert_b_id = vert_find_or_add(cu, b, tol);
  BLI_addtail(&cu->sheet_edges, edge);
  return edge;
}

void ed_sheet_feature_loops(Object *ob, int side_count, Span<int> loop_sizes)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr || side_count < 1) {
    return;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (BLI_listbase_count(&cu->nurb) < side_count + 2) {
    return;
  }
  BKE_curve_sheet_clear(cu);
  /* Every element is gone at once, without going through the primitives: start from nothing. */
  sheet_delta_begin(cu);
  clear_sheet_shares(cu);

  Vector<Nurb *> sides;
  Nurb *caps[2] = {nullptr, nullptr};
  int cap_index[2] = {-1, -1};
  int index = 0;
  int cap_n = 0;
  for (Nurb &nu : cu->nurb) {
    if (index < side_count) {
      sides.append(&nu);
    }
    else if (cap_n < 2) {
      caps[cap_n] = &nu;
      cap_index[cap_n] = index;
      cap_n++;
    }
    index++;
  }
  /* Which loop of the caps each wall bounds: 0 is the outside, the others are holes. */
  Vector<int> wall_loop(side_count, 0);
  {
    int at = 0;
    for (int l = 0; l < int(loop_sizes.size()); l++) {
      for (int k = 0; k < loop_sizes[l] && at < side_count; k++) {
        wall_loop[at++] = l;
      }
    }
  }
  struct SideEdge {
    CurveSheetEdge *v0;
    CurveSheetEdge *v1;
  };
  Vector<SideEdge> ends;
  for (int i = 0; i < side_count; i++) {
    CurveSheetLoop *loop = nullptr;
    CurveSheetFace *face = feature_face_new(cu, i, &loop);
    /* A rail of a closed wall is the whole closed side: one coedge from its seam
     * vertex back to it. */
    SideEdge end;
    end.v0 = feature_edge_new(cu, face, loop, sides[i], i, CU_SHEET_SIDE_V0, 0.0f, 1.0f);
    end.v1 = feature_edge_new(cu, face, loop, sides[i], i, CU_SHEET_SIDE_V1, 0.0f, 1.0f);
    /* A wall that is a whole loop by itself, a circle, closes on itself and has no ends. */
    const bool closed_wall = sides[i] != nullptr && (sides[i]->flagu & CU_NURB_CYCLIC) != 0;
    if (!closed_wall) {
      feature_edge_new(cu, face, loop, sides[i], i, CU_SHEET_SIDE_U0, 0.0f, 1.0f);
      feature_edge_new(cu, face, loop, sides[i], i, CU_SHEET_SIDE_U1, 0.0f, 1.0f);
    }
    ends.append(end);
  }
  for (int cap = 0; cap < cap_n; cap++) {
    CurveSheetLoop *loop = nullptr;
    CurveSheetFace *face = feature_face_new(cu, cap_index[cap], &loop);
    /* An untrimmed cap is bounded by its own parameter sides. Copies of the wall
     * rails would carry the wall's nu_index and side, so every UV lookup on the cap
     * (outline, inside point, imprint split) would read the wrong surface. */
    if (BLI_listbase_is_empty(&caps[cap]->trims)) {
      sheet_unlink(cu, &cu->sheet_loops, loop);
      MEM_freeN(loop);
      add_param_edges(cu, face, caps[cap]);
      continue;
    }
    /* A trimmed cap is bounded by the wall rails. Its coedges are trim edges of the
     * cap on the curves of those rails, so cap and wall share one boundary. The trim
     * the cap came with is written again from that loop. */
    const float stol = sheet_sample_tol(cu);
    CurveSheetLoop *outer_loop = loop;
    Vector<CurveSheetLoop *> hole_loops;
    for (int wall = 0; wall < ends.size(); wall++) {
      const SideEdge &end = ends[wall];
      CurveSheetEdge *src = (cap == 1) ? end.v1 : end.v0;
      if (src == nullptr) {
        continue;
      }
      loop = outer_loop;
      if (wall_loop[wall] > 0) {
        const int h = wall_loop[wall] - 1;
        while (hole_loops.size() <= h) {
          CurveSheetLoop *hole = MEM_callocN<CurveSheetLoop>(__func__);
          hole->loop_id = sheet_id(cu);
          hole->face_id = face->face_id;
          hole->kind = CU_SHEET_LOOP_HOLE;
          BLI_addtail(&cu->sheet_loops, hole);
          hole_loops.append(hole);
        }
        loop = hole_loops[h];
      }
      CurveSheetCurve *curve = curve_by_id(cu, src->curve_id);
      if (curve == nullptr) {
        curve = curve_from_coedge(cu, src, stol);
      }
      CurveSheetEdge *edge = MEM_callocN<CurveSheetEdge>(__func__);
      edge->edge_id = sheet_id(cu);
      edge->loop_id = loop->loop_id;
      edge->face_id = face->face_id;
      edge->nu_index = cap_index[cap];
      edge->side = -1;
      edge->flag = CU_SHEET_EDGE_LAMINAR;
      edge->tolerance = src->tolerance;
      edge->continuity = 1;
      copy_v3_v3(edge->a, src->b);
      copy_v3_v3(edge->b, src->a);
      edge->vert_a_id = src->vert_b_id;
      edge->vert_b_id = src->vert_a_id;
      BLI_addtail(&cu->sheet_edges, edge);
      curve_attach(cu, curve, 1, edge, stol);
      /* The rail of a closed wall has no chord to tell its direction. The cap runs
       * the shared edge against the wall, as the two sides of an edge of a solid do. */
      edge->reversed = src->reversed ? 0 : 1;
      make_share(cu, ob, src, edge);
    }
    for (NurbTrim &nt : listbase_typed<NurbTrim>(caps[cap]->trims).items_mutable()) {
      if (nt.owner_id == 0) {
        BLI_remlink(&caps[cap]->trims, &nt);
        BKE_nurbTrim_free(&nt);
      }
    }
    BKE_nurbs_cached_UV_mesh_clear(caps[cap], true);
  }
  sheet_refresh_geometry(cu);
  sheet_sew(ob);
  sheet_assign_kind(cu);
  sheet_sync_trims(ob, cu);
  sheet_delta_stage(ob, "feature");
}
