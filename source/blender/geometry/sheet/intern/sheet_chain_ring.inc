/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The fillet around a closed circular edge: the torus face, the imprint circle that replaces it, and the carrier row moved to meet it.
 * Part of sheet_chain.inc; included there in the order the code ran in.
 */
/** The circle through the samples of a closed edge. The axis follows the samples' direction. */
static bool ring_sweep_of(const Span<float3> pts, const float3 &origin, const float tol, FilletSweep &r_sw)
{
  const int n = int(pts.size());
  if (n < 6) {
    return false;
  }
  const float3 a = pts[0];
  const float3 b = pts[n / 3];
  const float3 c = pts[(2 * n) / 3];
  const float3 e1 = b - a;
  const float3 e2 = c - a;
  const float3 w = math::cross(e1, e2);
  if (math::length_squared(w) < 1.0e-20f) {
    return false;
  }
  const float3 center = a + math::cross(e2 * math::length_squared(e1) -
                                            e1 * math::length_squared(e2),
                                        w) /
                                (2.0f * math::length_squared(w));
  const float radius = math::distance(a, center);
  const float3 axis = math::normalize(w);
  for (const float3 &p : pts) {
    if (fabsf(math::distance(p, center) - radius) > tol ||
        fabsf(math::dot(p - center, axis)) > tol)
    {
      return false;
    }
  }
  r_sw.turn = true;
  r_sw.center = center;
  /* `w` is normal to the plane of the samples, the way they turn: a, then b, then c. */
  r_sw.dir = axis;
  r_sw.origin = origin;
  return true;
}

/**
 * Move one end of a carrier that is linear across `side`: the parameter across it, normalized,
 * runs over `lo` to `hi` of what it ran over before. Every UV on the carrier follows, as the
 * surface is the same map over another range. Fails, changing nothing, when the carrier is not
 * linear across, when it has parameter sides along that direction, or when a UV of another
 * edge would end up outside the carrier.
 */
static bool retarget_linear_carrier(Curve *cu,
                                    const int nu_index,
                                    const int side,
                                    const float lo,
                                    const float hi,
                                    const CurveSheetCurve *skip)
{
  Nurb *nu = nurb_at(cu, nu_index);
  if (!is_face_nurb(nu) || !(hi - lo > 1.0e-4f)) {
    return false;
  }
  /* The #Nurb of a plane or a cylinder moves too: the fillet still solves on the #Nurb. Its
   * points move along a linear direction, so it stays on the same surface and the carrier
   * keeps its kind. */
  /* Sides V0 and V1 lie at the ends of the v direction, U0 and U1 at the ends of u. */
  const int axis = (side == CU_SHEET_SIDE_V0 || side == CU_SHEET_SIDE_V1) ? 1 : 0;
  const bool linear = (axis == 0) ? (nu->pntsu == 2 && nu->orderu == 2 &&
                                     (nu->flagu & CU_NURB_CYCLIC) == 0) :
                                    (nu->pntsv == 2 && nu->orderv == 2 &&
                                     (nu->flagv & CU_NURB_CYCLIC) == 0);
  if (!linear) {
    return false;
  }
  const int pairs = (axis == 0) ? nu->pntsv : nu->pntsu;
  auto pair = [&](const int k, BPoint *&r_p0, BPoint *&r_p1) {
    r_p0 = (axis == 0) ? &nu->bp[k * 2] : &nu->bp[k];
    r_p1 = (axis == 0) ? &nu->bp[k * 2 + 1] : &nu->bp[nu->pntsu + k];
  };
  for (int k = 0; k < pairs; k++) {
    BPoint *p0, *p1;
    pair(k, p0, p1);
    if (p0->vec[3] != p1->vec[3]) {
      return false;
    }
  }
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.nu_index != nu_index || edge.side < 0) {
      continue;
    }
    const int edge_axis = (edge.side == CU_SHEET_SIDE_V0 || edge.side == CU_SHEET_SIDE_V1) ? 1 : 0;
    if (edge_axis != axis) {
      /* A side along the moved direction would need its span moved too. */
      return false;
    }
  }
  const float eps = 1.0e-4f;
  for (const CurveSheetCurve &curve : cu->sheet_curves) {
    if (&curve == skip) {
      continue;
    }
    for (int slot = 0; slot < 2; slot++) {
      const float *uv = curve_slot_uv(&curve, slot);
      const CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(&curve, slot));
      if (uv == nullptr || edge == nullptr || edge->nu_index != nu_index || edge->side >= 0) {
        continue;
      }
      for (int i = 0; i < curve.co_num; i++) {
        const float x = uv[i * 2 + axis];
        if (x < lo - eps || x > hi + eps) {
          return false;
        }
      }
    }
  }
  for (int k = 0; k < pairs; k++) {
    BPoint *p0, *p1;
    pair(k, p0, p1);
    const float3 a0(p0->vec), a1(p1->vec);
    copy_v3_v3(p0->vec, math::interpolate(a0, a1, lo));
    copy_v3_v3(p1->vec, math::interpolate(a0, a1, hi));
  }
  carrier_nurb_moved(cu, nu_index);
  auto remap = [&](float *uv) { uv[axis] = (uv[axis] - lo) / (hi - lo); };
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    for (int slot = 0; slot < 2; slot++) {
      float *uv = curve_slot_uv(&curve, slot);
      const CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(&curve, slot));
      if (uv == nullptr || edge == nullptr || edge->nu_index != nu_index) {
        continue;
      }
      for (int i = 0; i < curve.co_num; i++) {
        remap(&uv[i * 2]);
      }
    }
  }
  auto remap_nurb = [&](Nurb &cnu) {
    if (cnu.bp != nullptr) {
      for (int i = 0; i < cnu.pntsu * std::max(cnu.pntsv, 1); i++) {
        remap(cnu.bp[i].vec);
      }
    }
    if (cnu.bezt != nullptr) {
      for (int i = 0; i < cnu.pntsu; i++) {
        for (int k = 0; k < 3; k++) {
          remap(cnu.bezt[i].vec[k]);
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
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  return true;
}

static bool sheet_fillet_ring_roll(Object *ob,
                                   CurveSheetEdge *edge,
                                   float radius,
                                   bool chamfer,
                                   const char **r_err);

static bool sheet_fillet_ring(Object *ob,
                              CurveSheetEdge *edge,
                              const float radius,
                              const bool chamfer,
                              const bool numeric,
                              const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = sheet_tol_of(cu);
  const float stol = sheet_sample_tol(cu);
  const float flat = std::max(tol, stol);
  CurveSheetEdge *coedge[2] = {edge, edge_by_id(cu, edge->partner_edge_id)};
  CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
  if (coedge[1] == nullptr || curve == nullptr || coedge[1]->curve_id != edge->curve_id ||
      (curve->flag & CU_SHEET_CURVE_CLOSED) == 0)
  {
    *r_err = "The edge is not one closed curve shared by two faces";
    return false;
  }
  CurveSheetFace *face[2];
  Nurb *nu[2];
  for (int x = 0; x < 2; x++) {
    face[x] = face_by_id(cu, coedge[x]->face_id);
    nu[x] = (face[x] != nullptr) ? nurb_at(cu, face[x]->nu_index) : nullptr;
    if (!is_face_nurb(nu[x])) {
      *r_err = "The edge is not one closed curve shared by two faces";
      return false;
    }
  }
  if (face[0] == face[1]) {
    *r_err = "The edge is a seam of one face";
    return false;
  }
  if (numeric) {
    return sheet_fillet_ring_roll(ob, edge, radius, chamfer, r_err);
  }
  Vector<float3> pts;
  coedge_points(cu, edge, pts);
  /* Station zero on a vertex of a parameter side, so the corner of the fillet face meets the
   * corner of that carrier. */
  const CurveSheetEdge *at = (coedge[1]->side >= 0) ? coedge[1] : coedge[0];
  const CurveSheetVertex *corner = vert_by_id(cu, at->vert_a_id);
  const float3 origin = (corner != nullptr) ? float3(corner->co) : pts.first();
  FilletSweep sw;
  if (!coedge_ring_sweep(cu, edge, origin, std::max(flat, 2.0e-4f * curve_length(curve)), sw)) {
    /* No circle: the ball rolls around the edge. */
    return sheet_fillet_ring_roll(ob, edge, radius, chamfer, r_err);
  }
  const float len = curve_length(curve);
  FilletFaceSection fs[2];
  for (int x = 0; x < 2; x++) {
    if (!face_section(cu, face[x], sw, flat, fs[x])) {
      /* A face that does not turn around the axis of the circle: the ball rolls around. */
      return sheet_fillet_ring_roll(ob, edge, radius, chamfer, r_err);
    }
  }
  /* Which way each face leaves the edge, probed half way round: station zero sits on the
   * seam of a closed carrier, where a probe can land on either end of its parameter range.
   * The faces turn around the axis, so the direction found there turns back to station zero. */
  FilletSweep half = sw;
  half.origin = sw.carry(sw.origin, float(M_PI));
  const float3 t_half = half.tangent();
  float3 d[2];
  for (int x = 0; x < 2; x++) {
    FilletFaceSection fs_half;
    float3 d_half;
    if (!face_section(cu, face[x], half, flat, fs_half) ||
        !face_inward_dir(cu, face[x], nu[x], fs_half.normal, t_half, half.origin, len, d_half))
    {
      *r_err = "Could not tell which side of the edge its faces lie on";
      return false;
    }
    d[x] = sw.carry(sw.center + d_half, -float(M_PI)) - sw.center;
  }
  FilletSection sec;
  if (!fillet_solve_section(fs[0], fs[1], d[0], d[1], radius, chamfer, sec, r_err)) {
    return false;
  }
  for (int j = 0; j <= 8; j++) {
    if (sw.axis_distance(sw.origin + sec.at(float(j) / 8.0f)) <= flat) {
      *r_err = "The radius is too large for the round edge";
      return false;
    }
  }
  /* The spring on each face: v = 0 of the section on face 0, v = 1 on face 1. */
  constexpr int N = 64;
  auto spring = [&](const int x) {
    Vector<float3> co;
    const float3 p = sw.origin + sec.at(float(x));
    for (int k = 0; k <= N; k++) {
      co.append(sw.carry(p, 2.0f * float(M_PI) * float(k) / float(N)));
    }
    return co;
  };
  /* How each face takes its spring. */
  enum { RING_IMPRINT, RING_SIDE };
  int how[2];
  float side_lo[2] = {0.0f, 0.0f}, side_hi[2] = {1.0f, 1.0f};
  Vector<Vector<float2>> imprint_uv(2);
  for (int x = 0; x < 2; x++) {
    const Vector<float3> co = spring(x);
    if (coedge[x]->side < 0) {
      /* A closed imprint can only bound a face whose carrier it does not go around. */
      if ((nu[x]->flagu & CU_NURB_CYCLIC) != 0 || (nu[x]->flagv & CU_NURB_CYCLIC) != 0) {
        /* As the wall of an emboss on a sphere, ringed at both ends: the ball rolls around. */
        return sheet_fillet_ring_roll(ob, edge, radius, chamfer, r_err);
      }
      how[x] = RING_IMPRINT;
      NurbRegion region;
      region_add_face(cu, region, face[x]->face_id);
      float2 seed(0.5f);
      for (int k = 0; k < co.size(); k++) {
        float2 uv;
        if (project_point(nu[x], co[k], (k > 0) ? &seed : nullptr, stol, uv) > flat ||
            !region_contains(region, uv))
        {
          *r_err = "The radius is too large for the faces next to the edge";
          return false;
        }
        seed = uv;
        imprint_uv[x].append(uv);
      }
      continue;
    }
    how[x] = RING_SIDE;
    /* The spring has to be a parameter line of the carrier, parallel to the side. */
    const int side = coedge[x]->side;
    const int axis = (side == CU_SHEET_SIDE_V0 || side == CU_SHEET_SIDE_V1) ? 1 : 0;
    const bool at_one = side == CU_SHEET_SIDE_V1 || side == CU_SHEET_SIDE_U1;
    float f = 0.0f;
    float2 seed(0.5f);
    for (int k = 0; k < co.size(); k++) {
      float2 uv;
      if (project_point(nu[x], co[k], (k > 0) ? &seed : nullptr, stol, uv) > flat) {
        *r_err = "The radius is too large for the faces next to the edge";
        return false;
      }
      seed = uv;
      if (k == 0) {
        f = uv[axis];
      }
      else if (fabsf(uv[axis] - f) > 1.0e-3f) {
        /* A tapered wall's contact line is not one parameter: the height of the
         * band changes around the ring, so a fixed offset is not constant v.
         * The rolling ball builds that contact instead of cutting the carrier
         * on a parameter line. */
        return sheet_fillet_ring_roll(ob, edge, radius, chamfer, r_err);
      }
    }
    side_lo[x] = at_one ? 0.0f : f;
    side_hi[x] = at_one ? f : 1.0f;
  }

  /* The sides of the fillet face: v = 0 runs the way u does, v = 1 against it. A kept
   * parameter side has a direction of its own, so the fillet face runs the way that makes its
   * side run against it. */
  int flip = 0;
  for (int x = 0; x < 2; x++) {
    if (how[x] != RING_SIDE) {
      continue;
    }
    float u0, v0, u1, v1;
    side_uv_at(coedge[x]->side, 0.0f, u0, v0);
    side_uv_at(coedge[x]->side, 0.01f, u1, v1);
    float3 q0, q1;
    sheet_face_point(nu[x], u0, v0, q0);
    sheet_face_point(nu[x], u1, v1, q1);
    const float along = math::dot(q1 - q0, sw.speed(q0));
    /* The fillet side on face 0 runs with the sweep, the one on face 1 against it. */
    const int want = ((x == 0) == (along < 0.0f)) ? 1 : -1;
    if (flip != 0 && flip != want) {
      *r_err = "The faces of the round edge do not agree on its direction";
      return false;
    }
    flip = want;
  }
  if (flip < 0) {
    sw.dir = -sw.dir;
  }

  /* Changes start here. */
  for (int x = 0; x < 2; x++) {
    if (how[x] == RING_SIDE &&
        !retarget_linear_carrier(cu, face[x]->nu_index, coedge[x]->side, side_lo[x], side_hi[x], curve))
    {
      *r_err = "The fillet runs into another edge of the face next to the round edge";
      return false;
    }
  }
  const int old_verts[2] = {coedge[0]->vert_a_id, coedge[1]->vert_a_id};
  /* What the fillet face is made from. The release clears the curve and the coedges are freed
   * below, before the face gets its id. */
  const int old_edges[2] = {coedge[0]->edge_id, coedge[1]->edge_id};
  const int old_curve = coedge[0]->curve_id;
  curve_release(cu, coedge[0]);
  curve_release(cu, coedge[1]);
  for (int x = 0; x < 2; x++) {
    CurveSheetEdge *ce = coedge[x];
    if (how[x] == RING_SIDE) {
      ce->partner_edge_id = 0;
      ce->shared_edge_id = 0;
      ce->flag = short(ce->flag | CU_SHEET_EDGE_LAMINAR);
      ce->continuity = 1;
      continue;
    }
    /* The new imprint, on the samples of the spring taken the same way round again. */
    const Vector<float3> co = spring(x);
    CurveSheetVertex *v = vert_new(cu, co.first());
    CurveSheetEdge *ne = make_span_edge(
        cu, ce->loop_id, face[x]->face_id, face[x]->nu_index, v->vert_id, v->vert_id, 0);
    ne->loop_order = ce->loop_order;
    ne->continuity = 1;
    Vector<float2> uv(co.size());
    float2 seed(0.5f);
    for (int k = 0; k < co.size(); k++) {
      project_point(nu[x], co[k], (k > 0) ? &seed : nullptr, stol, uv[k]);
      seed = uv[k];
    }
    CurveSheetCurve *nc = curve_new(cu, co);
    curve_set_slot(nc, 0, ne, uv, false);
    nc->vert_a_id = nc->vert_b_id = v->vert_id;
    nc->flag |= CU_SHEET_CURVE_CLOSED;
    curve_measure(cu, nc);
    curve_set_spring(cu, nc, sw, sec, float(x));
    ne->surf_curve_id = sheet_pcurve(cu, ob, nu[x], [&]() {
      Vector<float> flat_uv;
      for (const float2 &p : uv) {
        flat_uv.append(p.x);
        flat_uv.append(p.y);
      }
      return flat_uv;
    }());
    sheet_unlink(cu, &cu->sheet_edges, ce);
    MEM_freeN(ce);
    coedge[x] = nullptr;
  }
  for (const int vert : old_verts) {
    bool used = false;
    for (const CurveSheetEdge &it : cu->sheet_edges) {
      used |= it.vert_a_id == vert || it.vert_b_id == vert;
    }
    if (!used) {
      if (CurveSheetVertex *v = vert_by_id(cu, vert)) {
        sheet_unlink(cu, &cu->sheet_verts, v);
        MEM_freeN(v);
      }
    }
  }

  /* The fillet face: closed around the axis as a rational circle in eight points, like a
   * cylinder carrier, the section across. */
  Nurb *fnu = ed_nurb_new_surface(8,
                                  sec.count,
                                  3,
                                  short(sec.count),
                                  CU_NURB_CYCLIC | CU_NURB_BEZIER,
                                  CU_NURB_ENDPOINT);
  if (fnu == nullptr) {
    *r_err = "Could not make the fillet face";
    return false;
  }
  const float wm = cosf(0.25f * float(M_PI));
  for (int j = 0; j < sec.count; j++) {
    const float3 p = sw.origin + sec.off[j];
    const float3 axis_point = sw.center + sw.dir * math::dot(p - sw.center, sw.dir);
    for (int i = 0; i < 8; i++) {
      const float3 q = sw.carry(p, 0.25f * float(M_PI) * float(i));
      BPoint &bp = fnu->bp[j * 8 + i];
      if (i % 2 == 0) {
        copy_v3_v3(bp.vec, q);
        bp.vec[3] = sec.weight[j];
      }
      else {
        copy_v3_v3(bp.vec, axis_point + (q - axis_point) / wm);
        bp.vec[3] = sec.weight[j] * wm;
      }
    }
  }
  BLI_addtail(&cu->nurb, fnu);
  CurveSheetFace *ff = MEM_callocN<CurveSheetFace>("CurveSheetFillet");
  ff->face_id = sheet_id(cu);
  sheet_delta_link_edge(cu, old_edges[0], old_edges[1], ff->face_id, chamfer ? SROLE_CHAMFER : SROLE_FILLET);
  sheet_delta_link(cu, old_curve, ff->face_id, SREL_GENERATED, chamfer ? SROLE_CHAMFER : SROLE_FILLET);
  ff->nu_index = nurb_index(cu, fnu);
  ff->tolerance = tol;
  ff->flag = CU_SHEET_FACE_FILLET;
  ff->role = CU_SURF_ROLE_FILLET;
  BLI_addtail(&cu->sheet_faces, ff);
  /* A torus around the axis; a cylinder, cone or plane for a chamfer. */
  carrier_set_fillet(cu, face_carrier(cu, ff), sw, sec);
  add_param_edges(cu, ff, fnu);
  for (CurveSheetEdge &e : cu->sheet_edges) {
    if (e.face_id == ff->face_id) {
      e.continuity = 1;
    }
  }
  sheet_rebuild(ob);
  /* The springs sewn on to parameter sides: the circles the ends of the section run on. */
  for (const CurveSheetEdge &e : cu->sheet_edges) {
    CurveSheetCurve *c = (e.face_id == ff->face_id) ? curve_by_id(cu, e.curve_id) : nullptr;
    if (c == nullptr || c->curve_kind != CU_SHEET_CURVE_KIND_UNKNOWN) {
      continue;
    }
    if (e.side == CU_SHEET_SIDE_V0 || e.side == CU_SHEET_SIDE_V1) {
      curve_set_spring(cu, c, sw, sec, (e.side == CU_SHEET_SIDE_V0) ? 0.0f : 1.0f);
    }
    else {
      curve_set_between(cu, c);
    }
  }
  for (const CurveSheetEdge &e : cu->sheet_edges) {
    if (e.face_id == ff->face_id && e.partner_edge_id == 0) {
      *r_err = "The fillet face did not sew to the faces of the edge";
      return false;
    }
  }
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Sheet check
 * \{ */

