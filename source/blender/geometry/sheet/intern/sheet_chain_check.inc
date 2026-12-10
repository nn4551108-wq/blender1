/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Measuring continuity of every shared edge on the exact surfaces.
 * Part of sheet_chain.inc; included there in the order the code ran in.
 */

/** \} */

/**
 * UV of a closed imprint once around a closed carrier, `n` pairs starting on its seam: the
 * parameter `axis` around is made continuous and put on 0 to 1, or 1 to 0 when it runs
 * backwards, its ends exactly on the seam.
 */
static void ring_unwrap(float *uv, const int n, const int axis)
{
  if (n < 2) {
    return;
  }
  for (int k = 1; k < n; k++) {
    float &cur = uv[k * 2 + axis];
    cur += floorf(uv[(k - 1) * 2 + axis] - cur + 0.5f);
  }
  const bool up = uv[(n - 1) * 2 + axis] > uv[axis];
  const float start = up ? 0.0f : 1.0f;
  const float shift = start - uv[axis];
  for (int k = 0; k < n; k++) {
    uv[k * 2 + axis] = std::clamp(uv[k * 2 + axis] + shift, 0.0f, 1.0f);
  }
  uv[axis] = start;
  uv[(n - 1) * 2 + axis] = 1.0f - start;
}

/**
 * A ring rolled around: the fillet face is closed around the edge, fitted through the sections
 * of the ball at its stations. Each face takes its spring as an imprint where it is not
 * closed around the edge, by moving the end row of a carrier that is linear across the edge
 * where the spring is a parameter line, or else as a closed imprint that replaces the edge on
 * a carrier closed along it, running once around from its seam.
 */
static bool sheet_fillet_ring_roll(Object *ob,
                                   CurveSheetEdge *edge,
                                   const float radius,
                                   const bool chamfer,
                                   const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = sheet_tol_of(cu);
  const float stol = sheet_sample_tol(cu);
  const float flat = std::max(tol, stol);
  CurveSheetEdge *coedge[2] = {edge, edge_by_id(cu, edge->partner_edge_id)};
  CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
  CurveSheetFace *face[2];
  Nurb *nu[2];
  for (int x = 0; x < 2; x++) {
    face[x] = face_by_id(cu, coedge[x]->face_id);
    nu[x] = nurb_at(cu, face[x]->nu_index);
  }
  Vector<float3> pts;
  coedge_points(cu, edge, pts);
  RollRail rail;
  rail.na = nu[0];
  rail.nb = nu[1];
  rail.radius = radius;
  rail.chamfer = chamfer;
  if (!roll_spine_init(cu, coedge[0], coedge[1], nu[0], nu[1], pts, rail.spine) ||
      !rail.spine.closed)
  {
    *r_err = "Could not follow the round edge on its faces";
    return false;
  }
  if (!roll_rail_init(cu, face[0], face[1], rail, r_err) ||
      !roll_march(rail, 0.0, rail.spine.length, r_err))
  {
    return false;
  }
  const double L = rail.spine.length;

  /* How each face takes its spring. */
  enum { RING_IMPRINT, RING_SIDE, RING_WRAP };
  int how[2];
  /* For a wrap: the parameter that runs around, closed. */
  int around[2] = {-1, -1};
  float side_lo[2] = {0.0f, 0.0f}, side_hi[2] = {1.0f, 1.0f};
  auto uv_of = [&](const RollSection &r, const int x) { return (x == 0) ? r.uv_a : r.uv_b; };
  for (int x = 0; x < 2; x++) {
    /* Which parameter the spring runs once around, if any. */
    double turn[2] = {0.0, 0.0};
    const int n = int(rail.sec.size());
    for (int k = 0; k < n; k++) {
      const double2 d = roll_uv_delta(nu[x], uv_of(rail.sec[k], x), uv_of(rail.sec[(k + 1) % n], x));
      turn[0] += d.x;
      turn[1] += d.y;
    }
    for (int axis = 0; axis < 2; axis++) {
      if (roll_cyclic(nu[x], axis) && fabs(fabs(turn[axis]) - 1.0) < 0.25) {
        around[x] = axis;
      }
    }
    const int side = coedge[x]->side;
    if (side < 0 && around[x] < 0) {
      if (roll_cyclic(nu[x], 0) || roll_cyclic(nu[x], 1)) {
        /* A closed carrier the spring does not go around: an imprint, as on an open one. */
      }
      how[x] = RING_IMPRINT;
      NurbRegion region;
      region_add_face(cu, region, face[x]->face_id);
      for (const RollSection &r : rail.sec) {
        const double2 uv = uv_of(r, x);
        if (!region_contains(region, float2(float(uv.x), float(uv.y)))) {
          *r_err = "The radius is too large for the faces next to the edge";
          return false;
        }
      }
      continue;
    }
    if (side >= 0) {
      /* A parameter side of a carrier linear across it, with the spring on one parameter line,
       * moves its end row. */
      const int across = (side == CU_SHEET_SIDE_V0 || side == CU_SHEET_SIDE_V1) ? 1 : 0;
      const bool at_one = side == CU_SHEET_SIDE_V1 || side == CU_SHEET_SIDE_U1;
      const double f = (across == 0) ? uv_of(rail.sec.first(), x).x : uv_of(rail.sec.first(), x).y;
      bool line = roll_linear(nu[x], across) && !roll_cyclic(nu[x], across);
      for (const RollSection &r : rail.sec) {
        const double2 uv = uv_of(r, x);
        line = line && fabs(((across == 0) ? uv.x : uv.y) - f) <= 1.0e-4;
      }
      if (line && f > 0.0 && f < 1.0) {
        how[x] = RING_SIDE;
        side_lo[x] = at_one ? 0.0f : float(f);
        side_hi[x] = at_one ? float(f) : 1.0f;
        continue;
      }
    }
    if (around[x] < 0) {
      *r_err = "The fillet does not run around the face next to the round edge";
      return false;
    }
    /* A closed imprint once around: the spring has to stay inside the face, clear of its other
     * edges. */
    how[x] = RING_WRAP;
    const int across = 1 - around[x];
    for (const RollSection &r : rail.sec) {
      const double2 uv = uv_of(r, x);
      const double q = (across == 0) ? uv.x : uv.y;
      if (!roll_cyclic(nu[x], across) && (q <= 1.0e-4 || q >= 1.0 - 1.0e-4)) {
        *r_err = "The radius is too large for the faces next to the edge";
        return false;
      }
    }
    for (const CurveSheetEdge &other : cu->sheet_edges) {
      if (other.face_id != face[x]->face_id || &other == coedge[x]) {
        continue;
      }
      for (int k = 0; k < rail.sec.size(); k += 4) {
        const float3 p = f3((x == 0) ? rail.sec[k].ta : rail.sec[k].tb);
        if (coedge_distance(cu, &other, p) <= flat) {
          *r_err = "The radius is too large for the faces next to the edge";
          return false;
        }
      }
    }
  }

  /* The seam of the fillet face: where a face that takes the spring as a closed imprint, or
   * as a parameter side of a closed carrier, has its own seam, so both start there. */
  int seam_face = -1;
  for (int x = 0; x < 2 && seam_face < 0; x++) {
    if (how[x] == RING_WRAP) {
      seam_face = x;
    }
  }
  for (int x = 0; x < 2 && seam_face < 0; x++) {
    if (how[x] == RING_SIDE) {
      const int along = (coedge[x]->side == CU_SHEET_SIDE_V0 || coedge[x]->side == CU_SHEET_SIDE_V1) ? 0 : 1;
      if (roll_cyclic(nu[x], along)) {
        seam_face = x;
        around[x] = along;
      }
    }
  }
  if (seam_face >= 0) {
    const int x = seam_face;
    const int axis = around[x];
    auto param = [&](const RollSection &r) { return (axis == 0) ? uv_of(r, x).x : uv_of(r, x).y; };
    const int n = int(rail.sec.size());
    int jump = -1;
    for (int k = 0; k < n && jump < 0; k++) {
      if (fabs(param(rail.sec[(k + 1) % n]) - param(rail.sec[k])) > 0.5) {
        jump = k;
      }
    }
    if (jump < 0) {
      *r_err = "The fillet does not run around the face next to the round edge";
      return false;
    }
    /* Between stations `jump` and the next the parameter wraps: find where it is zero. */
    const RollSection &ra = rail.sec[jump];
    const RollSection &rb = rail.sec[(jump + 1) % n];
    const double pa = param(ra);
    double a = ra.s, b = rb.s;
    if (b < a) {
      b += L;
    }
    RollSection seam = ra;
    for (int iter = 0; iter < 40; iter++) {
      const double m = 0.5 * (a + b);
      RollSection t = seam;
      if (!rail.solve(m, t)) {
        /* The wrap sits on the rational seam, where one sample will not converge.
         * The station already in hand is on one side of that wrap. */
        seam = ra;
        break;
      }
      /* On the side of the jump the first station is on. */
      if ((param(t) > 0.5) == (pa > 0.5)) {
        a = m;
        seam = t;
      }
      else {
        b = m;
      }
    }
    rail.solve(b, seam);
    /* The stations from the seam once around. */
    Vector<RollSection> around_sec;
    around_sec.append(seam);
    for (int k = 1; k <= n; k++) {
      RollSection r = rail.sec[(jump + k) % n];
      while (r.s <= seam.s) {
        r.s += L;
      }
      if (r.s - seam.s > 1.0e-9 * L && r.s - seam.s < L * (1.0 - 1.0e-9)) {
        around_sec.append(r);
      }
    }
    rail.sec = std::move(around_sec);
  }

  /* Each face keeps the direction of its edge: on face 0 the spring runs the way the stations
   * do, on face 1 against them. The sides of the fillet face run against those: v = 0 runs the
   * way u does and v = 1 against it, so u runs against the stations. */
  const bool reverse = true;
  auto spring_order = [&](const int x) {
    Vector<RollSection> order(rail.sec.as_span());
    if (x == 1) {
      std::reverse(order.begin() + 1, order.end());
    }
    return order;
  };

  /* Changes start here. */
  float fit_error = 0.0f;
  Nurb *fnu = roll_fillet_nurb(rail, 0.0, L, fit_error, r_err, reverse);
  if (fnu == nullptr) {
    return false;
  }
  for (int x = 0; x < 2; x++) {
    if (how[x] == RING_SIDE &&
        !retarget_linear_carrier(cu, face[x]->nu_index, coedge[x]->side, side_lo[x], side_hi[x], curve))
    {
      BKE_nurb_free(fnu);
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
  int wrap_edge[2] = {0, 0};
  for (int x = 0; x < 2; x++) {
    CurveSheetEdge *ce = coedge[x];
    if (how[x] == RING_SIDE) {
      ce->partner_edge_id = 0;
      ce->shared_edge_id = 0;
      ce->flag = short(ce->flag | CU_SHEET_EDGE_LAMINAR);
      ce->continuity = chamfer ? 0 : 1;
      continue;
    }
    /* The new imprint: the spring, the way the edge ran on this face, closed. */
    Vector<float3> co;
    Vector<float2> uv;
    for (const RollSection &r : spring_order(x)) {
      co.append(f3((x == 0) ? r.ta : r.tb));
      const double2 p = uv_of(r, x);
      uv.append(float2(float(p.x), float(p.y)));
    }
    co.append(co.first());
    uv.append(uv.first());
    if (how[x] == RING_WRAP) {
      ring_unwrap(&uv.first().x, int(uv.size()), around[x]);
    }
    CurveSheetVertex *v = vert_new(cu, co.first());
    CurveSheetEdge *ne = make_span_edge(
        cu, ce->loop_id, face[x]->face_id, face[x]->nu_index, v->vert_id, v->vert_id, 0);
    ne->loop_order = ce->loop_order;
    ne->continuity = chamfer ? 0 : 1;
    CurveSheetCurve *nc = curve_new(cu, co);
    curve_set_slot(nc, 0, ne, uv, false);
    nc->vert_a_id = nc->vert_b_id = v->vert_id;
    nc->flag |= CU_SHEET_CURVE_CLOSED;
    curve_measure(cu, nc);
    curve_set_free(nc, fit_error + stol, 0);
    ne->surf_curve_id = sheet_pcurve(cu, ob, nu[x], [&]() {
      Vector<float> flat_uv;
      for (const float2 &p : uv) {
        flat_uv.append(p.x);
        flat_uv.append(p.y);
      }
      return flat_uv;
    }());
    if (how[x] == RING_WRAP) {
      wrap_edge[x] = ne->edge_id;
    }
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
  carrier_set_free(cu, face_carrier(cu, ff), fit_error);
  add_param_edges(cu, ff, fnu);
  for (CurveSheetEdge &e : cu->sheet_edges) {
    if (e.face_id == ff->face_id) {
      e.continuity = chamfer ? 0 : 1;
    }
  }
  sheet_rebuild(ob);
  /* Sewing takes the curve of the fillet face side and projects it onto the face: a closed
   * imprint once around has to run from one end of its parameter to the other again. */
  bool resync = false;
  for (int x = 0; x < 2; x++) {
    CurveSheetEdge *we = edge_by_id(cu, wrap_edge[x]);
    CurveSheetCurve *wc = (we != nullptr) ? curve_by_id(cu, we->curve_id) : nullptr;
    const int slot = (wc != nullptr) ? curve_slot_of(wc, we->edge_id) : -1;
    float *uv = (slot >= 0) ? curve_slot_uv(wc, slot) : nullptr;
    if (uv == nullptr || wc->co_num < 2) {
      continue;
    }
    ring_unwrap(uv, wc->co_num, around[x]);
    resync = true;
  }
  for (const CurveSheetEdge &e : cu->sheet_edges) {
    if (e.face_id == ff->face_id) {
      if (e.partner_edge_id == 0) {
        *r_err = "The fillet face did not sew to the faces of the edge";
        return false;
      }
      if (CurveSheetCurve *c = curve_by_id(cu, e.curve_id)) {
        curve_set_free(c, fit_error + stol, 0);
      }
    }
  }
  if (resync) {
    sheet_sync_trims(ob, cu);
  }
  return true;
}
