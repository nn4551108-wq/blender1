/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * A fillet whose radius changes linearly along a straight edge between two planes (K5 of
 * memo/solid_feature_kernel_plan.md).
 *
 * In the plane square to the edge at each point the section is the circular arc of that radius
 * tangent to both planes. With the radius linear along the edge, the tangent points, the edge
 * point and the centre all move linearly, and the arc's sweep is the same everywhere: the face is
 * exactly the rational patch quadratic across (tangent point, edge point, tangent point, the middle
 * weighted by the cosine of half the sweep) and linear along, an oblique circular cone. Along each
 * tangent line both of its directions lie in that plane, so it meets the planes tangentially.
 *
 * The fillet of the larger radius is made first, as any fillet is: that gives the faces and edges.
 * Its face then takes the varying patch, the two tangent lines and the end arcs move to where the
 * law puts them, and the edges at their ends run along their planes to the new corners. So far
 * the edge has to end on planes square to it, where the end sections lie in those planes.
 * Part of sheet_kernel.inc; included before the operator that calls it.
 */

/** The cross-section area the fillet takes off a convex edge between planes whose outward
 * normals are `sweep` apart, for a unit radius: the kite between the edge and the arc's centre
 * less the sector. */
static double vary_cut_area(const double sweep)
{
  return tan(0.5 * sweep) - 0.5 * sweep;
}

struct VariableFilletPlan {
  int edge_id = 0;
  int partner_id = 0;
  int face_id[2] = {0, 0};
  int cap_face[2] = {0, 0};
  int vert_id[2] = {0, 0};
  float3 end[2];
  float3 na, nb, dir;
  float r[2] = {0.0f, 0.0f};
  float length = 0.0f;
  float kk = 0.0f;
  double sweep = 0.0;
};

static constexpr const char *variable_fillet_support =
    "Variable radius works on straight convex edges between two planes ending on planes "
    "square to them, so far";

/** Read every geometric prerequisite without changing the body. */
static bool sheet_fillet_variable_prepare(Curve *cu,
                                          const int edge_id,
                                          const float r0_in,
                                          const float r1_in,
                                          const float3 *along,
                                          VariableFilletPlan &plan,
                                          const char **r_err)
{
  const char *cannot = variable_fillet_support;
  const float tol = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  CurveSheetEdge *edge = edge_by_id(cu, edge_id);
  CurveSheetEdge *partner = (edge != nullptr) ? edge_by_id(cu, edge->partner_edge_id) : nullptr;
  if (edge == nullptr || partner == nullptr || edge->vert_a_id == edge->vert_b_id ||
      !(r0_in > 0.0f) || !(r1_in > 0.0f) || !std::isfinite(r0_in) || !std::isfinite(r1_in) ||
      (along != nullptr &&
       (!std::isfinite(along->x) || !std::isfinite(along->y) || !std::isfinite(along->z))))
  {
    *r_err = cannot;
    return false;
  }
  CurveSheetFace *fa = face_by_id(cu, edge->face_id);
  CurveSheetFace *fb = face_by_id(cu, partner->face_id);
  KPlane pa, pb;
  if (fa == nullptr || fb == nullptr || !k_read_plane(face_carrier(cu, fa), pa) || pa.cylinder ||
      !k_read_plane(face_carrier(cu, fb), pb) || pb.cylinder)
  {
    *r_err = cannot;
    return false;
  }
  const float3 na = k_outward(cu, fa, pa.n);
  const float3 nb = k_outward(cu, fb, pb.n);
  int vert_id[2] = {edge->vert_a_id, edge->vert_b_id};
  const CurveSheetVertex *va = vert_by_id(cu, vert_id[0]);
  const CurveSheetVertex *vb = vert_by_id(cu, vert_id[1]);
  if (va == nullptr || vb == nullptr) {
    *r_err = "A variable edge law has a missing endpoint";
    return false;
  }
  float3 end[2] = {float3(va->co), float3(vb->co)};
  if (along != nullptr && math::dot(end[1] - end[0], *along) < 0.0f) {
    std::swap(vert_id[0], vert_id[1]);
    std::swap(end[0], end[1]);
  }
  const float r[2] = {r0_in, r1_in};
  const float length = math::distance(end[0], end[1]);
  const float3 dir = (end[1] - end[0]) / std::max(length, 1.0e-12f);
  /* Straight, and convex: each face leans away from the other's outward side. */
  const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
  for (int i = 0; curve != nullptr && curve->co != nullptr && i < curve->co_num; i++) {
    float t = 0.0f;
    if (seg_param(end[0], end[1], &curve->co[size_t(i) * 3], &t) > tol) {
      *r_err = cannot;
      return false;
    }
  }
  float inside_a[3], inside_b[3];
  face_inside_point(cu, fa->face_id, inside_a);
  face_inside_point(cu, fb->face_id, inside_b);
  const float3 mid = (end[0] + end[1]) * 0.5f;
  if (math::dot(na, float3(inside_b) - mid) > -tol || math::dot(nb, float3(inside_a) - mid) > -tol)
  {
    *r_err = cannot;
    return false;
  }
  /* Three faces at each end, the third a plane square to the edge. */
  int cap_face[2] = {0, 0};
  for (int k = 0; k < 2; k++) {
    Set<int> around;
    for (const CurveSheetEdge &e : cu->sheet_edges) {
      if (e.vert_a_id == vert_id[k] || e.vert_b_id == vert_id[k]) {
        around.add(e.face_id);
      }
    }
    around.remove(fa->face_id);
    around.remove(fb->face_id);
    if (around.size() != 1) {
      *r_err = cannot;
      return false;
    }
    cap_face[k] = *around.begin();
    KPlane cap;
    if (!k_read_plane(face_carrier(cu, face_by_id(cu, cap_face[k])), cap) || cap.cylinder ||
        fabsf(math::dot(cap.n, dir)) < 1.0f - 1.0e-4f)
    {
      *r_err = cannot;
      return false;
    }
  }
  const float kk = math::dot(na, nb);
  const double sweep = acos(std::clamp(double(kk), -1.0, 1.0));
  if (length <= tol || !std::isfinite(sweep) || 1.0f + kk <= 1.0e-6f) {
    *r_err = cannot;
    return false;
  }
  plan.edge_id = edge->edge_id;
  plan.partner_id = partner->edge_id;
  plan.na = na;
  plan.nb = nb;
  plan.dir = dir;
  plan.kk = kk;
  plan.length = length;
  plan.sweep = sweep;
  plan.face_id[0] = fa->face_id;
  plan.face_id[1] = fb->face_id;
  for (int k = 0; k < 2; k++) {
    plan.cap_face[k] = cap_face[k];
    plan.vert_id[k] = vert_id[k];
    plan.end[k] = end[k];
    plan.r[k] = r[k];
  }
  return true;
}

/**
 * Round one straight edge with a linear law. Its start follows `along`, or the named coedge
 * when `along` is zero. The sheet is unchanged on failure.
 */
bool sheet_fillet_variable(Object *ob,
                           const int edge_id,
                           const float r0_in,
                           const float r1_in,
                           const float3 *along,
                           float3 *r_along,
                           const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  VariableFilletPlan plan;
  if (!sheet_fillet_variable_prepare(cu, edge_id, r0_in, r1_in, along, plan, r_err)) {
    return false;
  }
  const char *cannot = variable_fillet_support;
  CurveSheetFace *fa = face_by_id(cu, plan.face_id[0]);
  CurveSheetFace *fb = face_by_id(cu, plan.face_id[1]);
  const auto &cap_face = plan.cap_face;
  const auto &end = plan.end;
  const auto &r = plan.r;
  const float3 &na = plan.na, &nb = plan.nb, &dir = plan.dir;
  const float kk = plan.kk, length = plan.length;
  const double sweep = plan.sweep;
  double before = 0.0;
  if (!sheet_mass_volume(cu, before)) {
    *r_err = cannot;
    return false;
  }
  const double want = before - double(length) * vary_cut_area(sweep) *
                                   (double(r[0]) * r[0] + double(r[0]) * r[1] +
                                    double(r[1]) * r[1]) /
                                   3.0;

  const SheetLocalResult result = sheet_local_commit(ob, [&](Curve * /*snapshot*/, SheetLocalCheck &frame) {
    frame.name = "vary";
    frame.solid = true;
    frame.has_volume = true;
    frame.volume = want;
    frame.why = "The variable fillet did not close";
    Set<int> faces_before;
    for (const CurveSheetFace &face : cu->sheet_faces) {
      faces_before.add(face.face_id);
    }

    /* The fillet of the larger radius: its faces and edges are the ones the varying one has. */
    FilletOpts opts;
    opts.radius = std::max(r[0], r[1]);
    opts.tangent_chain = false;
    const Vector<int> todo = fillet_todo(cu, edge_id);
    const FilletResult made = sheet_fillet_apply(ob, todo, opts);
    cu = id_cast<Curve *>(ob->data);
    if (made.made == 0) {
      return SheetLocalResult::failed(made.why);
    }
    CurveSheetFace *round = nullptr;
    for (CurveSheetFace &face : cu->sheet_faces) {
      if (!faces_before.contains(face.face_id)) {
        if (round != nullptr) {
          return SheetLocalResult::failed(cannot);
        }
        round = &face;
      }
    }
    if (round == nullptr) {
      return SheetLocalResult::failed(cannot);
    }

    /* Where the law puts the section at each end: the centre, and the tangent points on A and B. */
    float3 centre[2], on_a[2], on_b[2];
    for (int k = 0; k < 2; k++) {
      centre[k] = end[k] - (na + nb) * (r[k] / (1.0f + kk));
      on_a[k] = centre[k] + na * r[k];
      on_b[k] = centre[k] + nb * r[k];
    }
    /* The round's edges by the face across them, and its corners by the two edges they join. */
    auto end_of = [&](const float3 &p) {
      return (math::dot(p - end[0], dir) < 0.5f * length) ? 0 : 1;
    };
    enum { SIDE_A = 0, SIDE_B = 1, END_0 = 2, END_1 = 3 };
    int round_curve[4] = {0, 0, 0, 0};
    Map<int, float3> moves;
    for (const CurveSheetEdge &e : cu->sheet_edges) {
      if (e.face_id != round->face_id) {
        continue;
      }
      const CurveSheetEdge *across = edge_by_id(cu, e.partner_edge_id);
      const CurveSheetVertex *va = vert_by_id(cu, e.vert_a_id);
      const CurveSheetVertex *vb = vert_by_id(cu, e.vert_b_id);
      if (across == nullptr || va == nullptr || vb == nullptr) {
        return SheetLocalResult::failed(cannot);
      }
      int which = -1;
      if (across->face_id == fa->face_id) {
        which = SIDE_A;
      }
      else if (across->face_id == fb->face_id) {
        which = SIDE_B;
      }
      else if (across->face_id == cap_face[0] || across->face_id == cap_face[1]) {
        which = (across->face_id == cap_face[0]) ? END_0 : END_1;
      }
      if (which < 0 || round_curve[which] != 0) {
        return SheetLocalResult::failed(cannot);
      }
      round_curve[which] = e.curve_id;
      if (which == SIDE_A || which == SIDE_B) {
        for (const CurveSheetVertex *v : {va, vb}) {
          const int k = end_of(float3(v->co));
          moves.add_overwrite(v->vert_id, (which == SIDE_A) ? on_a[k] : on_b[k]);
        }
      }
    }
    if (ELEM(0, round_curve[0], round_curve[1], round_curve[2], round_curve[3]) ||
        moves.size() != 4)
    {
      return SheetLocalResult::failed(cannot);
    }
    for (const auto item : moves.items()) {
      vert_set(vert_by_id(cu, item.key), item.value);
    }

    /* The round's face is the varying patch, its normal on the side the old one's was. */
    Nurb *nu = nurb_at(cu, round->nu_index);
    if (!is_face_nurb(nu)) {
      return SheetLocalResult::failed(cannot);
    }
    auto normal_at_middle = [&](const Nurb *n) {
      float p0[3], p1[3], q0[3], q1[3];
      sheet_face_point(n, 0.45f, 0.5f, p0);
      sheet_face_point(n, 0.55f, 0.5f, p1);
      sheet_face_point(n, 0.5f, 0.45f, q0);
      sheet_face_point(n, 0.5f, 0.55f, q1);
      return math::cross(float3(p1) - float3(p0), float3(q1) - float3(q0));
    };
    const float3 n_old = normal_at_middle(nu);
    const float w = cosf(0.5f * float(sweep));
    auto build = [&](const bool flip) {
      BPoint *bp = MEM_calloc_arrayN<BPoint>(6, "VaryFilletPatch");
      for (int k = 0; k < 2; k++) {
        const float3 row[3] = {flip ? on_b[k] : on_a[k], end[k], flip ? on_a[k] : on_b[k]};
        for (int u = 0; u < 3; u++) {
          BPoint &p = bp[k * 3 + u];
          p = nu->bp[0];
          copy_v3_v3(p.vec, row[u]);
          p.vec[3] = (u == 1) ? w : 1.0f;
        }
      }
      MEM_freeN(nu->bp);
      nu->bp = bp;
      nu->type = CU_NURBS;
      nu->pntsu = 3;
      nu->pntsv = 2;
      nu->orderu = 3;
      nu->orderv = 2;
      nu->flagu = CU_NURB_ENDPOINT;
      nu->flagv = CU_NURB_ENDPOINT;
      MEM_SAFE_FREE(nu->knotsu);
      MEM_SAFE_FREE(nu->knotsv);
      BKE_nurb_knot_calc_u(nu);
      BKE_nurb_knot_calc_v(nu);
      BKE_nurbs_cached_UV_mesh_clear(nu, true);
    };
    build(false);
    if (math::dot(normal_at_middle(nu), n_old) < 0.0f) {
      build(true);
    }
    if (CurveSheetCarrier *carrier = face_carrier(cu, round)) {
      carrier_clear(carrier);
      carrier->kind = CU_SHEET_CARRIER_NURBS;
      carrier->tol = sheet_tol_of(cu);
    }

    /* The curves: the tangent lines straight between their new ends, the end arcs on their
     * circles, and every other edge at a moved corner the meeting of its two planes. */
    Set<int> written;
    for (CurveSheetCurve &c : cu->sheet_curves) {
      const bool own = ELEM(c.curve_id, round_curve[0], round_curve[1], round_curve[2], round_curve[3]);
      if (!own && !moves.contains(c.vert_a_id) && !moves.contains(c.vert_b_id)) {
        continue;
      }
      const CurveSheetVertex *ca = vert_by_id(cu, c.vert_a_id);
      const CurveSheetVertex *cb = vert_by_id(cu, c.vert_b_id);
      if (ca == nullptr || cb == nullptr) {
        return SheetLocalResult::failed(cannot);
      }
      const float3 a(ca->co), b(cb->co);
      const int n = std::max(c.co_num, 9);
      Vector<float3> co;
      if (c.curve_id == round_curve[END_0] || c.curve_id == round_curve[END_1]) {
        const int k = (c.curve_id == round_curve[END_0]) ? 0 : 1;
        const float3 da = math::normalize(a - centre[k]);
        const float3 db = math::normalize(b - centre[k]);
        const float angle = acosf(std::clamp(math::dot(da, db), -1.0f, 1.0f));
        for (int i = 0; i < n; i++) {
          const float t = float(i) / float(n - 1);
          const float s = sinf(angle);
          const float3 d = (s > 1.0e-6f) ? (da * sinf((1.0f - t) * angle) + db * sinf(t * angle)) / s :
                                           da;
          co.append(centre[k] + d * r[k]);
        }
        curve_set_co(&c, co);
        curve_set_circle(&c, centre[k], dir, r[k], sheet_tol_of(cu), 0);
      }
      else if (own) {
        for (int i = 0; i < n; i++) {
          co.append(math::interpolate(a, b, float(i) / float(n - 1)));
        }
        curve_set_co(&c, co);
        curve_set_line(&c, a, b - a, sheet_tol_of(cu), 0);
      }
      else {
        const CurveSheetEdge *e0 = edge_by_id(cu, c.coedge_a);
        const CurveSheetEdge *e1 = edge_by_id(cu, c.coedge_b);
        if (e0 == nullptr || e1 == nullptr) {
          return SheetLocalResult::failed(cannot);
        }
        k_write_intersection(&c,
                             face_carrier(cu, face_by_id(cu, e0->face_id)),
                             face_carrier(cu, face_by_id(cu, e1->face_id)),
                             a,
                             b);
      }
      written.add(c.curve_id);
    }
    for (CurveSheetEdge &e : cu->sheet_edges) {
      if (moves.contains(e.vert_a_id) || moves.contains(e.vert_b_id)) {
        copy_v3_v3(e.a, vert_by_id(cu, e.vert_a_id)->co);
        copy_v3_v3(e.b, vert_by_id(cu, e.vert_b_id)->co);
      }
    }

    /* The planes around reach as far as their faces now do; every curve that moved is traced on
     * both its faces again, and the sides of their patches measured. */
    Set<int> patches;
    for (const int id : {fa->face_id, fb->face_id, cap_face[0], cap_face[1]}) {
      const CurveSheetFace *face = face_by_id(cu, id);
      if (face != nullptr) {
        k_cover_plane_patch(cu, face, sheet_patch_face_points(cu, face->nu_index));
        patches.add(face->nu_index);
      }
    }
    patches.add(round->nu_index);
    const float stol = sheet_sample_tol(cu);
    for (const int curve_id : written) {
      CurveSheetCurve *c = curve_by_id(cu, curve_id);
      for (int slot = 0; c != nullptr && slot < 2; slot++) {
        CurveSheetEdge *e = edge_by_id(cu, curve_slot_coedge(c, slot));
        const Nurb *on = (e != nullptr) ? nurb_at(cu, e->nu_index) : nullptr;
        if (e == nullptr || !is_face_nurb(on)) {
          continue;
        }
        /* The round's patch has new parameters: its old ones are no seed. */
        const float *old = (e->nu_index == round->nu_index) ? nullptr : curve_slot_uv(c, slot);
        Vector<float2> uv(c->co_num);
        for (int i = 0; i < c->co_num; i++) {
          const float2 seed = (old != nullptr) ? float2(&old[i * 2]) : float2(0.5f);
          project_point(on, &c->co[size_t(i) * 3], (old != nullptr) ? &seed : nullptr, stol, uv[i]);
        }
        curve_set_slot(c, slot, e, uv, e->reversed != 0);
        e->surf_curve_id = 0;
        patches.add(e->nu_index);
      }
    }
    for (const int nu_index : patches) {
      sheet_patch_resync_sides(cu, nu_index);
    }
    sheet_assign_kind(cu);
    sheet_sync_trims(ob, cu);
    return SheetLocalResult::done();
  });
  if (!result.ok()) {
    *r_err = result.why;
    return false;
  }
  if (r_along != nullptr) {
    *r_along = dir;
  }
  return true;
}

bool sheet_fillet_variable_batch(Object *ob,
                                 const Span<bke::sheet::FilletEdgeLaw> laws,
                                 const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  if (laws.is_empty()) {
    *r_err = "No variable edge laws";
    return false;
  }
  Vector<VariableFilletPlan> plan;
  for (const auto &law : laws) {
    VariableFilletPlan p;
    const float end = law.radius_end == 0.0f ? law.radius : law.radius_end;
    if (!sheet_fillet_variable_prepare(cu, law.edge_id, law.radius, end, &law.direction, p, r_err))
    {
      return false;
    }
    plan.append(p);
  }
  const float tol = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  for (const int i : plan.index_range()) {
    const VariableFilletPlan &a = plan[i];
    for (int j = 0; j < i; j++) {
      const VariableFilletPlan &b = plan[j];
      if (a.edge_id == b.edge_id || a.edge_id == b.partner_id || a.vert_id[0] == b.vert_id[0] ||
          a.vert_id[0] == b.vert_id[1] || a.vert_id[1] == b.vert_id[0] ||
          a.vert_id[1] == b.vert_id[1])
      {
        *r_err = "Variable edge laws require distinct edges without a shared corner";
        return false;
      }
      /* Conservative disjoint envelopes: a convex section is no farther from its edge than
       * its tangent point. Overlapping envelopes need a transition solver, not an order guess. */
      const double reach_a = std::max(a.r[0], a.r[1]) * tan(0.5 * a.sweep);
      const double reach_b = std::max(b.r[0], b.r[1]) * tan(0.5 * b.sweep);
      float3 closest_a, closest_b;
      isect_seg_seg_v3(a.end[0], a.end[1], b.end[0], b.end[1], closest_a, closest_b);
      if (math::distance(closest_a, closest_b) <= reach_a + reach_b + tol) {
        *r_err = "Variable edge law envelopes overlap; a transition solver is required";
        return false;
      }
    }
  }
  /* Same spatial order for a permuted input table. The prepared physical direction keeps
   * a law's endpoints fixed even when its partner coedge was selected. */
  std::sort(plan.begin(), plan.end(), [](const auto &a, const auto &b) {
    const float3 am = (a.end[0] + a.end[1]) * 0.5f;
    const float3 bm = (b.end[0] + b.end[1]) * 0.5f;
    if (am.x != bm.x) {
      return am.x < bm.x;
    }
    if (am.y != bm.y) {
      return am.y < bm.y;
    }
    if (am.z != bm.z) {
      return am.z < bm.z;
    }
    return std::min(a.edge_id, a.partner_id) < std::min(b.edge_id, b.partner_id);
  });
  double before = 0.0;
  if (!sheet_mass_volume(cu, before)) {
    *r_err = "Cannot measure the body before variable edge laws";
    return false;
  }
  double want = before;
  for (const auto &p : plan) {
    want -= double(p.length) * vary_cut_area(p.sweep) *
            (double(p.r[0]) * p.r[0] + double(p.r[0]) * p.r[1] + double(p.r[1]) * p.r[1]) / 3.0;
  }
  SheetKernelState &state = sheet_state();
  const bool previous_has_track = state.has_local_last;
  const SheetLocalTrack previous_track = state.local_last;
  const SheetLocalResult result = sheet_local_commit(ob, [&](Curve *, SheetLocalCheck &check) {
    check.name = "vary-batch";
    check.solid = true;
    check.has_volume = true;
    check.volume = want;
    check.validate_stage = "vary-batch.commit";
    check.why = "The variable edge law batch did not close at its analytic volume";
    for (const auto &p : plan) {
      const char *why = variable_fillet_support;
      if (!sheet_fillet_variable(ob, p.edge_id, p.r[0], p.r[1], &p.dir, nullptr, &why)) {
        return SheetLocalResult::failed(why);
      }
    }
    return SheetLocalResult::done();
  });
  if (!result.ok()) {
    state.has_local_last = previous_has_track;
    state.local_last = previous_track;
    *r_err = result.why;
    return false;
  }
  return true;
}
