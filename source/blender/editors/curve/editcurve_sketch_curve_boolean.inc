/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Curve boolean in the sketch (round 4, phase 32): the outline of picked regions, and the union,
 * intersection and difference of closed curves, as new curves. The boundary of the regions comes from
 * #BKE_sketch_regions_merge piece by piece, each piece copied exactly as a curve of its own kind:
 * lines and arcs stay analytic, a spline or a conic gives the part it had. The result is not
 * linked to the curves it came from; those become construction geometry.
 * Included in editcurve_sketch_session.inc after the topology commands.
 * \{ */

/** A copy of the closed curve \a ent, whole, on points of its own. \return The copy, or -1. */
static int session_bool_copy_closed(Sketch *sk, int ent, const SketchCurve &c)
{
  const SketchEntity e = sk->entities[ent];
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  if (ELEM(e.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE)) {
    const int center = session_add_point(sk, float(c.c.x), float(c.c.y), 0, z, as_3d);
    const int made = session_add_entity(sk, e.type, center, -1, -1, float(c.rx), e.type == SKETCH_ENT_ARC ? 0.0f : float(c.ry));
    if (e.type == SKETCH_ENT_ELLIPSE) {
      sk->entities[made]._pad = e._pad;
    }
    return made;
  }
  if (e.type != SKETCH_ENT_SPLINE || !(e.flag & SKETCH_ENT_CYCLIC) || !session_spline_ok(sk, e)) {
    return -1;
  }
  /* Copies of the coordinates and knots first: adding points and knots grows the arrays. */
  Vector<float2> co;
  for (int k = 0; k < e.p1; k++) {
    co.append(float2(sk->points[sk->extra_pts[e.p0 + k]].co));
  }
  Vector<float> knots;
  if (e.p2 >= 0 && sk->knots != nullptr && e.p2 + e.p1 + 1 <= sk->knots_num) {
    for (int i = 0; i <= e.p1; i++) {
      knots.append(sk->knots[e.p2 + i]);
    }
  }
  Vector<int> ids;
  for (const float2 &q : co) {
    ids.append(session_add_point(sk, q.x, q.y, 0, z, as_3d));
  }
  const int made = session_push_spline(sk, ids.data(), int(ids.size()), BKE_sketch_spline_order(e));
  if (made < 0) {
    return -1;
  }
  sk->entities[made].flag |= SKETCH_ENT_CYCLIC;
  if (!knots.is_empty()) {
    sk->entities[made].p2 = session_push_knots(sk, int(knots.size()), knots.data());
  }
  return made;
}

/**
 * Curve \a c of entity \a ent from parameter \a t0 to \a t1, as a new curve of the same kind from
 * point \a pa to point \a pb. \return The new entity, or -1.
 */
static int session_bool_copy_span(Sketch *sk, int ent, const SketchCurve &c, double t0, double t1, int pa, int pb)
{
  const SketchEntity e = sk->entities[ent];
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  const bool forward = t1 >= t0;
  switch (e.type) {
    case SKETCH_ENT_LINE:
      return session_add_entity(sk, SKETCH_ENT_LINE, pa, pb, -1, 0.0f, 0.0f);
    case SKETCH_ENT_ARC: {
      /* Stored counter-clockwise from its start. */
      const int center = session_add_point(sk, float(c.c.x), float(c.c.y), 0, z, as_3d);
      return session_add_entity(
          sk, SKETCH_ENT_ARC, center, forward ? pa : pb, forward ? pb : pa, float(c.rx), float(std::fabs(t1 - t0)));
    }
    case SKETCH_ENT_ELLIPSE: {
      /* An elliptical arc runs counter-clockwise in the ellipse's own axes. */
      const int center = session_add_point(sk, float(c.c.x), float(c.c.y), 0, z, as_3d);
      const int made = session_add_entity(
          sk, SKETCH_ENT_ELLIPSE, center, forward ? pa : pb, forward ? pb : pa, float(c.rx), float(c.ry));
      sk->entities[made]._pad = e._pad;
      sk->entities[made].flag |= e.flag & (SKETCH_ENT_RY_FIXED | SKETCH_ENT_ROT_FIXED);
      return made;
    }
    case SKETCH_ENT_CONIC: {
      Vector<SketchBezier> pieces;
      BKE_sketch_curve_range_beziers(c, t0, t1, pieces);
      if (pieces.size() != 1 || pieces[0].degree != 2) {
        return -1;
      }
      const SketchBezier &bz = pieces[0];
      const double w = bz.w[1] / std::sqrt(std::max(bz.w[0] * bz.w[2], 1.0e-300));
      const double2 shoulder = bz.p[1];
      const int ps = session_add_point(sk, float(shoulder.x), float(shoulder.y), 0, z, as_3d);
      return session_add_entity(sk, SKETCH_ENT_CONIC, pa, pb, ps, float(w), 0.0f);
    }
    case SKETCH_ENT_SPLINE: {
      Vector<SketchBezier> pieces;
      BKE_sketch_curve_range_beziers(c, t0, t1, pieces);
      return session_spline_from_pieces(sk, pieces, pa, pb, z, as_3d);
    }
    default:
      return -1;
  }
}

/**
 * Every loop of \a merged as new curves, end to end. The entities the loops came from are added to
 * \a r_used. \return The new curves, or empty when a piece could not be copied.
 */
static Vector<int> session_bool_write(Sketch *sk, const SketchRegions *merged, Vector<int> &r_used)
{
  Vector<int> made;
  struct Piece {
    int ent;
    SketchCurve c;
    double t0, t1;
    double2 start;
  };
  /* Read every piece before adding anything: the entity and point arrays grow. */
  Vector<Vector<Piece>> loops;
  for (int l = 0; l < merged->loop_num; l++) {
    Vector<Piece> loop;
    for (int s = merged->loop_spans[l]; s < merged->loop_spans[l + 1]; s++) {
      const SketchRegionSpan &span = merged->spans[s];
      Piece piece;
      piece.ent = span.entity;
      if (span.entity < 0 || span.entity >= sk->entities_num || !session_curve(sk, span.entity, piece.c)) {
        return {};
      }
      piece.t0 = double(span.t0);
      piece.t1 = double(span.t1);
      piece.start = piece.c.eval(piece.t0);
      loop.append(std::move(piece));
      r_used.append_non_duplicates(span.entity);
    }
    if (!loop.is_empty()) {
      loops.append(std::move(loop));
    }
  }
  for (const Vector<Piece> &loop : loops) {
    if (loop.size() == 1) {
      const int one = session_bool_copy_closed(sk, loop[0].ent, loop[0].c);
      if (one < 0) {
        return {};
      }
      made.append(one);
      continue;
    }
    Vector<int> pts;
    for (const Piece &piece : loop) {
      float z = 0.0f;
      bool as_3d = false;
      session_curve_lift(sk, piece.ent, z, as_3d);
      pts.append(session_add_point(sk, float(piece.start.x), float(piece.start.y), 0, z, as_3d));
    }
    for (const int k : loop.index_range()) {
      const Piece &piece = loop[k];
      const int ent = session_bool_copy_span(sk, piece.ent, piece.c, piece.t0, piece.t1, pts[k], pts[(k + 1) % pts.size()]);
      if (ent < 0) {
        return {};
      }
      made.append(ent);
    }
  }
  return made;
}

/** The written closed chain \a chain as a polygon in the sketch plane. */
static Vector<float2> session_bool_polygon(const Sketch *sk, const SketchChain &chain)
{
  Vector<float2> out;
  for (const SketchChainItem &item : chain.items) {
    SketchCurve c;
    if (!session_curve(sk, item.entity, c)) {
      continue;
    }
    const int n = c.type == SKETCH_CURVE_LINE ? 1 : 96;
    for (int s = 0; s < n; s++) {
      const double f = double(s) / double(n);
      out.append(session_f2(c.eval(c.at_frac(item.flip ? 1.0 - f : f))));
    }
  }
  return out;
}

/** Whether \a p is inside the closed polygon \a poly (by its winding number). */
static bool session_bool_inside(Span<float2> poly, const float2 &p)
{
  int wind = 0;
  for (const int i : poly.index_range()) {
    const float2 a = poly[i], b = poly[(i + 1) % poly.size()];
    const float side = (b.x - a.x) * (p.y - a.y) - (p.x - a.x) * (b.y - a.y);
    if (a.y <= p.y) {
      wind += (b.y > p.y && side > 0.0f) ? 1 : 0;
    }
    else {
      wind -= (b.y <= p.y && side < 0.0f) ? 1 : 0;
    }
  }
  return wind != 0;
}

/** Make the regions \a picked of \a regions into curves, and the curves they came from construction. */
static bool session_bool_finish(bContext *C,
                                SketchSession *session,
                                Sketch *sk,
                                const SketchRegions *regions,
                                Span<int> picked,
                                Span<int> inputs,
                                const char *what)
{
  SketchRegions *merged = BKE_sketch_regions_merge(sk, regions, picked.data(), int(picked.size()));
  if (merged == nullptr || merged->region_num == 0) {
    BKE_sketch_regions_free(merged);
    char note[160];
    SNPRINTF(note, "%s没有做：拼不出边界", what);
    session_note(session, note);
    return false;
  }
  const int before = session_topo_conflicts(sk);
  const int faces = merged->region_num, loops = merged->loop_num;
  Vector<int> used(inputs);
  const Vector<int> made = session_bool_write(sk, merged, used);
  BKE_sketch_regions_free(merged);
  if (made.is_empty()) {
    char note[160];
    SNPRINTF(note, "%s没有做：有一段曲线复制不出来（样条超过 64 个控制点？）", what);
    session_note(session, note);
    return false;
  }
  for (const int e : used) {
    sk->entities[e].flag |= SKETCH_ENT_CONSTRUCTION;
  }
  session_drop_unused_points(sk);
  if (!session_topo_solves(session, sk, before, what)) {
    return false;
  }
  char note[256];
  SNPRINTF(note,
           "已%s：%d 块、%d 圈新曲线（直线圆弧保持原样，样条取原来那段）。原曲线变成构造线；结果不关联（一次性）",
           what,
           faces,
           loops);
  session_forget_picks(session);
  session_publish(C, session, sk);
  session_solve(C, session, sk, true);
  for (const int e : made) {
    if (e < sk->entities_num) {
      session->sel.append(e);
    }
  }
  if (!session->keep_status) {
    session_note(session, note);
  }
  return true;
}

/** 32.1: the outline of the picked regions (Alt+3) as new curves. */
static bool session_run_outline(bContext *C, SketchSession *session, Sketch *sk)
{
  SketchRegions *regions = BKE_sketch_regions_new(sk);
  Vector<int> picked(std::max(regions ? regions->region_num : 0, 1));
  const int n = regions ? BKE_sketch_region_picked(sk, regions, picked.data(), int(picked.size())) : 0;
  if (n == 0) {
    BKE_sketch_regions_free(regions);
    session_note(session, "轮廓：先按 Alt+3 进区域选择，点选区域（Shift 加选），再执行");
    return true;
  }
  picked.resize(n);
  /* The picks are spent: the regions they named will be bounded by construction curves. */
  BKE_sketch_region_pick(sk, regions, -1, SKETCH_PICK_SET);
  session_bool_finish(C, session, sk, regions, picked, {}, "描出轮廓");
  BKE_sketch_regions_free(regions);
  return true;
}

enum {
  SESSION_BOOL_UNION = 0,
  SESSION_BOOL_INTERSECT = 1,
  SESSION_BOOL_DIFFERENCE = 2,
};

/** 32.2: union, intersection or difference of the picked closed curves. */
static bool session_run_curve_boolean(bContext *C, SketchSession *session, Sketch *sk, int op)
{
  static const char *names[3] = {"并", "交", "差"};
  Vector<SketchChain> chains;
  BKE_sketch_chains(sk, chains);
  Vector<int> shapes;
  bool open = false;
  for (const int e : session_picks(session, sk)) {
    const int c = session_chain_of(chains, e);
    if (c < 0) {
      continue;
    }
    /* A circle or a closed spline is a closed chain of its own. */
    if (!chains[c].closed) {
      open = true;
      continue;
    }
    shapes.append_non_duplicates(c);
  }
  if (shapes.size() < 2) {
    char note[192];
    SNPRINTF(note,
             "曲线布尔（%s）：选两条或更多闭合曲线（Shift 加选）%s%s",
             names[op],
             op == SESSION_BOOL_DIFFERENCE ? "，第一条减去其余的" : "",
             open ? "；选中的有开放曲线，先封闭" : "");
    session_note(session, note);
    return true;
  }
  Vector<Vector<float2>> polys;
  Vector<int> inputs;
  for (const int c : shapes) {
    polys.append(session_bool_polygon(sk, chains[c]));
    for (const SketchChainItem &item : chains[c].items) {
      inputs.append_non_duplicates(item.entity);
    }
  }
  SketchRegions *regions = BKE_sketch_regions_new(sk);
  Vector<int> picked;
  for (int r = 0; regions != nullptr && r < regions->region_num; r++) {
    float xy[2];
    if (!BKE_sketch_region_inside_point(sk, regions, r, xy)) {
      continue;
    }
    int in = 0;
    for (const int k : polys.index_range()) {
      in += session_bool_inside(polys[k], float2(xy)) ? 1 << std::min(k, 30) : 0;
    }
    const int all = (1 << std::min(int(polys.size()), 31)) - 1;
    const bool take = op == SESSION_BOOL_UNION     ? in != 0 :
                      op == SESSION_BOOL_INTERSECT ? in == all :
                                                     in == 1;
    if (take) {
      picked.append(r);
    }
  }
  char what[32];
  SNPRINTF(what, "求%s", names[op]);
  if (picked.is_empty()) {
    BKE_sketch_regions_free(regions);
    char note[160];
    SNPRINTF(note, "曲线布尔（%s）：结果是空的（%s）", names[op], op == SESSION_BOOL_INTERSECT ? "没有公共部分" : "全减掉了");
    session_note(session, note);
    return true;
  }
  session_bool_finish(C, session, sk, regions, picked, inputs, what);
  BKE_sketch_regions_free(regions);
  return true;
}

/** \} */
