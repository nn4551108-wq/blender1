/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, C1: more of the polygon family. A regular polygon by one of its edges, a star, and a rectangle with round
 * corners. They are tools of the polygon and rectangle families: the
 * polygon tool with #SKETCH_SHAPE_EDGE or #SKETCH_SHAPE_STAR, the rectangle tool with
 * #SKETCH_SHAPE_ROUNDED. Included in editcurve_sketch_session.inc after the polygon builder.
 */

/**
 * A regular polygon of \a sides with the edge from point \a pa to point \a pb, lying to its left
 * (the polygon runs counter-clockwise from \a pa to \a pb). Built as #session_polygon_build builds
 * one, round a construction rim with equal sides, so the side count can be typed again later.
 * \return The first side, or -1.
 */
static int session_polygon_edge_build(Sketch *sk, const int pa, const int pb, int sides, const float z, const bool as_3d)
{
  const int n = std::clamp(sides, 3, 24);
  const float2 a(sk->points[pa].co), b(sk->points[pb].co);
  const float edge = math::distance(a, b);
  if (!(edge > 1.0e-6f)) {
    return -1;
  }
  const float half = float(M_PI) / float(n);
  const float radius = 0.5f * edge / std::sin(half);
  const float2 d = (b - a) / edge;
  const float2 left(-d.y, d.x);
  const float2 c = (a + b) * 0.5f + left * (0.5f * edge / std::tan(half));
  const int center = session_add_point(sk, c.x, c.y, 0, z, as_3d);
  const int rim = session_add_entity(sk, SKETCH_ENT_ARC, center, -1, -1, radius, radius);
  sk->entities[rim].flag |= SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_POLYGON_RIM;
  const float a0 = std::atan2(a.y - c.y, a.x - c.x);
  Vector<int> ids = {pa, pb};
  for (int k = 2; k < n; k++) {
    const float ang = a0 + float(k) * 2.0f * half;
    ids.append(session_add_point(sk, c.x + std::cos(ang) * radius, c.y + std::sin(ang) * radius, 0, z, as_3d));
  }
  for (const int p : ids) {
    session_add_constraint(
        sk, SKETCH_CONS_COINCIDENT, session_point_entity(sk, p), rim, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, nullptr);
  }
  int first = -1;
  for (int k = 0; k < n; k++) {
    const int line = session_add_entity(sk, SKETCH_ENT_LINE, ids[k], ids[(k + 1) % n], -1, 0.0f, 0.0f);
    if (k == 0) {
      first = line;
    }
    else {
      session_add_constraint(sk, SKETCH_CONS_EQUAL, first, line, 0, 0, 0.0f, nullptr);
    }
  }
  return first;
}

/**
 * A star of \a points round point \a center: its tips on a construction circle of \a outer, the
 * corners between them on one of \a inner, the first tip at angle \a a0. All its edges are equal,
 * which with the two circles keeps it a regular star. \return The first edge, or -1.
 */
static int session_star_build(Sketch *sk,
                              const int center,
                              const float outer,
                              const float inner,
                              int points,
                              const float a0,
                              const float z,
                              const bool as_3d)
{
  const int n = std::clamp(points, 3, 24);
  if (!(outer > 1.0e-6f) || !(inner > 1.0e-6f)) {
    return -1;
  }
  const float2 c(sk->points[center].co);
  const int rim_out = session_add_entity(sk, SKETCH_ENT_ARC, center, -1, -1, outer, outer);
  const int rim_in = session_add_entity(sk, SKETCH_ENT_ARC, center, -1, -1, inner, inner);
  sk->entities[rim_out].flag |= SKETCH_ENT_CONSTRUCTION;
  sk->entities[rim_in].flag |= SKETCH_ENT_CONSTRUCTION;
  Vector<int> ids;
  for (int k = 0; k < 2 * n; k++) {
    const float ang = a0 + float(k) * float(M_PI) / float(n);
    const float r = (k % 2 == 0) ? outer : inner;
    ids.append(session_add_point(sk, c.x + std::cos(ang) * r, c.y + std::sin(ang) * r, 0, z, as_3d));
    session_add_constraint(sk,
                           SKETCH_CONS_COINCIDENT,
                           session_point_entity(sk, ids.last()),
                           (k % 2 == 0) ? rim_out : rim_in,
                           SKETCH_SUB_P0,
                           SKETCH_SUB_BODY,
                           0.0f,
                           nullptr);
  }
  int first = -1;
  for (int k = 0; k < 2 * n; k++) {
    const int line = session_add_entity(sk, SKETCH_ENT_LINE, ids[k], ids[(k + 1) % (2 * n)], -1, 0.0f, 0.0f);
    if (k == 0) {
      first = line;
    }
    else {
      session_add_constraint(sk, SKETCH_CONS_EQUAL, first, line, 0, 0, 0.0f, nullptr);
    }
  }
  /* Dimensions of the two radii: what a star is drawn by. */
  session_add_constraint(sk, SKETCH_CONS_RADIUS, rim_out, -1, 0, 0, outer, "star_outer");
  session_add_constraint(sk, SKETCH_CONS_RADIUS, rim_in, -1, 0, 0, inner, "star_inner");
  return first;
}

/**
 * The four sides \a sides of a rectangle (in order round it) with their corners rounded by
 * \a radius: one radius dimension on the first fillet, the other three held equal to it.
 * \return How many corners were rounded.
 */
static int session_round_rectangle(Sketch *sk, const int sides[4], const float radius)
{
  int rounded = 0;
  int first_arc = -1;
  for (int k = 0; k < 4; k++) {
    const int before = sk->entities_num;
    const int cons_before = sk->constraints_num;
    if (!session_fillet_lines(sk, sides[k], sides[(k + 1) % 4], radius, nullptr)) {
      continue;
    }
    rounded++;
    const int arc = (sk->entities_num > before) ? sk->entities_num - 1 : -1;
    if (arc < 0 || sk->entities[arc].type != SKETCH_ENT_ARC) {
      continue;
    }
    if (first_arc < 0) {
      first_arc = arc;
      continue;
    }
    /* The fillet's own radius dimension goes; the corner is held equal to the first instead. */
    for (int ci = sk->constraints_num - 1; ci >= cons_before; ci--) {
      const SketchConstraint &con = sk->constraints[ci];
      if (con.type == SKETCH_CONS_DISTANCE && con.entity_a == arc && con.entity_b == arc) {
        session_delete_constraint(sk, ci);
        break;
      }
    }
    session_add_constraint(sk, SKETCH_CONS_EQUAL, first_arc, arc, 0, 0, 0.0f, nullptr);
  }
  return rounded;
}

/** The shape tools of this file are the polygon or rectangle tool with one of these shapes. */
static bool session_is_c_shape(const SketchSession *session)
{
  return (session->tool == SKETCH_TOOL_POLYGON && ELEM(session->shape, SKETCH_SHAPE_EDGE, SKETCH_SHAPE_STAR)) ||
         (session->tool == SKETCH_TOOL_RECT && session->shape == SKETCH_SHAPE_ROUNDED);
}

/** The count typed for the polygon or star, else \a fallback. */
static int session_c_shape_count(const SketchSession *session, const int fallback)
{
  return hasNumInput(&session->num) ? std::clamp(int(session->num.val[0] + 0.5), 3, 24) : fallback;
}

static void session_c_shape_done(bContext *C, SketchSession *session, Sketch *sk, const int first, const char *note)
{
  session->active_line = first;
  session->phase = 0;
  session->anchor = -1;
  session->second = -1;
  session_num_reset(session);
  if (session_auto_ref(C)) {
    session_measure_drawn(sk, session->stroke_ent);
  }
  session_solve(C, session, sk, true);
  if (!session->keep_status) {
    session_note(session, note);
  }
}

/**
 * A click of a shape tool of this file at \a xy. Polygon by edge: the two ends of an edge. Star:
 * center, a tip, then the inner radius. Rounded rectangle: two corners, then the radius.
 * \return False when the tool is not one of them.
 */
static bool session_c_shape_click(
    bContext *C, SketchSession *session, Sketch *sk, const float xy[2], const float tol, const float place_tol)
{
  if (!session_is_c_shape(session)) {
    return false;
  }
  const float z = session->use_3d ? session->hover_z : 0.0f;
  if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
    session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
    session->second = -1;
    session->phase = 1;
    session_store(C, session, sk);
    return true;
  }
  const float2 a(sk->points[session->anchor].co);
  if (session->tool == SKETCH_TOOL_POLYGON && session->shape == SKETCH_SHAPE_EDGE) {
    const int pb = session_place_snapped(sk, session, xy, place_tol, false, z, session->use_3d);
    if (pb == session->anchor || math::distance(a, float2(sk->points[pb].co)) < 1.0e-5f) {
      session_note(session, "按边多边形：边的两端不能重合");
      return true;
    }
    const int sides = session_c_shape_count(session, 6);
    const int first = session_polygon_edge_build(sk, session->anchor, pb, sides, z, session->use_3d);
    char note[128];
    SNPRINTF(note, "已按边画正 %d 边形（在边的左侧）。选中一条边打数字改边数", sides);
    session_c_shape_done(C, session, sk, first, note);
    return true;
  }
  if (session->tool == SKETCH_TOOL_POLYGON && session->shape == SKETCH_SHAPE_STAR) {
    if (session->phase == 1) {
      if (math::distance(a, float2(xy)) < 1.0e-5f) {
        session_note(session, "星形：外径太小");
        return true;
      }
      session->star_tip[0] = xy[0];
      session->star_tip[1] = xy[1];
      session->phase = 2;
      session_note(session, "星形：再点一下定内径（打数字是角数，默认 5）");
      return true;
    }
    const float outer = math::distance(a, float2(session->star_tip));
    const float inner = std::min(math::distance(a, float2(xy)), outer * 0.98f);
    const float a0 = std::atan2(session->star_tip[1] - a.y, session->star_tip[0] - a.x);
    const int points = session_c_shape_count(session, 5);
    const int first = session_star_build(sk, session->anchor, outer, inner, points, a0, z, session->use_3d);
    if (first < 0) {
      session_note(session, "星形：内径太小");
      return true;
    }
    char note[128];
    SNPRINTF(note, "已画 %d 角星：外径 %.4g，内径 %.4g（两个半径是尺寸）", points, outer, inner);
    session_c_shape_done(C, session, sk, first, note);
    return true;
  }
  /* Rounded rectangle. */
  if (session->phase == 1) {
    if (std::fabs(xy[0] - a.x) < 1.0e-6f || std::fabs(xy[1] - a.y) < 1.0e-6f) {
      session_note(session, "矩形的两个角不能在同一条水平线或竖直线上");
      return true;
    }
    session->star_tip[0] = xy[0];
    session->star_tip[1] = xy[1];
    session->phase = 2;
    session_note(session, "圆角矩形：再点一下定圆角半径（或打数字回车）");
    return true;
  }
  const float2 b(session->star_tip);
  const float w = std::fabs(b.x - a.x), h = std::fabs(b.y - a.y);
  /* Clicked: as far from the nearest corner as the round corner reaches along a side. */
  const float2 p(xy);
  float radius = hasNumInput(&session->num) ?
                     float(session->num.val[0]) :
                     std::min({math::distance(p, a), math::distance(p, b), math::distance(p, float2(a.x, b.y)),
                               math::distance(p, float2(b.x, a.y))});
  radius = std::clamp(radius, 1.0e-4f, 0.499f * std::min(w, h));
  const int p1 = session_add_point(sk, b.x, a.y, 0, z, session->use_3d);
  const int p2 = session_add_point(sk, b.x, b.y, 0, z, session->use_3d);
  const int p3 = session_add_point(sk, a.x, b.y, 0, z, session->use_3d);
  const int sides[4] = {session_add_entity(sk, SKETCH_ENT_LINE, session->anchor, p1, -1, 0.0f, 0.0f),
                        session_add_entity(sk, SKETCH_ENT_LINE, p1, p2, -1, 0.0f, 0.0f),
                        session_add_entity(sk, SKETCH_ENT_LINE, p2, p3, -1, 0.0f, 0.0f),
                        session_add_entity(sk, SKETCH_ENT_LINE, p3, session->anchor, -1, 0.0f, 0.0f)};
  session_add_constraint(sk, SKETCH_CONS_HORIZONTAL, sides[0], -1, 0, 0, 0.0f, nullptr);
  session_add_constraint(sk, SKETCH_CONS_VERTICAL, sides[1], -1, 0, 0, 0.0f, nullptr);
  session_add_constraint(sk, SKETCH_CONS_HORIZONTAL, sides[2], -1, 0, 0, 0.0f, nullptr);
  session_add_constraint(sk, SKETCH_CONS_VERTICAL, sides[3], -1, 0, 0, 0.0f, nullptr);
  const int rounded = session_round_rectangle(sk, sides, radius);
  char note[128];
  SNPRINTF(note, "已画圆角矩形：%d 个角，半径 %.4g（一个半径尺寸，其余等半径）", rounded, radius);
  session_c_shape_done(C, session, sk, sides[0], note);
  return true;
}

/** The rubber band of a shape tool of this file. \return False when the tool is not one. */
static bool session_c_shape_preview(const Sketch *sk, const SketchSession *session, const uint pos, const float z)
{
  if (!session_is_c_shape(session) || !session_idx_ok(sk, session->anchor)) {
    return false;
  }
  const float2 a(sk->points[session->anchor].co);
  const float2 h(session->hover);
  Vector<float2> loop;
  if (session->tool == SKETCH_TOOL_POLYGON && session->shape == SKETCH_SHAPE_EDGE) {
    const int n = session_c_shape_count(session, 6);
    const float edge = math::distance(a, h);
    if (edge > 1.0e-6f) {
      const float half = float(M_PI) / float(n);
      const float radius = 0.5f * edge / std::sin(half);
      const float2 d = (h - a) / edge;
      const float2 c = (a + h) * 0.5f + float2(-d.y, d.x) * (0.5f * edge / std::tan(half));
      const float a0 = std::atan2(a.y - c.y, a.x - c.x);
      for (int k = 0; k < n; k++) {
        const float ang = a0 + float(k) * 2.0f * half;
        loop.append(c + float2(std::cos(ang), std::sin(ang)) * radius);
      }
    }
  }
  else if (session->tool == SKETCH_TOOL_POLYGON) {
    const int n = session_c_shape_count(session, 5);
    const float2 tip = (session->phase >= 2) ? float2(session->star_tip) : h;
    const float outer = math::distance(a, tip);
    const float inner = (session->phase >= 2) ? std::min(math::distance(a, h), outer * 0.98f) : outer * 0.45f;
    const float a0 = std::atan2(tip.y - a.y, tip.x - a.x);
    for (int k = 0; k < 2 * n && outer > 1.0e-6f; k++) {
      const float ang = a0 + float(k) * float(M_PI) / float(n);
      loop.append(a + float2(std::cos(ang), std::sin(ang)) * ((k % 2 == 0) ? outer : inner));
    }
  }
  else {
    const float2 b = (session->phase >= 2) ? float2(session->star_tip) : h;
    loop = {a, float2(b.x, a.y), b, float2(a.x, b.y)};
  }
  if (loop.size() < 3) {
    return true;
  }
  immBegin(GPU_PRIM_LINE_LOOP, uint(loop.size()));
  for (const float2 &p : loop) {
    float w[3];
    session_local_to_world(sk, p.x, p.y, z, w);
    immVertex3fv(pos, w);
  }
  immEnd();
  return true;
}
