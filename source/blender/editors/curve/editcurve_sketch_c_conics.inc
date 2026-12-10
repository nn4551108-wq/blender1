/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, C2: a parabola and a hyperbola drawn by their own points, and a catenary. They are ways of drawing of the conic tool.
 *
 * - Parabola: vertex, focus, then an end. The arc runs from that end to its mirror image across
 *   the axis: an exact conic (rho 0.5) whose shoulder is where the end tangents meet, on the axis
 *   as far behind the vertex as the ends are in front of it.
 * - Hyperbola: center, vertex, then a point the branch passes through. The branch runs from that
 *   point to its mirror image across the axis: an exact conic whose shoulder is on the axis at
 *   a^2 / x and whose middle weight is x / a, x the distance of the ends along the axis.
 * - Catenary: its two ends, then how low it hangs (or, above both ends, how high it arches), the
 *   sketch's Y axis being up. A cubic control-point curve fitted to y = c cosh((x - x0) / c),
 *   taken once: it does not follow its ends.
 *
 * The vertex, focus and center are not points of the sketch: the clicks are kept as coordinates
 * until the curve is made. Included in editcurve_sketch_round4b.inc.
 */

static bool session_is_c_conic(const SketchSession *session)
{
  return session->tool == SKETCH_TOOL_CONIC &&
         ELEM(session->shape, SKETCH_SHAPE_PARABOLA, SKETCH_SHAPE_HYPERBOLA, SKETCH_SHAPE_CATENARY);
}

/** A rational quadratic from \a p0 to \a p2 with shoulder \a s and middle weight \a w. */
struct SessionConicArc {
  float2 p0, p2, s;
  float w = 1.0f;
};

static float2 session_conic_arc_at(const SessionConicArc &arc, const float t)
{
  const float b0 = (1.0f - t) * (1.0f - t), b1 = 2.0f * t * (1.0f - t) * arc.w, b2 = t * t;
  return (arc.p0 * b0 + arc.s * b1 + arc.p2 * b2) / (b0 + b1 + b2);
}

/** The parabola of vertex \a v and focus \a f ending at \a end and its mirror. False when flat. */
static bool session_parabola_arc(const float2 v, const float2 f, const float2 end, SessionConicArc &r_arc)
{
  const float focal = math::distance(v, f);
  if (!(focal > 1.0e-6f)) {
    return false;
  }
  const float2 u = (f - v) / focal;
  const float2 n(-u.y, u.x);
  const float a = math::dot(end - v, n);
  if (!(std::fabs(a) > 1.0e-5f)) {
    return false;
  }
  const float y = a * a / (4.0f * focal);
  r_arc.p0 = v - n * a + u * y;
  r_arc.p2 = v + n * a + u * y;
  r_arc.s = v - u * y;
  r_arc.w = 1.0f;
  return true;
}

/** The hyperbola of center \a c and vertex \a vx through \a through and its mirror. */
static bool session_hyperbola_arc(const float2 c, const float2 vx, const float2 through, SessionConicArc &r_arc)
{
  const float a = math::distance(c, vx);
  if (!(a > 1.0e-6f)) {
    return false;
  }
  const float2 u = (vx - c) / a;
  const float2 n(-u.y, u.x);
  float x = math::dot(through - c, u);
  const float y = math::dot(through - c, n);
  if (!(std::fabs(y) > 1.0e-5f)) {
    return false;
  }
  /* The point must lie beyond the vertex, on the vertex's side. */
  x = std::max(x, a * 1.001f);
  r_arc.p0 = c + u * x - n * y;
  r_arc.p2 = c + u * x + n * y;
  r_arc.s = c + u * (a * a / x);
  r_arc.w = x / a;
  return true;
}

/**
 * The catenary from \a a to \a b that hangs down to \a low (or arches up to it when \a low is
 * above both ends): samples, and its parameter c. False when the ends are above each other or it
 * would be a straight line.
 */
static bool session_catenary(const float2 a, const float2 b, const float low, const int m, Vector<double2> &r_pts, double *r_c)
{
  r_pts.clear();
  const double L = std::fabs(double(b.x) - double(a.x));
  if (!(L > 1.0e-6)) {
    return false;
  }
  const bool arch = low > std::max(a.y, b.y);
  const double sign = arch ? -1.0 : 1.0;
  const double extreme = arch ? double(low) : std::min(double(low), double(std::min(a.y, b.y)));
  const double ha = sign * (double(a.y) - extreme), hb = sign * (double(b.y) - extreme);
  if (!(std::max(ha, hb) > 1.0e-6)) {
    return false;
  }
  /* Horizontal distance from an end at height h above the lowest point: c acosh(1 + h / c). */
  auto run = [](const double c, const double h) { return c * std::acosh(1.0 + std::max(h, 0.0) / c); };
  double lo = std::log(L * 1.0e-6), hi = std::log(L * 1.0e6);
  for (int it = 0; it < 200; it++) {
    const double mid = 0.5 * (lo + hi);
    const double c = std::exp(mid);
    if (run(c, ha) + run(c, hb) > L) {
      hi = mid;
    }
    else {
      lo = mid;
    }
  }
  const double c = std::exp(0.5 * (lo + hi));
  const double dir = (b.x > a.x) ? 1.0 : -1.0;
  const double x0 = double(a.x) + dir * run(c, ha);
  for (int i = 0; i <= m; i++) {
    const double x = double(a.x) + (double(b.x) - double(a.x)) * double(i) / double(m);
    const double y = extreme + sign * c * (std::cosh((x - x0) / c) - 1.0);
    r_pts.append(double2(x, y));
  }
  /* Exactly on the ends. */
  r_pts.first() = double2(a);
  r_pts.last() = double2(b);
  if (r_c != nullptr) {
    *r_c = c;
  }
  return true;
}

/** The curve of the stroke so far with \a third as its last click, as a polyline for the preview. */
static bool session_c_conic_polyline(const SketchSession *session, const float2 third, Vector<float2> &r_pts)
{
  r_pts.clear();
  const float2 p(session->c2_a), q(session->c2_b);
  if (session->phase == 1) {
    r_pts = {p, third};
    return true;
  }
  SessionConicArc arc;
  if (session->shape == SKETCH_SHAPE_PARABOLA || session->shape == SKETCH_SHAPE_HYPERBOLA) {
    const bool ok = (session->shape == SKETCH_SHAPE_PARABOLA) ? session_parabola_arc(p, q, third, arc) :
                                                                session_hyperbola_arc(p, q, third, arc);
    if (!ok) {
      return false;
    }
    for (int i = 0; i <= 48; i++) {
      r_pts.append(session_conic_arc_at(arc, float(i) / 48.0f));
    }
    return true;
  }
  Vector<double2> pts;
  if (!session_catenary(p, q, third.y, 48, pts, nullptr)) {
    return false;
  }
  for (const double2 &d : pts) {
    r_pts.append(float2(d));
  }
  return true;
}

/** The rubber band of a curve of this file. \return False when the tool is not one of them. */
static bool session_c_conic_preview(const Sketch *sk, const SketchSession *session, const uint pos)
{
  if (!session_is_c_conic(session) || session->phase == 0 || !session->hover_ok) {
    return false;
  }
  Vector<float2> pts;
  if (!session_c_conic_polyline(session, float2(session->hover), pts) || pts.size() < 2) {
    return true;
  }
  immBegin(GPU_PRIM_LINE_STRIP, uint(pts.size()));
  for (const float2 &p : pts) {
    float w[3];
    session_local_to_world(sk, p.x, p.y, 0.0f, w);
    immVertex3fv(pos, w);
  }
  immEnd();
  return true;
}

/** The conic \a arc as an entity, its shape held. \return It. */
static int session_c_conic_add(Sketch *sk, const SessionConicArc &arc, const float z, const bool as_3d)
{
  const int p0 = session_add_point(sk, arc.p0.x, arc.p0.y, 0, z, as_3d);
  const int p2 = session_add_point(sk, arc.p2.x, arc.p2.y, 0, z, as_3d);
  const int s = session_add_point(sk, arc.s.x, arc.s.y, 0, z, as_3d);
  const int conic = session_add_entity(sk, SKETCH_ENT_CONIC, p0, p2, s, arc.w, 0.0f);
  sk->entities[conic].flag |= SKETCH_ENT_RADIUS_FIXED;
  return conic;
}

/**
 * A click of a way of drawing of this file. \return False when the tool is not one of them.
 */
static bool session_c_conic_click(bContext *C, SketchSession *session, Sketch *sk, const float xy[2], const float tol)
{
  if (!session_is_c_conic(session)) {
    return false;
  }
  const bool catenary = session->shape == SKETCH_SHAPE_CATENARY;
  if (session->phase == 0) {
    copy_v2_v2(session->c2_a, xy);
    session->anchor = catenary ? session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d) : -1;
    if (catenary) {
      copy_v2_v2(session->c2_a, sk->points[session->anchor].co);
    }
    session->second = -1;
    session->phase = 1;
    session_store(C, session, sk);
    return true;
  }
  if (session->phase == 1) {
    if (math::distance(float2(session->c2_a), float2(xy)) < 1.0e-5f) {
      session_note(session, "两点不能重合");
      return true;
    }
    copy_v2_v2(session->c2_b, xy);
    if (catenary) {
      session->second = session_place_snapped(sk, session, xy, tol, false, session->hover_z, session->use_3d);
      copy_v2_v2(session->c2_b, sk->points[session->second].co);
      if (session->second == session->anchor) {
        session->second = -1;
        return true;
      }
    }
    session->phase = 2;
    session_store(C, session, sk);
    return true;
  }
  const float2 p(session->c2_a), q(session->c2_b);
  const float z = session->use_3d ? session->hover_z : 0.0f;
  auto done = [&](const int active, const char *note) {
    session->active_line = active;
    session->phase = 0;
    session->anchor = -1;
    session->second = -1;
    session_num_reset(session);
    session_solve(C, session, sk, true);
    if (!session->keep_status) {
      session_note(session, note);
    }
  };
  if (session->shape == SKETCH_SHAPE_PARABOLA) {
    SessionConicArc arc;
    if (!session_parabola_arc(p, q, float2(xy), arc)) {
      session_note(session, "抛物线：端点不能在轴上");
      return true;
    }
    char note[128];
    SNPRINTF(note, "已画出抛物线（精确的圆锥曲线，rho = 0.5），焦距 %.4g", math::distance(p, q));
    done(session_c_conic_add(sk, arc, z, session->use_3d), note);
    return true;
  }
  if (session->shape == SKETCH_SHAPE_HYPERBOLA) {
    SessionConicArc arc;
    if (!session_hyperbola_arc(p, q, float2(xy), arc)) {
      session_note(session, "双曲线：经过的点不能在轴上");
      return true;
    }
    char note[160];
    SNPRINTF(note, "已画出双曲线的一支（精确的圆锥曲线，rho = %.3f），实半轴 %.4g", arc.w / (1.0f + arc.w), math::distance(p, q));
    done(session_c_conic_add(sk, arc, z, session->use_3d), note);
    return true;
  }
  /* Catenary. */
  if (!session_idx_ok(sk, session->anchor) || !session_idx_ok(sk, session->second)) {
    session->phase = 0;
    return true;
  }
  Vector<double2> pts;
  double cpar = 0.0;
  if (!session_catenary(p, q, xy[1], 240, pts, &cpar)) {
    session_note(session, "悬链线：两端不能在同一条竖线上，也要有下垂（或拱起）");
    return true;
  }
  double2 lo, hi;
  lo = hi = pts[0];
  Vector<double3> p3;
  for (const double2 &d : pts) {
    lo = math::min(lo, d);
    hi = math::max(hi, d);
    p3.append(double3(d.x, d.y, 0.0));
  }
  Vector<double3> ctrl;
  const double err = session_fit_3d(p3, false, 40, std::max(math::distance(lo, hi), 1.0e-6) * 1.0e-4, ctrl);
  if (err < 0.0 || ctrl.size() < 4) {
    session_note(session, "悬链线没有拟合成");
    return true;
  }
  Vector<int> ids = {session->anchor};
  for (int i = 1; i + 1 < ctrl.size(); i++) {
    ids.append(session_add_point(sk, float(ctrl[i].x), float(ctrl[i].y), 0, z, session->use_3d));
  }
  ids.append(session->second);
  const int sp = session_push_spline(sk, ids.data(), int(ids.size()), 4);
  char note[160];
  SNPRINTF(note, "已画出悬链线（%d 个控制点拟合，偏差 %.2g；参数 c = %.4g；一次性，两端再动不会重算）", int(ctrl.size()), err, cpar);
  done(sp, note);
  return true;
}
