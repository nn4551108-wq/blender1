/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, C7: curve analysis next to the curvature comb.
 *
 * - Deviation: between the two picked curves, the largest and smallest gap from the first to the
 *   second, told in the status bar and marked with a line from where it is on the first to the
 *   nearest point on the second, the largest in warning, the smallest in the comb's color. The
 *   marks stay until they are turned off or the picks change.
 * - Self intersections: every point where a curve crosses itself is marked with a cross, while
 *   the toggle is on.
 * - Curvature circle: the osculating circle of the curve under the cursor, with its radius,
 *   while the toggle is on.
 *
 * Included in editcurve_sketch_round4b.inc; drawn from #session_draw_view.
 */

/** The largest and the smallest gap from curve \a a to curve \a b, by samples, and where it is. */
static void session_c_deviation(const SketchCurve &a,
                                const SketchCurve &b,
                                double &r_max,
                                double2 &r_max_a,
                                double2 &r_max_b,
                                double &r_min,
                                double2 &r_min_a,
                                double2 &r_min_b)
{
  r_max = -1.0;
  r_min = 1.0e300;
  const int m = 400;
  for (int i = 0; i <= m; i++) {
    const double2 p = a.eval(a.at_frac(double(i) / double(m)));
    double t = 0.0;
    const double d = BKE_sketch_curve_closest(b, p, false, &t);
    if (d > r_max) {
      r_max = d;
      r_max_a = p;
      r_max_b = b.eval(t);
    }
    if (d < r_min) {
      r_min = d;
      r_min_a = p;
      r_min_b = b.eval(t);
    }
  }
}

/** The deviation of the two picked curves into the session's marks. False without two curves. */
static bool session_c_deviation_mark(SketchSession *session, const Sketch *sk, const Span<int> picks)
{
  Vector<int> curves;
  for (const int e : picks) {
    if (sk->entities[e].type != SKETCH_ENT_POINT) {
      curves.append(e);
    }
  }
  SketchCurve a, b;
  if (curves.size() != 2 || !session_curve(sk, curves[0], a) || !session_curve(sk, curves[1], b)) {
    return false;
  }
  double max_d, min_d;
  double2 max_a, max_b, min_a, min_b;
  session_c_deviation(a, b, max_d, max_a, max_b, min_d, min_a, min_b);
  session->dev_on = true;
  session->dev_ents[0] = curves[0];
  session->dev_ents[1] = curves[1];
  session->dev_seg[0] = float2(max_a);
  session->dev_seg[1] = float2(max_b);
  session->dev_seg[2] = float2(min_a);
  session->dev_seg[3] = float2(min_b);
  session->dev_max = float(max_d);
  session->dev_min = float(min_d);
  return true;
}

/** The osculating circle of the curve nearest \a xy: center, signed radius. False on a line. */
static bool session_c_curvature_circle(const Sketch *sk, const float xy[2], const float tol, float2 &r_at, float2 &r_center, float &r_radius)
{
  const int ent = session_nearest_curve(sk, xy, tol * 3.0f);
  SketchCurve c;
  if (ent < 0 || !session_curve(sk, ent, c)) {
    return false;
  }
  double t = 0.0;
  BKE_sketch_curve_closest(c, double2(xy[0], xy[1]), false, &t);
  const double k = c.curvature(t);
  if (!(std::fabs(k) > 1.0e-9)) {
    return false;
  }
  const double2 p = c.eval(t);
  const double2 g = math::normalize(c.tangent(t));
  const double2 n(-g.y, g.x);
  r_at = float2(p);
  r_center = float2(p + n / k);
  r_radius = float(1.0 / k);
  return true;
}

/** Self intersections of every curve drawn. */
static void session_c_self_hits(const Sketch *sk, Vector<float2> &r_hits)
{
  r_hits.clear();
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    SketchCurve c;
    if (e.type != SKETCH_ENT_SPLINE || (e.flag & SKETCH_ENT_REFERENCE) || !session_curve(sk, i, c)) {
      continue;
    }
    Vector<SketchCurveHit> hits;
    BKE_sketch_curve_self_intersect(c, std::max(1.0e-6, c.length * 1.0e-6), hits);
    for (const SketchCurveHit &h : hits) {
      r_hits.append(float2(h.co));
    }
  }
}

/** The marks of this file, in the sketch's view. */
static void session_draw_c_analysis(const SketchSession *session, const Sketch *sk, const RegionView3D *rv3d, const uint pos)
{
  if (!session->dev_on && !session->show_self && !session->show_osc) {
    return;
  }
  float origin[3];
  session_local_to_world(sk, 0.0f, 0.0f, 0.0f, origin);
  const float px = (rv3d != nullptr) ? ED_view3d_pixel_size(rv3d, origin) : 0.005f;
  auto seg = [&](const float2 &a, const float2 &b) {
    float wa[3], wb[3];
    session_local_to_world(sk, a.x, a.y, 0.0f, wa);
    session_local_to_world(sk, b.x, b.y, 0.0f, wb);
    immBegin(GPU_PRIM_LINES, 2);
    immVertex3fv(pos, wa);
    immVertex3fv(pos, wb);
    immEnd();
  };
  auto cross = [&](const float2 &c, const float r) {
    seg(c + float2(-r, -r), c + float2(r, r));
    seg(c + float2(-r, r), c + float2(r, -r));
  };
  if (session->dev_on) {
    immUniformColor3f(1.0f, 0.35f, 0.3f);
    seg(session->dev_seg[0], session->dev_seg[1]);
    cross(session->dev_seg[0], 4.0f * px);
    immUniformColor3f(0.35f, 0.8f, 1.0f);
    seg(session->dev_seg[2], session->dev_seg[3]);
    cross(session->dev_seg[2], 4.0f * px);
  }
  if (session->show_self) {
    Vector<float2> hits;
    session_c_self_hits(sk, hits);
    immUniformColor3f(1.0f, 0.35f, 0.3f);
    for (const float2 &h : hits) {
      cross(h, 6.0f * px);
    }
  }
  if (session->show_osc && session->osc_ok) {
    immUniformColor3f(0.35f, 0.8f, 1.0f);
    const float2 c(session->osc_center);
    const float r = std::fabs(session->osc_radius);
    const int n = 96;
    immBegin(GPU_PRIM_LINE_LOOP, n);
    for (int k = 0; k < n; k++) {
      const float a = float(k) / float(n) * 2.0f * float(M_PI);
      float w[3];
      session_local_to_world(sk, c.x + std::cos(a) * r, c.y + std::sin(a) * r, 0.0f, w);
      immVertex3fv(pos, w);
    }
    immEnd();
    seg(float2(session->osc_at), c);
  }
}

/** The curvature circle follows the cursor. */
static void session_c_analysis_hover(SketchSession *session, const Sketch *sk, const float xy[2], const float tol)
{
  if (!session->show_osc) {
    return;
  }
  float2 at, center;
  float radius = 0.0f;
  session->osc_ok = session_c_curvature_circle(sk, xy, tol, at, center, radius);
  if (session->osc_ok) {
    copy_v2_v2(session->osc_at, at);
    copy_v2_v2(session->osc_center, center);
    session->osc_radius = radius;
  }
}

static bool session_run_c_analysis(bContext *C, SketchSession *session, Sketch *sk, const int cmd, const float xy[2], const float tol)
{
  if (!ELEM(cmd, SKETCH_KM_CURVE_DEVIATION, SKETCH_KM_SHOW_SELF_ISECT, SKETCH_KM_SHOW_CURVATURE_CIRCLE)) {
    return false;
  }
  char note[192];
  switch (cmd) {
    case SKETCH_KM_CURVE_DEVIATION:
      if (session->dev_on && session_picks(session, sk).size() < 2) {
        session->dev_on = false;
        session_note(session, "偏差标记：关");
        break;
      }
      if (!session_c_deviation_mark(session, sk, session_picks(session, sk))) {
        session_note(session, "两条曲线的偏差：先选两条曲线（Shift 加选）");
        return true;
      }
      SNPRINTF(note, "从第一条到第二条：最大偏差 %.5g（红线），最小 %.5g（蓝线）。再按一次（不选东西）关掉标记",
               session->dev_max, session->dev_min);
      session_note(session, note);
      break;
    case SKETCH_KM_SHOW_SELF_ISECT: {
      session->show_self = !session->show_self;
      Vector<float2> hits;
      session_c_self_hits(sk, hits);
      if (session->show_self) {
        SNPRINTF(note, "自交标记：开（现在有 %d 处自交，画红叉）", int(hits.size()));
      }
      else {
        STRNCPY(note, "自交标记：关");
      }
      session_note(session, note);
      /* The count, for tests. */
      if (wmWindowManager *wm = CTX_wm_manager(C)) {
        IDProperty *props = IDP_EnsureProperties(&wm->id);
        if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sketch_self_hits")) {
          IDP_FreeFromGroup(props, old);
        }
        IDP_AddToGroup(props, bke::idprop::create("sketch_self_hits", int(hits.size())).release());
      }
      break;
    }
    case SKETCH_KM_SHOW_CURVATURE_CIRCLE:
      session->show_osc = !session->show_osc;
      session_c_analysis_hover(session, sk, xy, tol);
      if (session->show_osc && session->osc_ok) {
        SNPRINTF(note, "曲率圆：开（光标下这一点的曲率半径 %.5g）", std::fabs(session->osc_radius));
      }
      else {
        STRNCPY(note, session->show_osc ? "曲率圆：开（把光标放到曲线上）" : "曲率圆：关");
      }
      session_note(session, note);
      break;
  }
  if (session->region != nullptr) {
    ED_region_tag_redraw(session->region);
  }
  return true;
}
