/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, C4: the rest of, and lines that go on for ever.
 *
 * - Control points and knots of control-point curves. Off until
 *   turned on: they crowd a curve with snaps. A knot binds the point to the curve at that
 *   parameter.
 * - Along a curve, once: the point at a typed percent of a curve's length, or a typed distance
 * from its end nearer the cursor. On a spline it binds at that
 *   parameter.
 * - Between: the middle of the last two points the cursor snapped to. Off
 *   until turned on.
 * - From: the cursor's point becomes the base of the next point: H and V tracking run through
 * it, and `@x,y` is measured from it.
 * - Infinite lines: a line with #SKETCH_ENT_INFINITE is drawn on across the view, and the cursor
 * snaps onto it and onto where it crosses curves anywhere along it. It is still a line of two points for the solver, which reads lines as
 *   endless anyway.
 *
 * Included in editcurve_sketch_session.inc after editcurve_sketch_snap.inc.
 */

/* Defined later in editcurve_sketch_session.inc and editcurve_sketch_ux.inc. */
static Vector<int> session_picks(const SketchSession *session, const Sketch *sk);
static void session_num_reset(SketchSession *session);

/** A window manager toggle of this file (`sketch_snap_cv`, `sketch_snap_between`). */
static bool session_c_snap_flag(const bContext *C, const char *name)
{
  wmWindowManager *wm = (C != nullptr) ? CTX_wm_manager(C) : nullptr;
  IDProperty *props = (wm != nullptr) ? IDP_GetProperties(&wm->id) : nullptr;
  const IDProperty *p = (props != nullptr) ? IDP_GetPropertyFromGroup(props, name) : nullptr;
  return p != nullptr && p->type == IDP_INT && IDP_int_get(p) != 0;
}

static bool session_c_snap_toggle(bContext *C, const char *name)
{
  wmWindowManager *wm = CTX_wm_manager(C);
  if (wm == nullptr) {
    return false;
  }
  IDProperty *props = IDP_EnsureProperties(&wm->id);
  const bool on = !session_c_snap_flag(C, name);
  if (IDProperty *old = IDP_GetPropertyFromGroup(props, name)) {
    IDP_FreeFromGroup(props, old);
  }
  IDP_AddToGroup(props, bke::idprop::create(name, int(on)).release());
  return on;
}

/** Samples of the curve's arc length: #SketchCurve.length is a rough chord sum. */
static constexpr int SESSION_C_ARC_SAMPLES = 1024;

/** The length of \a c, by the same samples #session_c_param_at_length walks. */
static double session_c_length(const SketchCurve &c)
{
  double run = 0.0;
  double2 prev = c.eval(c.t0);
  for (int i = 1; i <= SESSION_C_ARC_SAMPLES; i++) {
    const double2 p = c.eval(c.at_frac(double(i) / double(SESSION_C_ARC_SAMPLES)));
    run += math::distance(prev, p);
    prev = p;
  }
  return run;
}

/** The parameter at length \a s along \a c, from its start, by sampling. */
static double session_c_param_at_length(const SketchCurve &c, const double s)
{
  const int m = SESSION_C_ARC_SAMPLES;
  double run = 0.0;
  double2 prev = c.eval(c.t0);
  for (int i = 1; i <= m; i++) {
    const double t = c.at_frac(double(i) / double(m));
    const double2 p = c.eval(t);
    const double l = math::distance(prev, p);
    if (run + l >= s && l > 0.0) {
      return c.at_frac((double(i - 1) + (s - run) / l) / double(m));
    }
    run += l;
    prev = p;
  }
  return c.t1;
}

/** The middle of the drawn span of \a c is nearer \a xy at its end than at its start. */
static bool session_c_from_end(const SketchCurve &c, const float xy[2])
{
  const double2 p(xy[0], xy[1]);
  return math::distance(p, c.end()) < math::distance(p, c.start());
}

/** Where an infinite line \a ent lies: a point on it and its unit direction. */
static bool session_c_infinite_line(const Sketch *sk, const int ent, float2 &r_o, float2 &r_d)
{
  const SketchEntity &e = sk->entities[ent];
  if (e.type != SKETCH_ENT_LINE || !(e.flag & SKETCH_ENT_INFINITE) || !session_idx_ok(sk, e.p0) ||
      !session_idx_ok(sk, e.p1))
  {
    return false;
  }
  r_o = float2(sk->points[e.p0].co);
  const float2 d = float2(sk->points[e.p1].co) - r_o;
  const float l = math::length(d);
  if (!(l > 1.0e-8f)) {
    return false;
  }
  r_d = d / l;
  return true;
}

/** The snaps of this file at \a xy, offered to \a best. */
static void session_c_snap(const bContext *C, const Sketch *sk, SketchSession *session, const float xy[2], const float tol, SessionSnapPick &best)
{
  auto offer = [&](const int rank, const int kind, const float co[2], const int ent, const int ent_b = -1) {
    session_snap_consider(best, session_snap_at(rank, kind, co, xy, ent, ent_b), session, tol);
  };
  /* Along a curve, once: ranked above everything, it is what was asked for. */
  if (session->along_mode != 0) {
    int ent = -1;
    double gap = double(tol) * 3.0;
    SketchCurve hit;
    for (int i = 0; i < sk->entities_num; i++) {
      SketchCurve c;
      if (sk->entities[i].type == SKETCH_ENT_POINT || session_ent_is_ref(sk->entities[i]) || !session_curve(sk, i, c)) {
        continue;
      }
      const double d = BKE_sketch_curve_closest(c, double2(xy[0], xy[1]), false, nullptr);
      if (d < gap) {
        gap = d;
        ent = i;
        hit = std::move(c);
      }
    }
    const double length = (ent >= 0) ? session_c_length(hit) : 0.0;
    if (ent >= 0 && length > 0.0) {
      const bool from_end = session_c_from_end(hit, xy);
      double s = (session->along_mode == 1) ? length * std::clamp(double(session->along_value), 0.0, 100.0) / 100.0 :
                                              std::clamp(double(session->along_value), 0.0, length);
      if (session->along_mode == 2 && from_end) {
        s = length - s;
      }
      const double t = session_c_param_at_length(hit, s);
      const float2 co = session_f2(hit.eval(t));
      SessionSnapPick pick = session_snap_at(-1, SKETCH_SNAP_ALONG, co, xy, ent);
      /* Always within reach: the cursor picks the curve, not the point. */
      pick.d = 0.0f;
      if (pick.rank < best.rank || (pick.rank == best.rank && pick.d < best.d)) {
        best = pick;
        session->snap_param = float(hit.span_frac(t));
      }
    }
  }
  /* Control points and knots of control-point curves. */
  if (session_c_snap_flag(C, "sketch_snap_cv")) {
    for (int i = 0; i < sk->entities_num; i++) {
      const SketchEntity &e = sk->entities[i];
      if (e.type != SKETCH_ENT_SPLINE || (e.flag & SKETCH_ENT_FIT) || !session_spline_ok(sk, e)) {
        continue;
      }
      for (int k = 1; k + 1 < e.p1; k++) {
        const int p = sk->extra_pts[e.p0 + k];
        if (p != session->anchor) {
          offer(SNAP_RANK_END, SKETCH_SNAP_CV, sk->points[p].co, i);
        }
      }
      SketchCurve c;
      if (!session_curve(sk, i, c)) {
        continue;
      }
      /* Above the curve's middle by length, which is often right next to a knot. */
      for (int k = 0; k + 1 < c.pieces.size(); k++) {
        offer(SNAP_RANK_CENTER, SKETCH_SNAP_KNOT, session_f2(c.eval(c.pieces[k].tb)), i);
      }
    }
    if (best.kind == SKETCH_SNAP_KNOT) {
      /* The knot's parameter on its curve, for the binding. */
      SketchCurve c;
      double t = 0.0;
      if (session_curve(sk, best.ent, c)) {
        BKE_sketch_curve_closest(c, double2(best.co[0], best.co[1]), false, &t);
        session->snap_param = float(c.span_frac(t));
      }
    }
  }
  /* Between the last two points snapped to. */
  if (session_c_snap_flag(C, "sketch_snap_between") && session->track_num >= 2) {
    const float *a = session->track[session->track_num - 2];
    const float *b = session->track[session->track_num - 1];
    const float mid[2] = {0.5f * (a[0] + b[0]), 0.5f * (a[1] + b[1])};
    if (len_v2v2(a, b) > 1.0e-6f) {
      offer(SNAP_RANK_MID, SKETCH_SNAP_BETWEEN, mid, -1);
    }
  }
  /* Infinite lines: on them anywhere, and where they cross curves. */
  for (int i = 0; i < sk->entities_num; i++) {
    float2 o, d;
    if (!session_c_infinite_line(sk, i, o, d)) {
      continue;
    }
    const float t = math::dot(float2(xy) - o, d);
    const float2 foot = o + d * t;
    offer(SNAP_RANK_ON, SKETCH_SNAP_ON, foot, i);
    SketchCurve line;
    if (!session_curve(sk, i, line)) {
      continue;
    }
    for (int j = 0; j < sk->entities_num; j++) {
      SketchCurve c;
      if (j == i || sk->entities[j].type == SKETCH_ENT_POINT || !session_curve(sk, j, c)) {
        continue;
      }
      if (BKE_sketch_curve_closest(c, double2(xy[0], xy[1]), true, nullptr) > double(tol) * 2.0) {
        continue;
      }
      const int flag = SKETCH_ISECT_EXTEND_A |
                       ((sk->entities[j].flag & SKETCH_ENT_INFINITE) ? SKETCH_ISECT_EXTEND_B : 0);
      Vector<SketchCurveHit> hits;
      BKE_sketch_curve_intersect(line, c, std::max(1.0e-6, double(tol) * 1.0e-4), flag, hits);
      for (const SketchCurveHit &h : hits) {
        offer(SNAP_RANK_ISECT, SKETCH_SNAP_ISECT, session_f2(h.co), i, j);
      }
    }
  }
}

/** Bind \a point to a snap of this file. \return False when the snap is not one of them. */
static bool session_c_snap_bind(Sketch *sk, const SketchSession *session, const int point)
{
  const int kind = session->snap_kind;
  const int ent = session->snap_ent;
  if (!ELEM(kind, SKETCH_SNAP_ALONG, SKETCH_SNAP_KNOT, SKETCH_SNAP_CV, SKETCH_SNAP_BETWEEN)) {
    return false;
  }
  if (ELEM(kind, SKETCH_SNAP_CV, SKETCH_SNAP_BETWEEN) || ent < 0 || ent >= sk->entities_num) {
    /* A control point is merged with; the middle of two points only places it. */
    return true;
  }
  const int pent = session_point_entity(sk, point);
  if (sk->entities[ent].type == SKETCH_ENT_SPLINE && !(sk->entities[ent].flag & SKETCH_ENT_FIT)) {
    /* At that parameter of the spline. */
    session_add_constraint(sk, SKETCH_CONS_SPLINE_POINT, ent, pent, 0, SKETCH_SUB_P0, session->snap_param, nullptr);
  }
  else if (session_point_lies_on(sk, point, ent)) {
    session_add_constraint(sk, SKETCH_CONS_COINCIDENT, pent, ent, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, nullptr);
  }
  return true;
}

/** A point was placed: the one-shot snaps are used up. */
static void session_c_snap_placed(SketchSession *session)
{
  session->along_mode = 0;
  session->from_on = false;
}

/** The parts of infinite lines past their points, dashed, across \a reach on both sides. */
static void session_draw_infinite_lines(const Sketch *sk, const uint pos, const float reach, const float px)
{
  for (int i = 0; i < sk->entities_num; i++) {
    float2 o, d;
    if (!session_c_infinite_line(sk, i, o, d)) {
      continue;
    }
    const SketchEntity &e = sk->entities[i];
    const float len = math::distance(float2(sk->points[e.p0].co), float2(sk->points[e.p1].co));
    float a0[3], a1[3], b0[3], b1[3];
    session_local_to_world(sk, o.x - d.x * reach, o.y - d.y * reach, 0.0f, a0);
    session_local_to_world(sk, o.x, o.y, 0.0f, a1);
    session_local_to_world(sk, o.x + d.x * len, o.y + d.y * len, 0.0f, b0);
    session_local_to_world(sk, o.x + d.x * (len + reach), o.y + d.y * (len + reach), 0.0f, b1);
    session_dashed(pos, a0, a1, px);
    session_dashed(pos, b0, b1, px);
  }
}

static bool session_run_c_snap(bContext *C, SketchSession *session, Sketch *sk, const int cmd, const float xy[2])
{
  if (!ELEM(cmd,
            SKETCH_KM_SNAP_CV,
            SKETCH_KM_SNAP_BETWEEN,
            SKETCH_KM_SNAP_PERCENT,
            SKETCH_KM_SNAP_ALONG,
            SKETCH_KM_SNAP_FROM,
            SKETCH_KM_LINE_INFINITE))
  {
    return false;
  }
  const bool typed = hasNumInput(&session->num);
  const float value = typed ? float(session->num.val[0]) : 0.0f;
  session_num_reset(session);
  switch (cmd) {
    case SKETCH_KM_SNAP_CV:
      session_note(session, session_c_snap_toggle(C, "sketch_snap_cv") ?
                                "捕捉控制点和节点：开（只对控制点曲线；节点处的点会挂在曲线的那个参数上）" :
                                "捕捉控制点和节点：关");
      return true;
    case SKETCH_KM_SNAP_BETWEEN:
      session_note(session, session_c_snap_toggle(C, "sketch_snap_between") ?
                                "两点之间：开（光标先后碰过的两个点的正中间可以捕捉）" :
                                "两点之间：关");
      return true;
    case SKETCH_KM_SNAP_PERCENT:
    case SKETCH_KM_SNAP_ALONG: {
      if (!typed) {
        session_note(session, cmd == SKETCH_KM_SNAP_PERCENT ? "沿线百分比：先打 0 到 100" : "沿线距离：先打距离");
        return true;
      }
      session->along_mode = (cmd == SKETCH_KM_SNAP_PERCENT) ? 1 : 2;
      session->along_value = value;
      char note[160];
      SNPRINTF(note,
               cmd == SKETCH_KM_SNAP_PERCENT ? "下一个点落在光标下曲线长度的 %.4g%% 处（从曲线起点量起）" :
                                               "下一个点落在光标下曲线上、离光标近的那端 %.4g 处",
               value);
      session_note(session, note);
      return true;
    }
    case SKETCH_KM_SNAP_FROM: {
      const float co[2] = {xy[0], xy[1]};
      copy_v2_v2(session->from_base, co);
      session->from_on = true;
      session_track_push(session, co);
      char note[160];
      SNPRINTF(note, "基点 (%.4g, %.4g)：下一个点的 @x,y 从这里量，水平竖直对齐也过这里", co[0], co[1]);
      session_note(session, note);
      return true;
    }
    case SKETCH_KM_LINE_INFINITE: {
      int changed = 0;
      bool on = false;
      for (const int e : session_picks(session, sk)) {
        if (sk->entities[e].type != SKETCH_ENT_LINE || (sk->entities[e].flag & SKETCH_ENT_REFERENCE)) {
          continue;
        }
        on = !(sk->entities[e].flag & SKETCH_ENT_INFINITE);
        if (on) {
          sk->entities[e].flag |= SKETCH_ENT_INFINITE | SKETCH_ENT_CONSTRUCTION;
        }
        else {
          sk->entities[e].flag &= ~SKETCH_ENT_INFINITE;
        }
        changed++;
      }
      if (changed == 0) {
        session_note(session, "无限辅助线：先选一条或几条线");
        return true;
      }
      session_publish(C, session, sk);
      session_solve(C, session, sk, true);
      char note[128];
      SNPRINTF(note, on ? "已把 %d 条线改成无限辅助线（构造线，两头画到视图外，捕捉和交点按无限长算）" :
                          "已把 %d 条线改回有限长",
               changed);
      session_note(session, note);
      return true;
    }
  }
  return false;
}
