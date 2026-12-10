/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, C5: bend, taper, skew and flow the picked curves in the sketch, for a ring shank drawn flat and bent round.
 *
 * The maps work over the bounding box of the picked curves, its X running along the sketch's X:
 *
 * - Bend: the box's bottom edge is bent round a circle so that it turns by the typed angle
 *   (90 degrees by default), the rest following at its height above that edge.
 * - Taper: heights from the box's middle shrink from 1 at its left to the typed factor (0.5) at
 *   its right.
 * - Skew: points slide along X by their height above the box's bottom times the tangent of the
 *   typed angle (30 degrees).
 * - Flow: the box's middle line is laid along the last picked curve, stretched to its length; the
 *   rest follow at their height above that line, along the curve's normal.
 *
 * Bending and flowing do not keep lines lines or arcs arcs: every picked curve is sampled, mapped
 * and fitted again as a cubic control-point curve within a ten-thousandth of its size. Ends that
 * picked curves share stay shared; ends shared with curves not picked come apart. Points move.
 * The old curves and their constraints go: it is done once. Included in editcurve_sketch_round4b.inc.
 */

enum {
  SESSION_DEFORM_BEND = 0,
  SESSION_DEFORM_TAPER = 1,
  SESSION_DEFORM_SKEW = 2,
  SESSION_DEFORM_FLOW = 3,
};

struct SessionDeform {
  int kind = SESSION_DEFORM_BEND;
  double value = 0.0;
  double x0 = 0.0, len = 1.0, ybase = 0.0, ymid = 0.0;
  /** Flow: the path and its arc lengths. */
  SketchCurve path;
  SessionArcTable tab;
};

static double2 session_deform_map(const SessionDeform &d, const double2 p)
{
  const double u = p.x - d.x0;
  switch (d.kind) {
    case SESSION_DEFORM_BEND: {
      const double R = d.len / d.value;
      const double th = u / R;
      const double v = p.y - d.ybase;
      return double2(d.x0, d.ybase + R) + double2(std::sin(th), -std::cos(th)) * (R - v);
    }
    case SESSION_DEFORM_TAPER: {
      const double f = 1.0 + (d.value - 1.0) * std::clamp(u / d.len, 0.0, 1.0);
      return double2(p.x, d.ymid + (p.y - d.ymid) * f);
    }
    case SESSION_DEFORM_SKEW:
      return double2(p.x + (p.y - d.ybase) * std::tan(d.value), p.y);
    default: {
      const double s = std::clamp(u / d.len, 0.0, 1.0) * d.tab.total;
      const double t = session_arc_param(d.tab, s);
      const double2 g = math::normalize(d.path.tangent(t));
      return d.path.eval(t) + double2(-g.y, g.x) * (p.y - d.ymid);
    }
  }
}

/** The map of point \a p, once: a point the picked curves share goes to one new point. */
static int session_deform_point(Sketch *sk, const SessionDeform &d, const int p, Map<int, int> &moved)
{
  return moved.lookup_or_add_cb(p, [&]() {
    const double2 q = session_deform_map(d, double2(sk->points[p].co[0], sk->points[p].co[1]));
    const SketchPoint src = sk->points[p];
    return session_add_point(sk, float(q.x), float(q.y), 0, session_point_local_z(src), (src.flag & SKETCH_POINT_3D) != 0);
  });
}

/** Curve \a ent mapped by \a d as a cubic control-point curve. \return It, or -1. */
static int session_deform_curve(Sketch *sk, const SessionDeform &d, const int ent, Map<int, int> &moved, double &r_err)
{
  SketchCurve c;
  if (!session_curve(sk, ent, c)) {
    return -1;
  }
  const bool closed = c.closed();
  const int first = closed ? -1 : session_curve_end_point(sk, ent, false);
  const int last = closed ? -1 : session_curve_end_point(sk, ent, true);
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  const int m = 320;
  Vector<double3> pts;
  double2 lo(1.0e300), hi(-1.0e300);
  for (int i = 0; i < (closed ? m : m + 1); i++) {
    const double2 q = session_deform_map(d, c.eval(c.at_frac(double(i) / double(m))));
    pts.append(double3(q.x, q.y, 0.0));
    lo = math::min(lo, q);
    hi = math::max(hi, q);
  }
  /* The ends exactly where their points go. */
  const int pa = (first >= 0) ? session_deform_point(sk, d, first, moved) : -1;
  const int pb = (last >= 0) ? session_deform_point(sk, d, last, moved) : -1;
  if (pa >= 0) {
    pts.first() = double3(sk->points[pa].co[0], sk->points[pa].co[1], 0.0);
  }
  if (pb >= 0) {
    pts.last() = double3(sk->points[pb].co[0], sk->points[pb].co[1], 0.0);
  }
  Vector<double3> ctrl;
  const double err = session_fit_3d(pts, closed, 48, std::max(math::distance(lo, hi), 1.0e-6) * 1.0e-4, ctrl);
  if (err < 0.0 || ctrl.size() < 4) {
    return -1;
  }
  r_err = std::max(r_err, err);
  Vector<int> ids;
  for (int i = 0; i < ctrl.size(); i++) {
    if (i == 0 && pa >= 0) {
      ids.append(pa);
    }
    else if (i == ctrl.size() - 1 && pb >= 0) {
      ids.append(pb);
    }
    else {
      ids.append(session_add_point(sk, float(ctrl[i].x), float(ctrl[i].y), 0, z, as_3d));
    }
  }
  const int sp = session_push_spline(sk, ids.data(), int(ids.size()), 4);
  if (sp >= 0) {
    if (closed) {
      sk->entities[sp].flag |= SKETCH_ENT_CYCLIC;
    }
    sk->entities[sp].flag |= sk->entities[ent].flag & SKETCH_ENT_CONSTRUCTION;
  }
  return sp;
}

/** The deform a typed number could redo is gone. */
static void session_c_deform_forget(SketchSession *session)
{
  session->deform_cmd = 0;
  session->deform_picks.clear();
  for (IDProperty **p : {&session->deform_before, &session->deform_after}) {
    if (*p != nullptr) {
      IDP_FreeProperty(*p);
      *p = nullptr;
    }
  }
}

static const char *session_deform_name(const int kind)
{
  return kind == SESSION_DEFORM_BEND  ? "弯曲" :
         kind == SESSION_DEFORM_TAPER ? "锥化" :
         kind == SESSION_DEFORM_SKEW  ? "歪斜" :
                                        "沿曲线流动";
}

/** Deform the picks by command \a cmd with \a value (or its default when \a typed is false). */
static bool session_c_deform_apply(bContext *C, SketchSession *session, Sketch *sk, const int cmd, const bool typed, const double value)
{
  SessionDeform d;
  d.kind = cmd == SKETCH_KM_DEFORM_BEND  ? SESSION_DEFORM_BEND :
           cmd == SKETCH_KM_DEFORM_TAPER ? SESSION_DEFORM_TAPER :
           cmd == SKETCH_KM_DEFORM_SKEW  ? SESSION_DEFORM_SKEW :
                                           SESSION_DEFORM_FLOW;
  Vector<int> picks;
  for (const int e : session_picks(session, sk)) {
    if (!(sk->entities[e].flag & SKETCH_ENT_REFERENCE)) {
      picks.append_non_duplicates(e);
    }
  }
  if (d.kind == SESSION_DEFORM_FLOW) {
    if (picks.size() < 2 || !session_curve(sk, picks.last(), d.path)) {
      session_note(session, "沿曲线流动：先选要变形的，最后选路径曲线（Shift 加选）");
      return true;
    }
    session_arc_table(d.path, d.tab);
    picks.remove_last();
  }
  if (picks.is_empty()) {
    session_note(session, "先选要变形的曲线");
    return true;
  }
  /* The box of what is picked. */
  double2 lo(1.0e300), hi(-1.0e300);
  for (const int e : picks) {
    SketchCurve c;
    if (sk->entities[e].type == SKETCH_ENT_POINT && session_idx_ok(sk, sk->entities[e].p0)) {
      const double2 p(sk->points[sk->entities[e].p0].co[0], sk->points[sk->entities[e].p0].co[1]);
      lo = math::min(lo, p);
      hi = math::max(hi, p);
    }
    else if (session_curve(sk, e, c)) {
      double2 a, b;
      BKE_sketch_curve_bounds(c, a, b);
      lo = math::min(lo, a);
      hi = math::max(hi, b);
    }
  }
  d.x0 = lo.x;
  d.len = hi.x - lo.x;
  d.ybase = lo.y;
  d.ymid = 0.5 * (lo.y + hi.y);
  if (!(d.len > 1.0e-9) && d.kind != SESSION_DEFORM_SKEW) {
    session_note(session, "选中的曲线在 X 方向上没有长度，变不了形");
    return true;
  }
  switch (d.kind) {
    case SESSION_DEFORM_BEND:
      d.value = DEG2RAD(typed ? value : 90.0);
      if (std::fabs(d.value) < 1.0e-6) {
        session_note(session, "弯曲：角度不能是 0");
        return true;
      }
      break;
    case SESSION_DEFORM_TAPER:
      d.value = typed ? value : 0.5;
      break;
    case SESSION_DEFORM_SKEW:
      d.value = DEG2RAD(std::clamp(typed ? value : 30.0, -85.0, 85.0));
      break;
    default:
      break;
  }
  /* By uid: deleting renumbers. */
  Vector<int> uids;
  for (const int e : picks) {
    uids.append(session_uid(sk, e));
  }
  Map<int, int> moved;
  Vector<int> gone, made;
  double err = 0.0;
  for (const int uid : uids) {
    const int e = session_ent_of_uid(sk, uid);
    if (e < 0) {
      continue;
    }
    if (sk->entities[e].type == SKETCH_ENT_POINT) {
      const int q = session_deform_point(sk, d, sk->entities[e].p0, moved);
      made.append(session_add_entity(sk, SKETCH_ENT_POINT, q, -1, -1, 0.0f, 0.0f));
      gone.append(e);
      continue;
    }
    const int sp = session_deform_curve(sk, d, e, moved, err);
    if (sp >= 0) {
      made.append(sp);
      gone.append(e);
    }
  }
  if (made.is_empty()) {
    session_note(session, "没有变形成");
    return false;
  }
  Vector<int> made_uids;
  for (const int e : made) {
    made_uids.append(session_uid(sk, e));
  }
  session_delete_entities(sk, gone);
  session_forget_picks(session);
  for (const int uid : made_uids) {
    const int e = session_ent_of_uid(sk, uid);
    if (e >= 0) {
      session->sel.append(e);
    }
  }
  session_publish(C, session, sk);
  session_solve(C, session, sk, true);
  const char *unit = (d.kind == SESSION_DEFORM_TAPER) ? "" : "°";
  const double shown = (d.kind == SESSION_DEFORM_TAPER) ? d.value : RAD2DEG(d.value);
  char note[240];
  if (d.kind == SESSION_DEFORM_FLOW) {
    SNPRINTF(note, "已沿曲线流动 %d 条（重新拟合成控制点曲线，偏差 %.2g；一次性，原来的约束去掉）", int(made.size()), err);
  }
  else {
    SNPRINTF(note, "已%s %d 条，%.4g%s（现在打数字改它；重新拟合成控制点曲线，偏差 %.2g；一次性，原来的约束去掉）",
             session_deform_name(d.kind), int(made.size()), shown, unit, err);
  }
  session_note(session, note);
  return true;
}

/**
 * A number typed right after a deform, with nothing changed since: the deform again with that
 * value, from the sketch as it was before it, in place of the last step (as a pattern's count).
 */
static bool session_deform_take_number(bContext *C, SketchSession *session, Sketch * /*sk*/, const float value)
{
  if (session->deform_cmd == 0 || session->deform_after == nullptr || session->deform_before == nullptr) {
    return false;
  }
  if (!session_state_equals_current(session->ob, session->deform_after)) {
    session->deform_cmd = 0;
    return false;
  }
  session_group_restore(C, session, session->deform_before);
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return true;
  }
  session->sel.clear();
  for (const int uid : session->deform_picks) {
    const int e = session_ent_of_uid(sk, uid);
    if (e >= 0) {
      session->sel.append(e);
    }
  }
  if (session_c_deform_apply(C, session, sk, session->deform_cmd, true, double(value))) {
    IDP_FreeProperty(session->deform_after);
    session->deform_after = session_group_copy(session->ob);
  }
  BKE_sketch_free(sk);
  session->keep_status = true;
  return true;
}

static bool session_run_c_deform(bContext *C, SketchSession *session, Sketch *sk, const int cmd)
{
  if (!ELEM(cmd, SKETCH_KM_DEFORM_BEND, SKETCH_KM_DEFORM_TAPER, SKETCH_KM_DEFORM_SKEW, SKETCH_KM_DEFORM_FLOW)) {
    return false;
  }
  const bool typed = hasNumInput(&session->num);
  const double value = typed ? double(session->num.val[0]) : 0.0;
  session_num_reset(session);
  /* What a number typed next redoes it from. */
  Vector<int> pick_uids;
  for (const int e : session_picks(session, sk)) {
    pick_uids.append(session_uid(sk, e));
  }
  session_publish(C, session, sk);
  IDProperty *before = session_group_copy(session->ob);
  if (!session_c_deform_apply(C, session, sk, cmd, typed, value)) {
    IDP_FreeProperty(before);
    return true;
  }
  session_c_deform_forget(session);
  session->deform_cmd = cmd;
  session->deform_picks = pick_uids;
  session->deform_before = before;
  session->deform_after = session_group_copy(session->ob);
  return true;
}
