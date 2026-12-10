/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, 40.2 and 40.3: the 3D helix with its own start and end radius, pitch, points per turn
 * and direction, and a helix round another curve
 *. The helix is a cubic control-point spline of 3D points, fitted to
 * the exact helix, so it runs at the radius asked for. Its settings are kept by uid in the curve's
 * `sketch_helices` system property, so a helix picked later is made again in place when a setting
 * changes; one round a curve is fitted again when that curve changes. Included in
 * editcurve_sketch_round4b.inc.
 */

static constexpr const char *SKETCH_HELIX_GROUP = "sketch_helices";

/** What a helix is made from. */
struct SessionHelix {
  float center[2] = {0.0f, 0.0f};
  float r0 = 0.4f;
  /** Negative: the same as #r0. */
  float r1 = -1.0f;
  float pitch = 0.25f;
  float z0 = 0.0f;
  int turns = 3;
  int per_turn = 8;
  bool clockwise = false;
  /** Uid of the curve it winds round; 0 for a helix round the sketch normal. */
  int path_uid = 0;

  float end_radius() const
  {
    return (r1 >= 0.0f) ? r1 : r0;
  }
};

/** The exact helix, sampled evenly. */
static bool session_helix_samples(const Sketch *sk, const SessionHelix &h, Vector<double3> &r_pts, bool &r_closed)
{
  r_pts.clear();
  r_closed = false;
  const int turns = std::clamp(h.turns, 1, 64);
  const int m = turns * 32;
  const double sign = h.clockwise ? -1.0 : 1.0;
  const double ra = double(h.r0), rb = double(h.end_radius());
  if (h.path_uid > 0) {
    const int path = session_ent_of_uid(sk, h.path_uid);
    SketchCurve pc;
    if (path < 0 || !BKE_sketch_curve_build(sk, path, pc)) {
      return false;
    }
    SessionArcTable tab;
    session_arc_table(pc, tab);
    if (!(tab.total > 1.0e-9)) {
      return false;
    }
    r_closed = tab.closed;
    for (int i = 0; i < (r_closed ? m : m + 1); i++) {
      const double f = double(i) / double(m);
      const double t = session_arc_param(tab, f * tab.total);
      const double2 p = pc.eval(t);
      const double2 g = math::normalize(pc.tangent(t));
      const double2 nrm(-g.y, g.x);
      const double th = 2.0 * M_PI * double(turns) * f * sign;
      const double r = ra + (rb - ra) * f;
      const double2 xy = p + nrm * (r * std::cos(th));
      r_pts.append(double3(xy.x, xy.y, double(h.z0) + r * std::sin(th)));
    }
    return true;
  }
  for (int i = 0; i <= m; i++) {
    const double f = double(i) / double(m);
    const double th = 2.0 * M_PI * double(turns) * f * sign;
    const double r = ra + (rb - ra) * f;
    r_pts.append(double3(double(h.center[0]) + r * std::cos(th),
                         double(h.center[1]) + r * std::sin(th),
                         double(h.z0) + double(h.pitch) * double(turns) * f));
  }
  return true;
}

/** Least squares cubic through 3D samples at even parameters: x and y, then z, on the same basis. */
static bool session_fit_spline_3d(Span<double3> pts, const bool closed, const int n, Vector<double3> &r_ctrl)
{
  const int m = int(pts.size());
  Vector<double2> xy, zz;
  Vector<double> ts;
  for (int i = 0; i < m; i++) {
    xy.append(double2(pts[i].x, pts[i].y));
    zz.append(double2(pts[i].z, 0.0));
    ts.append(closed ? double(i) / double(m) : double(i) / double(m - 1));
  }
  Vector<double2> cxy, cz;
  if (!session_fit_spline(xy, ts, n, closed, cxy) || !session_fit_spline(zz, ts, n, closed, cz) ||
      cxy.size() != cz.size())
  {
    return false;
  }
  r_ctrl.clear();
  for (int i = 0; i < cxy.size(); i++) {
    r_ctrl.append(double3(cxy[i].x, cxy[i].y, cz[i].x));
  }
  return true;
}

static int session_helix_controls(const SessionHelix &h, const bool closed)
{
  const int n = std::clamp(h.turns, 1, 64) * std::clamp(h.per_turn, 4, 32);
  return std::clamp(closed ? n : n + 1, 4, 600);
}

/** Make helix \a h. \return The spline, or -1. */
static int session_helix_make(Sketch *sk, const SessionHelix &h)
{
  Vector<double3> pts;
  bool closed = false;
  Vector<double3> ctrl;
  if (!session_helix_samples(sk, h, pts, closed) ||
      !session_fit_spline_3d(pts, closed, session_helix_controls(h, closed), ctrl))
  {
    return -1;
  }
  Vector<int> ids;
  for (const double3 &q : ctrl) {
    ids.append(session_add_point(sk, float(q.x), float(q.y), 0, float(q.z), true));
  }
  const int sp = session_push_spline(sk, ids.data(), int(ids.size()), 4);
  if (sp >= 0 && closed) {
    sk->entities[sp].flag |= SKETCH_ENT_CYCLIC;
  }
  return sp;
}

static void session_helix_store(Object *ob, Sketch *sk, const int ent, const SessionHelix &h)
{
  IDProperty *group = session_sys_group(ob, SKETCH_HELIX_GROUP, true);
  if (group == nullptr || ent < 0) {
    return;
  }
  char name[32];
  SNPRINTF(name, "h%d", session_uid(sk, ent));
  if (IDProperty *old = IDP_GetPropertyFromGroup(group, name)) {
    IDP_FreeFromGroup(group, old);
  }
  IDProperty *rec = bke::idprop::create_group(name).release();
  const float f[6] = {h.center[0], h.center[1], h.r0, h.r1, h.pitch, h.z0};
  const int i[4] = {h.turns, h.per_turn, int(h.clockwise), h.path_uid};
  IDP_AddToGroup(rec, bke::idprop::create("f", Span<float>(f, 6)).release());
  IDP_AddToGroup(rec, bke::idprop::create("i", Span<int>(i, 4)).release());
  IDP_AddToGroup(group, rec);
}

static bool session_helix_read(const IDProperty *rec, SessionHelix &r_h)
{
  if (rec == nullptr) {
    return false;
  }
  const IDProperty *f = IDP_GetPropertyTypeFromGroup(rec, "f", IDP_ARRAY);
  const IDProperty *i = IDP_GetPropertyTypeFromGroup(rec, "i", IDP_ARRAY);
  if (f == nullptr || i == nullptr || f->len != 6 || i->len != 4 || f->subtype != IDP_FLOAT ||
      i->subtype != IDP_INT)
  {
    return false;
  }
  const float *fv = static_cast<const float *>(IDP_array_voidp_get(f));
  const int *iv = static_cast<const int *>(IDP_array_voidp_get(i));
  r_h.center[0] = fv[0];
  r_h.center[1] = fv[1];
  r_h.r0 = fv[2];
  r_h.r1 = fv[3];
  r_h.pitch = fv[4];
  r_h.z0 = fv[5];
  r_h.turns = iv[0];
  r_h.per_turn = iv[1];
  r_h.clockwise = iv[2] != 0;
  r_h.path_uid = iv[3];
  return true;
}

/** The helix record of entity \a ent, or null. */
static IDProperty *session_helix_record(Object *ob, const Sketch *sk, const int ent)
{
  IDProperty *group = session_sys_group(ob, SKETCH_HELIX_GROUP, false);
  if (group == nullptr || ent < 0 || ent >= sk->entities_num || sk->entities[ent].uid <= 0) {
    return nullptr;
  }
  char name[32];
  SNPRINTF(name, "h%d", sk->entities[ent].uid);
  return IDP_GetPropertyTypeFromGroup(group, name, IDP_GROUP);
}

/** A picked helix, or -1. */
static int session_picked_helix(const SketchSession *session, const Sketch *sk)
{
  for (const int e : session->sel) {
    if (e >= 0 && e < sk->entities_num && session_helix_record(session->ob, sk, e) != nullptr) {
      return e;
    }
  }
  if (session->active_line >= 0 && session_helix_record(session->ob, sk, session->active_line) != nullptr) {
    return session->active_line;
  }
  return -1;
}

/** Helix \a ent made again from \a h, with its record. \return The new spline, or -1. */
static int session_helix_remake(Object *ob, Sketch *sk, const int ent, const SessionHelix &h)
{
  if (IDProperty *old = session_helix_record(ob, sk, ent)) {
    IDP_FreeFromGroup(session_sys_group(ob, SKETCH_HELIX_GROUP, false), old);
  }
  const Vector<int> gone = {ent};
  session_delete_entities(sk, gone);
  const int made = session_helix_make(sk, h);
  if (made >= 0) {
    session_helix_store(ob, sk, made, h);
  }
  return made;
}

/**
 * 40.3: helices round a curve fitted again to the curve as it is now, into the same control
 * points, so what holds them keeps holding. A helix whose curve is gone stays as it is.
 */
static void session_helices_refresh(Object *ob, Sketch *sk)
{
  IDProperty *group = session_sys_group(ob, SKETCH_HELIX_GROUP, false);
  if (group == nullptr) {
    return;
  }
  Vector<IDProperty *> stale;
  for (IDProperty &rec : group->data.group) {
    SessionHelix h;
    const int uid = atoi(rec.name + 1);
    const int ent = session_ent_of_uid(sk, uid);
    if (ent < 0 || !session_helix_read(&rec, h)) {
      stale.append(&rec);
      continue;
    }
    if (h.path_uid <= 0 || session_ent_of_uid(sk, h.path_uid) < 0) {
      continue;
    }
    const SketchEntity &e = sk->entities[ent];
    Vector<double3> pts;
    bool closed = false;
    Vector<double3> ctrl;
    if (e.type != SKETCH_ENT_SPLINE || !session_helix_samples(sk, h, pts, closed) ||
        closed != ((e.flag & SKETCH_ENT_CYCLIC) != 0) ||
        !session_fit_spline_3d(pts, closed, e.p1, ctrl) || ctrl.size() != e.p1)
    {
      continue;
    }
    for (int k = 0; k < e.p1; k++) {
      const int p = sk->extra_pts[e.p0 + k];
      if (!session_idx_ok(sk, p)) {
        break;
      }
      sk->points[p].co[0] = float(ctrl[k].x);
      sk->points[p].co[1] = float(ctrl[k].y);
      const float z = float(ctrl[k].z);
      sk->points[p].flag |= SKETCH_POINT_3D;
      memcpy(&sk->points[p]._pad, &z, sizeof(z));
    }
  }
  for (IDProperty *rec : stale) {
    IDP_FreeFromGroup(group, rec);
  }
}

static void session_helix_text(const SessionHelix &h, char *r_text, const size_t len)
{
  const float r1 = h.end_radius();
  char radius[64], rise[64];
  if (std::fabs(r1 - h.r0) < 1.0e-6f) {
    SNPRINTF(radius, "半径 %.4g", h.r0);
  }
  else {
    SNPRINTF(radius, "半径 %.4g → %.4g", h.r0, r1);
  }
  if (h.path_uid > 0) {
    STRNCPY(rise, "绕曲线");
  }
  else {
    SNPRINTF(rise, "螺距 %.4g", h.pitch);
  }
  BLI_snprintf(r_text, len, "%d 圈，%s，%s，每圈 %d 点，%s", h.turns, radius, rise, h.per_turn,
               h.clockwise ? "顺时针" : "逆时针");
}

/** The setting command \a cmd set to \a value in \a h, as typed. False when it does not take it. */
static bool session_helix_set(SessionHelix &h, const int cmd, const bool typed, const float value)
{
  switch (cmd) {
    case SKETCH_KM_HELIX_TURNS:
      if (!typed || value < 1.0f) {
        return false;
      }
      h.turns = std::clamp(int(std::lround(value)), 1, 64);
      return true;
    case SKETCH_KM_HELIX_RADIUS:
      if (!typed || !(value > 0.0f)) {
        return false;
      }
      h.r0 = value;
      return true;
    case SKETCH_KM_HELIX_END_RADIUS:
      /* Nothing typed: the end radius is the start radius again. */
      h.r1 = (typed && value >= 0.0f) ? value : -1.0f;
      return true;
    case SKETCH_KM_HELIX_PITCH:
      if (!typed || !(std::fabs(value) > 1.0e-6f)) {
        return false;
      }
      h.pitch = value;
      return true;
    case SKETCH_KM_HELIX_POINTS:
      if (!typed || value < 4.0f) {
        return false;
      }
      h.per_turn = std::clamp(int(std::lround(value)), 4, 32);
      return true;
    case SKETCH_KM_HELIX_DIRECTION:
      h.clockwise = !h.clockwise;
      return true;
    default:
      return false;
  }
}

/** The settings of the next helix follow what was set on a helix. */
static void session_helix_keep(SketchSession *session, const SessionHelix &h)
{
  session->helix_r0 = h.r0;
  session->helix_r1 = h.r1;
  session->helix_pitch = h.pitch;
  session->helix_turns = h.turns;
  session->helix_per_turn = h.per_turn;
  session->helix_clockwise = h.clockwise;
}

/** Setting \a cmd applied to the picked helix. \return The new spline, or -1 (with a note). */
static int session_helix_apply(SketchSession *session, Sketch *sk, const int cmd, const bool typed, const float value, SessionHelix &r_h)
{
  const int ent = session_picked_helix(session, sk);
  if (ent < 0 || !session_helix_read(session_helix_record(session->ob, sk, ent), r_h)) {
    return -1;
  }
  if (!session_helix_set(r_h, cmd, typed, value)) {
    session_note(session, "这个数不能用在螺旋上");
    return -1;
  }
  session_helix_keep(session, r_h);
  const int made = session_helix_remake(session->ob, sk, ent, r_h);
  if (made < 0) {
    session_note(session, "螺旋线没有重做成");
  }
  return made;
}

static const char *session_helix_setting_name(const int cmd)
{
  switch (cmd) {
    case SKETCH_KM_HELIX_TURNS:
      return "圈数";
    case SKETCH_KM_HELIX_RADIUS:
      return "起始半径";
    case SKETCH_KM_HELIX_END_RADIUS:
      return "末端半径";
    case SKETCH_KM_HELIX_PITCH:
      return "螺距";
    case SKETCH_KM_HELIX_POINTS:
      return "每圈点数";
    default:
      return "";
  }
}

/**
 * A number typed after a helix setting was picked from the menu with a helix picked and nothing
 * typed: that setting of the helix, as it is typed. \return False when no setting waits for one.
 */
static bool session_helix_take_number(bContext *C, SketchSession *session, Sketch *sk, const float value)
{
  if (session->helix_edit == 0 || session->phase != 0 || session->tool != SKETCH_TOOL_SELECT ||
      session->active_cons >= 0)
  {
    return false;
  }
  if (session_picked_helix(session, sk) < 0) {
    session->helix_edit = 0;
    return false;
  }
  SessionHelix h;
  const int made = session_helix_apply(session, sk, session->helix_edit, true, value, h);
  if (made < 0) {
    session->keep_status = true;
    return true;
  }
  session->sel = {made};
  session->active_line = made;
  session_publish(C, session, sk);
  session_solve(C, session, sk, true);
  char text[160], note[256];
  session_helix_text(h, text, sizeof(text));
  SNPRINTF(note, "螺旋%s：%s", session_helix_setting_name(session->helix_edit), text);
  session_note(session, note);
  session->keep_status = true;
  return true;
}

/** The helix settings of the next helix, from the session. */
static SessionHelix session_helix_settings(const SketchSession *session)
{
  SessionHelix h;
  h.r0 = session->helix_r0;
  h.r1 = session->helix_r1;
  h.pitch = session->helix_pitch;
  h.turns = session->helix_turns;
  h.per_turn = session->helix_per_turn;
  h.clockwise = session->helix_clockwise;
  return h;
}

static bool session_run_b_helix(bContext *C, SketchSession *session, Sketch *sk, const int cmd, const float xy[2], const float tol)
{
  if (!ELEM(cmd,
            SKETCH_KM_HELIX,
            SKETCH_KM_HELIX_AROUND,
            SKETCH_KM_HELIX_TURNS,
            SKETCH_KM_HELIX_RADIUS,
            SKETCH_KM_HELIX_END_RADIUS,
            SKETCH_KM_HELIX_PITCH,
            SKETCH_KM_HELIX_POINTS,
            SKETCH_KM_HELIX_DIRECTION))
  {
    return false;
  }
  const bool typed = hasNumInput(&session->num);
  const float value = typed ? float(session->num.val[0]) : 0.0f;
  session_num_reset(session);
  auto finish = [&](const int made, const SessionHelix &h, const char *lead) {
    session_forget_picks(session);
    session->sel = {made};
    session->active_line = made;
    session_publish(C, session, sk);
    session_solve(C, session, sk, true);
    if (!session->keep_status) {
      char text[160], note[256];
      session_helix_text(h, text, sizeof(text));
      SNPRINTF(note, "%s%s", lead, text);
      session_note(session, note);
    }
  };
  if (cmd == SKETCH_KM_HELIX || cmd == SKETCH_KM_HELIX_AROUND) {
    SessionHelix h = session_helix_settings(session);
    if (typed && value >= 1.0f) {
      h.turns = std::clamp(int(std::lround(value)), 1, 64);
      session->helix_turns = h.turns;
    }
    if (cmd == SKETCH_KM_HELIX_AROUND) {
      Vector<int> picks = session_picks(session, sk);
      int path = -1;
      for (const int e : picks) {
        if (sk->entities[e].type != SKETCH_ENT_POINT) {
          path = e;
        }
      }
      if (path < 0) {
        path = session_nearest_curve(sk, xy, tol);
      }
      if (path < 0) {
        session_note(session, "绕曲线螺旋：先选一条曲线");
        return true;
      }
      h.path_uid = session_uid(sk, path);
      float z = 0.0f;
      bool as_3d = false;
      session_curve_lift(sk, path, z, as_3d);
      h.z0 = z;
    }
    else {
      /* A picked point is the center, else the cursor (snapped as it is): not the nearest point,
       * which near another helix is one of its control points. */
      int pt = -1;
      for (const int e : session_picks(session, sk)) {
        if (sk->entities[e].type == SKETCH_ENT_POINT && session_idx_ok(sk, sk->entities[e].p0)) {
          pt = sk->entities[e].p0;
        }
      }
      h.center[0] = (pt >= 0) ? sk->points[pt].co[0] : xy[0];
      h.center[1] = (pt >= 0) ? sk->points[pt].co[1] : xy[1];
      h.z0 = (pt >= 0) ? session_point_local_z(sk->points[pt]) : 0.0f;
    }
    const int made = session_helix_make(sk, h);
    if (made < 0) {
      session_note(session, "螺旋线没有做成");
      return true;
    }
    session_helix_store(session->ob, sk, made, h);
    finish(made, h,
           cmd == SKETCH_KM_HELIX_AROUND ? "已绕曲线放一条螺旋（曲线一变跟着重拟合）：" :
                                           "已放一条三维螺旋：");
    return true;
  }
  /* A setting. With a helix picked: that helix made again, or, with nothing typed, the next number
   * typed is this setting of it. Without one: the next helix. */
  session->helix_edit = 0;
  const bool needs_number = !ELEM(cmd, SKETCH_KM_HELIX_DIRECTION, SKETCH_KM_HELIX_END_RADIUS);
  if (session_picked_helix(session, sk) >= 0) {
    if (!typed && needs_number) {
      session->helix_edit = cmd;
      char note[128];
      SNPRINTF(note, "打数字改这条螺旋的%s", session_helix_setting_name(cmd));
      session_note(session, note);
      return true;
    }
    SessionHelix h;
    const int made = session_helix_apply(session, sk, cmd, typed, value, h);
    if (made >= 0) {
      finish(made, h, "已重做这条螺旋：");
    }
    return true;
  }
  SessionHelix next = session_helix_settings(session);
  if (!session_helix_set(next, cmd, typed, value)) {
    char note[128];
    SNPRINTF(note, "螺旋%s：先打数字再选（或先选中一条螺旋）", session_helix_setting_name(cmd));
    session_note(session, note);
    return true;
  }
  session_helix_keep(session, next);
  char text[160], note[256];
  session_helix_text(next, text, sizeof(text));
  SNPRINTF(note, "下一条螺旋：%s", text);
  session_note(session, note);
  return true;
}
