/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The sketch plane as a command you confirm: click the command, pick or type, see the plane,
 * Enter commits, Esc drops it. What is already drawn stays in the world. Included from
 * editcurve_sketch_c_plane.inc after the plane math.
 */

static bool session_plane_edit_is(const int cmd)
{
  return ELEM(cmd,
              SKETCH_KM_PLANE_OFFSET,
              SKETCH_KM_PLANE_EDGE,
              SKETCH_KM_PLANE_MID,
              SKETCH_KM_PLANE_SAVE,
              SKETCH_KM_PLANE_RESTORE,
              SKETCH_KM_PLANE_DELETE,
              SKETCH_KM_PLANE_3PT,
              SKETCH_KM_PLANE_THROUGH,
              SKETCH_KM_PLANE_ALONG);
}

static void session_plane_edit_clear(SketchSession *session)
{
  session->plane_edit_cmd = 0;
  session->plane_edit_ok = false;
  session->plane_edit_refused = false;
  session->plane_edit_typed = false;
  session->plane_edit_value = 0.0f;
  session->plane_edit_ent = -1;
  session->plane_edit_t_ok = false;
  session->plane_edit_n = 0;
  session->plane_edit_faces = 0;
  session->plane_edit_tag[0] = '\0';
  session->plane_edit_mark_ok = false;
  for (int i = 0; i < 3; i++) {
    session->plane_edit_pts[i] = -1;
  }
  /* The next digits start a new number. A value already read by the caller is kept in
   * #plane_edit_value. */
  session_num_reset(session);
  session->num.val_flag[0] = 0;
}

static void session_plane_edit_leave(SketchSession *session)
{
  session_reset_stroke_state(session);
  session_plane_edit_clear(session);
}

/** Object-local \a basis as a world matrix, using the sketch object's transform. */
static void session_plane_edit_to_world(const SketchSession *session, const float basis[4][4], float r_world[4][4])
{
  if (session->ob != nullptr) {
    mul_m4_m4m4(r_world, session->ob->object_to_world().ptr(), basis);
  }
  else {
    copy_m4_m4(r_world, basis);
  }
}

static void session_plane_edit_mark_at(SketchSession *session, const float local_basis[4][4])
{
  float world[4][4];
  session_plane_edit_to_world(session, local_basis, world);
  copy_v3_v3(session->plane_edit_mark, world[3]);
  session->plane_edit_mark_ok = true;
}

static void session_plane_edit_refused_now(SketchSession *session, const Sketch *sk, const float to[4][4])
{
  session->plane_edit_refused = sk != nullptr && !session_basis_same_axes(sk->basis, to) &&
                                session_sketch_has_flat_curves(sk);
}

/** A frame in world space: origin, X along \a x_raw, and \a y_hint on the positive Y side. */
static bool session_plane_frame_world(const float origin[3],
                                      const float x_raw[3],
                                      const float y_hint[3],
                                      float r_world[4][4])
{
  float x[3], y[3], z[3];
  copy_v3_v3(x, x_raw);
  if (normalize_v3(x) < 1.0e-8f) {
    return false;
  }
  cross_v3_v3v3(z, x, y_hint);
  if (normalize_v3(z) < 1.0e-8f) {
    return false;
  }
  cross_v3_v3v3(y, z, x);
  normalize_v3(y);
  unit_m4(r_world);
  copy_v3_v3(r_world[0], x);
  copy_v3_v3(r_world[1], y);
  copy_v3_v3(r_world[2], z);
  copy_v3_v3(r_world[3], origin);
  r_world[3][3] = 1.0f;
  return true;
}

/** The view's plane, in world space: Z points at the camera the way a new sketch's plane does. */
static bool session_plane_view_axes(const SketchSession *session, float r_x[3], float r_y[3], float r_z[3])
{
  if (session->region == nullptr || session->region->regiondata == nullptr) {
    return false;
  }
  const RegionView3D *rv3d = static_cast<const RegionView3D *>(session->region->regiondata);
  const float iview[4] = {-rv3d->viewquat[0], rv3d->viewquat[1], rv3d->viewquat[2], rv3d->viewquat[3]};
  float mat[4][4];
  quat_to_mat4(mat, iview);
  copy_v3_v3(r_x, mat[0]);
  copy_v3_v3(r_y, mat[1]);
  copy_v3_v3(r_z, mat[2]);
  return normalize_v3(r_z) > 1.0e-8f;
}

static bool session_plane_pick_world(SketchSession *session, const Sketch *sk, const float xy[2], float tol, float r_world[3])
{
  const int point = session_nearest_point(sk, xy, tol);
  if (point >= 0 && session_point_world(sk, point, r_world)) {
    return true;
  }
  if (session_snap_is_ext(session->snap_kind)) {
    copy_v3_v3(r_world, session->ext_world);
    return true;
  }
  return false;
}

static int session_plane_selected_line(const SketchSession *session, const Sketch *sk)
{
  for (const int e : session_picks(session, sk)) {
    if (sk->entities[e].type == SKETCH_ENT_LINE) {
      return e;
    }
  }
  return -1;
}

static int session_plane_selected_curve(const SketchSession *session, const Sketch *sk)
{
  for (const int e : session_picks(session, sk)) {
    if (ELEM(sk->entities[e].type, SKETCH_ENT_LINE, SKETCH_ENT_ARC, SKETCH_ENT_SPLINE)) {
      return e;
    }
  }
  return -1;
}

/** World point and unit tangent of sketch curve \a ent at its closest point to sketch \a xy. */
static bool session_plane_curve_at(const Sketch *sk,
                                   const int ent,
                                   const float xy[2],
                                   float r_world[3],
                                   float r_tangent[3])
{
  SketchCurve curve;
  if (!session_curve(sk, ent, curve)) {
    return false;
  }
  double t = 0.0;
  BKE_sketch_curve_closest(curve, double2(xy[0], xy[1]), false, &t);
  double2 p, d1, d2;
  curve.derivs(t, p, d1, d2);
  float origin[3], tip[3];
  session_local_to_world(sk, float(p.x), float(p.y), 0.0f, origin);
  session_local_to_world(sk, float(p.x + d1.x), float(p.y + d1.y), 0.0f, tip);
  sub_v3_v3v3(r_tangent, tip, origin);
  if (normalize_v3(r_tangent) < 1.0e-8f) {
    return false;
  }
  copy_v3_v3(r_world, origin);
  return true;
}

static bool session_plane_project_x(const float normal[3], float r_x[3])
{
  madd_v3_v3fl(r_x, normal, -dot_v3v3(r_x, normal));
  return normalize_v3(r_x) > 1.0e-4f;
}

/** X is the current sketch X projected onto the plane, or a stable stand-in when that vanishes. */
static bool session_plane_along_x(const Sketch *sk, const float normal[3], float r_x[3])
{
  float a[3], b[3];
  session_local_to_world(sk, 0.0f, 0.0f, 0.0f, a);
  session_local_to_world(sk, 1.0f, 0.0f, 0.0f, b);
  sub_v3_v3v3(r_x, b, a);
  if (session_plane_project_x(normal, r_x)) {
    return true;
  }
  session_local_to_world(sk, 0.0f, 1.0f, 0.0f, b);
  sub_v3_v3v3(r_x, b, a);
  if (session_plane_project_x(normal, r_x)) {
    return true;
  }
  r_x[0] = 0.0f;
  r_x[1] = 0.0f;
  r_x[2] = 1.0f;
  if (session_plane_project_x(normal, r_x)) {
    return true;
  }
  r_x[0] = 1.0f;
  r_x[1] = 0.0f;
  r_x[2] = 0.0f;
  return session_plane_project_x(normal, r_x);
}

static bool session_plane_faces_parallel(const float a[4][4], const float b[4][4])
{
  float na[3], nb[3];
  copy_v3_v3(na, a[2]);
  copy_v3_v3(nb, b[2]);
  if (normalize_v3(na) < 1.0e-8f || normalize_v3(nb) < 1.0e-8f) {
    return false;
  }
  return std::fabs(dot_v3v3(na, nb)) > 0.9999f;
}

/** Halfway from \a a to \a b along \a a's normal. \a a and \a b are object-local. */
static void session_plane_mid_between(const float a[4][4], const float b[4][4], float r_to[4][4])
{
  copy_m4_m4(r_to, a);
  float n[3];
  normalize_v3_v3(n, a[2]);
  float delta[3];
  sub_v3_v3v3(delta, b[3], a[3]);
  madd_v3_v3fl(r_to[3], n, 0.5f * dot_v3v3(delta, n));
}

static int session_plane_save_number(bContext *C, const SketchSession *session)
{
  if (session->plane_edit_typed) {
    return std::max(int(std::lround(session->plane_edit_value)), 1);
  }
  const Vector<int> used = sketch_named_plane_numbers(C);
  return used.is_empty() ? 1 : used.last() + 1;
}

static void session_plane_edit_refresh(bContext *C, SketchSession *session, Sketch *sk)
{
  session->plane_edit_ok = false;
  session->plane_edit_refused = false;
  session->plane_edit_mark_ok = false;
  session->plane_edit_tag[0] = '\0';
  if (sk == nullptr) {
    session_note(session, "没有打开的草图");
    return;
  }
  const float value = session->plane_edit_value;
  const bool typed = session->plane_edit_typed;
  char note[256];
  switch (session->plane_edit_cmd) {
    case SKETCH_KM_PLANE_OFFSET: {
      if (!typed || std::fabs(value) < 1.0e-6f) {
        session_note(session, "偏移平面：打距离，回车确认（负数往背面）");
        return;
      }
      copy_m4_m4(session->plane_edit_basis, sk->basis);
      float n[3];
      normalize_v3_v3(n, sk->basis[2]);
      madd_v3_v3fl(session->plane_edit_basis[3], n, value);
      session->plane_edit_ok = true;
      session_plane_edit_refused_now(session, sk, session->plane_edit_basis);
      session_plane_edit_mark_at(session, session->plane_edit_basis);
      SNPRINTF(session->plane_edit_tag, "预览 %+.4g", value);
      SNPRINTF(note, "预览 %+.4g。回车确认，已有的线留在原处", value);
      break;
    }
    case SKETCH_KM_PLANE_EDGE: {
      if (session->plane_edit_ent < 0) {
        session_note(session, "过线平面：点一条直线。打数字是角度，默认 90°，回车确认");
        return;
      }
      const float angle = DEG2RADF(typed ? value : 90.0f);
      const SketchEntity &e = sk->entities[session->plane_edit_ent];
      if (e.type != SKETCH_ENT_LINE || !session_idx_ok(sk, e.p0) || !session_idx_ok(sk, e.p1)) {
        session_note(session, "过线平面：点一条直线");
        return;
      }
      float a[3], b[3];
      session_point_world(sk, e.p0, a);
      session_point_world(sk, e.p1, b);
      float world[4][4];
      session_plane_world(session, sk, world);
      float x[3], z0[3], y0[3];
      sub_v3_v3v3(x, b, a);
      if (normalize_v3(x) < 1.0e-8f) {
        session_note(session, "这条线太短，不能当转轴");
        return;
      }
      normalize_v3_v3(z0, world[2]);
      cross_v3_v3v3(y0, z0, x);
      normalize_v3(y0);
      float y[3], z[3];
      for (int k = 0; k < 3; k++) {
        y[k] = y0[k] * std::cos(angle) + z0[k] * std::sin(angle);
      }
      cross_v3_v3v3(z, x, y);
      normalize_v3(z);
      float to_world[4][4];
      unit_m4(to_world);
      copy_v3_v3(to_world[0], x);
      copy_v3_v3(to_world[1], y);
      copy_v3_v3(to_world[2], z);
      copy_v3_v3(to_world[3], a);
      session_plane_local(session, to_world, session->plane_edit_basis);
      session->plane_edit_ok = true;
      session_plane_edit_refused_now(session, sk, session->plane_edit_basis);
      session_plane_edit_mark_at(session, session->plane_edit_basis);
      SNPRINTF(session->plane_edit_tag, "预览 %.4g°", typed ? value : 90.0f);
      SNPRINTF(note, "预览 %.4g°。回车确认，已有的线留在原处", typed ? value : 90.0f);
      break;
    }
    case SKETCH_KM_PLANE_MID: {
      if (session->plane_edit_faces <= 0) {
        session_note(session, "中面：点两个平行的面。只点一个就回车时，另一面用当前草图平面");
        return;
      }
      const float(*second)[4] = (session->plane_edit_faces >= 2) ? session->plane_edit_face[1] : sk->basis;
      if (!session_plane_faces_parallel(session->plane_edit_face[0], second)) {
        session_note(session, session->plane_edit_faces >= 2 ? "中面：这两个面不平行" :
                                                               "中面：这个面和草图平面不平行，再点一个和它平行的面");
        return;
      }
      session_plane_mid_between(session->plane_edit_face[0], second, session->plane_edit_basis);
      session->plane_edit_ok = true;
      session_plane_edit_refused_now(session, sk, session->plane_edit_basis);
      session_plane_edit_mark_at(session, session->plane_edit_basis);
      STRNCPY(session->plane_edit_tag, "预览 中面");
      STRNCPY(note, "预览中面。回车确认，已有的线留在原处");
      break;
    }
    case SKETCH_KM_PLANE_SAVE: {
      const int number = session_plane_save_number(C, session);
      char title[64];
      SNPRINTF(title, "平面 %d", number);
      SNPRINTF(note, "回车把当前平面存成「%s」", title);
      SNPRINTF(session->plane_edit_tag, "存 %s", title);
      break;
    }
    case SKETCH_KM_PLANE_RESTORE: {
      if (!typed) {
        session_plane_list_note(C, session, "换到命名平面：打编号，回车确认。");
        return;
      }
      const int number = int(std::lround(value));
      float world[4][4];
      if (!sketch_named_plane_basis(C, number, world)) {
        session_plane_list_note(C, session, "没有这个编号的命名平面。");
        return;
      }
      session_plane_local(session, world, session->plane_edit_basis);
      session->plane_edit_ok = true;
      session_plane_edit_refused_now(session, sk, session->plane_edit_basis);
      session_plane_edit_mark_at(session, session->plane_edit_basis);
      char title[64];
      sketch_named_plane_title(C, number, title, sizeof(title));
      SNPRINTF(session->plane_edit_tag, "预览 %s", title);
      SNPRINTF(note, "预览 %s。回车确认，已有的线留在原处", title);
      break;
    }
    case SKETCH_KM_PLANE_DELETE: {
      if (!typed) {
        session_plane_list_note(C, session, "删除命名平面：打编号，回车删除。");
        return;
      }
      const int number = int(std::lround(value));
      if (sketch_named_plane(C, number) == nullptr) {
        session_plane_list_note(C, session, "没有这个编号的命名平面。");
        return;
      }
      char title[64];
      sketch_named_plane_title(C, number, title, sizeof(title));
      SNPRINTF(note, "回车删除「%s」", title);
      SNPRINTF(session->plane_edit_tag, "删除 %s", title);
      break;
    }
    case SKETCH_KM_PLANE_3PT: {
      if (session->plane_edit_n < 2) {
        session_note(session, "三点平面：点原点，再点 +X。两点回车则平行于视图；第三点定 +Y");
        return;
      }
      float world[4][4];
      const float *p0 = session->plane_edit_co[0];
      const float *p1 = session->plane_edit_co[1];
      float x_raw[3];
      sub_v3_v3v3(x_raw, p1, p0);
      if (session->plane_edit_n >= 3) {
        float y_hint[3];
        sub_v3_v3v3(y_hint, session->plane_edit_co[2], p0);
        if (!session_plane_frame_world(p0, x_raw, y_hint, world)) {
          session_note(session, "这三点定不出一个平面");
          return;
        }
        STRNCPY(session->plane_edit_tag, "预览 三点");
        STRNCPY(note, "预览三点平面。回车确认，已有的线留在原处");
      }
      else {
        float vx[3], vy[3], vz[3];
        if (!session_plane_view_axes(session, vx, vy, vz)) {
          session_note(session, "读不到当前视图");
          return;
        }
        madd_v3_v3fl(x_raw, vz, -dot_v3v3(x_raw, vz));
        if (normalize_v3(x_raw) < 1.0e-6f) {
          session_note(session, "这两点正对视线，不能定平面");
          return;
        }
        if (!session_plane_frame_world(p0, x_raw, vy, world)) {
          session_note(session, "这两点定不出平行于视图的平面");
          return;
        }
        STRNCPY(session->plane_edit_tag, "预览 两点");
        STRNCPY(note, "预览两点平面，平行于当前视图。回车确认，或再点第三点");
      }
      session_plane_local(session, world, session->plane_edit_basis);
      session->plane_edit_ok = true;
      session_plane_edit_refused_now(session, sk, session->plane_edit_basis);
      session_plane_edit_mark_at(session, session->plane_edit_basis);
      break;
    }
    case SKETCH_KM_PLANE_THROUGH: {
      if (session->plane_edit_n < 1) {
        session_note(session, "过点平面：点一个点。平面的方向不变，移到包含这个点");
        return;
      }
      float world[4][4];
      session_plane_world(session, sk, world);
      float n[3];
      normalize_v3_v3(n, world[2]);
      float delta[3];
      sub_v3_v3v3(delta, session->plane_edit_co[0], world[3]);
      madd_v3_v3fl(world[3], n, dot_v3v3(delta, n));
      session_plane_local(session, world, session->plane_edit_basis);
      session->plane_edit_ok = true;
      session_plane_edit_refused_now(session, sk, session->plane_edit_basis);
      session_plane_edit_mark_at(session, session->plane_edit_basis);
      STRNCPY(session->plane_edit_tag, "预览 过点");
      STRNCPY(note, "预览过点平面。回车确认，已有的线留在原处");
      break;
    }
    case SKETCH_KM_PLANE_ALONG: {
      if (session->plane_edit_ent < 0) {
        session_note(session, "沿曲线：点一条草图曲线，再在曲线上点一个位置");
        return;
      }
      if (!session->plane_edit_t_ok) {
        session_note(session, "沿曲线：再在曲线上点一个位置，回车确认");
        return;
      }
      float origin[3], tangent[3], x_axis[3];
      if (!session_plane_curve_at(sk, session->plane_edit_ent, session->plane_edit_co[0], origin, tangent) ||
          !session_plane_along_x(sk, tangent, x_axis))
      {
        session_note(session, "这条曲线在这里没有切线");
        return;
      }
      float y[3];
      cross_v3_v3v3(y, tangent, x_axis);
      if (normalize_v3(y) < 1.0e-8f) {
        session_note(session, "这里定不出垂直于曲线的平面");
        return;
      }
      float world[4][4];
      unit_m4(world);
      copy_v3_v3(world[0], x_axis);
      copy_v3_v3(world[1], y);
      copy_v3_v3(world[2], tangent);
      copy_v3_v3(world[3], origin);
      session_plane_local(session, world, session->plane_edit_basis);
      session->plane_edit_ok = true;
      session_plane_edit_refused_now(session, sk, session->plane_edit_basis);
      session_plane_edit_mark_at(session, session->plane_edit_basis);
      STRNCPY(session->plane_edit_tag, "预览 沿曲线");
      STRNCPY(note, "预览垂直于曲线的平面。回车确认，已有的线留在原处");
      break;
    }
    default:
      session_note(session, "这个平面命令没有预览");
      return;
  }
  if (session->plane_edit_refused) {
    STRNCPY(note, "预览：弧、圆、椭圆和样条不能转到这个方向。回车不会换平面");
  }
  session_note(session, note);
}

static bool session_plane_edit_begin(bContext *C, SketchSession *session, const int cmd)
{
  const bool typed = hasNumInput(&session->num);
  const float value = typed ? float(session->num.val[0]) : 0.0f;
  session_plane_edit_clear(session);
  session->phase = SKETCH_PHASE_PLANE;
  session->plane_edit_cmd = cmd;
  session->plane_edit_typed = typed;
  session->plane_edit_value = value;
  session->num.val_flag[0] = 0;
  Sketch *sk = session_sketch(session->ob);
  if (sk != nullptr) {
    if (cmd == SKETCH_KM_PLANE_EDGE) {
      session->plane_edit_ent = session_plane_selected_line(session, sk);
    }
    else if (cmd == SKETCH_KM_PLANE_ALONG) {
      session->plane_edit_ent = session_plane_selected_curve(session, sk);
    }
  }
  session_plane_edit_refresh(C, session, sk);
  BKE_sketch_free(sk);
  if (session->region != nullptr) {
    ED_region_tag_redraw(session->region);
  }
  return true;
}

static void session_plane_edit_on_number(bContext *C, SketchSession *session)
{
  if (!hasNumInput(&session->num)) {
    return;
  }
  session->plane_edit_typed = true;
  session->plane_edit_value = float(session->num.val[0]);
  Sketch *sk = session_sketch(session->ob);
  session_plane_edit_refresh(C, session, sk);
  BKE_sketch_free(sk);
}

static void session_plane_edit_add_point(SketchSession *session, const Sketch *sk, const float xy[2], float tol)
{
  if (session->plane_edit_n >= 3) {
    return;
  }
  float world[3];
  if (!session_plane_pick_world(session, sk, xy, tol, world)) {
    session_note(session, "点一个草图点，或光标吸到的模型点");
    return;
  }
  const int n = session->plane_edit_n;
  copy_v3_v3(session->plane_edit_co[n], world);
  session->plane_edit_pts[n] = session_nearest_point(sk, xy, tol);
  session->plane_edit_n = n + 1;
}

static void session_plane_edit_add_face(bContext *C, SketchSession *session, const Sketch *sk, const wmEvent *event)
{
  if (session->region == nullptr || event == nullptr) {
    return;
  }
  float ray_start[3], ray_dir[3];
  const float m[2] = {float(event->mval[0]), float(event->mval[1])};
  session_view_ray(session->region, m, ray_start, ray_dir);
  Sketch *probe = BKE_sketch_new();
  SketchFacePick pick;
  const bool hit = sketch_plane_from_ray(C, session->ob, probe, ray_start, ray_dir, &pick);
  if (!hit) {
    BKE_sketch_free(probe);
    session_note(session, "中面：光标下没有面");
    return;
  }
  if (session->plane_edit_faces >= 1 &&
      !session_plane_faces_parallel(session->plane_edit_face[0], probe->basis))
  {
    BKE_sketch_free(probe);
    session_note(session, "中面：这个面和第一个面不平行");
    return;
  }
  if (session->plane_edit_faces < 2) {
    copy_m4_m4(session->plane_edit_face[session->plane_edit_faces], probe->basis);
    session->plane_edit_faces++;
  }
  BKE_sketch_free(probe);
  (void)sk;
}

static void session_plane_edit_click(bContext *C,
                                     SketchSession *session,
                                     Sketch *sk,
                                     const wmEvent *event,
                                     const float xy[2],
                                     const float tol)
{
  if (sk == nullptr) {
    return;
  }
  switch (session->plane_edit_cmd) {
    case SKETCH_KM_PLANE_EDGE: {
      const int ent = session_pick_entity(sk, xy, tol);
      if (ent >= 0 && sk->entities[ent].type == SKETCH_ENT_LINE) {
        session->plane_edit_ent = ent;
      }
      else {
        session_note(session, "过线平面：点一条直线");
      }
      break;
    }
    case SKETCH_KM_PLANE_MID:
      session_plane_edit_add_face(C, session, sk, event);
      break;
    case SKETCH_KM_PLANE_3PT:
      session_plane_edit_add_point(session, sk, xy, tol);
      break;
    case SKETCH_KM_PLANE_THROUGH:
      /* The latest point is the one the plane moves onto. */
      session->plane_edit_n = 0;
      session_plane_edit_add_point(session, sk, xy, tol);
      break;
    case SKETCH_KM_PLANE_ALONG: {
      if (session->plane_edit_ent < 0) {
        const int ent = session_pick_entity(sk, xy, tol);
        if (ent >= 0 && ELEM(sk->entities[ent].type, SKETCH_ENT_LINE, SKETCH_ENT_ARC, SKETCH_ENT_SPLINE)) {
          session->plane_edit_ent = ent;
          session->plane_edit_t_ok = false;
        }
        else {
          session_note(session, "沿曲线：点一条草图曲线");
        }
      }
      else {
        /* The click's sketch position, so the closest point on the curve can be found again. */
        session->plane_edit_co[0][0] = xy[0];
        session->plane_edit_co[0][1] = xy[1];
        session->plane_edit_co[0][2] = 0.0f;
        session->plane_edit_t_ok = true;
      }
      break;
    }
    default:
      break;
  }
  session_plane_edit_refresh(C, session, sk);
}

static void session_plane_edit_commit_basis(bContext *C,
                                            SketchSession *session,
                                            const int kind,
                                            const int face,
                                            const char *note)
{
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return;
  }
  float to[4][4];
  copy_m4_m4(to, session->plane_edit_basis);
  if (!session_basis_same_axes(sk->basis, to) && session_sketch_has_flat_curves(sk)) {
    session->plane_edit_refused = true;
    session_note(session, "这个面和草图的取向不同：弧、圆、椭圆和样条只能在它们原来的方向上。删掉它们，或者新建一张草图");
    BKE_sketch_free(sk);
    return;
  }
  session_replane_finish(C, session, sk, to, kind, 0, face, nullptr, -1, note);
  session_plane_edit_clear(session);
}

static void session_plane_edit_confirm(bContext *C, SketchSession *session)
{
  if (session->plane_edit_refused) {
    session_note(session, "这个面和草图的取向不同：弧、圆、椭圆和样条只能在它们原来的方向上。删掉它们，或者新建一张草图");
    return;
  }
  Sketch *sk = session_sketch(session->ob);
  const int cmd = session->plane_edit_cmd;
  const float value = session->plane_edit_value;
  const bool typed = session->plane_edit_typed;
  switch (cmd) {
    case SKETCH_KM_PLANE_OFFSET:
      BKE_sketch_free(sk);
      if (!typed || std::fabs(value) < 1.0e-6f) {
        session_note(session, "偏移平面：打距离，回车确认（负数往背面）");
        return;
      }
      if (session_plane_offset(C, session, value)) {
        session_plane_edit_clear(session);
      }
      return;
    case SKETCH_KM_PLANE_EDGE:
      BKE_sketch_free(sk);
      if (session->plane_edit_ent < 0) {
        session_note(session, "过线平面：点一条直线");
        return;
      }
      if (session_plane_edge(C, session, session->plane_edit_ent, DEG2RADF(typed ? value : 90.0f))) {
        session_plane_edit_clear(session);
      }
      return;
    case SKETCH_KM_PLANE_MID: {
      if (sk == nullptr || session->plane_edit_faces <= 0) {
        BKE_sketch_free(sk);
        session_note(session, "中面：点两个平行的面。只点一个就回车时，另一面用当前草图平面");
        return;
      }
      const float(*second)[4] = (session->plane_edit_faces >= 2) ? session->plane_edit_face[1] : sk->basis;
      if (!session_plane_faces_parallel(session->plane_edit_face[0], second)) {
        BKE_sketch_free(sk);
        session_note(session, "中面：需要两个互相平行的面");
        return;
      }
      session_plane_mid_between(session->plane_edit_face[0], second, session->plane_edit_basis);
      float n[3], delta[3];
      normalize_v3_v3(n, session->plane_edit_face[0][2]);
      sub_v3_v3v3(delta, second[3], session->plane_edit_face[0][3]);
      const float half = std::fabs(0.5f * dot_v3v3(delta, n));
      char note[160];
      SNPRINTF(note, "草图平面放到中面，两侧各 %.4g。已有的线留在原处", half);
      BKE_sketch_free(sk);
      session_plane_edit_commit_basis(C, session, SKETCH_PLANE_KIND_MID, 0, note);
      return;
    }
    case SKETCH_KM_PLANE_SAVE: {
      BKE_sketch_free(sk);
      const int number = session_plane_save_number(C, session);
      const int saved = session_plane_save(C, session, number);
      char lead[96];
      SNPRINTF(lead, "已把草图平面存成平面 %d。", saved);
      session_plane_list_note(C, session, lead);
      session_plane_edit_leave(session);
      return;
    }
    case SKETCH_KM_PLANE_RESTORE:
      BKE_sketch_free(sk);
      if (!typed) {
        session_plane_list_note(C, session, "换到命名平面：打编号，回车确认。");
        return;
      }
      if (!session_plane_restore(C, session, int(std::lround(value)), false)) {
        session_plane_list_note(C, session, "没有这个编号的命名平面，或者草图的曲线不能转过去。");
        return;
      }
      session_plane_edit_clear(session);
      return;
    case SKETCH_KM_PLANE_DELETE: {
      BKE_sketch_free(sk);
      if (!typed) {
        session_plane_list_note(C, session, "删除命名平面：打编号，回车删除。");
        return;
      }
      IDProperty *rec = sketch_named_plane(C, int(std::lround(value)));
      if (rec == nullptr) {
        session_plane_list_note(C, session, "没有这个编号的命名平面。");
        return;
      }
      IDP_FreeFromGroup(sketch_named_planes(C, false), rec);
      session_plane_list_note(C, session, "已删除。");
      session_plane_edit_leave(session);
      return;
    }
    case SKETCH_KM_PLANE_3PT: {
      BKE_sketch_free(sk);
      if (session->plane_edit_n < 2 || !session->plane_edit_ok) {
        session_note(session, "三点平面：至少点两个点，回车确认");
        return;
      }
      const int count = session->plane_edit_n >= 3 ? 3 : 2;
      const char *note = (count == 3) ? "草图平面过这三个点。已有的线留在原处" :
                                        "草图平面过这两点，平行于当前视图。已有的线留在原处";
      session_plane_edit_commit_basis(C, session, SKETCH_PLANE_KIND_POINTS, count, note);
      return;
    }
    case SKETCH_KM_PLANE_THROUGH:
      BKE_sketch_free(sk);
      if (session->plane_edit_n < 1 || !session->plane_edit_ok) {
        session_note(session, "过点平面：点一个点，回车确认");
        return;
      }
      session_plane_edit_commit_basis(C, session, SKETCH_PLANE_KIND_THROUGH, 0, "草图平面沿法向移到这个点。已有的线留在原处");
      return;
    case SKETCH_KM_PLANE_ALONG:
      BKE_sketch_free(sk);
      if (session->plane_edit_ent < 0 || !session->plane_edit_t_ok || !session->plane_edit_ok) {
        session_note(session, "沿曲线：点一条草图曲线，再在曲线上点一个位置，回车确认");
        return;
      }
      session_plane_edit_commit_basis(C, session, SKETCH_PLANE_KIND_ALONG, 0, "草图平面垂直于这条曲线。已有的线留在原处");
      return;
    default:
      BKE_sketch_free(sk);
      session_plane_edit_leave(session);
      return;
  }
}

static void session_plane_edit_cancel(SketchSession *session)
{
  session_plane_edit_leave(session);
  session_note(session, "已取消换平面");
}

static void session_plane_menu_fill(bContext *C, SketchSession *session)
{
  const Vector<int> numbers = sketch_named_plane_numbers(C);
  session->plane_menu_named_num = 0;
  for (const int number : numbers) {
    if (session->plane_menu_named_num >= 32) {
      break;
    }
    const int i = session->plane_menu_named_num++;
    session->plane_menu_named[i] = number;
    sketch_named_plane_title(C, number, session->plane_menu_label[i], sizeof(session->plane_menu_label[i]));
  }
  session->plane_menu_has_delete = session->plane_menu_named_num > 0;
}

static void session_plane_menu_extra_click(bContext *C, SketchSession *session, const int entry)
{
  const int named_i = entry - 4;
  if (named_i == session->plane_menu_named_num && session->plane_menu_has_delete) {
    session->plane_menu_open = false;
    session_plane_edit_begin(C, session, SKETCH_KM_PLANE_DELETE);
    return;
  }
  if (named_i < 0 || named_i >= session->plane_menu_named_num) {
    return;
  }
  const int number = session->plane_menu_named[named_i];
  const double now = BLI_time_now_seconds();
  const bool again = number == session->plane_named_click && (now - session->plane_named_time) < 0.8;
  session->plane_named_click = number;
  session->plane_named_time = now;
  /* Leave the list open so the second click can land on the same name and turn the view. */
  session->plane_menu_open = true;
  if (session->phase == SKETCH_PHASE_PLANE) {
    session_plane_edit_clear(session);
    session->phase = 0;
  }
  if (!session_plane_restore(C, session, number, again)) {
    session_plane_list_note(C, session, "没有换到这个命名平面，或者草图的曲线不能转过去。");
  }
}

static void session_plane_edit_draw_tag(const SketchSession *session, ARegion *region)
{
  if (session->phase != SKETCH_PHASE_PLANE || !session->plane_edit_mark_ok ||
      session->plane_edit_tag[0] == '\0' || region == nullptr)
  {
    return;
  }
  float s[2];
  if (ED_view3d_project_float_global(region, session->plane_edit_mark, s, V3D_PROJ_TEST_NOP) !=
      V3D_PROJ_RET_OK)
  {
    return;
  }
  const float px = UI_SCALE_FAC;
  GPU_matrix_push_projection();
  wmOrtho2_region_pixelspace(region);
  GPU_blend(GPU_BLEND_ALPHA);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  immUniformColor4f(0.95f, 0.85f, 0.35f, 0.95f);
  GPU_line_width(2.0f);
  immBegin(GPU_PRIM_LINES, 2);
  immVertex2f(pos, s[0], s[1]);
  immVertex2f(pos, s[0], s[1] + 18.0f * px);
  immEnd();
  immUnbindProgram();
  GPU_blend(GPU_BLEND_NONE);
  GPU_matrix_pop_projection();

  const int font = BLF_default();
  BLF_size(font, 13.0f * px);
  BLF_enable(font, BLF_SHADOW);
  const float shadow[4] = {0.0f, 0.0f, 0.0f, 0.85f};
  BLF_shadow(font, FontShadowType::Outline, shadow);
  BLF_shadow_offset(font, 0, 0);
  BLF_color4f(font, 1.0f, 0.92f, 0.45f, 1.0f);
  BLF_position(font, s[0] + 8.0f * px, s[1] + 20.0f * px, 0.0f);
  BLF_draw(font, session->plane_edit_tag, strlen(session->plane_edit_tag));
  BLF_disable(font, BLF_SHADOW);
}
