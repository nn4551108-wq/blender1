/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, phases 36–42: associative free-curve offsets, extensions, blend handles, rebuild and
 * simplify, a 3D helix, points and isocurves on a surface, and an array along a curve.
 * Included in editcurve_sketch_session.inc.
 */

#include <cstring>

#include "BKE_main.hh"

static constexpr const char *SKETCH_FACE_POINT_GROUP = "sketch_face_points";

static int session_bits_f(float v)
{
  int bits = 0;
  memcpy(&bits, &v, sizeof(bits));
  return bits;
}

static float session_f_bits(int bits)
{
  float v = 0.0f;
  memcpy(&v, &bits, sizeof(v));
  return v;
}

/* -------------------------------------------------------------------- */
/** \name Extension
 * \{ */

static bool session_extend_end(const Sketch *sk, int ent, const float xy[2], bool &r_at_end)
{
  SketchCurve c;
  if (!session_curve(sk, ent, c) || c.closed()) {
    return false;
  }
  const double2 click(xy[0], xy[1]);
  r_at_end = math::distance(click, c.end()) <= math::distance(click, c.start());
  return true;
}

static double session_frac_for_extra(const SketchCurve &c, bool at_end, double extra)
{
  if (!(extra > 0.0)) {
    return at_end ? 1.0 : 0.0;
  }
  double acc = 0.0;
  double2 prev = at_end ? c.end() : c.start();
  for (int i = 1; i <= 256; i++) {
    const double f = at_end ? 1.0 + double(i) / 64.0 : -double(i) / 64.0;
    const double2 p = c.eval(c.at_frac(f));
    acc += math::distance(prev, p);
    prev = p;
    if (acc >= extra) {
      return f;
    }
  }
  return at_end ? 5.0 : -4.0;
}

static bool session_extend_with_method(Sketch *sk,
                                       int ent,
                                       const float xy[2],
                                       int method,
                                       float length,
                                       int boundary,
                                       int to_point)
{
  bool at_end = true;
  if (!session_extend_end(sk, ent, xy, at_end)) {
    return false;
  }
  SketchCurve c;
  if (!session_curve(sk, ent, c)) {
    return false;
  }
  if (boundary >= 0) {
    std::vector<SessionCut> cuts;
    session_curve_cuts(sk, ent, cuts, true);
    double best = 0.0, gap = 1.0e300;
    for (const SessionCut &cut : cuts) {
      if (cut.cutter != boundary) {
        continue;
      }
      const double f = c.span_frac(cut.t);
      const double past = at_end ? f - 1.0 : -f;
      if (past > 1.0e-6 && past < gap) {
        gap = past;
        best = f;
      }
    }
    return gap < 1.0e299 && session_curve_end_to(sk, ent, at_end, best) >= 0;
  }
  if (to_point >= 0 && session_idx_ok(sk, to_point)) {
    const double2 target(sk->points[to_point].co[0], sk->points[to_point].co[1]);
    const double2 origin = at_end ? c.end() : c.start();
    const double2 dir = math::normalize(at_end ? c.tangent(c.t1) : -c.tangent(c.t0));
    const double along = math::dot(target - origin, dir);
    if (along > 1.0e-6) {
      length = float(along);
    }
  }
  if (!(length > 0.0f)) {
    if (method == 1) {
      bool reached = false;
      return session_extend_linear(sk, ent, xy, std::max(float(c.length) * 0.25f, 1.0e-3f), &reached) >= 0 ||
             (c.type == SKETCH_CURVE_LINE && session_curve_end_to(sk, ent, at_end, at_end ? 1.25 : -0.25) >= 0);
    }
    if (method == 2 && c.type != SKETCH_CURVE_CIRCLE) {
      const float rad = std::max(float(c.length) * 0.25f, 1.0e-3f);
      const double2 origin = at_end ? c.end() : c.start();
      const double2 dir = math::normalize(at_end ? c.tangent(c.t1) : -c.tangent(c.t0));
      const double2 nrm(-dir.y, dir.x);
      const double2 center = origin + nrm * double(rad);
      const int cp = session_add_point(sk, float(center.x), float(center.y), 0);
      const int ep = session_add_point(
          sk, float(origin.x + dir.x * rad), float(origin.y + dir.y * rad), 0);
      const int sp = session_curve_end_point(sk, ent, at_end);
      if (sp < 0) {
        return false;
      }
      const float center_f[2] = {float(center.x), float(center.y)};
      const float via_f[2] = {float(origin.x + dir.x * rad * 0.5 + nrm.x * rad),
                              float(origin.y + dir.y * rad * 0.5 + nrm.y * rad)};
      const float sweep = session_sweep_via(center_f, sk->points[sp].co, sk->points[ep].co, via_f);
      session_add_entity(sk, SKETCH_ENT_ARC, cp, at_end ? sp : ep, at_end ? ep : sp, rad, sweep);
      session_add_constraint(sk, SKETCH_CONS_TANGENT, sk->entities_num - 1, ent, 0, 0, 0.0f, nullptr);
      return true;
    }
    return session_extend_curve(sk, ent, xy) ||
           session_curve_end_to(sk, ent, at_end, session_frac_for_extra(c, at_end, c.length * 0.25)) >= 0;
  }
  if (method == 1 && c.type != SKETCH_CURVE_LINE) {
    bool reached = false;
    const int line = session_extend_linear(sk, ent, xy, length, &reached);
    return line >= 0;
  }
  return session_curve_end_to(sk, ent, at_end, session_frac_for_extra(c, at_end, length)) >= 0;
}

static void session_extend_drag_click(bContext *C, SketchSession *session, Sketch *sk, const float xy[2])
{
  if (session->phase == 1 && session->extend_ent >= 0) {
    session->phase = 0;
    session->extend_ent = -1;
    session_solve(C, session, sk, true);
    session_note(session, "已拖到光标处");
    return;
  }
  const int ent = session_nearest_curve(sk, xy, session->last_tol);
  bool at_end = true;
  SketchCurve c;
  if (ent < 0 || !session_extend_end(sk, ent, xy, at_end) || !session_curve(sk, ent, c)) {
    session_note(session, "延伸：先点要拖的那一头");
    return;
  }
  session->extend_ent = ent;
  session->extend_at_end = at_end;
  session->extend_a[0] = float(c.start().x);
  session->extend_a[1] = float(c.start().y);
  session->extend_b[0] = float(c.end().x);
  session->extend_b[1] = float(c.end().y);
  session->extend_sweep = (sk->entities[ent].type == SKETCH_ENT_ARC) ? sk->entities[ent].sweep : 0.0f;
  session->phase = 1;
  session_note(session, "拖动这一头。再点一下放下");
}

static void session_extend_drag_move(SketchSession *session, Sketch *sk, const float xy[2])
{
  const int ent = session->extend_ent;
  if (ent < 0 || ent >= sk->entities_num) {
    return;
  }
  const float2 a(session->extend_a);
  const float2 b(session->extend_b);
  const float2 dir = math::normalize(b - a);
  const float len = math::distance(a, b);
  if (!(len > 1.0e-8f) || math::length(dir) < 0.5f) {
    return;
  }
  const float s = math::dot(float2(xy) - a, dir);
  SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1)) {
    const float t = session->extend_at_end ? std::max(s, len) : std::min(s, 0.0f);
    const float2 p = a + dir * t;
    const int end = session->extend_at_end ? e.p1 : e.p0;
    sk->points[end].co[0] = p.x;
    sk->points[end].co[1] = p.y;
    return;
  }
  if (e.type == SKETCH_ENT_ARC && e.p0 >= 0 && session_idx_ok(sk, e.p0)) {
    const float2 c(sk->points[e.p0].co);
    const float ang = std::atan2(xy[1] - c.y, xy[0] - c.x);
    const float a0 = std::atan2(session->extend_a[1] - c.y, session->extend_a[0] - c.x);
    float sweep = ang - a0;
    constexpr float tau = 6.2831853f;
    if (session->extend_sweep >= 0.0f) {
      while (sweep < 0.0f) {
        sweep += tau;
      }
    }
    else {
      while (sweep > 0.0f) {
        sweep -= tau;
      }
    }
    if (std::fabs(sweep) > 1.0e-3f && std::fabs(sweep) < tau - 1.0e-3f) {
      e.sweep = sweep;
      const int end = session->extend_at_end ? e.p2 : e.p1;
      if (session_idx_ok(sk, end)) {
        sk->points[end].co[0] = c.x + std::cos(ang) * e.radius;
        sk->points[end].co[1] = c.y + std::sin(ang) * e.radius;
      }
    }
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name On a surface, and copies along a curve
 * \{ */

static IDProperty *session_sys_group(Object *ob, const char *name, bool ensure)
{
  if (ob == nullptr || ob->data == nullptr) {
    return nullptr;
  }
  ID *id = static_cast<ID *>(ob->data);
  IDProperty *sys = ensure ? IDP_ID_system_properties_ensure(id) : IDP_ID_system_properties_get(id);
  if (sys == nullptr) {
    return nullptr;
  }
  IDProperty *group = IDP_GetPropertyTypeFromGroup(sys, name, IDP_GROUP);
  if (group == nullptr && ensure) {
    group = bke::idprop::create_group(name).release();
    IDP_AddToGroup(sys, group);
  }
  return group;
}

static const Nurb *session_first_surface(Object *ob)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    return nullptr;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  return cu->nurb.first();
}

static bool session_surface_at(const Nurb *nu, float s, float t, float p[3])
{
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  EdNurbDeriv3 d;
  if (!ED_nurb_eval_surface_d3(nu, umin + (umax - umin) * s, vmin + (vmax - vmin) * t, &d)) {
    return false;
  }
  copy_v3_v3(p, d.point);
  return true;
}

static void session_face_points_refresh(bContext *C, Object *sketch_ob, Sketch *sk)
{
  IDProperty *group = session_sys_group(sketch_ob, SKETCH_FACE_POINT_GROUP, false);
  if (group == nullptr) {
    return;
  }
  Main *bmain = CTX_data_main(C);
  Vector<IDProperty *> stale;
  for (IDProperty &link_ref : group->data.group) {
    IDProperty *link = &link_ref;
    const IDProperty *pt = IDP_GetPropertyTypeFromGroup(link, "pt", IDP_INT);
    const IDProperty *obname = IDP_GetPropertyTypeFromGroup(link, "ob", IDP_STRING);
    const IDProperty *local = IDP_GetPropertyTypeFromGroup(link, "local", IDP_ARRAY);
    if (pt == nullptr || obname == nullptr || local == nullptr || local->len != 3) {
      stale.append(link);
      continue;
    }
    const int p = IDP_int_get(pt);
    Object *host = reinterpret_cast<Object *>(
        BKE_libblock_find_name(bmain, ID_OB, IDP_string_get(obname)));
    if (host == nullptr || !session_idx_ok(sk, p)) {
      stale.append(link);
      continue;
    }
    const float *loc = static_cast<const float *>(IDP_array_voidp_get(local));
    float world[3] = {loc[0], loc[1], loc[2]};
    mul_m4_v3(host->object_to_world().ptr(), world);
    float placed[4][4], inv[4][4];
    float q[3];
    session_sketch_world_matrix(sketch_ob, sk, placed);
    if (!invert_m4_m4(inv, placed)) {
      continue;
    }
    copy_v3_v3(q, world);
    mul_m4_v3(inv, q);
    sk->points[p].co[0] = q[0];
    sk->points[p].co[1] = q[1];
    sk->points[p].flag |= SKETCH_POINT_3D;
    memcpy(&sk->points[p]._pad, &q[2], sizeof(float));
  }
  for (IDProperty *link : stale) {
    IDP_FreeFromGroup(group, link);
  }
}

/**
 * The view ray through region pixel \a mval. An orthographic ray starts on the plane through the
 * view center, so what lies in front of that plane would be missed: it starts well before it.
 */
static void session_view_ray(const ARegion *region, const float mval[2], float r_start[3], float r_dir[3])
{
  ED_view3d_win_to_ray(region, mval, r_start, r_dir);
  const RegionView3D *rv3d = static_cast<const RegionView3D *>(region->regiondata);
  if (rv3d != nullptr && !rv3d->is_persp) {
    madd_v3_v3fl(r_start, r_dir, -std::max(rv3d->dist, 1.0f) * 1.0e3f);
  }
}

static Object *session_surf_under(bContext *C, SketchSession *session, const float xy[2])
{
  if (session->region == nullptr || session->cursor_mval[0] < 0) {
    return nullptr;
  }
  float ray_s[3], ray_d[3];
  const float mval[2] = {float(session->cursor_mval[0]), float(session->cursor_mval[1])};
  session_view_ray(session->region, mval, ray_s, ray_d);
  Object *best = nullptr;
  float best_t = 1.0e30f;
  CTX_DATA_BEGIN (C, Object *, ob, visible_objects) {
    const Nurb *nu = session_first_surface(ob);
    if (nu == nullptr) {
      continue;
    }
    for (int s = 0; s <= 6; s++) {
      for (int t = 0; t <= 6; t++) {
        float local[3];
        if (!session_surface_at(nu, float(s) / 6.0f, float(t) / 6.0f, local)) {
          continue;
        }
        const float3 world = math::transform_point(ob->object_to_world(), float3(local));
        const float3 rel(world[0] - ray_s[0], world[1] - ray_s[1], world[2] - ray_s[2]);
        const float along = math::dot(rel, float3(ray_d));
        if (along < 0.0f) {
          continue;
        }
        const float3 perp = rel - float3(ray_d) * along;
        if (math::length(perp) < 0.15f && along < best_t) {
          best_t = along;
          best = ob;
        }
      }
    }
  }
  CTX_DATA_END;
  (void)xy;
  return best;
}

/** \} */

/* The B grade filled in (2026-11-21), one fragment per phase. */
#include "editcurve_sketch_b_array.inc"
#include "editcurve_sketch_b_helix.inc"
#include "editcurve_sketch_b_rebuild.inc"
#include "editcurve_sketch_b_offset.inc"
#include "editcurve_sketch_b_blend.inc"
#include "editcurve_sketch_b_surface.inc"

/* The C grade (2026-11-21). */
#include "editcurve_sketch_c_conics.inc"
#include "editcurve_sketch_c_plane.inc"
#include "editcurve_sketch_c_deform.inc"
#include "editcurve_sketch_c_select.inc"
#include "editcurve_sketch_c_analysis.inc"
#include "editcurve_sketch_c_clipboard.inc"
#include "editcurve_sketch_c_text.inc"

/** What follows a solve: points on faces, offsets of free curves and the curves between two
 * curves, then helices round curves. Array copies are reconstructed inside the sketch solver. */
static void session_round4b_after_solve(bContext *C, SketchSession *session, Sketch *sk)
{
  if (session != nullptr) {
    session_face_points_refresh(C, session->ob, sk);
  }
  session_offset_fit_refresh(sk);
  if (session != nullptr) {
    session_tweens_refresh(session->ob, sk);
    session_helices_refresh(session->ob, sk);
  }
}

static bool session_run_round4b(bContext *C, SketchSession *session, Sketch *sk, int cmd, const float xy[2], float tol)
{
  auto finish = [&](const char *text, int active) {
    session_forget_picks(session);
    session->active_line = active;
    session_publish(C, session, sk);
    session_solve(C, session, sk, true);
    if (!session->keep_status) {
      session_note(session, text);
    }
  };
  if (session_run_b_array(C, session, sk, cmd) || session_run_b_helix(C, session, sk, cmd, xy, tol) ||
      session_run_b_rebuild(C, session, sk, cmd, xy, tol) || session_run_b_offset(C, session, sk, cmd) ||
      session_run_b_surface(C, session, sk, cmd, xy, tol) || session_run_c_plane(C, session, sk, cmd) ||
      session_run_c_snap(C, session, sk, cmd, xy) || session_run_c_deform(C, session, sk, cmd) ||
      session_run_c_select(C, session, sk, cmd, xy, tol) || session_run_c_analysis(C, session, sk, cmd, xy, tol) ||
      session_run_c_clipboard(C, session, sk, cmd, xy, tol))
  {
    return true;
  }
  const bool round4 = cmd >= SKETCH_KM_OFFSET_CORNER && cmd <= SKETCH_KM_ARRAY_CURVE;
  if (!round4) {
    return false;
  }
  const Vector<int> picks = session_picks(session, sk);
  switch (cmd) {
    case SKETCH_KM_OFFSET_CORNER: {
      session->offset_corner = (session->offset_corner + 1) % 4;
      const char *name = (session->offset_corner == 0) ? "尖角" :
                         (session->offset_corner == 1) ? "圆角" :
                         (session->offset_corner == 2) ? "光滑" : "倒角";
      char note[64];
      SNPRINTF(note, "偏移的角：%s", name);
      session_note(session, note);
      if (session->phase == SKETCH_PHASE_OFFSET) {
        session_offset_ui_rebuild(C, session);
      }
      return true;
    }
    case SKETCH_KM_OFFSET_TOL: {
      const float value = (hasNumInput(&session->num) && session->num.val[0] > 0.0) ? float(session->num.val[0]) : 1.0e-3f;
      session->offset_tol = value;
      session_num_reset(session);
      char note[96];
      SNPRINTF(note, "自由曲线偏移的公差 %.4g", value);
      session_note(session, note);
      return true;
    }
    case SKETCH_KM_OFFSET_BOTH:
    case SKETCH_KM_OFFSET_THROUGH:
    case SKETCH_KM_OFFSET_CAP: {
      const int ent = picks.is_empty() ? session_nearest_curve(sk, xy, tol) : picks[0];
      if (ent < 0) {
        session_note(session, "偏移：先选一条曲线");
        return true;
      }
      float distance = session_offset_distance(sk, ent, &session->num);
      if (cmd == SKETCH_KM_OFFSET_THROUGH) {
        const int pt = session_picked_point(session, sk, xy, tol * 4.0f);
        SketchCurve c;
        if (pt < 0 || !session_curve(sk, ent, c)) {
          session_note(session, "过点偏移：再选一个不在这条曲线上的点");
          return true;
        }
        double t = 0.0;
        distance = float(BKE_sketch_curve_closest(c, double2(sk->points[pt].co[0], sk->points[pt].co[1]), false, &t));
      }
      const int before = sk->entities_num;
      const bool one = session_offset_entity(sk, ent, xy, distance, session->ob, session->offset_tol, session->offset_loose);
      if (!one) {
        session_note(session, "偏移没有做成");
        return true;
      }
      SketchCurve c;
      if (session_curve(sk, ent, c)) {
        const double2 q = c.eval(c.at_frac(0.5));
        const float2 opp = float2(q) * 2.0f - float2(xy);
        const float side[2] = {opp.x, opp.y};
        if (cmd == SKETCH_KM_OFFSET_BOTH || cmd == SKETCH_KM_OFFSET_CAP) {
          session_offset_entity(sk, ent, side, distance, session->ob, session->offset_tol, session->offset_loose);
        }
      }
      if (cmd == SKETCH_KM_OFFSET_CAP && sk->entities_num >= before + 2) {
        const int a = before;
        const int b = sk->entities_num - 1;
        const int a0 = session_curve_end_point(sk, a, false);
        const int a1 = session_curve_end_point(sk, a, true);
        const int b0 = session_curve_end_point(sk, b, false);
        const int b1 = session_curve_end_point(sk, b, true);
        if (a0 >= 0 && b0 >= 0 && a1 >= 0 && b1 >= 0) {
          const bool swap = len_v2v2(sk->points[a0].co, sk->points[b0].co) > len_v2v2(sk->points[a0].co, sk->points[b1].co);
          session_add_entity(sk, SKETCH_ENT_LINE, a0, swap ? b1 : b0, -1, 0.0f, 0.0f);
          session_add_entity(sk, SKETCH_ENT_LINE, a1, swap ? b0 : b1, -1, 0.0f, 0.0f);
        }
      }
      finish(cmd == SKETCH_KM_OFFSET_CAP ? "已向两侧偏移，并在两端封口" : "已偏移。自由曲线记下了距离，源曲线一变会重拟合", -1);
      return true;
    }
    case SKETCH_KM_EXTEND_NATURAL:
    case SKETCH_KM_EXTEND_LINE:
    case SKETCH_KM_EXTEND_ARC:
    case SKETCH_KM_EXTEND_SMOOTH: {
      session->extend_method = int(cmd - SKETCH_KM_EXTEND_NATURAL);
      const char *name = (session->extend_method == 0) ? "沿自身" :
                         (session->extend_method == 1) ? "直线" :
                         (session->extend_method == 2) ? "圆弧" : "光滑";
      char note[64];
      SNPRINTF(note, "延伸方式：%s", name);
      session_note(session, note);
      return true;
    }
    case SKETCH_KM_EXTEND_DRAG:
      session->extend_drag = !session->extend_drag;
      session_note(session, session->extend_drag ? "延伸工具改为拖端点。再按一次恢复点击延伸" : "延伸工具恢复为点击延伸");
      return true;
    case SKETCH_KM_EXTEND_LENGTH:
    case SKETCH_KM_EXTEND_TO_POINT:
    case SKETCH_KM_EXTEND_TO_CURVE: {
      const int ent = picks.is_empty() ? session_nearest_curve(sk, xy, tol) : picks[0];
      float length = (hasNumInput(&session->num) && session->num.val[0] > 0.0) ? float(session->num.val[0]) : 0.5f;
      int boundary = -1;
      int point = -1;
      if (cmd == SKETCH_KM_EXTEND_TO_CURVE) {
        length = 0.0f;
        boundary = picks.size() >= 2 ? picks[1] : session_nearest_curve(sk, xy, tol * 8.0f);
        if (boundary == ent) {
          boundary = -1;
        }
      }
      if (cmd == SKETCH_KM_EXTEND_TO_POINT) {
        length = 0.0f;
        point = session_picked_point(session, sk, xy, tol * 4.0f);
      }
      if (ent < 0 || !session_extend_with_method(sk, ent, xy, session->extend_method, length, boundary, point)) {
        session_note(session, "延伸没有做成：要一条开放曲线，到点或到另一条曲线时交点要在延长线上");
        return true;
      }
      session_num_reset(session);
      finish("已延伸", ent);
      return true;
    }
    case SKETCH_KM_BRIDGE_BULGE: {
      float bulge = (hasNumInput(&session->num) && session->num.val[0] > 0.0) ? float(session->num.val[0]) : 1.5f;
      bulge = std::clamp(bulge, 0.05f, 8.0f);
      session->bridge_bulge[0] = bulge;
      if (session->bridge_sym) {
        session->bridge_bulge[1] = bulge;
      }
      session_num_reset(session);
      if (session->bridge_ent >= 0) {
        session_bridge_remake(C, session, sk, session->bridge_levels[0], session->bridge_levels[1]);
      }
      char note[96];
      SNPRINTF(note, "过渡的鼓起 %.3g%s", bulge, session->bridge_sym ? "（两端相同）" : "");
      session_note(session, note);
      return true;
    }
    case SKETCH_KM_BRIDGE_SYM:
      session->bridge_sym = !session->bridge_sym;
      if (session->bridge_sym) {
        session->bridge_bulge[1] = session->bridge_bulge[0];
        if (session->bridge_ent >= 0) {
          session_bridge_remake(C, session, sk, session->bridge_levels[0], session->bridge_levels[1]);
        }
      }
      session_note(session, session->bridge_sym ? "过渡两端的手柄一起动" : "过渡两端的手柄分开");
      return true;
    case SKETCH_KM_BRIDGE_JOIN: {
      if (session->bridge_ent < 0) {
        session_note(session, "先做一条过渡曲线");
        return true;
      }
      const Vector<int> join_a = {session->bridge_src[0], session->bridge_ent};
      SessionJoinReport rep;
      session_join_curves(sk, join_a, 1.0e-3f, rep);
      const Vector<int> join_b = {session->bridge_src[1], session->bridge_ent};
      session_join_curves(sk, join_b, 1.0e-3f, rep);
      session->bridge_ent = -1;
      finish(rep.joins > 0 ? "过渡已和两端的样条接成一条" : "过渡已经接在两端的端点上", -1);
      return true;
    }
    case SKETCH_KM_MATCH_EDGE: {
      if (session->region == nullptr || session->cursor_mval[0] < 0) {
        session_note(session, "匹配：把光标放在 sheet 边上");
        return true;
      }
      const float mval[2] = {float(session->cursor_mval[0]), float(session->cursor_mval[1])};
      Object *sheet = nullptr;
      int edge_id = 0;
      float best = 24.0f;
      CTX_DATA_BEGIN (C, Object *, ob, visible_objects) {
        if (ob == session->ob || ob->type != OB_SURF || !ed_sheet_is_body(ob)) {
          continue;
        }
        float px = 0.0f;
        const int id = ed_sheet_edge_at_px(session->region, ob, mval, best, &px);
        if (id != 0 && px < best) {
          best = px;
          sheet = ob;
          edge_id = id;
        }
      }
      CTX_DATA_END;
      const int curve = picks.is_empty() ? session_nearest_curve(sk, xy, tol) : picks[0];
      if (sheet == nullptr || curve < 0) {
        session_note(session, "匹配：选一条开放曲线，光标放在 sheet 边上");
        return true;
      }
      const int added = sketch_project_sheet_edge(session->ob, sk, sheet, edge_id);
      if (added <= 0) {
        session_note(session, "这条边没有投进草图");
        return true;
      }
      const int edge_ent = sk->entities_num - 1;
      bool at_end = true;
      session_extend_end(sk, curve, xy, at_end);
      const int end_pt = session_curve_end_point(sk, curve, at_end);
      SketchCurve edge;
      if (end_pt < 0 || !session_curve(sk, edge_ent, edge)) {
        session_note(session, "匹配没有做成");
        return true;
      }
      double t = 0.0;
      BKE_sketch_curve_closest(edge, double2(xy[0], xy[1]), false, &t);
      const double2 at = edge.eval(t);
      sk->points[end_pt].co[0] = float(at.x);
      sk->points[end_pt].co[1] = float(at.y);
      if (session->match_level >= 1 && sk->entities[curve].type == SKETCH_ENT_SPLINE) {
        const int sub = at_end ? SKETCH_SUB_P1 : SKETCH_SUB_P0;
        session_add_constraint(sk, SKETCH_CONS_TANGENT, curve, edge_ent, sub, SKETCH_SUB_BODY, 0.0f, nullptr);
      }
      if (session->match_level >= 2) {
        const int sub = at_end ? SKETCH_SUB_P1 : SKETCH_SUB_P0;
        session_add_constraint(sk, SKETCH_CONS_SMOOTH, curve, edge_ent, sub, SKETCH_SUB_BODY, 0.0f, nullptr);
      }
      session->match_level = (session->match_level + 1) % 3;
      finish(session->match_level == 1 ? "端点已落到边上（下一次是 G1）" :
             session->match_level == 2 ? "已相切于这条边（下一次是 G2）" : "已按曲率接上（下一次回到 G0）",
             curve);
      return true;
    }
    case SKETCH_KM_POINT_ON_FACE: {
      Object *host = session_surf_under(C, session, xy);
      const int pt = session_picked_point(session, sk, xy, tol * 4.0f);
      const Nurb *nu = session_first_surface(host);
      if (host == nullptr || nu == nullptr || pt < 0) {
        session_note(session, "点在面上：选一个点，光标放在曲面上");
        return true;
      }
      float best_p[3] = {};
      float best_d = 1.0e30f;
      float ray_s[3], ray_d[3];
      const float mval[2] = {float(session->cursor_mval[0]), float(session->cursor_mval[1])};
      session_view_ray(session->region, mval, ray_s, ray_d);
      for (int s = 0; s <= 8; s++) {
        for (int t = 0; t <= 8; t++) {
          float local[3];
          if (!session_surface_at(nu, float(s) / 8.0f, float(t) / 8.0f, local)) {
            continue;
          }
          const float3 world = math::transform_point(host->object_to_world(), float3(local));
          const float3 rel = world - float3(ray_s);
          const float along = math::dot(rel, float3(ray_d));
          const float3 perp = rel - float3(ray_d) * along;
          if (along > 0.0f && math::length(perp) < best_d) {
            best_d = math::length(perp);
            copy_v3_v3(best_p, local);
          }
        }
      }
      IDProperty *group = session_sys_group(session->ob, SKETCH_FACE_POINT_GROUP, true);
      if (group == nullptr) {
        return true;
      }
      char name[32];
      SNPRINTF(name, "pt%d", pt);
      if (IDProperty *old = IDP_GetPropertyFromGroup(group, name)) {
        IDP_FreeFromGroup(group, old);
      }
      IDProperty *link = bke::idprop::create_group(name).release();
      IDP_AddToGroup(link, bke::idprop::create("pt", pt).release());
      IDP_AddToGroup(link, bke::idprop::create("ob", StringRefNull(host->id.name + 2)).release());
      IDP_AddToGroup(link, bke::idprop::create("local", Span<float>(best_p, 3)).release());
      IDP_AddToGroup(group, link);
      session_face_points_refresh(C, session->ob, sk);
      finish("这个点约束在曲面上：曲面一动，更新关联时它跟着走", -1);
      return true;
    }
    default:
      return false;
  }
}
