/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, 38.5: the handles of the blend just made. Each end at G1 or above shows its first inner control point as a handle on the end
 * tangent; dragging it along the tangent sets that end's bulge, both ends' with the handles held
 * symmetric, and the blend is made again as the cursor goes. The bulge is the handle's distance
 * from the end over a p-th of the chord, which is how #session_bridge_curves places it.
 * Included in editcurve_sketch_round4b.inc.
 */

/** End \a which of the blend just made, and its handle, in sketch XY. False at G0 or without one. */
static bool session_bridge_handle(const SketchSession *session, const Sketch *sk, const int which, float2 &r_end, float2 &r_handle)
{
  const int ent = session->bridge_ent;
  if (ent < 0 || ent >= sk->entities_num || session->bridge_levels[which] < 1) {
    return false;
  }
  const SketchEntity &e = sk->entities[ent];
  if (e.type != SKETCH_ENT_SPLINE || !session_spline_ok(sk, e) || e.p1 < 4) {
    return false;
  }
  const int pe = sk->extra_pts[e.p0 + (which == 0 ? 0 : e.p1 - 1)];
  const int ph = sk->extra_pts[e.p0 + (which == 0 ? 1 : e.p1 - 2)];
  if (!session_idx_ok(sk, pe) || !session_idx_ok(sk, ph)) {
    return false;
  }
  r_end = float2(sk->points[pe].co);
  r_handle = float2(sk->points[ph].co);
  return math::distance(r_end, r_handle) > 1.0e-9f;
}

static bool session_sketch_to_px(ARegion *region, const Sketch *sk, const float2 &xy, float2 &r_px)
{
  float w[3], s[2];
  session_local_to_world(sk, xy.x, xy.y, 0.0f, w);
  if (ED_view3d_project_float_global(region, w, s, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK) {
    return false;
  }
  r_px = float2(s[0], s[1]);
  return true;
}

/** The handle of blend end \a which on screen, in region pixels, with its end. */
static bool session_bridge_handle_px(ARegion *region, const SketchSession *session, const Sketch *sk, const int which, float2 &r_end, float2 &r_handle)
{
  float2 end, handle;
  return region != nullptr && session_bridge_handle(session, sk, which, end, handle) &&
         session_sketch_to_px(region, sk, end, r_end) && session_sketch_to_px(region, sk, handle, r_handle);
}

/** The blend handle at region pixel \a mval: 0, 1, or -1. */
static int session_bridge_handle_at(ARegion *region, const SketchSession *session, const Sketch *sk, const int mval[2])
{
  const float reach = 8.0f * UI_SCALE_FAC;
  int best = -1;
  float best_d = reach;
  for (int which = 0; which < 2; which++) {
    float2 end, handle;
    if (session_bridge_handle_px(region, session, sk, which, end, handle)) {
      const float d = math::distance(handle, float2(float(mval[0]), float(mval[1])));
      if (d <= best_d) {
        best_d = d;
        best = which;
      }
    }
  }
  return best;
}

/** A press on handle \a which: the drag starts, along the end tangent as it is now. */
static void session_bridge_handle_press(SketchSession *session, const Sketch *sk, const int which)
{
  float2 end, handle;
  if (!session_bridge_handle(session, sk, which, end, handle)) {
    return;
  }
  const SketchEntity &e = sk->entities[session->bridge_ent];
  const float2 first(sk->points[sk->extra_pts[e.p0]].co);
  const float2 last(sk->points[sk->extra_pts[e.p0 + e.p1 - 1]].co);
  const float chord = math::distance(first, last);
  if (!(chord > 1.0e-9f)) {
    return;
  }
  const int degree = session_spline_order(e) - 1;
  session->bridge_drag = which;
  copy_v2_v2(session->bridge_drag_o, end);
  const float2 dir = math::normalize(handle - end);
  copy_v2_v2(session->bridge_drag_dir, dir);
  session->bridge_drag_k = float(degree) / chord;
  session->phase = SKETCH_PHASE_BLEND_HANDLE;
  session_note(session, "沿切线拖这个手柄改这一端的鼓起，松开定下");
}

/** The drag at \a xy: the bulge of the dragged end (both, held symmetric), and the blend again. */
static void session_bridge_handle_move(bContext *C, SketchSession *session, Sketch *sk, const float xy[2])
{
  const int which = session->bridge_drag;
  if (which < 0) {
    return;
  }
  const float along = math::dot(float2(xy) - float2(session->bridge_drag_o), float2(session->bridge_drag_dir));
  const float bulge = std::clamp(along * session->bridge_drag_k, 0.05f, 8.0f);
  if (std::fabs(bulge - session->bridge_bulge[which]) < 1.0e-5f) {
    return;
  }
  session->bridge_bulge[which] = bulge;
  if (session->bridge_sym) {
    session->bridge_bulge[1 - which] = bulge;
  }
  session_bridge_remake(C, session, sk, session->bridge_levels[0], session->bridge_levels[1]);
}

static void session_bridge_handle_release(SketchSession *session)
{
  session->phase = 0;
  session->bridge_drag = -1;
  const float b = session->bridge_sym ? session->bridge_bulge[0] : session->bridge_bulge[1];
  char note[128];
  SNPRINTF(note, "过渡鼓起：起点 %.3g，终点 %.3g%s", session->bridge_bulge[0], b,
           session->bridge_sym ? "（两端相同）" : "");
  session_note(session, note);
}

/** The handles of the blend just made: a line from each end and a diamond on its handle. */
static void session_draw_bridge_handles(ARegion *region, const SketchSession *session, const Sketch *sk)
{
  float2 end[2], handle[2];
  bool ok[2];
  for (int which = 0; which < 2; which++) {
    ok[which] = session_bridge_handle_px(region, session, sk, which, end[which], handle[which]);
  }
  if (!ok[0] && !ok[1]) {
    return;
  }
  GPU_matrix_push_projection();
  wmOrtho2_region_pixelspace(region);
  GPU_blend(GPU_BLEND_ALPHA);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  const float r = 5.0f * UI_SCALE_FAC;
  for (int which = 0; which < 2; which++) {
    if (!ok[which]) {
      continue;
    }
    const bool hot = session->hover_bridge_handle == which || session->bridge_drag == which;
    immUniformColor4f(0.95f, 0.75f, 0.2f, 0.85f);
    immBegin(GPU_PRIM_LINES, 2);
    immVertex2f(pos, end[which].x, end[which].y);
    immVertex2f(pos, handle[which].x, handle[which].y);
    immEnd();
    immUniformColor4f(hot ? 1.0f : 0.95f, hot ? 0.95f : 0.75f, hot ? 0.6f : 0.2f, 1.0f);
    const float2 c = handle[which];
    immBegin(GPU_PRIM_TRIS, 6);
    immVertex2f(pos, c.x - r, c.y);
    immVertex2f(pos, c.x, c.y - r);
    immVertex2f(pos, c.x + r, c.y);
    immVertex2f(pos, c.x - r, c.y);
    immVertex2f(pos, c.x + r, c.y);
    immVertex2f(pos, c.x, c.y + r);
    immEnd();
  }
  immUnbindProgram();
  GPU_blend(GPU_BLEND_NONE);
  GPU_matrix_pop_projection();
}
