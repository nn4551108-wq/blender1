/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Offset tool. Hover shows the contour a click would take. Dragging previews the offset and does
 * not write it; release or Enter does. Esc or right click drops the preview.
 *
 * A curve that shares endpoints around a loop is that whole loop. A click in a face, or faces
 * already picked, offsets that face's outer loop inward. Shift keeps a single curve.
 */

enum {
  SKETCH_OFFAIM_NONE = 0,
  SKETCH_OFFAIM_LOOP = 1,
  SKETCH_OFFAIM_REGION = 2,
  SKETCH_OFFAIM_CURVE = 3,
};

static void session_offset_ui_clear(SketchSession *session)
{
  session->offset_aim = SKETCH_OFFAIM_NONE;
  session->offset_aim_ent = -1;
  session->offset_aim_region = -1;
  session->offset_press = false;
  session->offset_lock = false;
  session->offset_dist = 0.0f;
  session->offset_picked.clear();
  session->offset_hover_pts.clear();
  session->offset_hover_span.clear();
  session->offset_result_pts.clear();
  session->offset_result_span.clear();
  if (session->phase == SKETCH_PHASE_OFFSET) {
    session->phase = 0;
  }
}

static void session_offset_push_span(Vector<float2> &pts, Vector<int> &span, const Vector<float2> &loop)
{
  if (loop.size() < 2) {
    return;
  }
  span.append(int(pts.size()));
  span.append(int(loop.size()));
  for (const float2 &p : loop) {
    pts.append(p);
  }
}

static void session_offset_trace_entity(const Sketch *sk, int ent, Vector<float2> &pts)
{
  pts.clear();
  SketchCurve curve;
  if (ent < 0 || !BKE_sketch_curve_build(sk, ent, curve) || !curve.valid()) {
    return;
  }
  const int n = (curve.type == SKETCH_CURVE_LINE) ? 1 : 32;
  for (int i = 0; i <= n; i++) {
    const double2 p = curve.eval(curve.at_frac(double(i) / double(n)));
    pts.append(float2(float(p.x), float(p.y)));
  }
}

static bool session_offset_sample_region(const Sketch *sk, int region, Vector<float2> &pts)
{
  pts.clear();
  SketchRegions *regions = BKE_sketch_regions_new(sk);
  if (regions == nullptr || region < 0 || region >= regions->region_num) {
    BKE_sketch_regions_free(regions);
    return false;
  }
  const int loop = regions->region_loops[region];
  float xy[1024][2];
  const int n = BKE_sketch_region_loop_sample(sk, regions, loop, xy, 1024);
  for (int i = 0; i < n; i++) {
    pts.append(float2(xy[i][0], xy[i][1]));
  }
  BKE_sketch_regions_free(regions);
  return pts.size() >= 2;
}

static float session_offset_seg_gap(const float2 &a, const float2 &b, const float2 &p)
{
  const float2 ab = b - a;
  const float lab2 = math::dot(ab, ab);
  if (lab2 < 1.0e-12f) {
    return math::distance(a, p);
  }
  const float t = std::clamp(math::dot(p - a, ab) / lab2, 0.0f, 1.0f);
  return math::distance(a + ab * t, p);
}

static float session_offset_loop_gap(const Span<float2> loop, const float2 &p)
{
  const int n = int(loop.size());
  if (n < 2) {
    return 1.0e30f;
  }
  const bool wrap = math::distance(loop.first(), loop.last()) > 1.0e-4f;
  const int last = wrap ? n : n - 1;
  float best = 1.0e30f;
  for (int i = 0; i < last; i++) {
    best = std::min(best, session_offset_seg_gap(loop[i], loop[(i + 1) % n], p));
  }
  return best;
}

static float session_offset_spans_gap(const Vector<float2> &pts, const Vector<int> &span, const float2 &p)
{
  float best = 1.0e30f;
  for (int i = 0; i + 1 < int(span.size()); i += 2) {
    const int a = span[i];
    const int n = span[i + 1];
    if (n < 2 || a < 0 || a + n > int(pts.size())) {
      continue;
    }
    best = std::min(best, session_offset_loop_gap(Span<float2>(&pts[a], n), p));
  }
  return best;
}

/** Longest outer-loop piece: a line's span, or a circle's diameter. */
static float session_offset_region_basis(const Sketch *sk, const SketchRegions *regions, int region)
{
  if (regions == nullptr || region < 0 || region >= regions->region_num) {
    return 1.0f;
  }
  const int loop = regions->region_loops[region];
  const int s0 = regions->loop_spans[loop];
  const int s1 = regions->loop_spans[loop + 1];
  float basis = 0.0f;
  for (int i = s0; i < s1; i++) {
    const SketchRegionSpan &span = regions->spans[i];
    SketchCurve curve;
    if (span.entity < 0 || !BKE_sketch_curve_build(sk, span.entity, curve)) {
      continue;
    }
    if (curve.type == SKETCH_CURVE_CIRCLE || curve.rx > 1.0e-8) {
      basis = std::max(basis, float(curve.rx) * 2.0f);
    }
    else {
      const double2 a = curve.eval(double(span.t0));
      const double2 b = curve.eval(double(span.t1));
      basis = std::max(basis, math::distance(float2(float(a.x), float(a.y)), float2(float(b.x), float(b.y))));
    }
  }
  return std::max(basis, 1.0e-3f);
}

static void session_offset_curve_preview(const Sketch *sk,
                                        int ent,
                                        const float xy[2],
                                        float distance,
                                        Vector<float2> &pts)
{
  pts.clear();
  if (ent < 0 || ent >= sk->entities_num || !(distance > 1.0e-8f)) {
    return;
  }
  const SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1)) {
    const float2 p0(sk->points[e.p0].co);
    const float2 p1(sk->points[e.p1].co);
    const float2 dir = p1 - p0;
    const float len = math::length(dir);
    if (len < 1.0e-8f) {
      return;
    }
    float2 n = session_perp(dir / len);
    const float side = math::dot(float2(xy) - p0, n);
    if (side < 0.0f) {
      n = -n;
    }
    pts.append(p0 + n * distance);
    pts.append(p1 + n * distance);
    return;
  }
  if (e.type == SKETCH_ENT_ARC && session_idx_ok(sk, e.p0) && e.radius > 1.0e-6f) {
    const float2 c(sk->points[e.p0].co);
    const float extra = (math::distance(c, float2(xy)) >= e.radius) ? distance : -distance;
    const float nr = e.radius + extra;
    if (nr < 1.0e-4f) {
      return;
    }
    constexpr int n = 48;
    for (int i = 0; i <= n; i++) {
      const float a = float(i) / float(n) * 6.2831853f;
      pts.append(c + float2(std::cos(a), std::sin(a)) * nr);
    }
    return;
  }
  SketchCurve curve;
  if (!BKE_sketch_curve_build(sk, ent, curve) || !curve.valid()) {
    return;
  }
  const int n = 32;
  const double2 mid = curve.eval(curve.at_frac(0.5));
  const double2 tan = curve.tangent(curve.at_frac(0.5));
  const float2 nrm = session_perp(float2(float(tan.x), float(tan.y)));
  const float side = math::dot(float2(xy) - float2(float(mid.x), float(mid.y)), nrm);
  const float step = (side < 0.0f) ? -distance : distance;
  for (int i = 0; i <= n; i++) {
    const double t = curve.at_frac(double(i) / double(n));
    const double2 p = curve.eval(t);
    const double2 d = curve.tangent(t);
    float2 nn = session_perp(float2(float(d.x), float(d.y)));
    if (math::length(nn) > 1.0e-8f) {
      nn = math::normalize(nn);
    }
    pts.append(float2(float(p.x), float(p.y)) + nn * step);
  }
}

static void session_offset_ui_hover(SketchSession *session,
                                    const Sketch *sk,
                                    const float xy[2],
                                    float tol,
                                    bool one)
{
  session->offset_hover_pts.clear();
  session->offset_hover_span.clear();
  session->offset_aim = SKETCH_OFFAIM_NONE;
  session->offset_aim_ent = -1;
  session->offset_aim_region = -1;
  const int ent = session_nearest_curve(sk, xy, tol);
  if (!one && ent >= 0) {
    Vector<SketchChainPiece> chain;
    if (session_closed_chain(sk, ent, chain)) {
      session->offset_aim = SKETCH_OFFAIM_LOOP;
      session->offset_aim_ent = ent;
      copy_v2_v2(session->offset_aim_xy, xy);
      for (const SketchChainPiece &piece : chain) {
        Vector<float2> loop;
        session_offset_trace_entity(sk, piece.ent, loop);
        session_offset_push_span(session->offset_hover_pts, session->offset_hover_span, loop);
      }
      return;
    }
  }
  if (!one) {
    const int region = session_region_at(sk, xy[0], xy[1]);
    Vector<float2> loop;
    if (region >= 0 && session_offset_sample_region(sk, region, loop)) {
      session->offset_aim = SKETCH_OFFAIM_REGION;
      session->offset_aim_region = region;
      copy_v2_v2(session->offset_aim_xy, xy);
      session_offset_push_span(session->offset_hover_pts, session->offset_hover_span, loop);
      return;
    }
  }
  if (ent >= 0) {
    Vector<float2> loop;
    session_offset_trace_entity(sk, ent, loop);
    if (loop.size() >= 2) {
      session->offset_aim = SKETCH_OFFAIM_CURVE;
      session->offset_aim_ent = ent;
      copy_v2_v2(session->offset_aim_xy, xy);
      session_offset_push_span(session->offset_hover_pts, session->offset_hover_span, loop);
    }
  }
}

static const char *session_offset_aim_text(int aim)
{
  if (aim == SKETCH_OFFAIM_LOOP) {
    return "整圈";
  }
  if (aim == SKETCH_OFFAIM_REGION) {
    return "这块面，向内";
  }
  if (aim == SKETCH_OFFAIM_CURVE) {
    return "这一条";
  }
  return "点在闭合链上、面里，或按住 Shift 点一条线";
}

static void session_offset_ui_result(SketchSession *session, Sketch *sk)
{
  session->offset_result_pts.clear();
  session->offset_result_span.clear();
  if (!(session->offset_dist > 1.0e-8f)) {
    return;
  }
  auto push = [&](const Vector<float2> &loop) {
    session_offset_push_span(session->offset_result_pts, session->offset_result_span, loop);
  };
  const float side[2] = {session->offset_side[0], session->offset_side[1]};
  if (session->offset_aim == SKETCH_OFFAIM_LOOP) {
    Vector<float2> loop;
    if (session_offset_loop(sk,
                            session->offset_aim_ent,
                            side,
                            session->offset_dist,
                            nullptr,
                            session->offset_corner,
                            &loop))
    {
      push(loop);
    }
  }
  else if (session->offset_aim == SKETCH_OFFAIM_CURVE) {
    Vector<float2> loop;
    session_offset_curve_preview(sk, session->offset_aim_ent, side, session->offset_dist, loop);
    push(loop);
  }
  else if (session->offset_aim == SKETCH_OFFAIM_REGION) {
    if (session->offset_picked.is_empty()) {
      const float at[2] = {session->offset_aim_xy[0], session->offset_aim_xy[1]};
      Vector<float2> loop;
      if (session_offset_region(sk, at, session->offset_dist, nullptr, &loop)) {
        push(loop);
      }
    }
    else {
      for (const float2 &p : session->offset_picked) {
        const float at[2] = {p.x, p.y};
        Vector<float2> loop;
        if (session_offset_region(sk, at, session->offset_dist, nullptr, &loop)) {
          push(loop);
        }
      }
    }
  }
}

static float session_offset_ui_gap(SketchSession *session, const Sketch *sk, const float xy[2])
{
  const float2 p(xy);
  if (session->offset_aim == SKETCH_OFFAIM_REGION) {
    const int cur = session_region_at(sk, xy[0], xy[1]);
    bool inside = cur >= 0 && cur == session->offset_aim_region;
    if (!session->offset_picked.is_empty()) {
      inside = false;
      for (const float2 &at : session->offset_picked) {
        if (cur >= 0 && session_region_at(sk, at.x, at.y) == cur) {
          inside = true;
          break;
        }
      }
    }
    if (!inside) {
      return 0.0f;
    }
    Vector<float2> loop;
    if (session_offset_sample_region(sk, cur, loop)) {
      return session_offset_loop_gap(loop, p);
    }
    return 0.0f;
  }
  const float gap = session_offset_spans_gap(session->offset_hover_pts, session->offset_hover_span, p);
  return (gap < 1.0e20f) ? gap : 0.0f;
}

static float session_offset_ui_default(SketchSession *session, const Sketch *sk)
{
  if (session->offset_aim == SKETCH_OFFAIM_REGION) {
    SketchRegions *regions = BKE_sketch_regions_new(sk);
    float basis = 1.0f;
    if (!session->offset_picked.is_empty()) {
      for (const float2 &p : session->offset_picked) {
        const int region = (regions != nullptr) ? BKE_sketch_region_at(sk, regions, p.x, p.y) : -1;
        basis = std::max(basis, session_offset_region_basis(sk, regions, region));
      }
    }
    else if (regions != nullptr) {
      basis = session_offset_region_basis(sk, regions, session->offset_aim_region);
    }
    BKE_sketch_regions_free(regions);
    return std::max(0.15f * basis, 1.0e-3f);
  }
  return session_offset_distance(sk, session->offset_aim_ent, nullptr);
}

static void session_offset_ui_note(bContext *C, SketchSession *session, const char *text)
{
  session_note(session, text);
  session_show_status(C, session);
}

static bool session_offset_ui_commit(bContext *C, SketchSession *session, Sketch *sk)
{
  if (sk == nullptr || session->offset_aim == SKETCH_OFFAIM_NONE) {
    return false;
  }
  if (hasNumInput(&session->num)) {
    session->offset_lock = true;
    session->offset_dist = std::max(float(session->num.val[0]), 1.0e-4f);
  }
  if (!(session->offset_dist > 1.0e-8f)) {
    session_offset_ui_note(C, session, "偏移：距离太小。拖远一点，或先打数字");
    return false;
  }
  bool done = false;
  if (session->offset_aim == SKETCH_OFFAIM_LOOP) {
    const float side[2] = {session->offset_side[0], session->offset_side[1]};
    done = session_offset_loop(sk,
                               session->offset_aim_ent,
                               side,
                               session->offset_dist,
                               session->ob,
                               session->offset_corner);
  }
  else if (session->offset_aim == SKETCH_OFFAIM_CURVE) {
    const float side[2] = {session->offset_side[0], session->offset_side[1]};
    done = session_offset_entity(sk,
                                 session->offset_aim_ent,
                                 side,
                                 session->offset_dist,
                                 session->ob,
                                 session->offset_tol,
                                 session->offset_loose);
  }
  else if (session->offset_aim == SKETCH_OFFAIM_REGION) {
    if (session->offset_picked.is_empty()) {
      const float at[2] = {session->offset_aim_xy[0], session->offset_aim_xy[1]};
      done = session_offset_region(sk, at, session->offset_dist, session->ob);
    }
    else {
      const Vector<float2> picked = session->offset_picked;
      int n = 0;
      for (const float2 &p : picked) {
        const float at[2] = {p.x, p.y};
        if (session_offset_region(sk, at, session->offset_dist, session->ob)) {
          n++;
        }
      }
      done = n > 0;
    }
  }
  if (!done) {
    session_offset_ui_note(C,
                           session,
                           session->offset_aim == SKETCH_OFFAIM_REGION ?
                               "偏移没有做成：这块面的外轮廓只能是直线和圆弧，距离也不能把圆弧缩没" :
                               "偏移没有做成：没有可偏的整圈或曲线，距离也不能把圆缩没");
    return false;
  }
  session->active_line = sk->entities_num - 1;
  session_solve(C, session, sk, true);
  sketch_offset_links_settle(session->ob, sk);
  session_offset_ui_clear(session);
  session_num_reset(session);
  session_offset_ui_note(C, session, "已偏移。面的外轮廓向内；整圈和单条随光标换边");
  return true;
}

static void session_offset_ui_track(bContext *C,
                                   SketchSession *session,
                                   Sketch *sk,
                                   const wmEvent *event,
                                   const float xy[2],
                                   float tol)
{
  if (session->tool != SKETCH_TOOL_OFFSET || sk == nullptr) {
    return;
  }
  if (session->phase == SKETCH_PHASE_OFFSET && hasNumInput(&session->num)) {
    session->offset_lock = true;
    session->offset_dist = std::max(float(session->num.val[0]), 1.0e-4f);
  }
  if (session->phase == SKETCH_PHASE_OFFSET) {
    copy_v2_v2(session->offset_side, xy);
    if (!session->offset_lock) {
      session->offset_dist = session_offset_ui_gap(session, sk, xy);
    }
    session_offset_ui_result(session, sk);
    char note[160];
    SNPRINTF(note,
             "%s  %.4g%s。松开或回车落下，Esc 取消",
             session_offset_aim_text(session->offset_aim),
             session->offset_dist,
             session->offset_lock ? "（数字锁定）" : "");
    session_offset_ui_note(C, session, note);
    return;
  }
  const int prev = session->offset_aim;
  const bool one = event != nullptr && (event->modifier & KM_SHIFT) != 0;
  session_offset_ui_hover(session, sk, xy, tol, one);
  if (session->offset_aim != prev) {
    char note[160];
    if (session->offset_aim == SKETCH_OFFAIM_NONE) {
      SNPRINTF(note, "偏移：%s", session_offset_aim_text(session->offset_aim));
    }
    else {
      SNPRINTF(note, "偏移：%s。按下拖动距离，Shift 只偏一条", session_offset_aim_text(session->offset_aim));
    }
    session_offset_ui_note(C, session, note);
  }
}

static void session_offset_ui_press(bContext *C,
                                   SketchSession *session,
                                   Sketch *sk,
                                   const float xy[2],
                                   float tol,
                                   const wmEvent *event)
{
  if (session->phase == SKETCH_PHASE_OFFSET && !session->offset_press) {
    copy_v2_v2(session->offset_side, xy);
    session_offset_ui_commit(C, session, sk);
    return;
  }
  const bool one = event != nullptr && (event->modifier & KM_SHIFT) != 0;
  session->offset_picked.clear();
  session_offset_ui_hover(session, sk, xy, tol, one);
  if (session->offset_aim == SKETCH_OFFAIM_NONE) {
    session_offset_ui_note(C, session, "偏移：点在闭合链上、面里，或按住 Shift 点一条线");
    return;
  }
  session->phase = SKETCH_PHASE_OFFSET;
  session->offset_press = true;
  session->offset_lock = false;
  copy_v2_v2(session->offset_press_xy, xy);
  copy_v2_v2(session->offset_side, xy);
  if (hasNumInput(&session->num)) {
    session->offset_lock = true;
    session->offset_dist = std::max(float(session->num.val[0]), 1.0e-4f);
  }
  else {
    session->offset_dist = session_offset_ui_gap(session, sk, xy);
  }
  session_offset_ui_result(session, sk);
  char note[160];
  SNPRINTF(note, "%s  %.4g。拖动调整，松开落下", session_offset_aim_text(session->offset_aim), session->offset_dist);
  session_offset_ui_note(C, session, note);
}

static void session_offset_ui_release(bContext *C, SketchSession *session, Sketch *sk, const float xy[2])
{
  if (session->phase != SKETCH_PHASE_OFFSET || !session->offset_press) {
    return;
  }
  copy_v2_v2(session->offset_side, xy);
  if (!session->offset_lock && !(session->offset_dist > 1.0e-4f)) {
    session->offset_dist = session_offset_ui_default(session, sk);
    copy_v2_v2(session->offset_side, session->offset_press_xy);
  }
  if (!session_offset_ui_commit(C, session, sk)) {
    session->offset_press = false;
  }
}

static void session_offset_arm_picks(bContext *C, SketchSession *session, Sketch *sk)
{
  session->offset_picked.clear();
  if (sk == nullptr || sk->region_picks_num <= 0) {
    session_status(C, session);
    return;
  }
  SketchRegions *regions = BKE_sketch_regions_new(sk);
  if (regions == nullptr || regions->region_num < 1) {
    BKE_sketch_regions_free(regions);
    session_status(C, session);
    return;
  }
  Vector<int> ids(regions->region_num);
  const int n = BKE_sketch_region_picked(sk, regions, ids.data(), regions->region_num);
  session->offset_hover_pts.clear();
  session->offset_hover_span.clear();
  float basis = 1.0f;
  for (int i = 0; i < n; i++) {
    float xy[2];
    if (!BKE_sketch_region_inside_point(sk, regions, ids[i], xy)) {
      continue;
    }
    session->offset_picked.append(float2(xy[0], xy[1]));
    Vector<float2> loop;
    if (session_offset_sample_region(sk, ids[i], loop)) {
      session_offset_push_span(session->offset_hover_pts, session->offset_hover_span, loop);
    }
    basis = std::max(basis, session_offset_region_basis(sk, regions, ids[i]));
  }
  BKE_sketch_regions_free(regions);
  if (session->offset_picked.is_empty()) {
    session_status(C, session);
    return;
  }
  session->offset_aim = SKETCH_OFFAIM_REGION;
  session->offset_aim_ent = -1;
  session->offset_aim_region = -1;
  session->offset_aim_xy[0] = session->offset_picked[0].x;
  session->offset_aim_xy[1] = session->offset_picked[0].y;
  session->offset_press = false;
  session->offset_lock = hasNumInput(&session->num);
  session->offset_dist = session->offset_lock ? std::max(float(session->num.val[0]), 1.0e-4f) :
                                                std::max(0.15f * basis, 1.0e-3f);
  copy_v2_v2(session->offset_side, session->offset_aim_xy);
  session->phase = SKETCH_PHASE_OFFSET;
  session_offset_ui_result(session, sk);
  char note[160];
  SNPRINTF(note, "已选 %d 块面，向内 %.4g。拖动改距离，单击或回车落下", int(session->offset_picked.size()), session->offset_dist);
  session_offset_ui_note(C, session, note);
}

static void session_offset_ui_rebuild(bContext *C, SketchSession *session)
{
  if (session->phase != SKETCH_PHASE_OFFSET) {
    return;
  }
  Sketch *sk = session_sketch(session->ob);
  if (sk != nullptr) {
    session_offset_ui_result(session, sk);
    BKE_sketch_free(sk);
  }
  session_show_status(C, session);
}

/** Every picked face's outer loop, inward by \a distance. The points are taken before any write. */
static int session_offset_picked(Sketch *sk, float distance, Object *ob)
{
  if (sk == nullptr || sk->region_picks_num <= 0 || !(distance > 1.0e-8f)) {
    return 0;
  }
  SketchRegions *regions = BKE_sketch_regions_new(sk);
  if (regions == nullptr || regions->region_num < 1) {
    BKE_sketch_regions_free(regions);
    return 0;
  }
  Vector<int> ids(regions->region_num);
  const int n = BKE_sketch_region_picked(sk, regions, ids.data(), regions->region_num);
  Vector<float2> pts;
  for (int i = 0; i < n; i++) {
    float xy[2];
    if (BKE_sketch_region_inside_point(sk, regions, ids[i], xy)) {
      pts.append(float2(xy[0], xy[1]));
    }
  }
  BKE_sketch_regions_free(regions);
  int done = 0;
  for (const float2 &p : pts) {
    const float at[2] = {p.x, p.y};
    if (session_offset_region(sk, at, distance, ob)) {
      done++;
    }
  }
  return done;
}

static void session_offset_ui_draw(const SketchSession *session, const Sketch *sk, uint pos)
{
  if (session->tool != SKETCH_TOOL_OFFSET) {
    return;
  }
  auto draw = [&](const Vector<float2> &pts, const Vector<int> &span, const float col[3], float width) {
    if (span.size() < 2) {
      return;
    }
    GPU_line_width(width);
    immUniformColor3fv(col);
    for (int i = 0; i + 1 < int(span.size()); i += 2) {
      const int a = span[i];
      const int n = span[i + 1];
      if (n < 2 || a < 0 || a + n > int(pts.size())) {
        continue;
      }
      immBegin(GPU_PRIM_LINE_STRIP, n);
      for (int k = 0; k < n; k++) {
        float w[3];
        session_local_to_world(sk, pts[a + k].x, pts[a + k].y, 0.0f, w);
        immVertex3fv(pos, w);
      }
      immEnd();
    }
  };
  const float hover_col[3] = {0.45f, 0.85f, 1.0f};
  const float result_col[3] = {1.0f, 0.72f, 0.15f};
  draw(session->offset_hover_pts, session->offset_hover_span, hover_col, 3.0f);
  draw(session->offset_result_pts, session->offset_result_span, result_col, 2.0f);
}

static void session_offset_ui_draw_label(const SketchSession *session)
{
  if (session->tool != SKETCH_TOOL_OFFSET || session->phase != SKETCH_PHASE_OFFSET) {
    return;
  }
  char buf[64];
  SNPRINTF(buf, "%.4g", session->offset_dist);
  const int font = BLF_default();
  BLF_size(font, 13.0f * UI_SCALE_FAC);
  BLF_enable(font, BLF_SHADOW);
  const float shadow[4] = {0.0f, 0.0f, 0.0f, 0.85f};
  BLF_shadow(font, FontShadowType::Outline, shadow);
  BLF_shadow_offset(font, 0, 0);
  BLF_color4f(font, 1.0f, 0.78f, 0.25f, 1.0f);
  BLF_position(font,
               float(session->cursor_mval[0]) + 16.0f * UI_SCALE_FAC,
               float(session->cursor_mval[1]) + 12.0f * UI_SCALE_FAC,
               0.0f);
  BLF_draw(font, buf, strlen(buf));
  BLF_disable(font, BLF_SHADOW);
}
