/* A sketch put on a sheet face, left alone: a chip beside the drawing that presses its closed
 * regions into that face. The chip appears after the pointer has rested, and it stays while the
 * pointer moves onto it. A new stroke or a change to the drawing puts it away. */

static const char *session_imprint_chip_text()
{
  return "压印";
}

static unsigned int session_imprint_fp(const Sketch *sk)
{
  unsigned int h = unsigned(sk->points_num) * 131u + unsigned(sk->entities_num);
  if (sk->points == nullptr) {
    return h;
  }
  for (int i = 0; i < sk->points_num; i++) {
    const int x = int(std::lround(double(sk->points[i].co[0]) * 1000.0));
    const int y = int(std::lround(double(sk->points[i].co[1]) * 1000.0));
    h = h * 33u + unsigned(x) + unsigned(y) * 17u;
  }
  return h;
}

/** The sketch is on a sheet face and has a closed region, and the user is not mid-stroke. */
static bool session_imprint_chip_ready(const SketchSession *session, const Sketch *sk)
{
  if (session == nullptr || sk == nullptr || session->ob == nullptr) {
    return false;
  }
  if (session->phase != 0 || session->expression_mode || session->edit_cons >= 0 ||
      session->xf_mode != 0 || hasNumInput(&session->num))
  {
    return false;
  }
  const Object *host = sketch_noted_host(session->ob);
  const ID *sid = static_cast<const ID *>(session->ob->data);
  const IDProperty *face = (sid != nullptr && sid->properties != nullptr) ?
                               IDP_GetPropertyTypeFromGroup(
                                   sid->properties, "sketch_host_face", IDP_INT) :
                               nullptr;
  if (host == nullptr || face == nullptr || IDP_int_get(face) == 0 || !ed_sheet_is_body(host)) {
    return false;
  }
  SketchRegions *regions = BKE_sketch_regions_new(sk);
  const bool closed = regions != nullptr && regions->region_num > 0;
  BKE_sketch_regions_free(regions);
  return closed;
}

/** Screen position just to the right of the drawing. False when nothing projects. */
static bool session_imprint_chip_place(const SketchSession *session,
                                      const Sketch *sk,
                                      float2 &r_px)
{
  ARegion *region = session->region;
  if (region == nullptr || sk == nullptr || sk->points == nullptr || sk->points_num < 1) {
    return false;
  }
  float minx = 1.0e30f, miny = 1.0e30f, maxx = -1.0e30f, maxy = -1.0e30f;
  int n = 0;
  for (int i = 0; i < sk->points_num; i++) {
    float world_v[3];
    session_local_to_world(sk, sk->points[i].co[0], sk->points[i].co[1], 0.0f, world_v);
    float px[2];
    if (ED_view3d_project_float_global(region, world_v, px, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK) {
      continue;
    }
    minx = std::min(minx, px[0]);
    miny = std::min(miny, px[1]);
    maxx = std::max(maxx, px[0]);
    maxy = std::max(maxy, px[1]);
    n++;
  }
  if (n < 1) {
    return false;
  }
  const char *text = session_imprint_chip_text();
  const float2 size = ED_view_chip_size(text);
  const float gap = 8.0f * UI_SCALE_FAC;
  float2 center(maxx + gap + 0.5f * size.x, 0.5f * (miny + maxy));
  const float margin = 4.0f * UI_SCALE_FAC;
  const float min_x = 0.5f * size.x + margin;
  const float min_y = 0.5f * size.y + margin;
  const float max_px = std::max(min_x, float(region->winx) - 0.5f * size.x - margin);
  const float max_py = std::max(min_y, float(region->winy) - 0.5f * size.y - margin);
  center.x = std::clamp(center.x, min_x, max_px);
  center.y = std::clamp(center.y, min_y, max_py);
  r_px = center;
  return true;
}

static void session_imprint_chip_report(const bContext *C,
                                        const SketchSession *session,
                                        const bool on)
{
  wmWindowManager *wm = CTX_wm_manager(C);
  if (wm == nullptr || wm->id.properties == nullptr) {
    return;
  }
  if (IDP_GetPropertyFromGroup(wm->id.properties, "sketch_imprint_chip_report") == nullptr) {
    return;
  }
  IDProperty *props = wm->id.properties;
  auto put = [&](const char *name, int value) {
    if (IDProperty *old = IDP_GetPropertyFromGroup(props, name)) {
      IDP_FreeFromGroup(props, old);
    }
    IDPropertyTemplate t{};
    t.i = value;
    IDP_AddToGroup(props, IDP_New(IDP_INT, &t, name));
  };
  put("sketch_imprint_chip_on", on ? 1 : 0);
  put("sketch_imprint_chip_x", on ? int(std::lround(session->imprint_chip_px[0])) : 0);
  put("sketch_imprint_chip_y", on ? int(std::lround(session->imprint_chip_px[1])) : 0);
}

static void session_imprint_chip_tick(bContext *C, SketchSession *session, Sketch *sk)
{
  const bool was = session->imprint_chip_on;
  if (!session_imprint_chip_ready(session, sk)) {
    session->imprint_chip_on = false;
    session->hover_imprint_chip = false;
  }
  else {
    const unsigned int fp = session_imprint_fp(sk);
    if (session->imprint_fp_valid && fp != session->imprint_fp) {
      session->imprint_chip_on = false;
      session->hover_imprint_chip = false;
      session->imprint_idle_at = BLI_time_now_seconds();
      if (fp != session->imprint_done_fp) {
        session->imprint_suppressed = false;
      }
    }
    session->imprint_fp = fp;
    session->imprint_fp_valid = true;
    if (session->imprint_suppressed && fp == session->imprint_done_fp) {
      session->imprint_chip_on = false;
    }
    else if (!session->imprint_chip_on &&
             BLI_time_now_seconds() - session->imprint_idle_at >= 2.5)
    {
      session->imprint_chip_on = true;
    }
  }
  if (session->imprint_chip_on) {
    float2 px;
    if (session_imprint_chip_place(session, sk, px)) {
      session->imprint_chip_px[0] = px.x;
      session->imprint_chip_px[1] = px.y;
    }
    else {
      session->imprint_chip_on = false;
    }
  }
  session_imprint_chip_report(C, session, session->imprint_chip_on);
  if (session->imprint_chip_on != was && session->region != nullptr) {
    ED_region_tag_redraw(session->region);
  }
}

static void session_imprint_chip_draw(const bContext *C,
                                      const SketchSession *session,
                                      const Sketch *sk)
{
  if (!session->imprint_chip_on) {
    session_imprint_chip_report(C, session, false);
    return;
  }
  float2 px;
  if (!session_imprint_chip_place(session, sk, px)) {
    session_imprint_chip_report(C, session, false);
    return;
  }
  /* Draw reads the session as const; the stored point is what the click tests, refreshed here
   * through the mutable session the draw callback owns. */
  SketchSession *live = const_cast<SketchSession *>(session);
  live->imprint_chip_px[0] = px.x;
  live->imprint_chip_px[1] = px.y;
  ED_view_chip_draw(px,
                    session_imprint_chip_text(),
                    VIEW_CHIP_ACTION,
                    true,
                    session->hover_imprint_chip,
                    false);
  session_imprint_chip_report(C, session, true);
}

/** True when the click landed on the chip. A press then runs, success or not. */
static bool session_imprint_chip_click(bContext *C,
                                      SketchSession *session,
                                      Sketch *sk,
                                      const int mval[2])
{
  if (!session->imprint_chip_on || sk == nullptr) {
    return false;
  }
  float2 px;
  if (!session_imprint_chip_place(session, sk, px)) {
    return false;
  }
  if (!ED_view_chip_hit(px, session_imprint_chip_text(), float2(float(mval[0]), float(mval[1])))) {
    return false;
  }
  session_publish(C, session, sk);
  wmOperatorType *ot = WM_operatortype_find("CURVE_OT_sketch_imprint_on_face", false);
  const wmOperatorStatus st = (ot != nullptr) ?
                                  WM_operator_name_call_ptr(
                                      C, ot, wm::OpCallContext::ExecDefault, nullptr, nullptr) :
                                  OPERATOR_CANCELLED;
  if (st == OPERATOR_FINISHED) {
    session->imprint_done_fp = session_imprint_fp(sk);
    session->imprint_suppressed = true;
    session->imprint_chip_on = false;
    session->hover_imprint_chip = false;
    session_note(session,
                 "已压印到这个面上。退出草图后，拉里面那一块可以抬高，推到对面则挖穿");
  }
  else {
    session_note(session,
                 "压印没有做成：需要贴在 sheet 面上的闭合区域，并且落在这个面里");
  }
  session->keep_status = true;
  session_imprint_chip_report(C, session, false);
  return true;
}

static void session_imprint_chip_start(bContext *C, SketchSession *session)
{
  session->imprint_idle_at = BLI_time_now_seconds();
  wmWindowManager *wm = CTX_wm_manager(C);
  wmWindow *win = CTX_wm_window(C);
  if (wm != nullptr && win != nullptr && session->imprint_timer == nullptr) {
    session->imprint_timer = WM_event_timer_add(wm, win, TIMER, 0.25);
  }
}

static void session_imprint_chip_stop(bContext *C, SketchSession *session)
{
  if (session->imprint_timer == nullptr) {
    return;
  }
  wmWindowManager *wm = CTX_wm_manager(C);
  wmWindow *win = CTX_wm_window(C);
  if (wm != nullptr && win != nullptr) {
    WM_event_timer_remove(wm, win, session->imprint_timer);
  }
  session->imprint_timer = nullptr;
}
