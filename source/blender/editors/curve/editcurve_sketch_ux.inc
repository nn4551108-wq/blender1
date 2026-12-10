/* Undo inside the sketch session, delete, selection, move, typed sizes while drawing, the modal
 * keymap and the status bar. Included inside namespace blender from
 * `editcurve_sketch_session.inc`, before the modal handler.
 *
 * The session stores the sketch in the curve's system properties after every change. Undo keeps
 * copies of that group: one per finished step. A stroke that is still open (the first point of a
 * line, a move with G) is compared against #SketchSession.base and goes back to it on cancel. */

/** Name of the group #BKE_sketch_write_id stores. */
static constexpr const char *SKETCH_ID_GROUP_NAME = "sketch_solver";
static constexpr const char *SKETCH_SESSION_STATE_NAME = "sketch_session_state";
constexpr int SKETCH_UNDO_MAX = 128;

static const IDProperty *session_state_group(const IDProperty *state, const char *name)
{
  return (state != nullptr && state->type == IDP_GROUP) ?
             IDP_GetPropertyTypeFromGroup(state, name, IDP_GROUP) :
             nullptr;
}

static bool session_state_equals_current(Object *ob, const IDProperty *state);

/* -------------------------------------------------------------------- */
/** \name Undo
 * \{ */

static IDProperty *session_group(Object *ob)
{
  IDProperty *sys = IDP_ID_system_properties_get(static_cast<ID *>(ob->data));
  return (sys != nullptr) ? IDP_GetPropertyTypeFromGroup(sys, SKETCH_ID_GROUP_NAME, IDP_GROUP) :
                            nullptr;
}

static IDProperty *session_group_copy(Object *ob)
{
  IDPropertyTemplate val{};
  IDProperty *state = IDP_New(IDP_GROUP, &val, SKETCH_SESSION_STATE_NAME);
  IDProperty *sys = IDP_ID_system_properties_get(static_cast<ID *>(ob->data));
  const IDProperty *solver = (sys != nullptr) ?
                                 IDP_GetPropertyTypeFromGroup(sys, SKETCH_ID_GROUP_NAME, IDP_GROUP) :
                                 nullptr;
  if (solver == nullptr) {
    IDP_FreeProperty(state);
    return nullptr;
  }
  for (const char *name : {SKETCH_ID_GROUP_NAME, "sketch_links", "sketch_face_links", "sketch_offset_links"}) {
    if (const IDProperty *group = IDP_GetPropertyTypeFromGroup(sys, name, IDP_GROUP)) {
      IDP_AddToGroup(state, IDP_CopyProperty(group));
    }
  }
  return state;
}

static bool session_state_equals_current(Object *ob, const IDProperty *state)
{
  IDProperty *current = session_group_copy(ob);
  const bool equal = current != nullptr && state != nullptr && IDP_EqualsProperties(state, current);
  if (current != nullptr) {
    IDP_FreeProperty(current);
  }
  return equal;
}

static void session_free_states(Vector<IDProperty *> &states)
{
  for (IDProperty *state : states) {
    IDP_FreeProperty(state);
  }
  states.clear();
}

static void session_undo_free(SketchSession *session)
{
  if (session->pattern_after != nullptr) {
    IDP_FreeProperty(session->pattern_after);
    session->pattern_after = nullptr;
  }
  if (session->draw_after != nullptr) {
    IDP_FreeProperty(session->draw_after);
    session->draw_after = nullptr;
  }
  for (IDProperty **p : {&session->deform_before, &session->deform_after}) {
    if (*p != nullptr) {
      IDP_FreeProperty(*p);
      *p = nullptr;
    }
  }
  session->deform_cmd = 0;
  session_free_states(session->undo);
  session_free_states(session->redo);
  if (session->base != nullptr) {
    IDP_FreeProperty(session->base);
    session->base = nullptr;
  }
  if (session->edit_base != nullptr) {
    IDP_FreeProperty(session->edit_base);
    session->edit_base = nullptr;
  }
  if (session->start != nullptr) {
    IDP_FreeProperty(session->start);
    session->start = nullptr;
  }
  session->edit_cons = -1;
}

static SketchSessionEndFn session_end_listener = nullptr;

void ED_curve_sketch_session_end_listen(SketchSessionEndFn fn)
{
  session_end_listener = fn;
}

Object *ED_curve_sketch_session_object()
{
  return session_live != nullptr ? session_live->ob : nullptr;
}

/**
 * Tell the listener how the sketch went: the state the session found, each kept step after it,
 * and the state now. Steps undone are not in the history, so they are not reported.
 */
static void session_end_notify(bContext *C, SketchSession *session)
{
  if (session_end_listener == nullptr || session->start == nullptr) {
    return;
  }
  const IDProperty *now = session_group(session->ob);
  if (now == nullptr) {
    return;
  }
  const IDProperty *start_solver = session_state_group(session->start, SKETCH_ID_GROUP_NAME);
  if (start_solver == nullptr) {
    return;
  }
  Vector<const IDProperty *> states = {start_solver};
  if (IDP_EqualsProperties(start_solver, now)) {
    /* Unchanged: one state, so the listener still learns the session ended. */
    session_end_listener(C, session->ob, states);
    return;
  }
  /* The undo list starts with the found state unless it overflowed; later entries are steps. */
  for (const IDProperty *state : session->undo) {
    const IDProperty *solver = session_state_group(state, SKETCH_ID_GROUP_NAME);
    if (solver != nullptr && !IDP_EqualsProperties(solver, states.last())) {
      states.append(solver);
    }
  }
  const IDProperty *base_solver = session_state_group(session->base, SKETCH_ID_GROUP_NAME);
  if (base_solver != nullptr && !IDP_EqualsProperties(base_solver, states.last())) {
    states.append(base_solver);
  }
  if (!IDP_EqualsProperties(now, states.last())) {
    states.append(now);
  }
  session_end_listener(C, session->ob, states);
}

/** Entity indexes can change with any restored state. */
static void session_forget_picks(SketchSession *session)
{
  session->sel.clear();
  session->hover_ent = -1;
  session->active_line = -1;
  session->prev_line = -1;
  session->active_circle = -1;
  session->radius_anchor = -1;
  session->active_cons = -1;
  session->hover_cons = -1;
  session->blocked_cons.clear();
  session->blocked_note[0] = '\0';
  session->len_dir_line = -1;
  /* The value box and the D cycle are tied to indexes. */
  session->edit_cons = -1;
  session->dim_cycle_ent = -1;
  session->dim_line_cycle = -1;
  session->dim_cycle_added = -1;
  /* The bridge chips name the last bridge curve by index. */
  session->bridge_ent = -1;
  session->hover_bridge_chip = -1;
  if (session->edit_base != nullptr) {
    IDP_FreeProperty(session->edit_base);
    session->edit_base = nullptr;
  }
}

/** Open the value box on dimension \a cons: typed numbers go to it, Enter keeps, Esc restores. */
static void session_dim_edit_open(SketchSession *session, int cons)
{
  if (session->edit_base != nullptr) {
    IDP_FreeProperty(session->edit_base);
  }
  session->edit_cons = cons;
  session->expression_mode = false;
  session->expression_text[0] = '\0';
  session->expression_cursor = 0;
  session->edit_base = session_group_copy(session->ob);
}

/** Close the value box, keeping what was typed. */
static void session_dim_edit_close(SketchSession *session)
{
  session->edit_cons = -1;
  session->expression_mode = false;
  session->expression_text[0] = '\0';
  session->expression_cursor = 0;
  if (session->edit_base != nullptr) {
    IDP_FreeProperty(session->edit_base);
    session->edit_base = nullptr;
  }
}

/** Store \a state as the sketch, rebuild the curve from it, and make it the new #base. */
static void session_group_restore(bContext *C, SketchSession *session, const IDProperty *state)
{
  ID *id = static_cast<ID *>(session->ob->data);
  IDProperty *sys = IDP_ID_system_properties_ensure(id);
  for (const char *name : {SKETCH_ID_GROUP_NAME,
                           "sketch_links",
                           "sketch_face_links",
                           "sketch_offset_links"})
  {
    const IDProperty *saved = session_state_group(state, name);
    if (saved != nullptr) {
      IDP_ReplaceInGroup(sys, IDP_CopyProperty(saved));
    }
    else if (IDProperty *old = IDP_GetPropertyFromGroup(sys, name)) {
      IDP_FreeFromGroup(sys, old);
    }
  }
  if (Sketch *sk = session_sketch(session->ob)) {
    session_publish(C, session, sk);
    BKE_sketch_free(sk);
  }
  DEG_id_tag_update(id, ID_RECALC_GEOMETRY);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, id);
  if (session->base != nullptr) {
    IDP_FreeProperty(session->base);
  }
  /* What was written back, which is what the next comparison sees. */
  session->base = session_group_copy(session->ob);
}

static void session_num_reset(SketchSession *session)
{
  initNumInput(&session->num);
  session->num.idx_max = 0;
  session->num.val_flag[0] = NUM_NO_NEGATIVE | NUM_NO_ZERO;
}

/** Leave the open stroke without touching the sketch. */
static void session_reset_stroke_state(SketchSession *session)
{
  session_coord_reset(session);
  session->phase = 0;
  session->anchor = -1;
  session->second = -1;
  session->ellipse_arc_ent = -1;
  session->stroke_line = -1;
  session->move_by_drag = false;
  session->move_rim = -1;
  session->spline_pts.clear();
  session_draw_line_reset(session);
  session->free_pts.clear();
  session->free_first = -1;
  session->reenter_ent = -1;
  session->step_done = false;
  session->live_fields = 0;
  session->move_pts.clear();
  session->move_orig.clear();
  session_track_reset(session);
  session_snap_clear(session);
  session_num_reset(session);
  session_offset_ui_clear(session);
  session->bridge_drag = -1;
  session->free_face = false;
  session->free_pts3.clear();
}

/**
 * Drop the open stroke: points it placed and a move in progress go back to #base.
 * \return True when a stroke was open.
 */
static bool session_cancel_stroke(bContext *C, SketchSession *session)
{
  const bool open = session->phase != 0;
  session_reset_stroke_state(session);
  if (!open || session->base == nullptr) {
    return open;
  }
  if (session_state_equals_current(session->ob, session->base)) {
    return true;
  }
  IDProperty *keep = session->base;
  session->base = nullptr;
  session_group_restore(C, session, keep);
  IDP_FreeProperty(keep);
  return true;
}

/** After an event: when no stroke is open and the sketch changed, that change is one step. */
static void session_history_sync(SketchSession *session)
{
  if (session->phase != 0 && !session->step_done) {
    return;
  }
  session->step_done = false;
  IDProperty *current = session_group_copy(session->ob);
  if (current == nullptr) {
    return;
  }
  if (session->base != nullptr && IDP_EqualsProperties(session->base, current)) {
    IDP_FreeProperty(current);
    return;
  }
  if (session->base != nullptr) {
    session->undo.append(session->base);
    if (session->undo.size() > SKETCH_UNDO_MAX) {
      IDP_FreeProperty(session->undo[0]);
      session->undo.remove(0);
    }
  }
  session->base = current;
  session_free_states(session->redo);
}

/** Close the value box and put the sketch back as it was when the box opened, as if nothing had
 * been typed: the steps the typing made are dropped from undo. */
static bool session_dim_edit_cancel(bContext *C, SketchSession *session)
{
  if (session->edit_cons < 0) {
    return false;
  }
  IDProperty *keep = session->edit_base;
  session->edit_base = nullptr;
  session->edit_cons = -1;
  session->expression_mode = false;
  session->expression_text[0] = '\0';
  session->expression_cursor = 0;
  if (keep == nullptr) {
    return true;
  }
  const bool changed = !session_state_equals_current(session->ob, keep);
  if (changed) {
    session_group_restore(C, session, keep);
    /* Each typed key was a step; the ones back to the opened state go (only when it is there). */
    int found = -1;
    for (int i = int(session->undo.size()) - 1; i >= 0 && found < 0; i--) {
      if (IDP_EqualsProperties(session->undo[i], keep)) {
        found = i;
      }
    }
    while (found >= 0 && int(session->undo.size()) > found) {
      IDP_FreeProperty(session->undo.pop_last());
    }
  }
  IDP_FreeProperty(keep);
  return true;
}

static void session_undo_step(bContext *C, SketchSession *session, bool redo)
{
  /* Ctrl+Z in the middle of a line takes back the stroke first, like Esc. */
  if (session_cancel_stroke(C, session) && !redo) {
    session_note(session, "已取消这一笔");
    return;
  }
  /* A change made from a menu since the last event is a step of its own. */
  session_history_sync(session);
  Vector<IDProperty *> &from = redo ? session->redo : session->undo;
  Vector<IDProperty *> &to = redo ? session->undo : session->redo;
  if (from.is_empty()) {
    session_note(session,
                 redo ? "没有可以重做的步骤" :
                        "草图里没有可以撤销的步骤了。退出草图后再按 Ctrl+Z，会撤销整个草图");
    return;
  }
  IDProperty *state = from.pop_last();
  to.append(session->base);
  session->base = nullptr;
  session_group_restore(C, session, state);
  IDP_FreeProperty(state);
  session_forget_picks(session);
  char note[128];
  SNPRINTF(note,
           redo ? "已重做。还可以重做 %d 步" : "已撤销。还可以撤销 %d 步，Ctrl+Shift+Z 重做",
           int(from.size()));
  session_note(session, note);
}

bool ED_curve_sketch_session_undo(bContext *C, bool redo)
{
  if (session_live == nullptr || !session_object_alive(C, session_live->ob)) {
    return false;
  }
  session_undo_step(C, session_live, redo);
  session_show_status(C, session_live);
  if (session_live->region != nullptr) {
    ED_region_tag_redraw(session_live->region);
  }
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Selection and delete
 * \{ */

/** Entities a click, A, Delete or G can act on. */
static bool session_ent_pickable(const SketchEntity &e)
{
  if (e.flag & (SKETCH_ENT_REFERENCE | SKETCH_ENT_DERIVED | SKETCH_ENT_HIDDEN)) {
    return false;
  }
  /* Construction points only carry constraints for the points of other curves. */
  return !(e.type == SKETCH_ENT_POINT && (e.flag & SKETCH_ENT_CONSTRUCTION));
}

static float session_segment_gap(const float a[2], const float b[2], const float xy[2])
{
  const float ab[2] = {b[0] - a[0], b[1] - a[1]};
  const float lab2 = ab[0] * ab[0] + ab[1] * ab[1];
  float t = 0.0f;
  if (lab2 > 1.0e-12f) {
    t = std::clamp(((xy[0] - a[0]) * ab[0] + (xy[1] - a[1]) * ab[1]) / lab2, 0.0f, 1.0f);
  }
  const float q[2] = {a[0] + ab[0] * t, a[1] + ab[1] * t};
  return len_v2v2(q, xy);
}

/** The curve under the cursor, else a placed point, else a construction line. */
static int session_pick_entity(const Sketch *sk, const float xy[2], float tol)
{
  const int curve = session_nearest_curve(sk, xy, tol);
  if (curve >= 0 && session_ent_pickable(sk->entities[curve])) {
    return curve;
  }
  int best = -1;
  float best_d = tol;
  for (int pass = 0; pass < 2 && best < 0; pass++) {
    for (int i = 0; i < sk->entities_num; i++) {
      const SketchEntity &e = sk->entities[i];
      if (!session_ent_pickable(e)) {
        continue;
      }
      float d = 1.0e30f;
      if (pass == 0 && e.type == SKETCH_ENT_POINT && session_idx_ok(sk, e.p0)) {
        d = len_v2v2(sk->points[e.p0].co, xy);
      }
      else if (pass == 1 && e.type == SKETCH_ENT_LINE && (e.flag & SKETCH_ENT_CONSTRUCTION) &&
               session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1))
      {
        d = session_segment_gap(sk->points[e.p0].co, sk->points[e.p1].co, xy);
      }
      if (d <= best_d) {
        best_d = d;
        best = i;
      }
    }
  }
  return best;
}

/** Pixel distance from \a mval to the segment \a a–\a b. */
static float session_px_seg(const float a[2], const float b[2], const float mval[2])
{
  const float ab[2] = {b[0] - a[0], b[1] - a[1]};
  const float lab2 = ab[0] * ab[0] + ab[1] * ab[1];
  float t = 0.0f;
  if (lab2 > 1.0e-6f) {
    t = std::clamp(((mval[0] - a[0]) * ab[0] + (mval[1] - a[1]) * ab[1]) / lab2, 0.0f, 1.0f);
  }
  const float q[2] = {a[0] + ab[0] * t, a[1] + ab[1] * t};
  return len_v2v2(q, mval);
}

static bool session_project_px(const ARegion *region, const Sketch *sk, float x, float y, float z, float r_px[2])
{
  float world[3];
  session_local_to_world(sk, x, y, z, world);
  return ED_view3d_project_float_global(region, world, r_px, V3D_PROJ_TEST_NOP) == V3D_PROJ_RET_OK;
}

/** The height the stroke is drawn at, except a line, whose ends each keep their own. */
static float session_entity_draw_z(const Sketch *sk, const SketchEntity &e)
{
  int point = e.p0;
  if (e.type == SKETCH_ENT_SPLINE && sk->extra_pts != nullptr && e.p0 >= 0 && e.p0 < sk->extra_pts_num) {
    point = sk->extra_pts[e.p0];
  }
  if (session_idx_ok(sk, point)) {
    return session_point_local_z(sk->points[point]);
  }
  return 0.0f;
}

/** How far the cursor is from the curve as it is drawn, in pixels. A line that has left the
 * reference plane is still the segment between its two heights, not its footprint on the plane. */
static float session_entity_px(const ARegion *region, const Sketch *sk, const int ent, const float mval[2])
{
  const SketchEntity &e = sk->entities[ent];
  float best = 1.0e30f;
  auto nearer = [&](const float a[2], const float b[2]) {
    best = std::min(best, session_px_seg(a, b, mval));
  };
  if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1)) {
    float a[2], b[2];
    if (session_project_px(region, sk, sk->points[e.p0].co[0], sk->points[e.p0].co[1], session_point_local_z(sk->points[e.p0]), a) &&
        session_project_px(region, sk, sk->points[e.p1].co[0], sk->points[e.p1].co[1], session_point_local_z(sk->points[e.p1]), b))
    {
      nearer(a, b);
    }
    return best;
  }
  if (e.type == SKETCH_ENT_POINT && session_idx_ok(sk, e.p0)) {
    float s[2];
    if (session_project_px(region, sk, sk->points[e.p0].co[0], sk->points[e.p0].co[1], session_point_local_z(sk->points[e.p0]), s)) {
      best = len_v2v2(s, mval);
    }
    return best;
  }
  SketchCurve curve;
  if (!BKE_sketch_curve_build(sk, ent, curve)) {
    return best;
  }
  const float z = session_entity_draw_z(sk, e);
  const int steps = (curve.type == SKETCH_CURVE_LINE) ? 1 : 24;
  float prev[2];
  bool have = false;
  for (int s = 0; s <= steps; s++) {
    const double t = curve.at_frac(double(s) / double(steps));
    const double2 p = curve.eval(t);
    float px[2];
    if (!session_project_px(region, sk, float(p.x), float(p.y), z, px)) {
      have = false;
      continue;
    }
    if (have) {
      nearer(prev, px);
    }
    copy_v2_v2(prev, px);
    have = true;
  }
  return best;
}

/**
 * What a click selects. The plane test still wins for a curve lying on the reference plane.
 * A curve drawn off that plane is chosen when the cursor is closer to the stroke on screen
 * than to its footprint, which is what happens after the chip replaces the plane it was drawn on.
 */
static int session_pick_drawn(const ARegion *region, const Sketch *sk, const float xy[2], float tol, const int mval[2])
{
  const int flat = session_pick_entity(sk, xy, tol);
  if (region == nullptr) {
    return flat;
  }
  const float m[2] = {float(mval[0]), float(mval[1])};
  constexpr float pick_px = 18.0f;
  float best_px = 1.0e30f;
  int best = -1;
  if (flat >= 0) {
    best = flat;
    best_px = session_entity_px(region, sk, flat, m);
  }
  for (int i = 0; i < sk->entities_num; i++) {
    if (i == flat || !session_ent_pickable(sk->entities[i])) {
      continue;
    }
    const float px = session_entity_px(region, sk, i, m);
    if (px <= pick_px && px < best_px) {
      best_px = px;
      best = i;
    }
  }
  return best;
}

static void session_select_all(SketchSession *session, const Sketch *sk)
{
  session->sel.clear();
  for (int i = 0; i < sk->entities_num; i++) {
    if (session_ent_pickable(sk->entities[i])) {
      session->sel.append(i);
    }
  }
}

static void session_sel_toggle(SketchSession *session, int ent)
{
  const int64_t at = session->sel.first_index_of_try(ent);
  if (at >= 0) {
    session->sel.remove(at);
  }
  else {
    session->sel.append(ent);
  }
}

/** What Delete and G act on: the selection, else what is under the cursor, else the current
 * line or circle. */
static Vector<int> session_targets(const SketchSession *session, const Sketch *sk)
{
  Vector<int> out;
  auto ok = [&](int ent) {
    return ent >= 0 && ent < sk->entities_num && session_ent_pickable(sk->entities[ent]);
  };
  for (const int ent : session->sel) {
    if (ok(ent)) {
      out.append_non_duplicates(ent);
    }
  }
  if (out.is_empty() && ok(session->hover_ent)) {
    out.append(session->hover_ent);
  }
  if (out.is_empty() && ok(session->active_line)) {
    out.append(session->active_line);
  }
  if (out.is_empty() && ok(session->active_circle)) {
    out.append(session->active_circle);
  }
  return out;
}

static void session_ent_points(const Sketch *sk, const SketchEntity &e, Vector<int> &r_points)
{
  r_points.clear();
  if (e.type == SKETCH_ENT_SPLINE) {
    for (int k = 0; k < e.p1; k++) {
      const int at = e.p0 + k;
      if (sk->extra_pts != nullptr && at >= 0 && at < sk->extra_pts_num &&
          session_idx_ok(sk, sk->extra_pts[at]))
      {
        r_points.append(sk->extra_pts[at]);
      }
    }
    return;
  }
  for (const int p : {e.p0, e.p1, e.p2}) {
    if (session_idx_ok(sk, p)) {
      r_points.append_non_duplicates(p);
    }
  }
}

/* In editcurve_sketch_session.inc. */
static void session_patterns_after_delete(Sketch *sk, float min_spacing);
static void session_pattern_status(SketchSession *session, char *r_text, size_t len);

/**
 * Remove \a targets, the constraints on them, and the points nothing else uses. Points that
 * only construction point entities hold (the anchors of coincident or distance constraints, the
 * rim point of a circle) go too.
 * \return The number of entities removed.
 */
static int session_delete_entities(Sketch *sk, Span<int> targets)
{
  const int ent_n = sk->entities_num;
  const int pt_n = sk->points_num;
  Vector<bool> kill(ent_n, false);
  bool any = false;
  for (const int ent : targets) {
    if (ent >= 0 && ent < ent_n && !(sk->entities[ent].flag & SKETCH_ENT_REFERENCE)) {
      kill[ent] = true;
      any = true;
    }
  }
  if (!any) {
    return 0;
  }
  auto carrier = [](const SketchEntity &e) {
    return e.type == SKETCH_ENT_POINT && (e.flag & SKETCH_ENT_CONSTRUCTION) &&
           !(e.flag & SKETCH_ENT_REFERENCE);
  };
  Vector<int> pts;
  Vector<bool> held(pt_n, false);
  for (int i = 0; i < ent_n; i++) {
    if (kill[i] || carrier(sk->entities[i])) {
      continue;
    }
    session_ent_points(sk, sk->entities[i], pts);
    for (const int p : pts) {
      held[p] = true;
    }
  }
  /* A carrier that a constraint ties to a curve that stays is held by that curve: the through
   * points of a through-point curve are only tied to it that way. */
  Vector<bool> tied(ent_n, false);
  for (int c = 0; c < sk->constraints_num; c++) {
    const SketchConstraint &con = sk->constraints[c];
    for (const auto &[a, b] : {std::pair(con.entity_a, con.entity_b), std::pair(con.entity_b, con.entity_a)}) {
      if (a >= 0 && a < ent_n && b >= 0 && b < ent_n && carrier(sk->entities[a]) && !kill[b] &&
          !carrier(sk->entities[b]))
      {
        tied[a] = true;
      }
    }
  }
  for (int i = 0; i < ent_n; i++) {
    const SketchEntity &e = sk->entities[i];
    if (!kill[i] && carrier(e) && !tied[i] && (!session_idx_ok(sk, e.p0) || !held[e.p0])) {
      kill[i] = true;
    }
  }

  Vector<int> ent_map(ent_n, -1);
  int kept_ents = 0;
  for (int i = 0; i < ent_n; i++) {
    if (!kill[i]) {
      ent_map[i] = kept_ents++;
    }
  }
  Vector<bool> used(pt_n, false);
  for (int i = 0; i < ent_n; i++) {
    if (kill[i]) {
      continue;
    }
    session_ent_points(sk, sk->entities[i], pts);
    for (const int p : pts) {
      used[p] = true;
    }
  }
  Vector<int> pt_map(pt_n, -1);
  int kept_pts = 0;
  for (int i = 0; i < pt_n; i++) {
    if (used[i]) {
      pt_map[i] = kept_pts++;
    }
  }

  /* Points. */
  SketchPoint *points = (kept_pts > 0) ? MEM_calloc_arrayN<SketchPoint>(size_t(kept_pts), __func__) :
                                         nullptr;
  for (int i = 0; i < pt_n; i++) {
    if (pt_map[i] >= 0) {
      points[pt_map[i]] = sk->points[i];
      const int source = points[pt_map[i]].pattern_source - 1;
      if (source >= 0) {
        points[pt_map[i]].pattern_source =
            (source < pt_n && pt_map[source] >= 0) ? pt_map[source] + 1 : 0;
        if (points[pt_map[i]].pattern_source == 0) {
          points[pt_map[i]].pattern_copy = 0;
        }
      }
    }
  }
  /* Entities, with spline control indexes packed again. */
  Vector<int> extra;
  SketchEntity *ents = (kept_ents > 0) ?
                           MEM_calloc_arrayN<SketchEntity>(size_t(kept_ents), __func__) :
                           nullptr;
  for (int i = 0; i < ent_n; i++) {
    if (kill[i]) {
      continue;
    }
    SketchEntity e = sk->entities[i];
    if (e.type == SKETCH_ENT_SPLINE) {
      session_ent_points(sk, sk->entities[i], pts);
      e.p0 = int(extra.size());
      e.p1 = int(pts.size());
      for (const int p : pts) {
        extra.append(pt_map[p]);
      }
    }
    else {
      e.p0 = (e.p0 >= 0 && e.p0 < pt_n) ? pt_map[e.p0] : -1;
      e.p1 = (e.p1 >= 0 && e.p1 < pt_n) ? pt_map[e.p1] : -1;
      e.p2 = (e.p2 >= 0 && e.p2 < pt_n) ? pt_map[e.p2] : -1;
    }
    ents[ent_map[i]] = e;
  }
  /* Constraints, without the ones on removed entities. */
  auto gone = [&](int ent) { return ent >= 0 && (ent >= ent_n || kill[ent]); };
  Vector<SketchConstraint> cons;
  Vector<char> names;
  for (int i = 0; i < sk->constraints_num; i++) {
    SketchConstraint c = sk->constraints[i];
    /* A mirror line, a turn's center or a step line that goes takes its constraint with it. */
    const bool pad_entity = BKE_sketch_constraint_pad_entity(c);
    if (gone(c.entity_a) || gone(c.entity_b) || (pad_entity && gone(c._pad))) {
      continue;
    }
    c.entity_a = (c.entity_a >= 0) ? ent_map[c.entity_a] : c.entity_a;
    c.entity_b = (c.entity_b >= 0) ? ent_map[c.entity_b] : c.entity_b;
    if (pad_entity && c._pad >= 0) {
      c._pad = ent_map[c._pad];
    }
    cons.append(c);
    for (int k = 0; k < 64; k++) {
      names.append(sk->names != nullptr ? sk->names[size_t(i) * 64 + k] : '\0');
    }
  }

  MEM_SAFE_FREE(sk->points);
  MEM_SAFE_FREE(sk->entities);
  MEM_SAFE_FREE(sk->constraints);
  MEM_SAFE_FREE(sk->names);
  MEM_SAFE_FREE(sk->extra_pts);
  sk->points = points;
  sk->points_num = kept_pts;
  sk->entities = ents;
  sk->entities_num = kept_ents;
  sk->constraints_num = int(cons.size());
  if (!cons.is_empty()) {
    sk->constraints = MEM_calloc_arrayN<SketchConstraint>(size_t(cons.size()), __func__);
    memcpy(sk->constraints, cons.data(), sizeof(SketchConstraint) * size_t(cons.size()));
    sk->names = MEM_calloc_arrayN<char>(size_t(names.size()), __func__);
    memcpy(sk->names, names.data(), size_t(names.size()));
  }
  sk->extra_pts_num = int(extra.size());
  if (!extra.is_empty()) {
    sk->extra_pts = MEM_calloc_arrayN<int>(size_t(extra.size()), __func__);
    memcpy(sk->extra_pts, extra.data(), sizeof(int) * size_t(extra.size()));
  }
  return ent_n - kept_ents;
}

static void session_delete(bContext *C, SketchSession *session, Sketch *sk, bool whole_curves = false)
{
  /* A picked constraint, else one under the cursor, before any curve. */
  int cons = (session->sel.is_empty() && session->active_cons >= 0) ? session->active_cons :
                                                                     session->hover_cons;
  if (session->sel.is_empty() && cons >= 0 && cons < sk->constraints_num) {
    const int type = sk->constraints[cons].type;
    session_delete_constraint(sk, cons);
    session_forget_picks(session);
    session_solve(C, session, sk, true);
    if (!session->keep_status) {
      char note[96];
      SNPRINTF(note, "已删除%s约束。Ctrl+Z 撤销", session_cons_name(type));
      session_note(session, note);
    }
    return;
  }
  /* A picked through point or control point comes out of its curve; the curve stays. Their point
   * entities are construction points, which are not targets, so they are read from the picks. */
  {
    Vector<int> targets;
    for (const int ent : session->sel) {
      if (ent >= 0 && ent < sk->entities_num) {
        targets.append_non_duplicates(ent);
      }
    }
    Vector<int> curve_pts;
    for (const int ent : targets) {
      const SketchEntity &e = sk->entities[ent];
      bool fit = false;
      if (e.type == SKETCH_ENT_POINT && session_idx_ok(sk, e.p0) && session_curve_of_point(sk, e.p0, &fit) >= 0) {
        curve_pts.append(e.p0);
      }
    }
    if (!curve_pts.is_empty() && curve_pts.size() == targets.size() && whole_curves) {
      /* The curves of the picked points, whole, with their through points and handles. */
      Vector<int> gone;
      for (const int p : curve_pts) {
        bool fit = false;
        const int curve = session_curve_of_point(sk, p, &fit);
        if (curve >= 0 && !gone.contains(curve)) {
          gone.append(curve);
          session_spline_extras(sk, curve, gone);
        }
      }
      const int n_curves = int(std::count_if(
          gone.begin(), gone.end(), [&](int e) { return sk->entities[e].type == SKETCH_ENT_SPLINE; }));
      session_delete_entities(sk, gone);
      session_patterns_after_delete(sk, session->last_tol * 4.0f);
      session_forget_picks(session);
      session_solve(C, session, sk, true);
      if (!session->keep_status) {
        char note[96];
        SNPRINTF(note, "已删除 %d 条曲线（Shift+Delete 删整条，Delete 只删点）。Ctrl+Z 撤销", n_curves);
        session_note(session, note);
      }
      return;
    }
    if (!curve_pts.is_empty() && curve_pts.size() == targets.size()) {
      /* A point of a curve drawn in a mode takes its images along (33.5). */
      bool paired_few = false;
      const int paired = session_draw_delete_paired(sk, curve_pts, &paired_few);
      if (paired >= 0) {
        session_forget_picks(session);
        session_publish(C, session, sk);
        session_solve(C, session, sk, true);
        if (!session->keep_status) {
          char note[128];
          SNPRINTF(note,
                   paired_few ? "已去掉 %d 个点（连同对应的点）；有的曲线点数已经最少，没有去掉" :
                                "已去掉 %d 个点，对应的点一起去掉，曲线保留",
                   paired);
          session_note(session, note);
        }
        return;
      }
      int done = 0, too_few = 0;
      /* Point indexes move as curves are rebuilt: find each point again by where it is. */
      Vector<float2> where;
      for (const int p : curve_pts) {
        where.append(float2(sk->points[p].co));
      }
      for (const float2 &co : where) {
        const int p = session_nearest_point(sk, co, 1.0e-6f);
        const int r = (p >= 0) ? session_curve_delete_point(sk, p) : -1;
        done += r >= 0;
        too_few += r == -2;
      }
      session_forget_picks(session);
      session_publish(C, session, sk);
      session_solve(C, session, sk, true);
      if (!session->keep_status) {
        char note[128];
        SNPRINTF(note,
                 too_few > 0 ? "已从曲线上去掉 %d 个点；有的曲线点数已经最少，没有去掉" : "已从曲线上去掉 %d 个点，曲线保留",
                 done);
        session_note(session, note);
      }
      return;
    }
  }
  const Vector<int> targets = session_targets(session, sk);
  if (targets.is_empty()) {
    session_note(session, "删除：先选中，或者把光标放到要删的线、圆或点上");
    return;
  }
  session_delete_entities(sk, targets);
  /* Seeds take their copies along; a deleted copy is left out of its pattern. */
  session_patterns_after_delete(sk, session->last_tol * 4.0f);
  session_forget_picks(session);
  session_solve(C, session, sk, true);
  if (!session->keep_status) {
    char note[96];
    SNPRINTF(note, "已删除 %d 个。Ctrl+Z 撤销", int(targets.size()));
    session_note(session, note);
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Move (G)
 * \{ */

/**
 * A point a move does not carry: a reference point, one the user fixed (Shift+F), or one linked to
 * the model. Since #SKETCH_FLAG_EXPLICIT nothing else is fixed.
 */
static bool session_point_held(const SketchPoint &pt)
{
  return (pt.flag & SKETCH_POINT_REF) || (pt.flag & SKETCH_POINT_FIXED) == SKETCH_POINT_FIXED;
}

static bool session_move_begin(SketchSession *session, const Sketch *sk, const float xy[2])
{
  const Vector<int> targets = session_targets(session, sk);
  session->move_pts.clear();
  session->move_orig.clear();
  session->move_rim = -1;
  Vector<int> pts;
  for (const int ent : targets) {
    session_ent_points(sk, sk->entities[ent], pts);
    for (const int p : pts) {
      /* A fixed point stays: the rest of the curve swings about it. */
      if (session_point_held(sk->points[p]) || session->move_pts.contains(p)) {
        continue;
      }
      session->move_pts.append(p);
      session->move_orig.append(float2(sk->points[p].co[0], sk->points[p].co[1]));
    }
  }
  if (session->move_pts.is_empty()) {
    return false;
  }
  copy_v2_v2(session->move_start, xy);
  session->phase = SKETCH_PHASE_MOVE;
  return true;
}

/**
 * How a dragged point weighs in the minimum-change solve: moving it costs 400 times as much as
 * moving any other point, so it stays at the cursor and the rest follow, or it stops as near as
 * the constraints let it.
 */
static constexpr double SESSION_DRAG_WEIGHT = 1.0 / 20.0;

/** Say what holds \a pts when a drag cannot move them: a fix, or the constraints on their curves. */
static void session_note_holders(SketchSession *session, const Sketch *sk, Span<int> pts)
{
  session->drag_blocked = true;
  for (const int p : pts) {
    if (session_idx_ok(sk, p) && (sk->points[p].flag & SKETCH_POINT_PINNED)) {
      session_note(session, "拖不动：这个点固定了（Shift+F 解开）");
      return;
    }
  }
  Vector<int> ents;
  Vector<int> ep;
  for (int i = 0; i < sk->entities_num; i++) {
    session_ent_points(sk, sk->entities[i], ep);
    for (const int p : ep) {
      if (pts.contains(p)) {
        ents.append(i);
        break;
      }
    }
  }
  Vector<int> types;
  char names[160] = "";
  for (int i = 0; i < sk->constraints_num && types.size() < 4; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if ((c.flag & SKETCH_CONS_REFERENCE) || !(ents.contains(c.entity_a) || ents.contains(c.entity_b)) ||
        types.contains(c.type))
    {
      continue;
    }
    types.append(c.type);
    const size_t len = strlen(names);
    BLI_snprintf(names + len, sizeof(names) - len, "%s%s", len > 0 ? "、" : "", session_cons_name(c.type));
  }
  char note[256];
  if (names[0] != '\0') {
    SNPRINTF(note, "拖不动：被%s定住了。删掉其中一个，或 Shift+D 把尺寸改成参考尺寸", names);
  }
  else {
    STRNCPY(note, "拖不动：这里已经完全约束");
  }
  session_note(session, note);
}

/** The note when a move or a rim drag is put down: what held it, when it did not move. */
static void session_moved_note(SketchSession *session)
{
  if (session->drag_blocked) {
    session->keep_status = true;
    return;
  }
  session_note(session, "已移动。Ctrl+Z 撤销");
}

/** A circle dragged by its rim: its radius goes to the cursor, its center is held softly. */
static void session_rim_update(bContext *C, SketchSession *session, Sketch *sk, const float xy[2])
{
  const int circ = session->move_rim;
  if (circ < 0 || circ >= sk->entities_num || sk->entities[circ].type != SKETCH_ENT_ARC ||
      !session_idx_ok(sk, sk->entities[circ].p0))
  {
    return;
  }
  const int center = sk->entities[circ].p0;
  const float was = sk->entities[circ].radius;
  const float want = std::max(len_v2v2(sk->points[center].co, xy), 1.0e-4f);
  sk->entities[circ].radius = want;
  Vector<double> weights(sk->points_num, 1.0);
  weights[center] = SESSION_DRAG_WEIGHT;
  const bool ok = session_solve_held(C, session, sk, weights);
  const float now = sk->entities[circ].radius;
  if (!ok || (std::fabs(now - was) < 1.0e-6f && std::fabs(want - was) > 1.0e-4f)) {
    const Array<int> pts = {center};
    session_note_holders(session, sk, pts);
  }
  BKE_sketch_write_id(static_cast<ID *>(session->ob->data), sk);
}

/**
 * Put the moved points at their start plus the cursor offset and let the rest follow. When they
 * cannot all get there, they pull toward it as soft targets and stop as near as they can.
 */
static void session_move_update(bContext *C, SketchSession *session, Sketch *sk, const float xy[2])
{
  session->drag_blocked = false;
  if (session->move_rim >= 0) {
    session_rim_update(C, session, sk, xy);
    return;
  }
  const float dx = xy[0] - session->move_start[0];
  const float dy = xy[1] - session->move_start[1];
  Vector<float2> frame;
  for (const int p : session->move_pts) {
    frame.append(session_idx_ok(sk, p) ? float2(sk->points[p].co) : float2(0.0f));
  }
  Vector<int> flags;
  for (const int i : session->move_pts.index_range()) {
    const int p = session->move_pts[i];
    if (!session_idx_ok(sk, p)) {
      flags.append(0);
      continue;
    }
    flags.append(sk->points[p].flag);
    sk->points[p].co[0] = session->move_orig[i].x + dx;
    sk->points[p].co[1] = session->move_orig[i].y + dy;
    sk->points[p].flag |= SKETCH_POINT_FIXED;
  }
  const bool held = session_solve_held(C, session, sk);
  for (const int i : session->move_pts.index_range()) {
    const int p = session->move_pts[i];
    if (session_idx_ok(sk, p)) {
      sk->points[p].flag = flags[i];
    }
  }
  if (!held) {
    /* Out of reach as a whole (a fixed end, a length): the moved points are soft targets at the
     * offset, so what can follow does and the curve ends as near as the constraints let it. */
    Vector<double> weights(sk->points_num, 1.0);
    for (const int i : session->move_pts.index_range()) {
      const int p = session->move_pts[i];
      if (session_idx_ok(sk, p)) {
        sk->points[p].co[0] = session->move_orig[i].x + dx;
        sk->points[p].co[1] = session->move_orig[i].y + dy;
        weights[p] = SESSION_DRAG_WEIGHT;
      }
    }
    bool ok = session_solve_held(C, session, sk, weights);
    float moved = 0.0f;
    for (const int i : session->move_pts.index_range()) {
      const int p = session->move_pts[i];
      if (session_idx_ok(sk, p)) {
        moved = std::max(moved, len_v2v2(sk->points[p].co, frame[i]));
      }
    }
    if (!ok || moved < 1.0e-6f) {
      session_note_holders(session, sk, session->move_pts);
    }
  }
  BKE_sketch_write_id(static_cast<ID *>(session->ob->data), sk);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Typed sizes while drawing
 *
 * While a line, circle, arc or rectangle is open, typed numbers size the rubber band: the
 * cursor only gives the direction. Tab goes to the next field, a click or Enter places it.
 * \{ */

static int session_live_field_count(const SketchSession *session)
{
  if (session->phase == SKETCH_PHASE_GUIDE) {
    return 1;
  }
  if ((session_is_rect3(session) || session_is_rect_center3(session) ||
       (session->tool == SKETCH_TOOL_SLOT && !session_is_slot_arc(session))) &&
      session->phase == 2)
  {
    /* The height of a three-point rectangle, the radius of a slot. */
    return 1;
  }
  if ((session_is_arc_ser(session) || session_is_circle_radius(session)) && session->phase == 2) {
    return 1;
  }
  if (session_is_slot_arc(session) && session->phase == 3) {
    return 1;
  }
  if (session->phase != 1) {
    return 0;
  }
  if (session_is_ellipse_corner(session)) {
    return 2;
  }
  if (ELEM(session->tool, SKETCH_TOOL_LINE, SKETCH_TOOL_RECT, SKETCH_TOOL_SLOT)) {
    return 2;
  }
  if (session->tool == SKETCH_TOOL_CIRCLE && session->shape == SKETCH_SHAPE_3POINT) {
    return 0;
  }
  if (session_is_arc_ser(session) || session_is_circle_radius(session)) {
    return 0;
  }
  if (ELEM(session->tool, SKETCH_TOOL_CIRCLE, SKETCH_TOOL_ARC)) {
    return 1;
  }
  return 0;
}

/** The first side of a three-point rectangle takes a length and an angle, as a line does. */
static bool session_live_like_line(const SketchSession *session)
{
  return session->tool == SKETCH_TOOL_LINE ||
         ((session_is_rect3(session) || session_is_rect_center3(session) ||
           session_is_parallelogram(session) || session->tool == SKETCH_TOOL_SLOT) &&
          session->phase == 1);
}

static bool session_live_typed(const SketchSession *session)
{
  return session->live_fields > 0 && hasNumInput(&session->num);
}

/** Line: length and angle. Rectangle: width and height. Circle and arc: radius. */
static void session_live_values(SketchSession *session, float r_val[2], bool r_typed[2])
{
  r_val[0] = r_val[1] = 0.0f;
  r_typed[0] = r_typed[1] = false;
  if (!session_live_typed(session)) {
    return;
  }
  float vec[3] = {0.0f, 0.0f, 0.0f};
  applyNumInput(&session->num, vec);
  for (int i = 0; i < 2 && i <= session->num.idx_max; i++) {
    r_typed[i] = hasNumInputIndex(&session->num, i);
    r_val[i] = vec[i];
  }
}

static void session_live_sync(SketchSession *session)
{
  const int want = session_live_field_count(session);
  if (want == session->live_fields) {
    return;
  }
  session->live_fields = want;
  session_num_reset(session);
  if (want == 2) {
    session->num.idx_max = 1;
    /* A line angle may be negative; a rectangle side may not. */
    session->num.val_flag[1] = session_live_like_line(session) ? 0 : (NUM_NO_NEGATIVE | NUM_NO_ZERO);
  }
  else if (want == 1 && session->phase == SKETCH_PHASE_GUIDE) {
    /* The typed number is an angle, which may be negative. */
    session->num.val_flag[0] = 0;
  }
}

/** Keep only the guides that go through the anchor: a typed length stays on them. */
static void session_live_keep_guides(SketchSession *session, bool keep)
{
  SketchGuide kept[2];
  int kept_num = 0;
  for (int i = 0; keep && i < session->snap_guide_num; i++) {
    const SketchGuide &g = session->snap_guides[i];
    if (ELEM(g.kind, SKETCH_GUIDE_H, SKETCH_GUIDE_V, SKETCH_GUIDE_PARALLEL, SKETCH_GUIDE_PERP)) {
      kept[kept_num++] = g;
    }
  }
  session_snap_clear(session);
  if (kept_num > 0) {
    session->snap_kind = SKETCH_SNAP_GUIDE;
    session->snap_guide_num = kept_num;
    for (int i = 0; i < kept_num; i++) {
      session->snap_guides[i] = kept[i];
    }
  }
}

/** Replace the snapped cursor \a xy by the typed sizes, measured from the anchor. */
static void session_live_apply(SketchSession *session, const Sketch *sk, float xy[2])
{
  copy_v2_v2(session->cursor_xy, xy);
  if (session->phase == SKETCH_PHASE_GUIDE && session_live_typed(session)) {
    float val[2];
    bool typed[2];
    session_live_values(session, val, typed);
    if (typed[0]) {
      const float ang = DEG2RADF(val[0]);
      const float reach = std::max(
          std::hypot(xy[0] - session->guide_o[0], xy[1] - session->guide_o[1]), 1.0f);
      xy[0] = session->guide_o[0] + std::cos(ang) * reach;
      xy[1] = session->guide_o[1] + std::sin(ang) * reach;
      session_snap_clear(session);
    }
    return;
  }
  if (!session_live_typed(session) || !session_idx_ok(sk, session->anchor)) {
    return;
  }
  float val[2];
  bool typed[2];
  session_live_values(session, val, typed);
  if (!typed[0] && !typed[1]) {
    return;
  }
  const float *a = sk->points[session->anchor].co;
  const float d[2] = {xy[0] - a[0], xy[1] - a[1]};
  const float len = std::hypot(d[0], d[1]);
  float dir[2] = {1.0f, 0.0f};
  if (len > 1.0e-8f) {
    dir[0] = d[0] / len;
    dir[1] = d[1] / len;
  }
  if (session_live_like_line(session)) {
    if (typed[1]) {
      const float ang = DEG2RADF(val[1]);
      dir[0] = std::cos(ang);
      dir[1] = std::sin(ang);
    }
    const float l = typed[0] ? val[0] : len;
    const float mode_scale = (session->tool == SKETCH_TOOL_SLOT &&
                              session->shape == SKETCH_SHAPE_SLOT_CENTERED) ||
                                     session_is_rect_center3(session) ?
                                 0.5f :
                                 1.0f;
    xy[0] = a[0] + dir[0] * l * mode_scale;
    xy[1] = a[1] + dir[1] * l * mode_scale;
    /* A typed angle replaces the horizontal or parallel guide; a typed length keeps it. */
    session_live_keep_guides(session, !typed[1]);
  }
  else if (session_is_rect_center3(session)) {
    /* The typed height is the full side length. The cursor is a corner, half of that from the
     * side midpoint. */
    if (typed[0] && session_idx_ok(sk, session->second)) {
      const float *m = sk->points[session->second].co;
      float u[2] = {m[0] - a[0], m[1] - a[1]};
      if (normalize_v2(u) > 1.0e-8f) {
        const float n[2] = {-u[1], u[0]};
        const float side = ((xy[0] - a[0]) * n[0] + (xy[1] - a[1]) * n[1]) < 0.0f ? -1.0f : 1.0f;
        xy[0] = m[0] + n[0] * val[0] * 0.5f * side;
        xy[1] = m[1] + n[1] * val[0] * 0.5f * side;
      }
    }
    session_snap_clear(session);
  }
  else if (session_is_rect3(session) || session->tool == SKETCH_TOOL_SLOT) {
    if (session_is_slot_arc(session) && session->phase == 3 &&
        session_idx_ok(sk, session->ellipse_arc_ent))
    {
      const SketchEntity &path = sk->entities[session->ellipse_arc_ent];
      const float *center = sk->points[path.p0].co;
      const float d[2] = {xy[0] - center[0], xy[1] - center[1]};
      const float len = std::hypot(d[0], d[1]);
      if (len > 1.0e-8f) {
        const float radius = path.radius + (len >= path.radius ? val[0] : -val[0]);
        xy[0] = center[0] + d[0] * radius / len;
        xy[1] = center[1] + d[1] * radius / len;
      }
      session_snap_clear(session);
      return;
    }
    /* Height across the first side or the slot axis, on the side of the cursor. */
    if (typed[0] && session_idx_ok(sk, session->second)) {
      const float *b = sk->points[session->second].co;
      float u[2] = {b[0] - a[0], b[1] - a[1]};
      if (normalize_v2(u) > 1.0e-8f) {
        const float n[2] = {-u[1], u[0]};
        const float side = ((xy[0] - b[0]) * n[0] + (xy[1] - b[1]) * n[1]) < 0.0f ? -1.0f : 1.0f;
        xy[0] = b[0] + n[0] * val[0] * side;
        xy[1] = b[1] + n[1] * val[0] * side;
      }
    }
    session_snap_clear(session);
  }
  else if (session->tool == SKETCH_TOOL_RECT || session_is_ellipse_corner(session)) {
    /* From the center the typed sizes are the whole width and height. A corner ellipse uses the
     * same: the typed numbers are the box, not the semi-axes. */
    const float k = (session->tool == SKETCH_TOOL_RECT &&
                     session->shape == SKETCH_SHAPE_CENTER_OR_2POINT) ?
                        0.5f :
                        1.0f;
    const float w = typed[0] ? val[0] * k : std::fabs(d[0]);
    const float h = typed[1] ? val[1] * k : std::fabs(d[1]);
    xy[0] = a[0] + (d[0] < 0.0f ? -w : w);
    xy[1] = a[1] + (d[1] < 0.0f ? -h : h);
    session_snap_clear(session);
  }
  else if (typed[0]) {
    xy[0] = a[0] + dir[0] * val[0];
    xy[1] = a[1] + dir[1] * val[0];
    session_snap_clear(session);
  }
}

/** A typed line angle becomes an angle constraint from the sketch X axis. */
static void session_live_constrain_line(SketchSession *session, Sketch *sk, int line)
{
  float val[2];
  bool typed[2];
  session_live_values(session, val, typed);
  if (session_live_like_line(session) && typed[1] && line >= 0 && line < sk->entities_num) {
    char name[32];
    SNPRINTF(name, "angle%d", line);
    session_add_constraint(sk, SKETCH_CONS_ANGLE, line, -1, 0, 0, DEG2RADF(val[1]), name);
  }
}

static void session_live_next_field(SketchSession *session)
{
  NumInput &n = session->num;
  n.idx = short((n.idx + 1) % (n.idx_max + 1));
  /* Show what was typed in that field, or start it empty. */
  if (hasNumInputIndex(&n, n.idx)) {
    SNPRINTF(n.str, "%g", double(n.val[n.idx]));
  }
  else {
    n.str[0] = '\0';
  }
  n.str_cur = int(strlen(n.str));
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Events
 * \{ */

/** The event is over the sketch's own view, not a header, toolbar, sidebar or another area. */
static bool session_event_in_view(bContext *C, const SketchSession *session, const wmEvent *event)
{
  wmWindow *win = CTX_wm_window(C);
  if (win == nullptr || session->area == nullptr || session->region == nullptr) {
    return false;
  }
  bScreen *screen = WM_window_get_active_screen(win);
  ScrArea *area = BKE_screen_find_area_xy(screen, SPACE_TYPE_ANY, event->xy);
  if (area != session->area) {
    return false;
  }
  return ED_area_find_region_xy_visual(area, RGN_TYPE_ANY, event->xy) == session->region;
}

/** The navigation gizmo in the corner of the view is under the cursor. */
static bool session_navigate_gizmo_hot(const SketchSession *session)
{
  wmGizmoMap *gzmap = session->region->runtime->gizmo_map;
  const wmGizmo *gz = (gzmap != nullptr) ? WM_gizmomap_get_highlight(gzmap) : nullptr;
  return gz != nullptr && gz->parent_gzgroup != nullptr && gz->parent_gzgroup->type != nullptr &&
         STREQ(gz->parent_gzgroup->type->idname, "VIEW3D_GGT_navigate");
}

/**
 * A command is waiting for a typed number, so a number-pad digit belongs to it.
 * Idle sketching still gives the pad to the view (7 top, 1 front, 3 right, 0 camera).
 */
static bool session_numpad_types_number(const SketchSession *session)
{
  if (session->live_fields > 0 || session->weight_edit >= 0 || session->edit_cons >= 0 ||
      session->pattern_angle_edit || session->coord_input || session->helix_edit != 0 ||
      session->array_edit != 0 || session->draw_count_armed || session->active_cons >= 0)
  {
    return true;
  }
  if (ELEM(session->phase, SKETCH_PHASE_PLANE, SKETCH_PHASE_OFFSET, SKETCH_PHASE_XFORM)) {
    return true;
  }
  /* Just made an array or a deform: the next number replaces its count or its value. */
  if (session->pattern_cmd != 0 && session->pattern_cmd != SKETCH_KM_MIRROR &&
      session->pattern_after != nullptr)
  {
    return true;
  }
  if (session->deform_cmd != 0 && session->deform_after != nullptr && session->deform_before != nullptr) {
    return true;
  }
  /* Sides, turns, rho, radius, chamfer and offset distance, before the first digit. */
  return ELEM(session->tool,
              SKETCH_TOOL_POLYGON,
              SKETCH_TOOL_SPIRAL,
              SKETCH_TOOL_CONIC,
              SKETCH_TOOL_FILLET,
              SKETCH_TOOL_CHAMFER,
              SKETCH_TOOL_OFFSET,
              SKETCH_TOOL_TCIRCLE);
}

/** Keys the view and the window keep while sketching: navigation, toolbar and sidebar toggles,
 * search, save. Number keys only while nothing is being typed. */
static bool session_event_passes(const SketchSession *session, const wmEvent *event)
{
  if (ELEM(event->type,
           MIDDLEMOUSE,
           MOUSEPAN,
           MOUSEROTATE,
           MOUSEZOOM,
           MOUSESMARTZOOM,
           WHEELUPMOUSE,
           WHEELDOWNMOUSE,
           WHEELINMOUSE,
           WHEELOUTMOUSE,
           NDOF_MOTION) ||
      ISNDOF_BUTTON(event->type))
  {
    return true;
  }
  if (event->type == LEFTMOUSE && (event->modifier & KM_ALT) && (U.flag & USER_TWOBUTTONMOUSE)) {
    return true;
  }
  if (event->type == LEFTMOUSE && event->val == KM_PRESS && session_navigate_gizmo_hot(session)) {
    return true;
  }
  if (session->expression_mode) {
    return false;
  }
  const bool plain = (event->modifier & (KM_CTRL | KM_ALT | KM_OSKEY)) == 0;
  if (ELEM(event->type, EVT_HOMEKEY, EVT_ACCENTGRAVEKEY) && !hasNumInput(&session->num) &&
      session->edit_cons < 0)
  {
    return true;
  }
  if (ELEM(event->type, EVT_TKEY, EVT_NKEY) && plain && (event->modifier & KM_SHIFT) == 0 &&
      session->edit_cons < 0)
  {
    return true;
  }
  if (event->type >= EVT_F1KEY && event->type <= EVT_F12KEY) {
    return true;
  }
  if (event->type == EVT_SKEY && (event->modifier & KM_CTRL)) {
    return true;
  }
  if (event->type == EVT_SPACEKEY && (event->modifier & KM_CTRL)) {
    return true;
  }
  /* Number-pad views, unless a command is waiting for a digit. The first key of an empty
   * field must stay in the field: a dimension chip, a plane distance or angle, an offset,
   * a fillet radius, a side count. Once any digit is in, #hasNumInput keeps the rest. */
  const bool numpad = (event->type >= EVT_PAD0 && event->type <= EVT_PAD9) ||
                      ELEM(event->type, EVT_PADPERIOD, EVT_PADMINUS, EVT_PADPLUSKEY, EVT_PADSLASHKEY);
  if (numpad && !hasNumInput(&session->num) && !session_numpad_types_number(session)) {
    return true;
  }
  return false;
}

/** Follow the toolbar: picking one of the sketch tools there switches the session's tool. */
static int session_tool_from_toolbar(bContext *C, SketchSession *session)
{
  const bToolRef *tref = WM_toolsystem_ref_from_context(C);
  if (tref == nullptr || STREQ(tref->idname, session->tool_idname)) {
    return -1;
  }
  STRNCPY(session->tool_idname, tref->idname);
  static const struct {
    const char *idname;
    int tool;
  } map[] = {
      {"builtin.sketch_line", SKETCH_TOOL_LINE},
      {"builtin.sketch_circle", SKETCH_TOOL_CIRCLE},
      {"builtin.sketch_circle_2point", SKETCH_TOOL_CIRCLE_2POINT},
      {"builtin.sketch_circle_3point", SKETCH_TOOL_CIRCLE_3POINT},
      {"builtin.sketch_arc", SKETCH_TOOL_ARC},
      {"builtin.sketch_rectangle", SKETCH_TOOL_RECT},
      {"builtin.sketch_rectangle_center", SKETCH_TOOL_RECT_CENTER},
      {"builtin.sketch_rectangle_3point", SKETCH_TOOL_RECT_3POINT},
      {"builtin.sketch_spline", SKETCH_TOOL_SPLINE},
      {"builtin.sketch_spline_cv", SKETCH_TOOL_SPLINE_CV},
      {"builtin.sketch_freehand", SKETCH_TOOL_FREEHAND},
  };
  for (const auto &item : map) {
    if (STREQ(tref->idname, item.idname)) {
      return item.tool;
    }
  }
  return -1;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Modal keymap
 * \{ */

wmKeyMap *sketch_edit_modal_keymap(wmKeyConfig *keyconf)
{
  static const EnumPropertyItem modal_items[] = {
      {SKETCH_KM_CANCEL, "CANCEL", 0, "Cancel", "Drop the open stroke, or leave the sketch"},
      {SKETCH_KM_CONFIRM, "CONFIRM", 0, "Confirm", "Place the typed size, end a line chain, or finish"},
      {SKETCH_KM_CONTEXT, "CONTEXT", 0, "Cancel Stroke or Menu", "Drop the open stroke, or open the sketch menu"},
      {SKETCH_KM_TAB, "NEXT_FIELD", 0, "Next Field or Finish", "Next typed size, or leave the sketch"},
      {SKETCH_KM_UNDO, "UNDO", 0, "Undo", ""},
      {SKETCH_KM_REDO, "REDO", 0, "Redo", ""},
      {SKETCH_KM_DELETE, "DELETE", 0, "Delete", "Delete the selection, or what is under the cursor"},
      {SKETCH_KM_SELECT_ALL, "SELECT_ALL", 0, "Select All", ""},
      {SKETCH_KM_DESELECT_ALL, "DESELECT_ALL", 0, "Deselect All", ""},
      {SKETCH_KM_MOVE, "MOVE", 0, "Move", "Move the selection, or what is under the cursor"},
      {SKETCH_KM_EXTRUDE, "EXTRUDE", 0, "Extrude", "Extrude the picked regions"},
      {SKETCH_KM_SNAP_TOGGLE, "SNAP_TOGGLE", 0, "Toggle Snapping", ""},
      {SKETCH_KM_GRID_TOGGLE, "GRID_TOGGLE", 0, "Toggle Grid Snapping", ""},
      {SKETCH_KM_SNAP_PANEL, "SNAP_PANEL", 0, "Snap Settings", "Every snap category, the angle step and the grid in one menu"},
      {SKETCH_KM_3D_TOGGLE, "3D_TOGGLE", 0, "Toggle 3D Points", ""},
      {SKETCH_KM_DIMENSION, "DIMENSION", 0, "Dimension", "Choose what a typed number sets"},
      {SKETCH_KM_HORIZONTAL, "HORIZONTAL", 0, "Horizontal", ""},
      {SKETCH_KM_VERTICAL, "VERTICAL", 0, "Vertical", ""},
      {SKETCH_KM_PARALLEL, "PARALLEL", 0, "Parallel", ""},
      {SKETCH_KM_PERPENDICULAR, "PERPENDICULAR", 0, "Perpendicular", ""},
      {SKETCH_KM_EQUAL, "EQUAL", 0, "Equal", ""},
      {SKETCH_KM_TANGENT, "TANGENT", 0, "Tangent", ""},
      {SKETCH_KM_COINCIDENT, "COINCIDENT", 0, "Coincident", ""},
      {SKETCH_KM_MIDPOINT, "MIDPOINT", 0, "Midpoint", ""},
      {SKETCH_KM_RATIO, "RATIO", 0, "Length Ratio", ""},
      {SKETCH_KM_COLLINEAR, "COLLINEAR", 0, "Collinear", ""},
      {SKETCH_KM_CONCENTRIC, "CONCENTRIC", 0, "Concentric", ""},
      {SKETCH_KM_SYMMETRIC, "SYMMETRIC", 0, "Symmetric", "Two picks, then the line of symmetry"},
      {SKETCH_KM_FIX, "FIX", 0, "Fix / Unfix", ""},
      {SKETCH_KM_REFERENCE, "REFERENCE", 0, "Reference Dimension", "Toggle driving and reference on the picked dimension"},
      {SKETCH_KM_MIRROR, "MIRROR", 0, "Mirror", "The picks about the last picked line"},
      {SKETCH_KM_ARRAY_LINEAR, "ARRAY_LINEAR", 0, "Linear Pattern", ""},
      {SKETCH_KM_ARRAY_POLAR, "ARRAY_POLAR", 0, "Circular Pattern", ""},
      {SKETCH_KM_ARRAY_RECT, "ARRAY_RECT", 0, "Rectangular Pattern", ""},
      {SKETCH_KM_SMOOTH, "SMOOTH", 0, "Smooth (G2)", ""},
      {SKETCH_KM_CONSTRUCTION, "CONSTRUCTION", 0, "Toggle Construction", ""},
      {SKETCH_KM_PROJECT_EDGE, "PROJECT_EDGE", 0, "Project Mesh Edge", ""},
      {SKETCH_KM_FACE_EDGES, "FACE_EDGES", 0, "Use Face Edges", ""},
      {SKETCH_KM_PLANE_FACE, "PLANE_FACE", 0, "Plane from Face", "Sketch on the face under the cursor and look at it"},
      {SKETCH_KM_PLANE_FACE_KEEP_VIEW, "PLANE_FACE_KEEP_VIEW", 0, "Plane from Face, Keep View", "Sketch on the face under the cursor"},
      {SKETCH_KM_PLANE_CYCLE, "PLANE_CYCLE", 0, "Next Plane", "XY, XZ and YZ in turn; what is drawn stays where it is"},
      {SKETCH_KM_ROTATE, "ROTATE", 0, "Rotate", "Turn the selection; with nothing picked, the rectangle tool"},
      {SKETCH_KM_SCALE, "SCALE", 0, "Scale", "Scale the selection; with nothing picked, the select tool"},
      {SKETCH_KM_SELECT_POINT, "SELECT_POINT", 0, "Select Points", "Pick only points; with Shift add or remove them"},
      {SKETCH_KM_SELECT_CURVE, "SELECT_CURVE", 0, "Select Curves", "Pick only curves; with Shift add or remove them"},
      {SKETCH_KM_SELECT_REGION, "SELECT_REGION", 0, "Select Regions", "Pick only closed regions; with Shift add or remove them"},
      {SKETCH_KM_SELECT_LINKED, "SELECT_LINKED", 0, "Select Linked", "Every curve joined end to end with the picked ones"},
      {SKETCH_KM_CURVE_INSERT, "CURVE_INSERT_POINT", 0, "Insert Curve Point", ""},
      {SKETCH_KM_CURVE_CONVERT, "CURVE_CONVERT", 0, "Convert Curve", ""},
      {SKETCH_KM_CURVE_DEGREE, "CURVE_DEGREE", 0, "Curve Degree", ""},
      {SKETCH_KM_CURVE_HANDLE, "CURVE_HANDLE", 0, "Show Handle", ""},
      {SKETCH_KM_CURVE_COMB, "CURVE_COMB", 0, "Curvature Comb", ""},
      {SKETCH_KM_BRIDGE_CURVE, "BRIDGE_CURVE", 0, "Blend Curve", ""},
      {SKETCH_KM_SHEET_REFS, "SHEET_REFS", 0, "Reference Selected Sheet Elements", ""},
      {SKETCH_KM_SHEET_SECTION, "SHEET_SECTION", 0, "Intersect Models", ""},
      {SKETCH_KM_PATTERN_ADD, "PATTERN_ADD", 0, "Add to Pattern", ""},
      {SKETCH_KM_PATTERN_DISSOLVE, "PATTERN_DISSOLVE", 0, "Dissolve Pattern", ""},
      {SKETCH_KM_PATTERN_ANGLE, "PATTERN_ANGLE", 0, "Circular Pattern Angle", "Type the total sweep angle of the picked circular pattern"},
      {SKETCH_KM_PATTERN_ROWS, "PATTERN_ROWS", 0, "Pattern Rows", "Type the second count of the picked rectangular pattern"},
      {SKETCH_KM_ANGLE_STEP_45, "ANGLE_STEP_45", 0, "45 Degree Angle Step", ""},
      {SKETCH_KM_ANGLE_STEP_30, "ANGLE_STEP_30", 0, "30 Degree Angle Step", ""},
      {SKETCH_KM_ANGLE_STEP_15, "ANGLE_STEP_15", 0, "15 Degree Angle Step", ""},
      {SKETCH_KM_ANGLE_STEP_10, "ANGLE_STEP_10", 0, "10 Degree Angle Step", ""},
      {SKETCH_KM_ANGLE_STEP_5, "ANGLE_STEP_5", 0, "5 Degree Angle Step", ""},
      {SKETCH_KM_CURVE_JOIN, "CURVE_JOIN", 0, "Join Curves", ""},
      {SKETCH_KM_CURVE_CLOSE, "CURVE_CLOSE", 0, "Close Curve", ""},
      {SKETCH_KM_CURVE_OPEN, "CURVE_OPEN", 0, "Open Curve", ""},
      {SKETCH_KM_CURVE_BREAK, "CURVE_BREAK", 0, "Break Curve", ""},
      {SKETCH_KM_CURVE_EXPLODE, "CURVE_EXPLODE", 0, "Explode Curves", ""},
      {SKETCH_KM_CURVE_REVERSE, "CURVE_REVERSE", 0, "Reverse Curve", ""},
      {SKETCH_KM_CURVE_SEAM, "CURVE_SEAM", 0, "Curve Seam", ""},
      {SKETCH_KM_CURVE_MATCH_DIR, "CURVE_MATCH_DIR", 0, "Match Curve Direction", ""},
      {SKETCH_KM_CURVE_DIRECTION, "CURVE_DIRECTION", 0, "Curve Direction", ""},
      {SKETCH_KM_CURVE_CONNECT, "CURVE_CONNECT", 0, "Connect Curves", ""},
      {SKETCH_KM_CURVE_FILLET_CORNERS, "CURVE_FILLET_CORNERS", 0, "Fillet Corners", ""},
      {SKETCH_KM_CURVE_OUTLINE, "CURVE_OUTLINE", 0, "Region Outline", ""},
      {SKETCH_KM_CURVE_UNION, "CURVE_UNION", 0, "Curve Union", ""},
      {SKETCH_KM_CURVE_INTERSECT, "CURVE_INTERSECT", 0, "Curve Intersection", ""},
      {SKETCH_KM_CURVE_DIFFERENCE, "CURVE_DIFFERENCE", 0, "Curve Difference", ""},
      {SKETCH_KM_DRAW_MODE, "DRAW_MODE", 0, "Next Drawing Mode", "Plain, left-right, up-down, four-way and half-turn drawing in turn"},
      {SKETCH_KM_DRAW_PLAIN, "DRAW_PLAIN", 0, "Plain Drawing", ""},
      {SKETCH_KM_DRAW_MIRROR_X, "DRAW_MIRROR_X", 0, "Draw Left-Right Symmetric", ""},
      {SKETCH_KM_DRAW_MIRROR_Y, "DRAW_MIRROR_Y", 0, "Draw Up-Down Symmetric", ""},
      {SKETCH_KM_DRAW_FOUR, "DRAW_FOUR", 0, "Draw Four-Way Symmetric", ""},
      {SKETCH_KM_DRAW_HALF_TURN, "DRAW_HALF_TURN", 0, "Draw 180 Degree Symmetric", ""},
      {SKETCH_KM_DRAW_REPEAT, "DRAW_REPEAT", 0, "Draw Repeated", ""},
      {SKETCH_KM_DRAW_REVOLVE, "DRAW_REVOLVE", 0, "Draw Revolved", ""},
      {SKETCH_KM_CURVE_KINK, "CURVE_KINK", 0, "Sharp / Smooth Point", ""},
      {SKETCH_KM_CURVE_DEGREE_UP, "CURVE_DEGREE_UP", 0, "Degree Up", ""},
      {SKETCH_KM_CURVE_DEGREE_DOWN, "CURVE_DEGREE_DOWN", 0, "Degree Down", ""},
      {SKETCH_KM_CURVE_TO_SPLINE, "CURVE_TO_SPLINE", 0, "To Control-Point Curve", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_SELECT, "TOOL_SELECT", 0, "Select Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_LINE, "TOOL_LINE", 0, "Line Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_BRIDGE, "TOOL_BRIDGE", 0, "Bridge Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_CIRCLE, "TOOL_CIRCLE", 0, "Circle Tool", "Again in the circle tool: the next way of drawing"},
      {SKETCH_KM_TOOL + SKETCH_TOOL_CIRCLE_2POINT, "TOOL_CIRCLE_2POINT", 0, "2-Point Circle Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_CIRCLE_3POINT, "TOOL_CIRCLE_3POINT", 0, "3-Point Circle Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_CIRCLE_RADIUS, "TOOL_CIRCLE_RADIUS", 0, "2-Point Radius Circle Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_TCIRCLE, "TOOL_TANGENT_CIRCLE", 0, "Tangent Circle Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_ARC, "TOOL_ARC", 0, "Center Arc Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_ARC_SER, "TOOL_ARC_SER", 0, "Start End Radius Arc Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_ARC3, "TOOL_ARC3", 0, "3-Point Arc Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_TARC, "TOOL_TANGENT_ARC", 0, "Tangent Arc Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_RECT, "TOOL_RECT", 0, "Rectangle Tool", "Again in the rectangle tool: the next way of drawing"},
      {SKETCH_KM_TOOL + SKETCH_TOOL_RECT_CENTER, "TOOL_RECT_CENTER", 0, "Center Rectangle Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_RECT_3POINT, "TOOL_RECT_3POINT", 0, "3-Point Rectangle Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_RECT_CENTER_3POINT, "TOOL_RECT_CENTER_3POINT", 0, "3-Point Center Rectangle Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_PARALLELOGRAM, "TOOL_PARALLELOGRAM", 0, "Parallelogram Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_POINT, "TOOL_POINT", 0, "Point Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_ELLIPSE, "TOOL_ELLIPSE", 0, "Ellipse Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_ELLIPSE_CORNER, "TOOL_ELLIPSE_CORNER", 0, "Corner Ellipse Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_ELLIPSE_ARC, "TOOL_ELLIPSE_ARC", 0, "Elliptical Arc Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_POLYGON, "TOOL_POLYGON", 0, "Polygon Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_SPIRAL, "TOOL_SPIRAL", 0, "Spiral Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_SPLINE, "TOOL_SPLINE", 0, "Spline Tool", "Again in the spline tool: through points or control points"},
      {SKETCH_KM_TOOL + SKETCH_TOOL_SPLINE_CV, "TOOL_SPLINE_CV", 0, "Control Point Spline Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_FREEHAND, "TOOL_FREEHAND", 0, "Freehand Curve Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_SLOT, "TOOL_SLOT", 0, "Slot Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_SLOT_OVERALL, "TOOL_SLOT_OVERALL", 0, "Overall-Length Slot Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_SLOT_CENTERED, "TOOL_SLOT_CENTERED", 0, "Centered Slot Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_SLOT_ARC3, "TOOL_SLOT_ARC3", 0, "Three-Point Arc Slot Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_SLOT_CENTER_ARC, "TOOL_SLOT_CENTER_ARC", 0, "Center Arc Slot Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_CIRCLE_TAN3, "TOOL_CIRCLE_TAN3", 0, "3-Tangent Circle Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_POLYGON_OUT, "TOOL_POLYGON_OUT", 0, "Circumscribed Polygon Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_TRIM, "TOOL_TRIM", 0, "Trim Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_SPLIT, "TOOL_SPLIT", 0, "Split Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_EXTEND, "TOOL_EXTEND", 0, "Extend Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_FILLET, "TOOL_FILLET", 0, "Fillet Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_CHAMFER, "TOOL_CHAMFER", 0, "Chamfer Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_OFFSET, "TOOL_OFFSET", 0, "Offset Tool", ""},
      {SKETCH_KM_TOOL + SKETCH_TOOL_FACE, "TOOL_FACE", 0, "Face Plane Tool", ""},
      {0, nullptr, 0, nullptr, nullptr},
  };
  wmKeyMap *keymap = WM_modalkeymap_find(keyconf, "Sketch Edit Modal Map");
  if (keymap && keymap->modal_items) {
    return nullptr;
  }
  keymap = WM_modalkeymap_ensure(keyconf, "Sketch Edit Modal Map", modal_items);
  WM_modalkeymap_assign(keymap, "CURVE_OT_sketch_edit");
  return keymap;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Status bar
 * \{ */

static void session_show_status(bContext *C, SketchSession *session)
{
  /* For tests: the status line as `sketch_status` on the window manager. */
  if (wmWindowManager *wm = CTX_wm_manager(C)) {
    IDProperty *props = wm->id.properties;
    const IDProperty *on = props ? IDP_GetPropertyFromGroup(props, "sketch_marks_report") : nullptr;
    if (on != nullptr && on->type == IDP_INT && IDP_int_get(on) != 0) {
      if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sketch_status")) {
        IDP_FreeFromGroup(props, old);
      }
      IDP_AddToGroup(props, bke::idprop::create("sketch_status", StringRefNull(session->status)).release());
      /* The last solve: converged, largest residual, degrees of freedom, iterations. */
      if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sketch_solve")) {
        IDP_FreeFromGroup(props, old);
      }
      const float solve[4] = {session->info.converged ? 1.0f : 0.0f,
                              float(session->info.max_residual),
                              float(session->info.dof),
                              float(session->info.iterations)};
      IDP_AddToGroup(props, bke::idprop::create("sketch_solve", Span<float>(solve, 4)).release());
    }
  }
  wmOperatorType *ot = WM_operatortype_find("CURVE_OT_sketch_edit", true);
  WorkspaceStatus status(C);
  /* The plane the next stroke is drawn on, first: a plane picked from the menu, Space or Ctrl+P
   * changes it, and the hint that follows is long enough to push it off the bar. */
  if (Sketch *sk = BKE_sketch_read_id(static_cast<ID *>(session->ob->data), nullptr)) {
    char label[96];
    sketch_plane_label(session->ob, sk, label, sizeof(label));
    char plane[128];
    SNPRINTF(plane, "平面 %s", label);
    status.item(plane, ICON_NONE);
    BKE_sketch_free(sk);
    status.separator(2.0f);
  }
  status.item(session->status, ICON_NONE);
  status.separator(2.0f);
  /* The face entry of the plane chip was picked: the next click puts the sketch on that face, and
   * the bar says so until it does. */
  if (session->plane_pick_face) {
    status.item("点一下要贴上去的面", ICON_NONE);
    status.separator(2.0f);
  }
  /* A copy or a seed of a pattern picked: how many and how far apart. */
  char pattern[128];
  session_pattern_status(session, pattern, sizeof(pattern));
  if (pattern[0] != '\0') {
    status.item(pattern, ICON_NONE);
    status.separator(2.0f);
  }
  if (ot == nullptr) {
    return;
  }
  const bool open = session->phase != 0;
  if (session_live_typed(session) || open) {
    status.opmodal("确认", ot, SKETCH_KM_CONFIRM);
  }
  if (session->live_fields == 2) {
    status.opmodal(session_live_like_line(session) ? "长度/角度" : "宽/高", ot, SKETCH_KM_TAB);
  }
  status.opmodal(open ? "取消这一笔" : "菜单", ot, SKETCH_KM_CONTEXT);
  status.opmodal(open ? "取消这一笔" : "退出", ot, SKETCH_KM_CANCEL);
  if (!open) {
    status.opmodal("完成", ot, SKETCH_KM_TAB);
  }
  status.opmodal("撤销", ot, SKETCH_KM_UNDO);
  status.opmodal("删除", ot, SKETCH_KM_DELETE);
  status.opmodal("移动", ot, SKETCH_KM_MOVE);
  status.opmodal("全选", ot, SKETCH_KM_SELECT_ALL);
  status.opmodal("挤出", ot, SKETCH_KM_EXTRUDE);
  status.item_bool("暂停捕捉", session->snap_held_off, ICON_EVENT_CTRL);
  status.opmodal("捕捉", ot, SKETCH_KM_SNAP_TOGGLE, session->snap_off);
  status.opmodal("捕捉设置", ot, SKETCH_KM_SNAP_PANEL);
  status.opmodal("网格", ot, SKETCH_KM_GRID_TOGGLE, session->grid_on);
  status.opmodal("平面", ot, SKETCH_KM_PLANE_CYCLE);
}

/** \} */
