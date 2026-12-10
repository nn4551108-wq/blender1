/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, 42.2 and 42.3: copies along a curve. They are a pattern record of
 * kind #SKETCH_PATTERN_CURVE, so the count is changed, a copy left out and the pattern dissolved
 * as with the other patterns, and the copies are placed again from the path and the seeds after
 * every solve. Each copy is the seed moved from the path frame nearest the seed to the frame of
 * its station: what lies off the path stays off it by as much. Included in
 * editcurve_sketch_round4b.inc.
 */

/* Arc-length utilities are also used by helix, rebuild and curve-offset tools. */
using SessionArcTable = bke::sketch_pattern::PatternArcTable;
static void session_arc_table(const SketchCurve &curve, SessionArcTable &table)
{
  bke::sketch_pattern::pattern_arc_table(curve, table);
}
static double session_arc_param(const SessionArcTable &table, double distance)
{
  return bke::sketch_pattern::pattern_arc_parameter(table, distance);
}
static double session_arc_length_to(const SketchCurve &curve, const SessionArcTable &table, double t)
{
  return bke::sketch_pattern::pattern_arc_length_to(curve, table, t);
}

/**
 * Copies of \a seeds along \a path for #session_build_pattern: every entity made, with the copy
 * it belongs to (negative for construction). \a r_options gets which way a spaced pattern runs.
 * \return How many instances there are with the seeds, 0 when none could be made.
 */
static int session_curve_pattern_build(Sketch *sk,
                                       Span<int> seeds_in,
                                       const int path,
                                       const int count,
                                       const float spacing,
                                       const float margin,
                                       int &r_options,
                                       Vector<int2> &r_made,
                                       int *r_skipped)
{
  Vector<int> seeds;
  for (const int s : seeds_in) {
    if (s != path && s >= 0 && s < sk->entities_num) {
      seeds.append_non_duplicates(s);
    }
  }
  using namespace bke::sketch_pattern;
  const SketchGeomSrc src{sk};
  const std::vector<int> seed_entities(seeds.begin(), seeds.end());
  PatternRecord pattern;
  pattern.type = SKETCH_PATTERN_CURVE;
  pattern.count = count;
  pattern.value = spacing;
  pattern.value_b = margin;
  pattern.options = r_options;
  pattern.axis_uid = session_uid(sk, path);
  std::vector<PatternPlacement> placements;
  if (spacing > 0.0f && !(r_options & SKETCH_PATTERN_CURVE_DIRECTION_FIXED)) {
    PatternRecord reverse = pattern;
    reverse.options |= SKETCH_PATTERN_CURVE_BACKWARD;
    std::vector<PatternPlacement> forward_placements;
    std::vector<PatternPlacement> backward_placements;
    const bool forward_ok = pattern_placements(sk, pattern, src, seed_entities, forward_placements, true);
    const bool backward_ok =
        pattern_placements(sk, reverse, src, seed_entities, backward_placements, true);
    if (backward_ok && (!forward_ok || backward_placements.size() > forward_placements.size())) {
      r_options |= SKETCH_PATTERN_CURVE_BACKWARD;
    }
    r_options |= SKETCH_PATTERN_CURVE_DIRECTION_FIXED;
    pattern.options = r_options;
  }
  if (!pattern_placements(sk, pattern, src, seed_entities, placements, true)) {
    return 0;
  }
  if (!session_pattern_geometry_fits(sk, seeds, int(placements.size()))) {
    return 0;
  }
  int skipped = 0;
  for (int j = 0; j + 1 < int(placements.size()); j++) {
    SessionCopier copier;
    copier.rigid_pattern = true;
    copier.copy_index = j + 1;
    copier.place = session_pattern_identity_place;
    copier.hold = [](int /*p*/, int /*q*/) {};
    const int before = sk->entities_num;
    int skipped_here = 0;
    const Vector<int> out = session_copy_curves(sk, seeds, copier, &skipped_here);
    skipped = std::max(skipped, skipped_here);
    for (int i = before; i < sk->entities_num; i++) {
      r_made.append(int2(i, out.contains(i) ? j + 1 : -(j + 1)));
    }
  }
  if (r_skipped != nullptr) {
    *r_skipped = skipped;
  }
  return int(placements.size());
}

/** The curve pattern one of the picks belongs to, or -1. */
static int session_picked_curve_pattern(const SketchSession *session, const Sketch *sk)
{
  const Vector<SessionPatternRec> recs = session_patterns_get(sk);
  const int index = session_picked_pattern(session, sk, recs);
  return (index >= 0 && recs[index].type == SKETCH_PATTERN_CURVE) ? index : -1;
}

static void session_curve_pattern_note(SketchSession *session, const Sketch *sk, const int index, const char *lead)
{
  const Vector<SessionPatternRec> recs = session_patterns_get(sk);
  char text[160], note[256];
  text[0] = '\0';
  if (index >= 0 && index < recs.size()) {
    session_pattern_text(recs[index], text, sizeof(text));
  }
  SNPRINTF(note, "%s%s", lead, text);
  session_note(session, note);
}

/** The picked seeds, then the path: copies along it. */
static void session_run_curve_array(bContext *C, SketchSession *session, Sketch *sk, Span<int> picks)
{
  if (picks.size() < 2) {
    session_note(session, "沿曲线阵列：先选要复制的，最后选路径曲线（Shift 加选）");
    return;
  }
  const int path = picks.last();
  const Vector<int> seeds(picks.drop_back(1));
  const bool typed = hasNumInput(&session->num) && session->num.val[0] >= 2.0;
  if (typed && (!std::isfinite(session->num.val[0]) ||
                session->num.val[0] > bke::sketch_pattern::pattern_max_instances))
  {
    session_note(session, "沿曲线阵列份数必须在 2 到 100000 之间");
    return;
  }
  const int count = typed ? int(std::lround(session->num.val[0])) :
                    (session->array_spacing > 0.0f) ?
                        bke::sketch_pattern::pattern_max_instances :
                        4;
  session_num_reset(session);
  const int options = session->array_fixed_turn ? SKETCH_PATTERN_CURVE_FIXED_TURN : 0;
  SessionPatternRec rec = session_build_pattern(sk,
                                                SKETCH_PATTERN_CURVE,
                                                seeds,
                                                path,
                                                count,
                                                session->array_spacing,
                                                0,
                                                0.0f,
                                                nullptr,
                                                -1,
                                                0,
                                                session->array_margin,
                                                options);
  const Vector<int> made = session_pattern_copies(sk, rec);
  if (made.is_empty()) {
    session_note(session, "沿曲线阵列没有做成（路径太短、放不下，或选中的不能复制）");
    return;
  }
  Vector<SessionPatternRec> recs = session_patterns_get(sk);
  recs.append(rec);
  session_patterns_set(sk, recs);
  session_forget_picks(session);
  session->sel = made;
  session->active_line = -1;
  session_publish(C, session, sk);
  session_solve(C, session, sk, true);
  if (!session->keep_status) {
    session_curve_pattern_note(
        session, sk, int(recs.size()) - 1, "已沿曲线阵列，路径或种子一变副本跟着走。选中副本打数字改份数：");
  }
}

/** Setting \a cmd of curve pattern \a index set to \a value, and the pattern made again. */
static void session_curve_pattern_set(bContext *C, SketchSession *session, Sketch *sk, const int index, const int cmd, const float value)
{
  Vector<SessionPatternRec> recs = session_patterns_get(sk);
  SessionPatternRec &r = recs[index];
  int count = r.count;
  if (cmd == SKETCH_KM_ARRAY_CURVE_SPACING) {
    r.value = value;
    /* Spaced, as many as fit; spread, the count it had. */
    count = (value > 0.0f) ? bke::sketch_pattern::pattern_max_instances :
                             std::max(r.count, 2);
  }
  else if (cmd == SKETCH_KM_ARRAY_CURVE_MARGIN) {
    r.value_b = value;
  }
  else {
    r.options ^= SKETCH_PATTERN_CURVE_FIXED_TURN;
  }
  session_patterns_set(sk, recs);
  session_pattern_rebuild(sk, index, count, {}, 0.0f, true);
  const Vector<SessionPatternRec> now = session_patterns_get(sk);
  session_forget_picks(session);
  session->sel = (index < now.size()) ? session_pattern_copies(sk, now[index]) : Vector<int>();
  session_publish(C, session, sk);
  session_solve(C, session, sk, true);
  session_curve_pattern_note(session, sk, index, "已改：");
}

/**
 * A number typed after the spacing or the margin was picked from the menu with a curve pattern
 * picked and nothing typed. \return False when neither waits for one.
 */
static bool session_curve_pattern_take_number(bContext *C, SketchSession *session, Sketch *sk, const float value)
{
  if (session->array_edit == 0 || session->phase != 0 || session->tool != SKETCH_TOOL_SELECT) {
    return false;
  }
  const int index = session_picked_curve_pattern(session, sk);
  if (index < 0) {
    session->array_edit = 0;
    return false;
  }
  session_curve_pattern_set(C,
                            session,
                            sk,
                            index,
                            session->array_edit == 1 ? SKETCH_KM_ARRAY_CURVE_SPACING : SKETCH_KM_ARRAY_CURVE_MARGIN,
                            std::max(value, 0.0f));
  session->keep_status = true;
  return true;
}

/** A setting of the array along a curve: for the next one, or for the picked one. */
static void session_run_curve_array_setting(bContext *C, SketchSession *session, Sketch *sk, const int cmd)
{
  const bool typed = hasNumInput(&session->num);
  const float value = typed ? std::max(float(session->num.val[0]), 0.0f) : 0.0f;
  session_num_reset(session);
  session->array_edit = 0;
  const int index = session_picked_curve_pattern(session, sk);
  if (index >= 0) {
    if (!typed && cmd != SKETCH_KM_ARRAY_CURVE_TURN) {
      /* The number comes next: typed now it would be the count. */
      session->array_edit = (cmd == SKETCH_KM_ARRAY_CURVE_SPACING) ? 1 : 2;
      session_note(session, cmd == SKETCH_KM_ARRAY_CURVE_SPACING ? "打数字改这个阵列的间距（0 是铺满）" :
                                                                   "打数字改这个阵列两端的留白");
      return;
    }
    session_curve_pattern_set(C, session, sk, index, cmd, value);
    return;
  }
  if (cmd == SKETCH_KM_ARRAY_CURVE_SPACING) {
    session->array_spacing = value;
  }
  else if (cmd == SKETCH_KM_ARRAY_CURVE_MARGIN) {
    session->array_margin = value;
  }
  else {
    session->array_fixed_turn = !session->array_fixed_turn;
  }
  char note[160];
  if (cmd == SKETCH_KM_ARRAY_CURVE_SPACING) {
    if (value > 0.0f) {
      SNPRINTF(note, "下一次沿曲线阵列：从种子起每隔 %.4g 放一个，放到路径头为止（打数字限份数）", value);
    }
    else {
      STRNCPY(note, "下一次沿曲线阵列：份数铺满整条路径");
    }
  }
  else if (cmd == SKETCH_KM_ARRAY_CURVE_MARGIN) {
    SNPRINTF(note, "下一次沿曲线阵列：两端各留 %.4g", value);
  }
  else {
    STRNCPY(note, session->array_fixed_turn ? "沿曲线阵列的副本不转，保持种子的朝向" :
                                              "沿曲线阵列的副本跟着路径切线转");
  }
  session_note(session, note);
}

static bool session_run_b_array(bContext *C, SketchSession *session, Sketch *sk, const int cmd)
{
  switch (cmd) {
    case SKETCH_KM_ARRAY_CURVE:
      session_run_curve_array(C, session, sk, session_picks(session, sk));
      return true;
    case SKETCH_KM_ARRAY_CURVE_SPACING:
    case SKETCH_KM_ARRAY_CURVE_MARGIN:
    case SKETCH_KM_ARRAY_CURVE_TURN:
      session_run_curve_array_setting(C, session, sk, cmd);
      return true;
    default:
      return false;
  }
}
