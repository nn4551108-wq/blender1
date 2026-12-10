/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, C8: copy, cut and paste with a base point, and hiding: the picked curves, all shown again, hidden and shown swapped
 *, and the control points of control-point curves (PointsOff).
 *
 * The clipboard is the process's, so a copy from one sketch pastes into another, at the same
 * place in its own plane. Constraints are not copied; a curve through points is pasted as the
 * control-point curve it is. Hidden curves are solved, but not drawn, picked, snapped to, written
 * to the curve or part of a region (see #SKETCH_ENT_HIDDEN). Included in
 * editcurve_sketch_round4b.inc.
 */

/** Curves in sketch coordinates, by index into its own arrays. */
struct SessionClipboard {
  Vector<SketchPoint> points;
  /** Point indexes into #points; a spline's #SketchEntity.p0 into #ctrl, its p2 into #knots. */
  Vector<SketchEntity> ents;
  Vector<int> ctrl;
  Vector<float> knots;
  float2 base = float2(0.0f);
};

static SessionClipboard &session_clipboard()
{
  static SessionClipboard clip;
  return clip;
}

/** How many knots spline \a e keeps in #Sketch.knots: one period of a closed one. */
static int session_c_knots_num(const SketchEntity &e)
{
  return (e.flag & SKETCH_ENT_CYCLIC) ? e.p1 + 1 : e.p1 + std::max(e._pad, 2);
}

/**
 * The pieces only curve \a ent has: the handle lines and the through points of a curve through
 * points. Hidden and copied with it.
 */
static void session_c_curve_parts(const Sketch *sk, const int ent, Vector<int> &r_parts)
{
  session_spline_extras(sk, ent, r_parts);
  if (!(sk->entities[ent].flag & SKETCH_ENT_FIT)) {
    return;
  }
  for (int c = 0; c < sk->constraints_num; c++) {
    const SketchConstraint &con = sk->constraints[c];
    if (con.type == SKETCH_CONS_SPLINE_POINT && con.entity_a == ent && con.entity_b >= 0 &&
        con.entity_b < sk->entities_num && sk->entities[con.entity_b].type == SKETCH_ENT_POINT)
    {
      r_parts.append_non_duplicates(con.entity_b);
    }
  }
}

/** The picked curves, else the one under the cursor; with what only they have when \a parts. */
static Vector<int> session_c_clip_targets(const SketchSession *session, const Sketch *sk, const float xy[2], const float tol, const bool parts)
{
  Vector<int> out;
  for (const int e : session->sel) {
    if (e >= 0 && e < sk->entities_num && !(sk->entities[e].flag & (SKETCH_ENT_REFERENCE | SKETCH_ENT_DERIVED))) {
      out.append_non_duplicates(e);
    }
  }
  if (out.is_empty()) {
    const int near = session_nearest_curve(sk, xy, tol);
    if (near >= 0) {
      out.append(near);
    }
  }
  if (parts) {
    const int n = int(out.size());
    for (int i = 0; i < n; i++) {
      Vector<int> more;
      session_c_curve_parts(sk, out[i], more);
      for (const int m : more) {
        out.append_non_duplicates(m);
      }
    }
  }
  return out;
}

/**
 * Copy \a ents to the clipboard, \a base where it is held from. The handle lines and through
 * points of a curve through points are left out: it goes as a control-point curve.
 * \return The number of entities copied.
 */
static int session_clip_copy(const Sketch *sk, Span<int> ents, const float2 base)
{
  Set<int> parts;
  for (const int e : ents) {
    Vector<int> more;
    session_c_curve_parts(sk, e, more);
    for (const int m : more) {
      parts.add(m);
    }
  }
  SessionClipboard clip;
  clip.base = base;
  Map<int, int> mapped;
  auto map_pt = [&](const int p) -> int {
    if (p < 0 || p >= sk->points_num) {
      return -1;
    }
    if (const int *q = mapped.lookup_ptr(p)) {
      return *q;
    }
    SketchPoint sp = sk->points[p];
    /* A copy is free: no locks, pins or reference marks. */
    sp.flag &= SKETCH_POINT_3D;
    sp.pattern_source = 0;
    sp.pattern_copy = 0;
    const int q = int(clip.points.append_and_get_index(sp));
    mapped.add(p, q);
    return q;
  };
  for (const int i : ents) {
    if (i < 0 || i >= sk->entities_num || parts.contains(i)) {
      continue;
    }
    SketchEntity e = sk->entities[i];
    if (e.flag & SKETCH_ENT_REFERENCE) {
      continue;
    }
    e.flag &= ~(SKETCH_ENT_DERIVED | SKETCH_ENT_HIDDEN | SKETCH_ENT_FIT | SKETCH_ENT_CHORD);
    e.uid = 0;
    e.pattern_source_uid = 0;
    e.pattern_copy = 0;
    if (e.type == SKETCH_ENT_SPLINE) {
      if (!session_spline_ok(sk, e)) {
        continue;
      }
      const int first = int(clip.ctrl.size());
      for (int k = 0; k < e.p1; k++) {
        clip.ctrl.append(map_pt(sk->extra_pts[e.p0 + k]));
      }
      const int nk = session_c_knots_num(e);
      const int src = e.p2;
      e.p0 = first;
      e.p2 = -1;
      if (src >= 0 && sk->knots != nullptr && src + nk <= sk->knots_num) {
        e.p2 = int(clip.knots.size());
        clip.knots.extend(Span<float>(sk->knots + src, nk));
      }
    }
    else {
      e.p0 = map_pt(e.p0);
      e.p1 = map_pt(e.p1);
      e.p2 = map_pt(e.p2);
    }
    clip.ents.append(e);
  }
  const int copied = int(clip.ents.size());
  if (copied > 0) {
    session_clipboard() = std::move(clip);
  }
  return copied;
}

/** Add the clipboard to \a sk moved by \a offset. \return The new entities. */
static Vector<int> session_clip_paste(Sketch *sk, const float2 offset)
{
  const SessionClipboard &clip = session_clipboard();
  Vector<int> pmap(clip.points.size(), -1);
  for (const int i : clip.points.index_range()) {
    const SketchPoint &sp = clip.points[i];
    pmap[i] = session_add_point(sk,
                                sp.co[0] + offset.x,
                                sp.co[1] + offset.y,
                                0,
                                session_point_local_z(sp),
                                (sp.flag & SKETCH_POINT_3D) != 0);
    sk->points[pmap[i]].weight = sp.weight;
  }
  auto pm = [&](const int p) { return (p >= 0 && p < pmap.size()) ? pmap[p] : -1; };
  Vector<int> out;
  for (const SketchEntity &ce : clip.ents) {
    if (ce.type == SKETCH_ENT_SPLINE) {
      Vector<int> ids;
      for (int k = 0; k < ce.p1; k++) {
        ids.append(pm(clip.ctrl[ce.p0 + k]));
      }
      const int ent = session_push_spline(sk, ids.data(), ce.p1, ce._pad);
      if (ent < 0) {
        continue;
      }
      const int knots = (ce.p2 >= 0) ? session_push_knots(sk, session_c_knots_num(ce), clip.knots.data() + ce.p2) : -1;
      SketchEntity &e = sk->entities[ent];
      e.flag = ce.flag;
      e.radius = ce.radius;
      e.sweep = ce.sweep;
      e.p2 = knots;
      out.append(ent);
      continue;
    }
    const int ent = session_add_entity(sk, ce.type, pm(ce.p0), pm(ce.p1), pm(ce.p2), ce.radius, ce.sweep);
    sk->entities[ent].flag = ce.flag;
    sk->entities[ent]._pad = ce._pad;
    out.append(ent);
  }
  return out;
}

static bool session_run_c_clipboard(bContext *C, SketchSession *session, Sketch *sk, const int cmd, const float xy[2], const float tol)
{
  if (!ELEM(cmd,
            SKETCH_KM_CLIP_COPY,
            SKETCH_KM_CLIP_CUT,
            SKETCH_KM_CLIP_PASTE,
            SKETCH_KM_HIDE_CURVES,
            SKETCH_KM_SHOW_ALL,
            SKETCH_KM_HIDE_SWAP,
            SKETCH_KM_HIDE_CVS))
  {
    return false;
  }
  char note[192];
  auto done = [&](const Vector<int> &sel) {
    session_forget_picks(session);
    session->sel = sel;
    session->active_line = sel.is_empty() ? -1 : sel.last();
    session_publish(C, session, sk);
    session_solve(C, session, sk, true);
    session_note(session, note);
  };
  const float2 at = session->hover_ok ? float2(xy) : float2(0.0f);
  switch (cmd) {
    case SKETCH_KM_CLIP_COPY:
    case SKETCH_KM_CLIP_CUT: {
      const Vector<int> ents = session_c_clip_targets(session, sk, xy, tol, false);
      const int copied = session_clip_copy(sk, ents, at);
      if (copied == 0) {
        session_note(session, cmd == SKETCH_KM_CLIP_CUT ? "剪切：先选曲线，或者把光标放到曲线上" :
                                                          "复制：先选曲线，或者把光标放到曲线上");
        return true;
      }
      if (cmd == SKETCH_KM_CLIP_COPY) {
        SNPRINTF(note, "已复制 %d 条曲线，基点在光标处（%.4g, %.4g）。光标移到要放的地方按粘贴", copied, at.x, at.y);
        session_note(session, note);
        return true;
      }
      const Vector<int> gone = session_c_clip_targets(session, sk, xy, tol, true);
      session_delete_entities(sk, gone);
      session_patterns_after_delete(sk, session->last_tol * 4.0f);
      SNPRINTF(note, "已剪切 %d 条曲线，基点在光标处。光标移到要放的地方按粘贴", copied);
      done({});
      return true;
    }
    case SKETCH_KM_CLIP_PASTE: {
      const SessionClipboard &clip = session_clipboard();
      if (clip.ents.is_empty()) {
        session_note(session, "粘贴：剪贴板是空的，先复制或剪切曲线");
        return true;
      }
      const float2 offset = session->hover_ok ? at - clip.base : float2(0.0f);
      const Vector<int> made = session_clip_paste(sk, offset);
      SNPRINTF(note, "已粘贴 %d 条曲线，基点放在光标处（不带约束，通过点曲线贴成控制点曲线）。Ctrl+Z 撤销", int(made.size()));
      done(made);
      return true;
    }
    case SKETCH_KM_HIDE_CURVES: {
      const Vector<int> ents = session_c_clip_targets(session, sk, xy, tol, true);
      int n = 0;
      for (const int e : ents) {
        n += session_ent_pickable(sk->entities[e]);
        sk->entities[e].flag |= SKETCH_ENT_HIDDEN;
      }
      if (ents.is_empty()) {
        session_note(session, "隐藏：先选曲线，或者把光标放到曲线上");
        return true;
      }
      SNPRINTF(note, "已隐藏 %d 条曲线（仍参与求解，不写进曲线）。「全部显示」拿回来", n);
      done({});
      return true;
    }
    case SKETCH_KM_SHOW_ALL:
    case SKETCH_KM_HIDE_SWAP: {
      Vector<int> shown;
      int hidden = 0;
      for (int i = 0; i < sk->entities_num; i++) {
        SketchEntity &e = sk->entities[i];
        if (e.flag & (SKETCH_ENT_REFERENCE | SKETCH_ENT_DERIVED)) {
          continue;
        }
        if (e.flag & SKETCH_ENT_HIDDEN) {
          e.flag &= ~SKETCH_ENT_HIDDEN;
          if (session_ent_pickable(e)) {
            shown.append(i);
          }
        }
        else if (cmd == SKETCH_KM_HIDE_SWAP) {
          hidden += session_ent_pickable(e);
          e.flag |= SKETCH_ENT_HIDDEN;
        }
      }
      if (shown.is_empty() && cmd == SKETCH_KM_SHOW_ALL) {
        session_note(session, "没有隐藏的曲线");
        return true;
      }
      if (cmd == SKETCH_KM_SHOW_ALL) {
        SNPRINTF(note, "已显示 %d 条隐藏的曲线（选中了）", int(shown.size()));
        done(shown);
      }
      else {
        SNPRINTF(note, "已对调：显示 %d 条，隐藏其余 %d 条", int(shown.size()), hidden);
        done(shown);
      }
      return true;
    }
    case SKETCH_KM_HIDE_CVS: {
      session->hide_cvs = !session->hide_cvs;
      session_forget_picks(session);
      session_note(session, session->hide_cvs ? "控制点曲线的控制点已隐藏（两端照常显示）。再按一次显示" :
                                                "控制点已显示");
      ED_region_tag_redraw(session->region);
      return true;
    }
    default:
      break;
  }
  return false;
}
