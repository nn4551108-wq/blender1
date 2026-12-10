/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, C6: picking a tangent chain, and
 * finding curves that lie on other curves, to delete with X.
 *
 * The end-to-end chain of Ctrl+L and the double click (#session_select_chain) now takes elliptical
 * arcs and conics too. Included in editcurve_sketch_round4b.inc.
 */

/* In editcurve_sketch_xform.inc, included later. */
static bool session_chain_ends(const Sketch *sk, const SketchEntity &e, int &r_a, int &r_b);

/** How far two tangents may turn at a joint and still run on smoothly, in degrees. */
static constexpr double SESSION_TANGENT_DEG = 2.0;

/** The way curve \a c runs out of its end nearer \a at, away from the curve. */
static double2 session_c_out_dir(const SketchCurve &c, const double2 at)
{
  const bool end = math::distance(c.end(), at) < math::distance(c.start(), at);
  return math::normalize(c.tangent(end ? c.t1 : c.t0)) * (end ? 1.0 : -1.0);
}

/**
 * The curves joined end to end to \a seed where they run on smoothly, \a seed first. Ends are
 * joined when they share a point or lie on each other; at a joint of more than two curves the
 * chain goes on through every one that is smooth with it.
 */
static Vector<int> session_tangent_chain(const Sketch *sk, const int seed)
{
  Vector<int> chain = {seed};
  Vector<int> todo = {seed};
  const bool construction = (sk->entities[seed].flag & SKETCH_ENT_CONSTRUCTION) != 0;
  const double cos_max = std::cos(SESSION_TANGENT_DEG * M_PI / 180.0);
  while (!todo.is_empty()) {
    const int cur = todo.pop_last();
    int a, b;
    SketchCurve cc;
    if (!session_chain_ends(sk, sk->entities[cur], a, b) || !session_curve(sk, cur, cc)) {
      continue;
    }
    for (const int end : {a, b}) {
      const double2 at(sk->points[end].co[0], sk->points[end].co[1]);
      const double2 out = session_c_out_dir(cc, at);
      for (int i = 0; i < sk->entities_num; i++) {
        const SketchEntity &e = sk->entities[i];
        int c, d;
        SketchCurve oc;
        if (chain.contains(i) || !session_ent_pickable(e) || ((e.flag & SKETCH_ENT_CONSTRUCTION) != 0) != construction ||
            !session_chain_ends(sk, e, c, d) || !session_curve(sk, i, oc))
        {
          continue;
        }
        const bool joined = c == end || d == end || len_v2v2(sk->points[c].co, sk->points[end].co) < 1.0e-5f ||
                            len_v2v2(sk->points[d].co, sk->points[end].co) < 1.0e-5f;
        if (!joined) {
          continue;
        }
        /* Smooth: the other curve runs on the way this one runs out. */
        const double2 in = session_c_out_dir(oc, at) * -1.0;
        if (math::dot(out, in) >= cos_max) {
          chain.append(i);
          todo.append(i);
        }
      }
    }
  }
  return chain;
}

/** Curve \a a lies along curve \a b within \a tol all the way. */
static bool session_c_lies_on(const SketchCurve &a, const SketchCurve &b, const double tol)
{
  for (int k = 0; k <= 24; k++) {
    if (BKE_sketch_curve_closest(b, a.eval(a.at_frac(double(k) / 24.0)), false, nullptr) > tol) {
      return false;
    }
  }
  return true;
}

/**
 * The curves that lie all along another curve, the shorter of each pair (the later one of two the
 * same): what and Overlap find.
 */
static Vector<int> session_overlapping_curves(const Sketch *sk)
{
  Vector<int> ents;
  Vector<SketchCurve> curves;
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    SketchCurve c;
    if (e.type == SKETCH_ENT_POINT || !session_ent_pickable(e) || (e.flag & SKETCH_ENT_CONSTRUCTION) ||
        !session_curve(sk, i, c))
    {
      continue;
    }
    ents.append(i);
    curves.append(std::move(c));
  }
  Vector<int> out;
  for (int x = 0; x < ents.size(); x++) {
    for (int y = 0; y < ents.size(); y++) {
      if (x == y || out.contains(ents[y])) {
        continue;
      }
      const double tol = std::max(1.0e-5, std::min(curves[x].length, curves[y].length) * 1.0e-4);
      if (!session_c_lies_on(curves[x], curves[y], tol)) {
        continue;
      }
      /* x lies on y: x goes, unless they are the same and x came first. */
      const bool same = session_c_lies_on(curves[y], curves[x], tol);
      if (!same || x > y) {
        out.append_non_duplicates(ents[x]);
        break;
      }
    }
  }
  return out;
}

static bool session_run_c_select(bContext *C, SketchSession *session, Sketch *sk, const int cmd, const float xy[2], const float tol)
{
  if (!ELEM(cmd, SKETCH_KM_SELECT_TANGENT, SKETCH_KM_SELECT_OVERLAP)) {
    return false;
  }
  if (cmd == SKETCH_KM_SELECT_OVERLAP) {
    const Vector<int> dup = session_overlapping_curves(sk);
    session->sel = dup;
    session->active_line = dup.is_empty() ? -1 : dup.last();
    char note[160];
    if (dup.is_empty()) {
      STRNCPY(note, "没有重合的曲线");
    }
    else {
      SNPRINTF(note, "选中了 %d 条躺在别的曲线上的曲线（重合的两条留一条）。按 X 删掉", int(dup.size()));
    }
    session_note(session, note);
    ED_region_tag_redraw(session->region);
    return true;
  }
  Vector<int> seeds;
  for (const int e : session_picks(session, sk)) {
    if (sk->entities[e].type != SKETCH_ENT_POINT) {
      seeds.append(e);
    }
  }
  if (seeds.is_empty()) {
    const int near = session_nearest_curve(sk, xy, tol);
    if (near >= 0) {
      seeds.append(near);
    }
  }
  if (seeds.is_empty()) {
    session_note(session, "选相切链：先选一条曲线，或者把光标放到曲线上");
    return true;
  }
  Vector<int> all;
  for (const int s : seeds) {
    for (const int e : session_tangent_chain(sk, s)) {
      all.append_non_duplicates(e);
    }
  }
  session->sel = all;
  session->active_line = all.last();
  char note[128];
  SNPRINTF(note, "已选中相切的链，共 %d 条（接点处转角在 %.0f° 以内）", int(all.size()), SESSION_TANGENT_DEG);
  session_note(session, note);
  ED_region_tag_redraw(session->region);
  (void)C;
  return true;
}
