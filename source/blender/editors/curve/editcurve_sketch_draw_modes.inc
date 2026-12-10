/* Drawing modes of the curve and line tools (round 4, phase 33),: what is drawn is
 * mirrored, repeated or turned round a center while it is drawn. Every clicked point gets its
 * images, the curve runs through all of them, and point constraints (#SKETCH_CONS_SYMMETRIC,
 * #SKETCH_CONS_POINT_ROTATE, #SKETCH_CONS_POINT_TRANSLATE) hold each image to its point, so a
 * drag on one moves the others. Included inside namespace blender. */

/* -------------------------------------------------------------------- */
/** \name Settings
 *
 * The mode, the repeat and revolve counts and the repeat spacing live in the window manager
 * (`sketch_draw_mode`, `sketch_draw_repeat`, `sketch_draw_revolve`, `sketch_draw_step`), so the
 * menu can show them and they stay for the rest of the Blender session.
 * \{ */

static int session_draw_wm_int(const bContext *C, const char *name, int fallback)
{
  const wmWindowManager *wm = CTX_wm_manager(C);
  const IDProperty *props = (wm != nullptr) ? wm->id.properties : nullptr;
  const IDProperty *p = props ? IDP_GetPropertyFromGroup(props, name) : nullptr;
  return (p != nullptr && p->type == IDP_INT) ? IDP_int_get(p) : fallback;
}

static float session_draw_wm_float(const bContext *C, const char *name, float fallback)
{
  const wmWindowManager *wm = CTX_wm_manager(C);
  const IDProperty *props = (wm != nullptr) ? wm->id.properties : nullptr;
  const IDProperty *p = props ? IDP_GetPropertyFromGroup(props, name) : nullptr;
  if (p != nullptr && p->type == IDP_FLOAT) {
    return IDP_float_get(p);
  }
  if (p != nullptr && p->type == IDP_DOUBLE) {
    return float(IDP_double_get(p));
  }
  if (p != nullptr && p->type == IDP_INT) {
    return float(IDP_int_get(p));
  }
  return fallback;
}

static void session_draw_wm_set(bContext *C, const char *name, int value)
{
  wmWindowManager *wm = CTX_wm_manager(C);
  if (wm == nullptr) {
    return;
  }
  IDProperty *props = IDP_EnsureProperties(&wm->id);
  if (IDProperty *old = IDP_GetPropertyFromGroup(props, name)) {
    IDP_FreeFromGroup(props, old);
  }
  IDP_AddToGroup(props, bke::idprop::create(name, value).release());
}

static int session_draw_mode(const bContext *C)
{
  const int mode = session_draw_wm_int(C, "sketch_draw_mode", SKETCH_DRAW_PLAIN);
  return (mode >= SKETCH_DRAW_PLAIN && mode <= SKETCH_DRAW_REVOLVE) ? mode : SKETCH_DRAW_PLAIN;
}

static int session_draw_repeat_count(const bContext *C)
{
  return std::clamp(session_draw_wm_int(C, "sketch_draw_repeat", 3), 2, 32);
}

static int session_draw_revolve_count(const bContext *C)
{
  return std::clamp(session_draw_wm_int(C, "sketch_draw_revolve", 6), 2, 64);
}

/** The repeat spacing along the sketch X axis, when no line was picked as the step. */
static float session_draw_step(const bContext *C)
{
  const float step = session_draw_wm_float(C, "sketch_draw_step", 1.0f);
  return (std::isfinite(step) && std::fabs(step) > 1.0e-6f) ? step : 1.0f;
}

/** The tools the modes act on. */
static bool session_draw_mode_tool(const SketchSession *session)
{
  return ELEM(session->tool, SKETCH_TOOL_LINE, SKETCH_TOOL_SPLINE, SKETCH_TOOL_FREEHAND);
}

static const char *session_draw_mode_name(int mode)
{
  switch (mode) {
    case SKETCH_DRAW_MIRROR_X:
      return "左右对称";
    case SKETCH_DRAW_MIRROR_Y:
      return "上下对称";
    case SKETCH_DRAW_FOUR:
      return "四向对称";
    case SKETCH_DRAW_HALF_TURN:
      return "180° 对称";
    case SKETCH_DRAW_REPEAT:
      return "重复";
    case SKETCH_DRAW_REVOLVE:
      return "旋转";
    default:
      return "";
  }
}

/** " · 左右对称", " · 旋转 6 份" ...; empty without a mode or for other tools. */
static void session_draw_mode_label(const bContext *C, const SketchSession *session, char *buf, size_t len)
{
  buf[0] = '\0';
  const int mode = session_draw_mode(C);
  if (mode == SKETCH_DRAW_PLAIN || !session_draw_mode_tool(session)) {
    return;
  }
  if (mode == SKETCH_DRAW_REPEAT) {
    BLI_snprintf(buf, len, " · 重复 %d 份", session_draw_repeat_count(C));
  }
  else if (mode == SKETCH_DRAW_REVOLVE) {
    BLI_snprintf(buf, len, " · 旋转 %d 份", session_draw_revolve_count(C));
  }
  else {
    BLI_snprintf(buf, len, " · %s", session_draw_mode_name(mode));
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Images
 * \{ */

/**
 * Where the images of a drawn point go. Image 0 is the point itself. The mirror lines, the center
 * and the step are read from the picked reference (#SketchSession.draw_ref_uid) or are the
 * sketch's own axes, origin and X direction; their entities are -1 until #session_draw_refs makes
 * them.
 */
struct SessionDrawGeom {
  int mode = SKETCH_DRAW_PLAIN;
  int images = 1;
  /** Mirror lines through #axis_o along the unit #axis_d: [0] the left-right one (or the only
   * one), [1] the up-down one of the four-way mode. */
  float2 axis_o[2] = {float2(0.0f), float2(0.0f)};
  float2 axis_d[2] = {float2(0.0f, 1.0f), float2(1.0f, 0.0f)};
  int axis_ent[2] = {-1, -1};
  float2 center = float2(0.0f);
  int center_ent = -1;
  float angle = 0.0f;
  float2 step = float2(1.0f, 0.0f);
  int step_ent = -1;
};

static int session_ent_of_uid(const Sketch *sk, int uid);

/** Read the mode and where its images go. False without a mode. */
static bool session_draw_geom(const bContext *C, const SketchSession *session, const Sketch *sk, SessionDrawGeom &g)
{
  g = SessionDrawGeom();
  g.mode = session_draw_mode(C);
  if (g.mode == SKETCH_DRAW_PLAIN) {
    return false;
  }
  const int ref = (session->draw_ref_uid > 0) ? session_ent_of_uid(sk, session->draw_ref_uid) : -1;
  const SketchEntity *re = (ref >= 0) ? &sk->entities[ref] : nullptr;
  const bool ref_line = re != nullptr && re->type == SKETCH_ENT_LINE && session_idx_ok(sk, re->p0) &&
                        session_idx_ok(sk, re->p1) &&
                        len_v2v2(sk->points[re->p0].co, sk->points[re->p1].co) > 1.0e-6f;
  const bool ref_center = re != nullptr && ELEM(re->type, SKETCH_ENT_POINT, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE) &&
                          session_idx_ok(sk, re->p0);
  switch (g.mode) {
    case SKETCH_DRAW_MIRROR_X:
    case SKETCH_DRAW_MIRROR_Y:
      g.images = 2;
      if (ref_line) {
        g.axis_o[0] = float2(sk->points[re->p0].co);
        g.axis_d[0] = math::normalize(float2(sk->points[re->p1].co) - g.axis_o[0]);
        g.axis_ent[0] = ref;
      }
      else if (g.mode == SKETCH_DRAW_MIRROR_Y) {
        g.axis_d[0] = float2(1.0f, 0.0f);
      }
      break;
    case SKETCH_DRAW_FOUR:
      g.images = 4;
      break;
    case SKETCH_DRAW_HALF_TURN:
    case SKETCH_DRAW_REVOLVE:
      g.images = (g.mode == SKETCH_DRAW_HALF_TURN) ? 2 : session_draw_revolve_count(C);
      g.angle = float(2.0 * M_PI) / float(g.images);
      if (ref_center) {
        g.center = float2(sk->points[re->p0].co);
        g.center_ent = ref;
      }
      break;
    case SKETCH_DRAW_REPEAT:
      g.images = session_draw_repeat_count(C);
      if (ref_line) {
        g.step = float2(sk->points[re->p1].co) - float2(sk->points[re->p0].co);
        g.step_ent = ref;
      }
      else {
        g.step = float2(session_draw_step(C), 0.0f);
      }
      break;
    default:
      return false;
  }
  return true;
}

static float2 session_reflect(const float2 &p, const float2 &o, const float2 &d)
{
  const float2 v = p - o;
  return o + 2.0f * math::dot(v, d) * d - v;
}

static float2 session_turn(const float2 &p, const float2 &c, float angle)
{
  const float co = std::cos(angle), si = std::sin(angle);
  const float2 v = p - c;
  return c + float2(co * v.x - si * v.y, si * v.x + co * v.y);
}

/** Image \a j of \a p. The four-way images go round: 1 across the first axis, 2 across both,
 * 3 across the second. */
static float2 session_draw_map(const SessionDrawGeom &g, int j, const float2 &p)
{
  if (j == 0) {
    return p;
  }
  switch (g.mode) {
    case SKETCH_DRAW_MIRROR_X:
    case SKETCH_DRAW_MIRROR_Y:
      return session_reflect(p, g.axis_o[0], g.axis_d[0]);
    case SKETCH_DRAW_FOUR: {
      const float2 a = (j == 3) ? p : session_reflect(p, g.axis_o[0], g.axis_d[0]);
      return (j == 1) ? a : session_reflect(a, g.axis_o[1], g.axis_d[1]);
    }
    case SKETCH_DRAW_HALF_TURN:
    case SKETCH_DRAW_REVOLVE:
      return session_turn(p, g.center, g.angle * float(j));
    case SKETCH_DRAW_REPEAT:
      return p + g.step * float(j);
    default:
      return p;
  }
}

/** Distance from \a p to mirror line \a k. */
static float session_draw_axis_dist(const SessionDrawGeom &g, int k, const float2 &p)
{
  const float2 v = p - g.axis_o[k];
  return std::fabs(v.x * g.axis_d[k].y - v.y * g.axis_d[k].x);
}

/** \a p moved onto an axis or onto the center when it is within \a tol of it. */
static float2 session_draw_snap(const SessionDrawGeom &g, const float2 &p, float tol)
{
  float2 q = p;
  if (tol <= 0.0f) {
    return q;
  }
  const int axes = (g.mode == SKETCH_DRAW_FOUR) ? 2 : ELEM(g.mode, SKETCH_DRAW_MIRROR_X, SKETCH_DRAW_MIRROR_Y) ? 1 : 0;
  for (int k = 0; k < axes; k++) {
    if (session_draw_axis_dist(g, k, q) < tol) {
      q = g.axis_o[k] + g.axis_d[k] * math::dot(q - g.axis_o[k], g.axis_d[k]);
    }
  }
  if (ELEM(g.mode, SKETCH_DRAW_HALF_TURN, SKETCH_DRAW_REVOLVE) && math::distance(q, g.center) < tol) {
    q = g.center;
  }
  return q;
}

/**
 * The images of every drawn point as slots `i * images + j`, and the curve through them.
 * #canon gives the slot an image shares with an earlier one (a point on a mirror line is its own
 * image). #order is the curve as canonical slots, running the way the points were drawn.
 */
struct SessionDrawLayout {
  int images = 1;
  Vector<float2> pos;
  Vector<int> canon;
  Vector<int> order;
  bool closed = false;
};

static void session_draw_layout(const SessionDrawGeom &g, Span<float2> drawn, float snap_tol, SessionDrawLayout &r)
{
  r = SessionDrawLayout();
  const int K = g.images;
  const int m = int(drawn.size());
  r.images = K;
  r.pos.resize(m * K);
  r.canon.resize(m * K);
  float size = 1.0f;
  for (const float2 &p : drawn) {
    size = std::max({size, std::fabs(p.x), std::fabs(p.y)});
  }
  const float same = 1.0e-5f * size;
  for (int i = 0; i < m; i++) {
    const float2 p = session_draw_snap(g, drawn[i], snap_tol);
    for (int j = 0; j < K; j++) {
      const int s = i * K + j;
      r.pos[s] = session_draw_map(g, j, p);
      r.canon[s] = s;
      for (int jj = 0; jj < j; jj++) {
        if (math::distance(r.pos[s], r.pos[i * K + jj]) < same) {
          r.canon[s] = r.canon[i * K + jj];
          break;
        }
      }
    }
  }
  if (m == 0) {
    return;
  }
  auto slot = [&](int i, int j) { return r.canon[i * K + j]; };
  auto fixed = [&](int i, int j) { return slot(i, j) == slot(i, 0); };
  Vector<int> seq;
  auto run = [&](int j, bool forward) {
    for (int k = 0; k < m; k++) {
      seq.append(slot(forward ? k : m - 1 - k, j));
    }
  };
  const int last = m - 1;
  switch (g.mode) {
    case SKETCH_DRAW_MIRROR_X:
    case SKETCH_DRAW_MIRROR_Y:
    case SKETCH_DRAW_HALF_TURN:
      if (m >= 2 && fixed(0, 1) && fixed(last, 1)) {
        /* Both ends on the axis (or at the center): one closed loop. */
        run(0, true);
        run(1, false);
        r.closed = true;
      }
      else if (fixed(0, 1) && !fixed(last, 1)) {
        /* Started on the axis: the image comes first, then what was drawn. */
        run(1, false);
        run(0, true);
      }
      else if (g.mode == SKETCH_DRAW_HALF_TURN && !fixed(last, 1)) {
        /* Neither end at the center: the half-turned copy closes the loop. */
        run(0, true);
        run(1, true);
        r.closed = true;
      }
      else {
        run(0, true);
        run(1, false);
      }
      break;
    case SKETCH_DRAW_FOUR: {
      /* Across the axis the last point is nearer to first, then both, then back across the other. */
      const float2 end = r.pos[last * K];
      const bool first_axis = session_draw_axis_dist(g, 0, end) <= session_draw_axis_dist(g, 1, end);
      run(0, true);
      run(first_axis ? 1 : 3, false);
      run(2, true);
      run(first_axis ? 3 : 1, false);
      r.closed = true;
      break;
    }
    case SKETCH_DRAW_REPEAT:
    case SKETCH_DRAW_REVOLVE:
      for (int j = 0; j < K; j++) {
        run(j, true);
      }
      r.closed = g.mode == SKETCH_DRAW_REVOLVE;
      break;
    default:
      run(0, true);
      break;
  }
  for (const int s : seq) {
    if (r.order.is_empty() || r.order.last() != s) {
      r.order.append(s);
    }
  }
  if (r.order.size() > 1 && r.order.first() == r.order.last()) {
    r.order.pop_last();
    r.closed = true;
  }
  if (r.closed && r.order.size() < 3) {
    r.closed = false;
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Building
 * \{ */

/** Make the reference entities of \a g that are still -1: the sketch axes, the origin, a step line
 * from \a step_at. */
static void session_draw_refs(Sketch *sk, SessionDrawGeom &g, const float2 &step_at, float z, bool as_3d)
{
  if (ELEM(g.mode, SKETCH_DRAW_MIRROR_X, SKETCH_DRAW_MIRROR_Y) && g.axis_ent[0] < 0) {
    g.axis_ent[0] = session_ref_axis(sk, g.mode == SKETCH_DRAW_MIRROR_X ? 2 : 1);
  }
  if (g.mode == SKETCH_DRAW_FOUR) {
    g.axis_ent[0] = session_ref_axis(sk, 2);
    g.axis_ent[1] = session_ref_axis(sk, 1);
  }
  if (ELEM(g.mode, SKETCH_DRAW_HALF_TURN, SKETCH_DRAW_REVOLVE) && g.center_ent < 0) {
    const float zero[2] = {0.0f, 0.0f};
    g.center_ent = session_ref_point(sk, zero);
  }
  if (g.mode == SKETCH_DRAW_REPEAT && g.step_ent < 0) {
    /* A construction line of its own, so its length can be dimensioned; held level. It sits a
     * little beside the first point, so its ends are not on top of the drawn ones. */
    const float2 at = step_at + float2(g.step.y, -g.step.x) * 0.25f;
    const int a = session_add_point(sk, at.x, at.y, 0, z, as_3d);
    const int b = session_add_point(sk, at.x + g.step.x, at.y + g.step.y, 0, z, as_3d);
    g.step_ent = session_add_entity(sk, SKETCH_ENT_LINE, a, b, -1, 0.0f, 0.0f);
    sk->entities[g.step_ent].flag |= SKETCH_ENT_CONSTRUCTION;
    session_add_constraint(sk, SKETCH_CONS_HORIZONTAL, g.step_ent, -1, 0, 0, 0.0f, nullptr);
  }
}

/** Point \a point is held on line \a line, or on point entity \a line, by a coincidence already. */
static bool session_draw_bound(const Sketch *sk, int point, int ent)
{
  for (int c = 0; c < sk->constraints_num; c++) {
    const SketchConstraint &con = sk->constraints[c];
    if (con.type != SKETCH_CONS_COINCIDENT) {
      continue;
    }
    for (const auto &[a, b] : {std::pair(con.entity_a, con.entity_b), std::pair(con.entity_b, con.entity_a)}) {
      if (a >= 0 && a < sk->entities_num && b == ent && sk->entities[a].type == SKETCH_ENT_POINT &&
          sk->entities[a].p0 == point)
      {
        return true;
      }
    }
  }
  return false;
}

/** The constraints that hold image \a b to image \a a, hidden like a mirror's copies. */
static void session_draw_pair(Sketch *sk, const SessionDrawGeom &g, int ja, int jb, int a, int b)
{
  const int ea = session_point_carrier(sk, a);
  const int eb = session_point_carrier(sk, b);
  int type = SKETCH_CONS_SYMMETRIC;
  int pad = -1;
  float value = 0.0f;
  switch (g.mode) {
    case SKETCH_DRAW_MIRROR_X:
    case SKETCH_DRAW_MIRROR_Y:
      pad = g.axis_ent[0];
      break;
    case SKETCH_DRAW_FOUR:
      /* 0-1 and 2-3 are across the first axis, 0-3 and 1-2 across the second. */
      pad = ((ja == 0 && jb == 1) || (ja == 3 && jb == 2)) ? g.axis_ent[0] : g.axis_ent[1];
      break;
    case SKETCH_DRAW_HALF_TURN:
    case SKETCH_DRAW_REVOLVE:
      type = SKETCH_CONS_POINT_ROTATE;
      pad = g.center_ent;
      value = g.angle * float(jb - ja);
      break;
    case SKETCH_DRAW_REPEAT:
      type = SKETCH_CONS_POINT_TRANSLATE;
      pad = g.step_ent;
      break;
    default:
      return;
  }
  const int id = session_add_constraint(sk, type, ea, eb, SKETCH_SUB_P0, SKETCH_SUB_P0, value, nullptr);
  sk->constraints[id]._pad = pad;
  sk->constraints[id].flag |= SKETCH_CONS_HIDDEN;
}

/** Image pairs that are held, as (from, to): enough to fix every image from the drawn point. */
static Vector<int2> session_draw_pair_list(const SessionDrawGeom &g)
{
  Vector<int2> out;
  switch (g.mode) {
    case SKETCH_DRAW_FOUR:
      out = {int2(0, 1), int2(0, 3), int2(3, 2)};
      break;
    case SKETCH_DRAW_REPEAT:
    case SKETCH_DRAW_REVOLVE:
      for (int j = 0; j + 1 < g.images; j++) {
        out.append(int2(j, j + 1));
      }
      break;
    default:
      if (g.images >= 2) {
        out.append(int2(0, 1));
      }
      break;
  }
  return out;
}

/**
 * Points for the slots of \a lay: a drawn point is \a drawn[i] (moved onto the axis or the center
 * when the layout put it there), an image is a new point. Then the pair constraints, and a drawn
 * point on an axis or at the center is held there. \return The point of each slot.
 */
static int session_draw_pair_of(const Sketch *sk, int a, int b, bool *r_forward);

static Vector<int> session_draw_points(Sketch *sk,
                                       const SessionDrawGeom &g,
                                       const SessionDrawLayout &lay,
                                       Span<int> drawn,
                                       float z,
                                       bool as_3d,
                                       Span<int> known = {})
{
  const int K = lay.images;
  const int m = int(drawn.size());
  Vector<int> pt(m * K, -1);
  for (int i = 0; i < m; i++) {
    const int p = drawn[i];
    pt[i * K] = p;
    const float2 at = lay.pos[i * K];
    if (math::distance(at, float2(sk->points[p].co)) > 0.0f) {
      sk->points[p].co[0] = at.x;
      sk->points[p].co[1] = at.y;
    }
  }
  for (int s = 0; s < m * K; s++) {
    if (pt[s] < 0 && lay.canon[s] == s) {
      /* An image where a point of the stroke already is: that point (a line drawn back to an image). */
      for (const int k : known) {
        if (session_idx_ok(sk, k) && math::distance(float2(sk->points[k].co), lay.pos[s]) < 1.0e-6f) {
          pt[s] = k;
          break;
        }
      }
      if (pt[s] < 0) {
        pt[s] = session_add_point(sk, lay.pos[s].x, lay.pos[s].y, 0, z, as_3d);
      }
    }
  }
  for (int s = 0; s < m * K; s++) {
    if (pt[s] < 0) {
      pt[s] = pt[lay.canon[s]];
    }
  }
  Set<std::pair<int, int>> done;
  for (int i = 0; i < m; i++) {
    for (const int2 &pr : session_draw_pair_list(g)) {
      const int a = pt[i * K + pr.x];
      const int b = pt[i * K + pr.y];
      bool forward = true;
      if (a == b || done.contains({std::min(a, b), std::max(a, b)}) || session_draw_pair_of(sk, a, b, &forward) >= 0) {
        continue;
      }
      done.add({std::min(a, b), std::max(a, b)});
      session_draw_pair(sk, g, pr.x, pr.y, a, b);
    }
    /* On a mirror line, or at the center: held there. */
    const int p = pt[i * K];
    auto hold_on = [&](int ent, int sub) {
      if (ent >= 0 && !session_draw_bound(sk, p, ent)) {
        session_add_constraint(
            sk, SKETCH_CONS_COINCIDENT, session_point_carrier(sk, p), ent, SKETCH_SUB_P0, sub, 0.0f, nullptr);
      }
    };
    if (ELEM(g.mode, SKETCH_DRAW_MIRROR_X, SKETCH_DRAW_MIRROR_Y, SKETCH_DRAW_FOUR) && K >= 2 &&
        lay.canon[i * K + 1] == i * K)
    {
      hold_on(g.axis_ent[0], SKETCH_SUB_BODY);
    }
    if (g.mode == SKETCH_DRAW_FOUR && lay.canon[i * K + 3] == i * K) {
      hold_on(g.axis_ent[1], SKETCH_SUB_BODY);
    }
    if (ELEM(g.mode, SKETCH_DRAW_HALF_TURN, SKETCH_DRAW_REVOLVE) && K >= 2 && lay.canon[i * K + 1] == i * K) {
      /* A point entity or a circle's center. */
      const SketchEntity &c = sk->entities[g.center_ent];
      if (c.type == SKETCH_ENT_POINT) {
        hold_on(g.center_ent, SKETCH_SUB_P0);
      }
      else if (!session_draw_bound(sk, p, g.center_ent)) {
        const int cp = session_point_carrier(sk, c.p0);
        session_add_constraint(
            sk, SKETCH_CONS_COINCIDENT, session_point_carrier(sk, p), cp, SKETCH_SUB_P0, SKETCH_SUB_P0, 0.0f, nullptr);
      }
    }
  }
  return pt;
}

/**
 * The curve of a drawing mode through the points \a drawn, in the order they were drawn: a
 * control-point curve (\a fit false) or a curve through the points. The images are made and
 * held, and the handles of an open curve through points are held as each other's image.
 * \return The spline, -1 when it would have too many points (\a r_too_many) or too few.
 */
static int session_draw_build(
    Sketch *sk, SessionDrawGeom &g, Span<int> drawn, bool fit, float snap_tol, bool *r_too_many = nullptr)
{
  if (r_too_many) {
    *r_too_many = false;
  }
  if (drawn.is_empty() || !session_idx_ok(sk, drawn[0])) {
    return -1;
  }
  const float z = session_point_local_z(sk->points[drawn[0]]);
  const bool as_3d = (sk->points[drawn[0]].flag & SKETCH_POINT_3D) != 0;
  Vector<float2> pos;
  for (const int p : drawn) {
    pos.append(float2(sk->points[p].co));
  }
  SessionDrawLayout lay;
  session_draw_layout(g, pos, snap_tol, lay);
  const int n = int(lay.order.size());
  if (n < 2 || (lay.closed && n < 3)) {
    return -1;
  }
  if ((fit && !lay.closed ? n + 2 : n) > 64) {
    if (r_too_many) {
      *r_too_many = true;
    }
    return -1;
  }
  session_draw_refs(sk, g, lay.pos[0], z, as_3d);
  const Vector<int> pt = session_draw_points(sk, g, lay, drawn, z, as_3d);
  Vector<int> ids;
  for (const int s : lay.order) {
    ids.append(pt[s]);
  }
  int made = -1;
  if (fit) {
    made = session_build_fit(sk, ids, lay.closed, -1, -1, z, as_3d);
    if (made >= 0 && !lay.closed && ELEM(g.mode, SKETCH_DRAW_MIRROR_X, SKETCH_DRAW_MIRROR_Y, SKETCH_DRAW_HALF_TURN)) {
      /* The curve is its own image end to end: so are its two handles. */
      int h0 = -1, h1 = -1;
      session_fit_handles(sk, made, h0, h1);
      session_draw_pair(sk, g, 0, 1, h0, h1);
    }
  }
  else {
    made = session_push_spline(sk, ids.data(), n, std::min(4, n));
    if (lay.closed) {
      sk->entities[made].flag |= SKETCH_ENT_CYCLIC;
    }
  }
  return made;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Lines
 *
 * The line tool makes the images of each line as it is drawn. The images of the points the chain
 * went through are kept for the stroke (#SketchSession.draw_src and #SketchSession.draw_img), so
 * the next line starts from the same images.
 * \{ */

static void session_draw_line_reset(SketchSession *session)
{
  session->draw_src.clear();
  session->draw_img.clear();
  for (int k = 0; k < 4; k++) {
    session->draw_line_refs[k] = -1;
  }
}

/** The images of line \a line just drawn, as lines of their own. */
static void session_draw_line(const bContext *C, SketchSession *session, Sketch *sk, int line)
{
  SessionDrawGeom g;
  if (!session_draw_geom(C, session, sk, g) || line < 0 || line >= sk->entities_num) {
    return;
  }
  const SketchEntity e = sk->entities[line];
  if (e.type != SKETCH_ENT_LINE || !session_idx_ok(sk, e.p0) || !session_idx_ok(sk, e.p1)) {
    return;
  }
  const int K = g.images;
  if (session->draw_line_refs[3] != g.mode) {
    session_draw_line_reset(session);
  }
  /* The axes, center or step line the first line of the chain made, unless a picked one is used. */
  auto cached = [&](int k) {
    const int ent = session->draw_line_refs[k];
    return (ent >= 0 && ent < sk->entities_num) ? ent : -1;
  };
  if (g.axis_ent[0] < 0) {
    g.axis_ent[0] = cached(0);
  }
  if (g.axis_ent[1] < 0) {
    g.axis_ent[1] = cached(1);
  }
  if (g.mode == SKETCH_DRAW_REPEAT) {
    g.step_ent = (g.step_ent >= 0) ? g.step_ent : cached(2);
  }
  else if (g.center_ent < 0) {
    g.center_ent = cached(2);
  }
  const float z = session_point_local_z(sk->points[e.p0]);
  const bool as_3d = (sk->points[e.p0].flag & SKETCH_POINT_3D) != 0;
  session_draw_refs(sk, g, float2(sk->points[e.p0].co), z, as_3d);
  session->draw_line_refs[0] = g.axis_ent[0];
  session->draw_line_refs[1] = g.axis_ent[1];
  session->draw_line_refs[2] = (g.mode == SKETCH_DRAW_REPEAT) ? g.step_ent : g.center_ent;
  session->draw_line_refs[3] = g.mode;
  Vector<int> img[2];
  const int ends[2] = {e.p0, e.p1};
  for (int k = 0; k < 2; k++) {
    const int p = ends[k];
    const int at = int(session->draw_src.first_index_of_try(p));
    if (at >= 0 && int(session->draw_img.size()) >= (at + 1) * K) {
      bool ok = true;
      for (int j = 0; j < K; j++) {
        ok &= session_idx_ok(sk, session->draw_img[at * K + j]);
      }
      if (ok) {
        for (int j = 0; j < K; j++) {
          img[k].append(session->draw_img[at * K + j]);
        }
        continue;
      }
    }
    /* A point seen for the first time: its images, as a one-point layout. */
    SessionDrawLayout lay;
    const float2 one[1] = {float2(sk->points[p].co)};
    session_draw_layout(g, Span<float2>(one, 1), session->last_tol, lay);
    const int drawn[1] = {p};
    Vector<int> known(session->draw_src);
    known.extend(session->draw_img);
    const Vector<int> pt = session_draw_points(sk, g, lay, Span<int>(drawn, 1), z, as_3d, known);
    img[k] = pt;
    session->draw_src.append(p);
    session->draw_img.extend(pt);
  }
  Set<std::pair<int, int>> made;
  made.add({std::min(e.p0, e.p1), std::max(e.p0, e.p1)});
  for (int j = 1; j < K; j++) {
    const int a = img[0][j];
    const int b = img[1][j];
    if (a == b || made.contains({std::min(a, b), std::max(a, b)})) {
      continue;
    }
    made.add({std::min(a, b), std::max(a, b)});
    const int copy = session_add_entity(sk, SKETCH_ENT_LINE, a, b, -1, 0.0f, 0.0f);
    sk->entities[copy].flag |= e.flag & SKETCH_ENT_CONSTRUCTION;
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Preview
 * \{ */

/** A polyline in sketch XY, solid or dashed. */
static void session_draw_poly(const Sketch *sk, uint pos, Span<float2> pts, float z, bool dashed, float px)
{
  if (pts.size() < 2) {
    return;
  }
  if (!dashed) {
    immBegin(GPU_PRIM_LINE_STRIP, uint(pts.size()));
    for (const float2 &q : pts) {
      float w[3];
      session_local_to_world(sk, q.x, q.y, z, w);
      immVertex3fv(pos, w);
    }
    immEnd();
    return;
  }
  for (int i = 1; i < pts.size(); i++) {
    float a[3], b[3];
    session_local_to_world(sk, pts[i - 1].x, pts[i - 1].y, z, a);
    session_local_to_world(sk, pts[i].x, pts[i].y, z, b);
    session_dashed(pos, a, b, px * 0.6f);
  }
}

/** The curve through \a ctrl as the spline tool will make it: a cubic B-spline of the controls,
 * or a Catmull-Rom curve through the points (the finished curve is close to it). */
static void session_draw_preview_samples(Span<float2> ctrl, bool control, bool closed, int per, Vector<float2> &r_pts, Vector<float> &r_u)
{
  r_pts.clear();
  r_u.clear();
  const int n = int(ctrl.size());
  if (n < 2) {
    return;
  }
  const int samples = std::clamp(n * per, 16, 1024);
  SketchCurve periodic;
  if (control && closed) {
    periodic.type = SKETCH_CURVE_SPLINE;
    periodic.degree = std::min(3, n - 1);
    for (int k = 0; k < n + periodic.degree; k++) {
      periodic.cp.append(double2(ctrl[k % n].x, ctrl[k % n].y));
    }
    for (int k = 0; k < n + 2 * periodic.degree + 1; k++) {
      periodic.knots.append(double(k - periodic.degree) / double(n));
    }
    periodic.periodic = true;
    periodic.update();
  }
  for (int s = 0; s <= samples; s++) {
    const float t = float(s) / float(samples);
    float2 q(0.0f);
    float u = 0.0f;
    if (control && closed) {
      q = session_f2(periodic.eval(double(t)));
      u = t * float(n);
    }
    else if (control) {
      double basis[64];
      if (n <= 64 && BKE_sketch_spline_basis(n, std::min(4, n), double(t), basis)) {
        for (int k = 0; k < n; k++) {
          q += ctrl[k] * float(basis[k]);
        }
      }
      u = t * float(n - 1);
    }
    else {
      const int segs = closed ? n : n - 1;
      u = t * float(segs);
      const int i = std::min(int(u), segs - 1);
      const float f = u - float(i);
      auto at = [&](int k) { return closed ? ctrl[((k % n) + n) % n] : ctrl[std::clamp(k, 0, n - 1)]; };
      const float2 p0 = at(i - 1), p1 = at(i), p2 = at(i + 1), p3 = at(i + 2);
      q = 0.5f * ((2.0f * p1) + (p2 - p0) * f + (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * f * f +
                  (3.0f * p1 - p0 - 3.0f * p2 + p3) * f * f * f);
    }
    r_pts.append(q);
    r_u.append(u);
  }
}

/**
 * The open stroke of the curve tool in a drawing mode: the whole curve the next point would make,
 * solid where it runs through the drawn points and dashed through their images. \a drawn are the
 * points so far, with the cursor as the last.
 */
static void session_draw_mode_curve(const bContext *C,
                                    const SketchSession *session,
                                    const Sketch *sk,
                                    uint pos,
                                    Span<float2> drawn,
                                    bool control,
                                    float z,
                                    float px)
{
  SessionDrawGeom g;
  if (!session_draw_geom(C, session, sk, g) || drawn.is_empty()) {
    return;
  }
  SessionDrawLayout lay;
  session_draw_layout(g, drawn, session->last_tol, lay);
  Vector<float2> ctrl;
  Vector<bool> own;
  for (const int s : lay.order) {
    ctrl.append(lay.pos[s]);
    own.append(s % lay.images == 0);
  }
  Vector<float2> pts;
  Vector<float> us;
  session_draw_preview_samples(ctrl, control, lay.closed, 16, pts, us);
  if (pts.size() < 2) {
    return;
  }
  const int n = int(ctrl.size());
  /* Each span between two points is solid when both ends are drawn points. */
  auto drawn_span = [&](float u) {
    const int i = std::clamp(int(u), 0, n - 1);
    return own[i] && own[(i + 1) % n];
  };
  Vector<float2> run;
  bool solid = drawn_span(us[0]);
  run.append(pts[0]);
  for (int s = 1; s < pts.size(); s++) {
    const bool now = drawn_span(0.5f * (us[s - 1] + us[s]));
    if (now != solid) {
      session_draw_poly(sk, pos, run, z, !solid, px);
      const float2 keep = run.last();
      run.clear();
      run.append(keep);
      solid = now;
    }
    run.append(pts[s]);
  }
  session_draw_poly(sk, pos, run, z, !solid, px);
}

/** The images of the line from \a a to the cursor \a b, dashed. */
static void session_draw_mode_line(
    const bContext *C, const SketchSession *session, const Sketch *sk, uint pos, const float2 &a, const float2 &b, float z, float px)
{
  SessionDrawGeom g;
  if (!session_draw_geom(C, session, sk, g)) {
    return;
  }
  const float2 sa = session_draw_snap(g, a, session->last_tol);
  const float2 sb = session_draw_snap(g, b, session->last_tol);
  for (int j = 1; j < g.images; j++) {
    const float2 pts[2] = {session_draw_map(g, j, sa), session_draw_map(g, j, sb)};
    session_draw_poly(sk, pos, Span<float2>(pts, 2), z, true, px);
  }
}

/** The mirror lines, the center or the step of the mode, faint and dashed, while a tool it acts
 * on is out. */
static void session_draw_mode_guides(const bContext *C, const SketchSession *session, const Sketch *sk, uint pos, float px)
{
  SessionDrawGeom g;
  if (!session_draw_mode_tool(session) || !session_draw_geom(C, session, sk, g)) {
    return;
  }
  const float col[4] = {0.55f, 0.75f, 1.0f, 0.55f};
  immUniformColor4fv(col);
  const float reach = px * 2000.0f;
  if (ELEM(g.mode, SKETCH_DRAW_MIRROR_X, SKETCH_DRAW_MIRROR_Y, SKETCH_DRAW_FOUR)) {
    for (int k = 0; k < (g.mode == SKETCH_DRAW_FOUR ? 2 : 1); k++) {
      const float2 pts[2] = {g.axis_o[k] - g.axis_d[k] * reach, g.axis_o[k] + g.axis_d[k] * reach};
      session_draw_poly(sk, pos, Span<float2>(pts, 2), 0.0f, true, px * 1.5f);
    }
  }
  else if (ELEM(g.mode, SKETCH_DRAW_HALF_TURN, SKETCH_DRAW_REVOLVE)) {
    /* Spokes from the center, one per copy. */
    const float len = px * 60.0f;
    for (int j = 0; j < g.images; j++) {
      const float ang = g.angle * float(j);
      const float2 pts[2] = {g.center, g.center + len * float2(std::cos(ang), std::sin(ang))};
      session_draw_poly(sk, pos, Span<float2>(pts, 2), 0.0f, true, px);
    }
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Pairs after drawing
 *
 * 33.5: a point of a curve drawn in a mode and its images are found again through the point
 * constraints that hold them, so a delete or an insert can take all of them.
 * \{ */

/** The point of entity \a ent, sub \a sub, for the point constraints; -1 when it is no point. */
static int session_draw_cons_point(const Sketch *sk, int ent, int sub)
{
  if (ent < 0 || ent >= sk->entities_num) {
    return -1;
  }
  const SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_POINT) {
    return e.p0;
  }
  if (e.type == SKETCH_ENT_LINE || e.type == SKETCH_ENT_ARC) {
    return sub == SKETCH_SUB_P0 ? e.p0 : sub == SKETCH_SUB_P1 ? e.p1 : sub == SKETCH_SUB_P2 ? e.p2 : -1;
  }
  return -1;
}

/** A point constraint between two points: symmetric about a line, turned, or stepped. */
static bool session_draw_is_pair(const SketchConstraint &c)
{
  return (c.type == SKETCH_CONS_SYMMETRIC && c.sub_a != SKETCH_SUB_BODY && c.sub_b != SKETCH_SUB_BODY) ||
         ELEM(c.type, SKETCH_CONS_POINT_ROTATE, SKETCH_CONS_POINT_TRANSLATE);
}

/** \a point and every point the point constraints tie to it, \a point first. */
static Vector<int> session_draw_group(const Sketch *sk, int point)
{
  Vector<int> out = {point};
  for (int k = 0; k < out.size(); k++) {
    for (int c = 0; c < sk->constraints_num; c++) {
      const SketchConstraint &con = sk->constraints[c];
      if (!session_draw_is_pair(con)) {
        continue;
      }
      const int a = session_draw_cons_point(sk, con.entity_a, con.sub_a);
      const int b = session_draw_cons_point(sk, con.entity_b, con.sub_b);
      if (a == out[k] && b >= 0) {
        out.append_non_duplicates(b);
      }
      else if (b == out[k] && a >= 0) {
        out.append_non_duplicates(a);
      }
    }
  }
  return out;
}

/** The point constraint from \a a to \a b, -1 when there is none. */
static int session_draw_pair_of(const Sketch *sk, int a, int b, bool *r_forward)
{
  for (int c = 0; c < sk->constraints_num; c++) {
    const SketchConstraint &con = sk->constraints[c];
    if (!session_draw_is_pair(con)) {
      continue;
    }
    const int pa = session_draw_cons_point(sk, con.entity_a, con.sub_a);
    const int pb = session_draw_cons_point(sk, con.entity_b, con.sub_b);
    if ((pa == a && pb == b) || (pa == b && pb == a)) {
      *r_forward = pa == a;
      return c;
    }
  }
  return -1;
}

/** The points of spline \a ent in curve order: its through points, or its controls. */
static Vector<int> session_draw_curve_points(const Sketch *sk, int ent)
{
  const SketchEntity &e = sk->entities[ent];
  if (e.flag & SKETCH_ENT_FIT) {
    return session_fit_points(sk, ent);
  }
  Vector<int> out;
  for (int k = 0; k < e.p1; k++) {
    out.append(sk->extra_pts[e.p0 + k]);
  }
  return out;
}

/** Some point of spline \a ent is held to another by a point constraint. */
static bool session_draw_paired_curve(const Sketch *sk, int ent)
{
  if (ent < 0 || ent >= sk->entities_num || sk->entities[ent].type != SKETCH_ENT_SPLINE ||
      !session_spline_ok(sk, sk->entities[ent]))
  {
    return false;
  }
  for (const int p : session_draw_curve_points(sk, ent)) {
    if (session_draw_group(sk, p).size() > 1) {
      return true;
    }
  }
  return false;
}

/** Where the point \a b of a pair constraint \a c is when its \a a is at \a at. */
static float2 session_draw_pair_map(const Sketch *sk, const SketchConstraint &c, bool forward, const float2 &at)
{
  const SketchEntity &ref = sk->entities[c._pad];
  if (c.type == SKETCH_CONS_SYMMETRIC) {
    const float2 o(sk->points[ref.p0].co);
    const float2 d = math::normalize(float2(sk->points[ref.p1].co) - o);
    return session_reflect(at, o, d);
  }
  if (c.type == SKETCH_CONS_POINT_ROTATE) {
    return session_turn(at, float2(sk->points[ref.p0].co), forward ? c.value : -c.value);
  }
  const float2 step = float2(sk->points[ref.p1].co) - float2(sk->points[ref.p0].co);
  return forward ? at + step : at - step;
}

/**
 * Put a point into curve \a ent at the cursor \a xy, and into every image of the span it falls in
 * (33.5). A control-point curve takes the point into its control polygon where it is nearest, so
 * the points it had keep their constraints; a curve through points as Alt+I does it.
 *
 * First every span is found and its new point placed, then the new points are held to each other,
 * and only then are the curves made again: that renumbers entities and points, so each curve is
 * found by where its points are. \return How many points were put in.
 */
static int session_draw_insert_paired(Sketch *sk, int ent, const float xy[2])
{
  SketchCurve c;
  if (!session_curve(sk, ent, c)) {
    return 0;
  }
  const bool fit = (sk->entities[ent].flag & SKETCH_ENT_FIT) != 0;
  const bool closed = (sk->entities[ent].flag & SKETCH_ENT_CYCLIC) != 0;
  double t = 0.0;
  BKE_sketch_curve_closest(c, double2(xy[0], xy[1]), false, &t);
  const float2 q = session_f2(c.eval(t));
  /* The span (a, b) of the curve's points the new point goes between. */
  const Vector<int> pts = session_draw_curve_points(sk, ent);
  const int n = int(pts.size());
  int at = -1;
  if (fit) {
    const Vector<double> params = session_fit_params(sk, ent);
    const double tt = closed ? t - std::floor(t) : t;
    at = 0;
    while (at < params.size() && params[at] < tt) {
      at++;
    }
    at = closed ? at % n : std::clamp(at, 1, n - 1);
  }
  else {
    float best = FLT_MAX;
    for (int k = 0; k < (closed ? n : n - 1); k++) {
      float cp[2];
      closest_to_line_segment_v2(cp, q, sk->points[pts[k]].co, sk->points[pts[(k + 1) % n]].co);
      const float d = len_v2v2(cp, q);
      if (d < best) {
        best = d;
        at = k + 1;
      }
    }
  }
  if (at < 0) {
    return 0;
  }
  struct Job {
    int a, b;
    float2 at;
    /** The job this one is the image of, and the constraint that maps that one's points here. */
    int parent;
    int cons;
    bool forward;
    int point = -1;
    float2 pa, pb;
  };
  Vector<Job> jobs = {{pts[(at - 1 + n) % n], pts[at % n], q, -1, -1, true}};
  Set<std::pair<int, int>> seen;
  for (int k = 0; k < jobs.size(); k++) {
    const Job job = jobs[k];
    const std::pair<int, int> key(std::min(job.a, job.b), std::max(job.a, job.b));
    if (seen.contains(key)) {
      jobs[k].a = -1;
      continue;
    }
    seen.add(key);
    /* Its images: each pair constraint that takes a to a' and b to b' alike. */
    for (int ci = 0; ci < sk->constraints_num; ci++) {
      const SketchConstraint &con = sk->constraints[ci];
      if (!session_draw_is_pair(con)) {
        continue;
      }
      const int pa = session_draw_cons_point(sk, con.entity_a, con.sub_a);
      const int pb = session_draw_cons_point(sk, con.entity_b, con.sub_b);
      if (pa != job.a && pb != job.a) {
        continue;
      }
      const bool fwd = pa == job.a;
      const int a2 = fwd ? pb : pa;
      for (int cj = 0; cj < sk->constraints_num; cj++) {
        const SketchConstraint &o = sk->constraints[cj];
        if (o.type != con.type || o._pad != con._pad || std::fabs(o.value - con.value) > 1.0e-6f ||
            !session_draw_is_pair(o))
        {
          continue;
        }
        const int oa = session_draw_cons_point(sk, o.entity_a, o.sub_a);
        const int ob = session_draw_cons_point(sk, o.entity_b, o.sub_b);
        if ((fwd ? oa : ob) != job.b) {
          continue;
        }
        jobs.append({a2, fwd ? ob : oa, session_draw_pair_map(sk, con, fwd, job.at), k, ci, fwd});
      }
    }
  }
  float z = 0.0f;
  bool as_3d = false;
  session_curve_lift(sk, ent, z, as_3d);
  /* New points, and each held to the one it is the image of. Nothing is removed yet. */
  for (Job &job : jobs) {
    if (job.a < 0) {
      continue;
    }
    job.pa = float2(sk->points[job.a].co);
    job.pb = float2(sk->points[job.b].co);
    job.point = session_add_point(sk, job.at.x, job.at.y, 0, z, as_3d);
  }
  for (const Job &job : jobs) {
    if (job.a < 0 || job.parent < 0 || jobs[job.parent].point < 0) {
      continue;
    }
    const SketchConstraint con = sk->constraints[job.cons];
    const int from = jobs[job.parent].point;
    const int ea = session_point_carrier(sk, job.forward ? from : job.point);
    const int eb = session_point_carrier(sk, job.forward ? job.point : from);
    const int id = session_add_constraint(sk, con.type, ea, eb, SKETCH_SUB_P0, SKETCH_SUB_P0, con.value, nullptr);
    sk->constraints[id]._pad = con._pad;
    sk->constraints[id].flag |= SKETCH_CONS_HIDDEN;
  }
  /* Into the curves. Every curve that takes a point is made again with all its new points at once,
   * and the old ones go together at the end: a delete before then would drop the new points not
   * on a curve yet. Nothing is renumbered until then. */
  Map<int, Vector<int>> by_curve;
  for (const int k : jobs.index_range()) {
    const Job &job = jobs[k];
    if (job.a < 0 || job.point < 0) {
      continue;
    }
    for (int i = 0; i < sk->entities_num; i++) {
      if (sk->entities[i].type != SKETCH_ENT_SPLINE || !session_spline_ok(sk, sk->entities[i])) {
        continue;
      }
      const Vector<int> cp = session_draw_curve_points(sk, i);
      const bool cyc = (sk->entities[i].flag & SKETCH_ENT_CYCLIC) != 0;
      const int m = int(cp.size());
      bool found = false;
      for (int j = 0; j < (cyc ? m : m - 1) && !found; j++) {
        const int u = cp[j], v = cp[(j + 1) % m];
        found = (u == job.a && v == job.b) || (u == job.b && v == job.a);
      }
      if (found) {
        by_curve.lookup_or_add_default(i).append(k);
        break;
      }
    }
  }
  int count = 0;
  Vector<int> gone;
  for (const auto item : by_curve.items()) {
    const int curve = item.key;
    const SketchEntity e = sk->entities[curve];
    const bool cyc = (e.flag & SKETCH_ENT_CYCLIC) != 0;
    const Vector<int> cp = session_draw_curve_points(sk, curve);
    const int m = int(cp.size());
    /* The curve's points with each new point between the two it goes between. */
    Vector<int> ids;
    int added = 0;
    for (int j = 0; j < m; j++) {
      ids.append(cp[j]);
      if (!cyc && j == m - 1) {
        break;
      }
      const int u = cp[j], v = cp[(j + 1) % m];
      for (const int k : item.value) {
        const Job &job = jobs[k];
        if ((u == job.a && v == job.b) || (u == job.b && v == job.a)) {
          ids.append(job.point);
          added++;
          break;
        }
      }
    }
    int made = -1;
    if (e.flag & SKETCH_ENT_FIT) {
      int h0 = -1, h1 = -1;
      if (!cyc) {
        session_fit_handles(sk, curve, h0, h1);
      }
      made = session_build_fit(sk, ids, cyc, h0, h1, z, as_3d);
    }
    else if (int(ids.size()) <= 64) {
      made = session_push_spline(sk, ids.data(), int(ids.size()), BKE_sketch_spline_order(e));
      sk->entities[made].flag |= e.flag & SKETCH_ENT_CYCLIC;
    }
    if (made < 0) {
      continue;
    }
    sk->entities[made].flag |= e.flag & SKETCH_ENT_CONSTRUCTION;
    session_pass_uid(sk, e.uid, made);
    gone.append(curve);
    session_spline_extras(sk, curve, gone);
    count += added;
  }
  session_delete_entities(sk, gone);
  return count;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Counts after drawing
 *
 * The copies of a repeated or revolved curve can be changed afterwards: pick the curve and type
 * how many (33.3, 33.4).
 * \{ */

/**
 * The structure of a curve drawn in the repeat or revolve mode: the points of copy 0 and the
 * constraint that steps a point to its next copy. False when \a ent is not such a curve.
 */
static bool session_draw_copies_of(const Sketch *sk, int ent, Vector<int> &r_first, int &r_copies, SketchConstraint &r_step)
{
  if (ent < 0 || ent >= sk->entities_num || sk->entities[ent].type != SKETCH_ENT_SPLINE ||
      !session_spline_ok(sk, sk->entities[ent]))
  {
    return false;
  }
  const Vector<int> pts = session_draw_curve_points(sk, ent);
  const int n = int(pts.size());
  /* The next copy of the first point tells how many points a copy has. */
  int m = -1;
  for (int c = 0; c < sk->constraints_num && m < 0; c++) {
    const SketchConstraint &con = sk->constraints[c];
    if (!ELEM(con.type, SKETCH_CONS_POINT_ROTATE, SKETCH_CONS_POINT_TRANSLATE) ||
        session_draw_cons_point(sk, con.entity_a, con.sub_a) != pts[0])
    {
      continue;
    }
    const int b = session_draw_cons_point(sk, con.entity_b, con.sub_b);
    const int at = int(pts.first_index_of_try(b));
    if (at > 0 && n % at == 0) {
      m = at;
      r_step = con;
    }
  }
  if (m <= 0) {
    return false;
  }
  for (int i = 0; i + m < n; i++) {
    bool forward = true;
    const int c = session_draw_pair_of(sk, pts[i], pts[i + m], &forward);
    if (c < 0 || !forward || sk->constraints[c].type != r_step.type || sk->constraints[c]._pad != r_step._pad) {
      return false;
    }
  }
  r_first.clear();
  for (int i = 0; i < m; i++) {
    r_first.append(pts[i]);
  }
  r_copies = n / m;
  return true;
}

/**
 * Curve \a ent made again with \a copies copies of its first copy. A revolved curve keeps going
 * round the full turn. \return The new spline, -1 when \a ent is no repeated or revolved curve.
 */
static int session_draw_recount(Sketch *sk, int ent, int copies)
{
  Vector<int> first;
  int old = 0;
  SketchConstraint step{};
  if (!session_draw_copies_of(sk, ent, first, old, step)) {
    return -1;
  }
  const SketchEntity e = sk->entities[ent];
  SessionDrawGeom g;
  g.mode = (step.type == SKETCH_CONS_POINT_ROTATE) ? SKETCH_DRAW_REVOLVE : SKETCH_DRAW_REPEAT;
  g.images = std::clamp(copies, 2, g.mode == SKETCH_DRAW_REVOLVE ? 64 : 32);
  if (g.mode == SKETCH_DRAW_REVOLVE) {
    g.center_ent = step._pad;
    g.center = float2(sk->points[sk->entities[step._pad].p0].co);
    g.angle = float(2.0 * M_PI) / float(g.images);
  }
  else {
    g.step_ent = step._pad;
    const SketchEntity &line = sk->entities[step._pad];
    g.step = float2(sk->points[line.p1].co) - float2(sk->points[line.p0].co);
  }
  const bool fit = (e.flag & SKETCH_ENT_FIT) != 0;
  const int made = session_draw_build(sk, g, first, fit, 0.0f);
  if (made < 0) {
    return -1;
  }
  sk->entities[made].flag |= e.flag & SKETCH_ENT_CONSTRUCTION;
  session_pass_uid(sk, e.uid, made);
  /* The old curve goes, and with it the points only it had: the old copies. */
  return session_replace_spline(sk, ent, made);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Commands
 * \{ */

static Vector<int> session_picks(const SketchSession *session, const Sketch *sk);
static IDProperty *session_group(Object *ob);
static IDProperty *session_group_copy(Object *ob);
static void session_group_restore(bContext *C, SketchSession *session, const IDProperty *state);
static void session_forget_picks(SketchSession *session);
static void session_num_reset(SketchSession *session);

/**
 * Alt+M and the drawing mode menu. A line picked when a mirror mode is set is the mirror line, a
 * point, circle or arc picked when a turning mode is set is the center, a line picked when the
 * repeat mode is set is the step. \return False when \a cmd is no drawing mode command.
 */
static bool session_run_draw_mode(bContext *C, SketchSession *session, Sketch *sk, int cmd)
{
  if (cmd < SKETCH_KM_DRAW_MODE || cmd > SKETCH_KM_DRAW_REVOLVE) {
    return false;
  }
  int mode = SKETCH_DRAW_PLAIN;
  if (cmd == SKETCH_KM_DRAW_MODE) {
    /* Plain, left-right, up-down, four-way, half turn, and round again; repeat and revolve are in
     * the menu, they need a count. */
    const int now = session_draw_mode(C);
    mode = (now >= SKETCH_DRAW_HALF_TURN) ? SKETCH_DRAW_PLAIN : now + 1;
  }
  else {
    mode = SKETCH_DRAW_PLAIN + (cmd - SKETCH_KM_DRAW_PLAIN);
  }
  session_draw_wm_set(C, "sketch_draw_mode", mode);
  session->draw_ref_uid = 0;
  session_draw_line_reset(session);
  const char *ref_note = "";
  /* Only what is picked: the line just drawn is no mirror line unless it is picked. */
  for (const int e : session->sel) {
    if (e < 0 || e >= sk->entities_num || (sk->entities[e].flag & SKETCH_ENT_DERIVED)) {
      continue;
    }
    const SketchEntity &pe = sk->entities[e];
    const bool line = pe.type == SKETCH_ENT_LINE;
    const bool center = ELEM(pe.type, SKETCH_ENT_POINT, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE);
    if (pe.uid > 0 && ((line && ELEM(mode, SKETCH_DRAW_MIRROR_X, SKETCH_DRAW_MIRROR_Y, SKETCH_DRAW_REPEAT)) ||
                       (center && ELEM(mode, SKETCH_DRAW_HALF_TURN, SKETCH_DRAW_REVOLVE))))
    {
      session->draw_ref_uid = pe.uid;
      ref_note = line ? (mode == SKETCH_DRAW_REPEAT ? "，步长取选中的线" : "，对称轴取选中的线") : "，中心取选中的";
      break;
    }
  }
  session->draw_count_armed = ELEM(mode, SKETCH_DRAW_REPEAT, SKETCH_DRAW_REVOLVE);
  session_num_reset(session);
  char note[256];
  if (mode == SKETCH_DRAW_PLAIN) {
    STRNCPY(note, "绘画模式：关（Alt+M 再开）");
  }
  else if (mode == SKETCH_DRAW_REPEAT) {
    SNPRINTF(note,
             "绘画模式：重复 %d 份%s。现在打数字改份数；落点时各份对应位置都有一个点",
             session_draw_repeat_count(C),
             session->draw_ref_uid > 0 ? ref_note : "，沿 X 间距 1（选一条线再设可当步长）");
  }
  else if (mode == SKETCH_DRAW_REVOLVE) {
    SNPRINTF(note,
             "绘画模式：旋转 %d 份%s。现在打数字改份数；画一份，各扇区跟着有",
             session_draw_revolve_count(C),
             session->draw_ref_uid > 0 ? ref_note : "，绕原点");
  }
  else {
    SNPRINTF(note,
             "绘画模式：%s%s。曲线工具、直线工具和手绘落点时同时放对应的点；Alt+M 换下一种",
             session_draw_mode_name(mode),
             ref_note);
  }
  session_note(session, note);
  return true;
}

/** A number typed right after the repeat or revolve mode was set: its count. */
static bool session_draw_count_number(bContext *C, SketchSession *session, float value)
{
  if (!session->draw_count_armed || session->phase != 0) {
    return false;
  }
  const int mode = session_draw_mode(C);
  if (!ELEM(mode, SKETCH_DRAW_REPEAT, SKETCH_DRAW_REVOLVE)) {
    session->draw_count_armed = false;
    return false;
  }
  const int count = std::clamp(int(std::lround(value)), 2, mode == SKETCH_DRAW_REVOLVE ? 64 : 32);
  session_draw_wm_set(C, mode == SKETCH_DRAW_REVOLVE ? "sketch_draw_revolve" : "sketch_draw_repeat", count);
  char note[128];
  SNPRINTF(note, "绘画模式：%s %d 份", session_draw_mode_name(mode), count);
  session_note(session, note);
  return true;
}

/**
 * A number typed with a repeated or revolved curve picked: that curve made again with so many
 * copies (33.3, 33.4). The keys of one number are one step: each one after the first goes back to
 * where the first started.
 */
static bool session_draw_recount_picked(bContext *C, SketchSession *session, Sketch *sk, float value)
{
  if (session->phase != 0 || session->active_cons >= 0) {
    return false;
  }
  int ent = -1;
  for (const int e : session_picks(session, sk)) {
    Vector<int> first;
    int copies = 0;
    SketchConstraint step{};
    if (session_draw_copies_of(sk, e, first, copies, step)) {
      ent = e;
      break;
    }
  }
  if (ent < 0) {
    return false;
  }
  const int uid = sk->entities[ent].uid;
  IDProperty *current = session_group_copy(session->ob);
  if (session->draw_after != nullptr && current != nullptr && uid == session->draw_recount_uid &&
      IDP_EqualsProperties(session->draw_after, current) && !session->undo.is_empty())
  {
    /* The next key of the same number: from the state before its first key. */
    IDProperty *before = session->undo.pop_last();
    session_group_restore(C, session, before);
    IDP_FreeProperty(before);
    Sketch *again = session_sketch(session->ob);
    if (again == nullptr) {
      if (current != nullptr) {
        IDP_FreeProperty(current);
      }
      return true;
    }
    const int e = session_ent_of_uid(again, uid);
    const bool done = e >= 0 && session_draw_recount(again, e, int(std::lround(value))) >= 0;
    if (done) {
      session->sel = {session_ent_of_uid(again, uid)};
      session_solve(C, session, again, true);
    }
    BKE_sketch_free(again);
  }
  else {
    const int made = session_draw_recount(sk, ent, int(std::lround(value)));
    if (made < 0) {
      if (current != nullptr) {
        IDP_FreeProperty(current);
      }
      session_note(session, "改份数没有做成（点太多）");
      return true;
    }
    session->sel = {made};
    session_solve(C, session, sk, true);
  }
  if (current != nullptr) {
    IDP_FreeProperty(current);
  }
  if (session->draw_after != nullptr) {
    IDP_FreeProperty(session->draw_after);
  }
  session->draw_after = session_group_copy(session->ob);
  session->draw_recount_uid = uid;
  if (!session->keep_status) {
    char note[96];
    SNPRINTF(note, "已改成 %d 份", std::max(int(std::lround(value)), 2));
    session_note(session, note);
  }
  return true;
}

/**
 * Delete with picked points of a curve drawn in a mode: their images go with them (33.5).
 * \a points are the picked points; \return How many points the curves lost, or -1 when none of
 * them has an image (the plain delete then runs).
 */
static int session_draw_delete_paired(Sketch *sk, Span<int> points, bool *r_too_few)
{
  *r_too_few = false;
  Vector<float2> where;
  for (const int p : points) {
    const Vector<int> group = session_draw_group(sk, p);
    if (group.size() < 2) {
      continue;
    }
    for (const int q : group) {
      bool fit = false;
      if (session_curve_of_point(sk, q, &fit) >= 0) {
        where.append_non_duplicates(float2(sk->points[q].co));
      }
    }
  }
  if (where.is_empty()) {
    return -1;
  }
  int done = 0;
  for (const float2 &co : where) {
    const int p = session_nearest_point(sk, co, 1.0e-6f);
    const int r = (p >= 0) ? session_curve_delete_point(sk, p) : -1;
    done += r >= 0;
    *r_too_few |= r == -2;
  }
  return done;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Freehand (34)
 *
 * and: hold the button and draw. The stroke is sampled on the sketch
 * plane, split at its sharp corners (`curve_fit_corners_detect_fl`), each piece fitted with a
 * clamped cubic B-spline by least squares with as few control points as keep it within a few
 * pixels, and the pieces joined into one control-point curve whose knots are full at the corners:
 * sharp there, smooth (C2) in between, and few points to drag.
 * \{ */

/** Add a stroke sample: at least \a gap from the last one. */
static void session_freehand_sample(SketchSession *session, const float xy[2], float gap)
{
  const float2 p(xy[0], xy[1]);
  if (session->free_pts.is_empty() || math::distance(session->free_pts.last(), p) > gap) {
    session->free_pts.append(p);
  }
}

/** The cubic B-spline of controls \a ctrl, clamped with even knots, or periodic. */
static void session_freehand_curve(Span<double2> ctrl, bool closed, SketchCurve &c)
{
  const int n = int(ctrl.size());
  c = SketchCurve();
  c.type = SKETCH_CURVE_SPLINE;
  c.degree = 3;
  c.cp = Vector<double2>(ctrl);
  if (closed) {
    for (int k = 0; k < 3; k++) {
      c.cp.append(ctrl[k]);
    }
    for (int k = 0; k < n + 7; k++) {
      c.knots.append(double(k - 3) / double(n));
    }
    c.periodic = true;
  }
  else {
    for (int k = 0; k < 4; k++) {
      c.knots.append(0.0);
    }
    for (int k = 1; k < n - 3; k++) {
      c.knots.append(double(k) / double(n - 3));
    }
    for (int k = 0; k < 4; k++) {
      c.knots.append(1.0);
    }
  }
  c.update();
}

/** Least squares cubic with as few controls as stay within \a err of \a pts. */
static bool session_freehand_fit_span(Span<float2> pts, bool closed, double err, Vector<double2> &r_ctrl)
{
  r_ctrl.clear();
  const int m = int(pts.size());
  Vector<double2> P;
  for (const float2 &p : pts) {
    P.append(double2(p.x, p.y));
  }
  /* Chord-length parameters; a closed span runs back to its first sample. */
  Vector<double> ts(m, 0.0);
  double total = 0.0;
  for (int i = 1; i < m; i++) {
    total += math::distance(P[i - 1], P[i]);
    ts[i] = total;
  }
  const double whole = total + (closed ? math::distance(P[m - 1], P[0]) : 0.0);
  if (whole <= 0.0) {
    return false;
  }
  for (double &t : ts) {
    t /= whole;
  }
  const int hi = std::min(m, 40);
  for (int n = 4; n <= hi; n++) {
    Vector<double2> ctrl;
    if (!session_fit_spline(P, ts, n, closed, ctrl)) {
      break;
    }
    SketchCurve c;
    session_freehand_curve(ctrl, closed, c);
    double worst = 0.0;
    for (int i = 0; i < m; i++) {
      worst = std::max(worst, math::distance(c.eval(c.t0 + ts[i] * (c.t1 - c.t0)), P[i]));
    }
    r_ctrl = ctrl;
    if (worst <= err) {
      break;
    }
  }
  return !r_ctrl.is_empty();
}

/**
 * The curve of a freehand stroke \a stroke: one control-point spline. \a first and \a last are
 * points its ends go on (a snapped end), or -1. In a drawing mode \a g, the corners are not kept:
 * the controls of one smooth fit become the drawn points of the mode's curve.
 * \return The spline, -1 when the stroke is too short or needs too many points.
 */
static int session_freehand_build(Sketch *sk,
                                  Span<float2> stroke,
                                  float tol,
                                  int first,
                                  int last,
                                  bool closed,
                                  SessionDrawGeom *g,
                                  float z,
                                  bool as_3d)
{
  Vector<float2> pts;
  for (const float2 &p : stroke) {
    if (pts.is_empty() || math::distance(pts.last(), p) > 1.0e-7f) {
      pts.append(p);
    }
  }
  if (session_idx_ok(sk, first) && !pts.is_empty()) {
    pts[0] = float2(sk->points[first].co);
  }
  if (session_idx_ok(sk, last) && !closed && pts.size() > 1) {
    pts.last() = float2(sk->points[last].co);
  }
  if (closed) {
    /* The samples back near the start are the closing gap, not a part of the curve. */
    while (pts.size() > 4 && math::distance(pts.last(), pts.first()) < tol * 0.25f) {
      pts.pop_last();
    }
  }
  float length = 0.0f;
  for (int i = 1; i < pts.size(); i++) {
    length += math::distance(pts[i - 1], pts[i]);
  }
  if (pts.size() < (closed ? 6 : 3) || length < tol) {
    return -1;
  }
  const double err = std::max(double(tol) * 0.3, 1.0e-6);
  if (g != nullptr) {
    /* A drawing mode: one smooth fit, its controls the drawn points. */
    Vector<double2> ctrl;
    if (!session_freehand_fit_span(pts, false, err, ctrl)) {
      return -1;
    }
    Vector<int> ids;
    for (int k = 0; k < ctrl.size(); k++) {
      ids.append((k == 0 && session_idx_ok(sk, first)) ?
                     first :
                     session_add_point(sk, float(ctrl[k].x), float(ctrl[k].y), 0, z, as_3d));
    }
    return session_draw_build(sk, *g, ids, false, tol);
  }
  /* Corners: where the stroke turns by more than about 72 degrees within a few snap distances. The
   * detector compares its threshold with half the turn, so this is a fifth of a half circle. */
  Vector<int> corners;
  {
    /* A closed stroke is looked at with the samples on both sides of its start, and a corner
     * counts once, where it falls within the loop itself. */
    const int n = int(pts.size());
    const int wrap = closed ? std::min(n, 16) : 0;
    Vector<float> flat;
    for (int i = -wrap; i < n + wrap; i++) {
      const float2 &p = pts[(i + n) % n];
      flat.append(p.x);
      flat.append(p.y);
    }
    uint *found = nullptr;
    uint found_len = 0;
    if (curve_fit_corners_detect_fl(flat.data(),
                                    uint(flat.size() / 2),
                                    2,
                                    tol * 0.5f,
                                    tol * 3.0f,
                                    16,
                                    float(M_PI) / 5.0f,
                                    &found,
                                    &found_len) == 0 &&
        found != nullptr)
    {
      /* The first and the last sample come back as corners too: they are not. */
      for (uint k = 1; k + 1 < found_len; k++) {
        const int c = int(found[k]) - wrap;
        if (closed ? (c < 0 || c >= n) : (c <= 0 || c >= n - 1)) {
          continue;
        }
        if (!corners.contains(c)) {
          corners.append(c);
        }
      }
      free(found);
    }
    std::sort(corners.begin(), corners.end());
  }
  if (closed && corners.is_empty()) {
    Vector<double2> ctrl;
    if (!session_freehand_fit_span(pts, true, err, ctrl) || ctrl.size() > 64) {
      return -1;
    }
    Vector<int> ids;
    for (const double2 &q : ctrl) {
      ids.append(session_add_point(sk, float(q.x), float(q.y), 0, z, as_3d));
    }
    const int made = session_push_spline(sk, ids.data(), int(ids.size()), 4);
    sk->entities[made].flag |= SKETCH_ENT_CYCLIC;
    return made;
  }
  /* Open pieces from corner to corner; a closed stroke starts at its first corner and comes back
   * to it. */
  Vector<Vector<float2>> spans;
  {
    Vector<float2> run(pts);
    Vector<int> cut;
    if (closed) {
      const int n = int(pts.size());
      const int start = corners[0];
      run.clear();
      for (int i = 0; i <= n; i++) {
        run.append(pts[(start + i) % n]);
      }
      for (const int c : corners) {
        cut.append((c - start + n) % n);
      }
      cut.append(n);
    }
    else {
      cut.append(0);
      cut.extend(corners);
      cut.append(int(pts.size()) - 1);
    }
    for (int s = 0; s + 1 < cut.size(); s++) {
      if (cut[s + 1] > cut[s]) {
        spans.append(Vector<float2>(run.as_span().slice(cut[s], cut[s + 1] - cut[s] + 1)));
      }
    }
  }
  float whole = 0.0f;
  Vector<float> lengths;
  for (const Vector<float2> &span : spans) {
    float l = 0.0f;
    for (int i = 1; i < span.size(); i++) {
      l += math::distance(span[i - 1], span[i]);
    }
    lengths.append(l);
    whole += l;
  }
  /* Each piece as a clamped cubic, joined at the corners with the knot there three times: C0, so
   * the corner stays sharp. Open: one clamped spline. Closed: one periodic spline whose period
   * starts at the first corner. */
  Vector<double2> all;
  Vector<float> inner;
  float at = 0.0f;
  for (int s = 0; s < spans.size(); s++) {
    Vector<double2> ctrl;
    if (spans[s].size() < 4 || !session_freehand_fit_span(spans[s], false, err, ctrl)) {
      /* A short piece between two corners: a straight cubic. */
      const double2 a(spans[s].first().x, spans[s].first().y);
      const double2 b(spans[s].last().x, spans[s].last().y);
      ctrl = {a, a + (b - a) / 3.0, a + (b - a) * (2.0 / 3.0), b};
    }
    const float a0 = at / std::max(whole, 1.0e-9f);
    at += lengths[s];
    const float a1 = (s + 1 == spans.size()) ? 1.0f : at / std::max(whole, 1.0e-9f);
    const int n = int(ctrl.size());
    if (s > 0 || closed) {
      /* The corner the piece starts at. */
      for (int k = 0; k < 3; k++) {
        inner.append(a0);
      }
    }
    for (int k = 1; k < n - 3; k++) {
      inner.append(a0 + (a1 - a0) * float(k) / float(n - 3));
    }
    for (int k = all.is_empty() ? 0 : 1; k < n; k++) {
      all.append(ctrl[k]);
    }
  }
  if (closed) {
    /* The last control is the first corner again. */
    all.pop_last();
  }
  const int n = int(all.size());
  if (n < 4 || n > 64) {
    return -1;
  }
  if (closed) {
    /* One period's knots, u[0..n]. A periodic cubic passes through control 2 at a triple knot at
     * its start, so the controls turn by two to put the first corner there. */
    Vector<float> u(inner);
    u.append(1.0f);
    if (u.size() != n + 1) {
      return -1;
    }
    Vector<int> ids(n);
    for (int i = 0; i < n; i++) {
      ids[(i + 2) % n] = session_add_point(sk, float(all[i].x), float(all[i].y), 0, z, as_3d);
    }
    const int made = session_push_spline(sk, ids.data(), n, 4);
    sk->entities[made].flag |= SKETCH_ENT_CYCLIC;
    sk->entities[made].p2 = session_push_knots(sk, n + 1, u.data());
    return made;
  }
  Vector<float> knots = {0.0f, 0.0f, 0.0f, 0.0f};
  knots.extend(inner);
  for (int k = 0; k < 4; k++) {
    knots.append(1.0f);
  }
  Vector<int> ids;
  for (int k = 0; k < n; k++) {
    if (k == 0 && session_idx_ok(sk, first)) {
      ids.append(first);
    }
    else if (k == n - 1 && session_idx_ok(sk, last)) {
      ids.append(last);
    }
    else {
      ids.append(session_add_point(sk, float(all[k].x), float(all[k].y), 0, z, as_3d));
    }
  }
  const int made = session_push_spline(sk, ids.data(), n, 4);
  if (spans.size() > 1 && int(knots.size()) == n + 4) {
    sk->entities[made].p2 = session_push_knots(sk, int(knots.size()), knots.data());
  }
  return made;
}


/** The button went down with the freehand tool: the stroke starts, on an end point it snapped to. */
static void session_freehand_begin(SketchSession *session, const Sketch *sk, const float raw[2])
{
  session->free_pts.clear();
  session->free_first = -1;
  float2 at(raw[0], raw[1]);
  if (session->snap_kind == SKETCH_SNAP_END) {
    session->free_first = session_nearest_point(sk, session->hover, 1.0e-5f);
    if (session->free_first >= 0) {
      at = float2(sk->points[session->free_first].co);
    }
  }
  session->free_pts.append(at);
  session->free_z = session->use_3d ? session->hover_z : 0.0f;
  session->phase = 1;
}

/** The button came up: the stroke becomes a curve. */
static void session_freehand_finish(bContext *C, SketchSession *session, Sketch *sk, const float raw[2], float tol)
{
  session_freehand_sample(session, raw, tol * 0.01f);
  int last = -1;
  if (session->snap_kind == SKETCH_SNAP_END) {
    last = session_nearest_point(sk, session->hover, 1.0e-5f);
  }
  const Vector<float2> stroke = session->free_pts;
  const int first = session->free_first;
  float run = 0.0f;
  for (int i = 1; i < stroke.size(); i++) {
    run += math::distance(stroke[i - 1], stroke[i]);
  }
  /* Let go near where it started, on nothing else: a closed curve. */
  const bool back = stroke.size() > 6 && run > tol * 6.0f && math::distance(stroke.first(), stroke.last()) < tol;
  const bool closed = back && (last < 0 || last == first);
  if (closed || last == first) {
    last = -1;
  }
  session->free_pts.clear();
  session->free_first = -1;
  session->phase = 0;
  session->anchor = -1;
  SessionDrawGeom g;
  const bool mode = session_draw_geom(C, session, sk, g);
  const int made = session_freehand_build(sk,
                                          stroke,
                                          tol,
                                          closed ? -1 : first,
                                          last,
                                          closed && !mode,
                                          mode ? &g : nullptr,
                                          session->free_z,
                                          session->use_3d);
  if (made < 0) {
    session_note(session, "手绘：拖得太短，或者要的点太多（最多 64 个）");
    return;
  }
  const int controls = sk->entities[made].p1;
  session->active_line = made;
  session_solve(C, session, sk, true);
  if (!session->keep_status) {
    char note[160];
    SNPRINTF(note, "已画出控制点曲线（%d 个控制点%s）。拖控制点改形状", controls, closed && !mode ? "，闭合" : "");
    session_note(session, note);
  }
}

/** The stroke so far, and its images in a drawing mode, dashed. */
static void session_draw_freehand(const bContext *C, const SketchSession *session, const Sketch *sk, uint pos, float px)
{
  if (session->tool != SKETCH_TOOL_FREEHAND || session->phase != 1 || session->free_pts.size() < 2) {
    return;
  }
  const float col[3] = {1.0f, 0.65f, 0.2f};
  immUniformColor3fv(col);
  session_draw_poly(sk, pos, session->free_pts, session->free_z, false, px);
  SessionDrawGeom g;
  if (!session_draw_geom(C, session, sk, g)) {
    return;
  }
  Vector<float2> img;
  for (int j = 1; j < g.images; j++) {
    img.clear();
    for (const float2 &p : session->free_pts) {
      img.append(session_draw_map(g, j, p));
    }
    session_draw_poly(sk, pos, img, session->free_z, true, px);
  }
}

/** \} */
