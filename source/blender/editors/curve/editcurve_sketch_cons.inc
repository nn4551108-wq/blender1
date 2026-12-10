/* Constraints shown in the view: small glyph badges next to
 * the curves they hold, a dot on coincident points, and dimensions drawn as dimension lines with
 * the value on them. Included inside namespace blender from `editcurve_sketch_session.inc`.
 *
 * #session_cons_layout places every mark in region pixels. Drawing and picking both use it, so
 * what is under the cursor is what is drawn there. */

/* In `editcurve_sketch_ux.inc`. */
static int session_delete_entities(Sketch *sk, Span<int> targets);

/** Glyph badges and coincident dots. */
static bool sketch_show_constraints = true;
/** Dimensions. Hidden ones still show on a picked curve and while their value box is open. */
static bool sketch_show_dimensions = true;

/** How a reference dimension — a size read off the geometry — is drawn. Kept in the window manager
 * as `sketch_ref_style`, so the display menu can show it and it outlives the session. */
enum {
  /** Parentheses and gray text only, as before this had its own look. */
  SKETCH_REF_PLAIN = 0,
  /** Dashed dimension line, open arrowheads and an unfilled value field. */
  SKETCH_REF_DASHED = 1,
  /** Dashed, and an unfilled field that fades until the cursor is on it. */
  SKETCH_REF_FADED = 2,
};

static int session_ref_style(const bContext *C)
{
  const wmWindowManager *wm = CTX_wm_manager(C);
  const IDProperty *props = (wm != nullptr) ? wm->id.properties : nullptr;
  const IDProperty *style = props ? IDP_GetPropertyFromGroup(props, "sketch_ref_style") : nullptr;
  if (style == nullptr || style->type != IDP_INT) {
    return SKETCH_REF_DASHED;
  }
  return std::clamp(IDP_int_get(style), int(SKETCH_REF_PLAIN), int(SKETCH_REF_FADED));
}

enum {
  CONS_MARK_ICON = 0,
  CONS_MARK_DOT = 1,
  /** Value text at #ConsMark.at, with a dimension drawn from the fields below. */
  CONS_MARK_DIM = 2,
};

enum {
  CONS_DIM_TEXT = 0,
  /** Between #a and #b, the dimension line from #a2 to #b2. */
  CONS_DIM_ALIGNED = 1,
  /** From the center #a out through the rim point #b. */
  CONS_DIM_RADIUS = 2,
  /** Arc around #a from #ang0 to #ang1 at radius #r. */
  CONS_DIM_ANGLE = 3,
};

struct ConsMark {
  int cons = -1;
  int kind = CONS_MARK_ICON;
  /** Constraint type, which glyph an icon draws. */
  int glyph = 0;
  float2 at = float2(0.0f);
  int dim = CONS_DIM_TEXT;
  float2 a = float2(0.0f), b = float2(0.0f), a2 = float2(0.0f), b2 = float2(0.0f);
  float r = 0.0f, ang0 = 0.0f, ang1 = 0.0f;
  char text[64] = {};
  /** Half size of the box a click has to land in. */
  float2 half = float2(9.0f);
};

static bool cons_project(ARegion *region, const Sketch *sk, const float xy[2], float z, float2 &r_px)
{
  float w[3], s[2];
  session_local_to_world(sk, xy[0], xy[1], z, w);
  if (ED_view3d_project_float_global(region, w, s, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK) {
    return false;
  }
  r_px = float2(s[0], s[1]);
  return true;
}

static bool cons_point_px(ARegion *region, const Sketch *sk, int p, float2 &r_px)
{
  return session_idx_ok(sk, p) &&
         cons_project(region, sk, sk->points[p].co, session_point_local_z(sk->points[p]), r_px);
}

/** The point a constraint side names: the point of a point entity, else an end or the center. */
static int cons_sub_point(const Sketch *sk, int ent, int sub)
{
  if (ent < 0 || ent >= sk->entities_num) {
    return -1;
  }
  const SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_POINT) {
    return e.p0;
  }
  switch (sub) {
    case SKETCH_SUB_P0:
      return e.p0;
    case SKETCH_SUB_P1:
      return e.p1;
    case SKETCH_SUB_P2:
      return e.p2;
    default:
      return -1;
  }
}

static bool cons_is_curve(const Sketch *sk, int ent)
{
  return ent >= 0 && ent < sk->entities_num &&
         ELEM(sk->entities[ent].type, SKETCH_ENT_LINE, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE);
}

static float2 cons_perp(const float2 &d)
{
  return float2(-d.y, d.x);
}

/**
 * Where the badges of a curve start and which way the next one goes: beside the middle of a line,
 * on the side toward the middle of the sketch (dimensions go on the other side), or above an arc.
 */
static bool cons_curve_slot_base(ARegion *region,
                                 const Sketch *sk,
                                 int ent,
                                 const float2 &centroid,
                                 float2 &r_base,
                                 float2 &r_step)
{
  const SketchEntity &e = sk->entities[ent];
  const float px = UI_SCALE_FAC;
  if (e.type == SKETCH_ENT_LINE) {
    float2 a, b;
    if (!cons_point_px(region, sk, e.p0, a) || !cons_point_px(region, sk, e.p1, b)) {
      return false;
    }
    const float2 d = b - a;
    const float len = math::length(d);
    const float2 t = (len > 1.0f) ? d / len : float2(1.0f, 0.0f);
    float2 n = cons_perp(t);
    const float2 mid = (a + b) * 0.5f;
    if (math::dot(centroid - mid, n) < 0.0f) {
      n = -n;
    }
    r_base = mid + n * (15.0f * px);
    r_step = t * (20.0f * px);
    return true;
  }
  if (ELEM(e.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE) && session_idx_ok(sk, e.p0)) {
    const float *c = sk->points[e.p0].co;
    const float z = session_point_local_z(sk->points[e.p0]);
    float ang = 0.5f * float(M_PI);
    if (e.type == SKETCH_ENT_ARC && session_idx_ok(sk, e.p1) && session_idx_ok(sk, e.p2)) {
      ang = std::atan2(sk->points[e.p1].co[1] - c[1], sk->points[e.p1].co[0] - c[0]) + 0.5f * e.sweep;
    }
    const float rad = std::max(e.radius, 0.0f);
    const float rim_xy[2] = {c[0] + std::cos(ang) * rad, c[1] + std::sin(ang) * rad};
    float2 center, rim;
    if (!cons_project(region, sk, c, z, center) || !cons_project(region, sk, rim_xy, z, rim)) {
      return false;
    }
    float2 out = rim - center;
    const float len = math::length(out);
    out = (len > 1.0f) ? out / len : float2(0.0f, 1.0f);
    r_base = rim + out * (15.0f * px);
    r_step = -cons_perp(out) * (20.0f * px);
    return true;
  }
  return false;
}

/** An aligned dimension between two pixel points, its line \a offset pixels off to the outside. */
static bool cons_aligned(ConsMark &m, const float2 &a, const float2 &b, const float2 &centroid, float offset)
{
  const float2 d = b - a;
  const float len = math::length(d);
  if (len < 4.0f) {
    return false;
  }
  float2 n = cons_perp(d / len);
  const float2 mid = (a + b) * 0.5f;
  if (math::dot(mid - centroid, n) < 0.0f) {
    n = -n;
  }
  m.dim = CONS_DIM_ALIGNED;
  m.a = a;
  m.b = b;
  m.a2 = a + n * offset;
  m.b2 = b + n * offset;
  m.at = (m.a2 + m.b2) * 0.5f;
  return true;
}

/** A leader from the center out through the rim: at 45 degrees on a circle, the middle of an arc. */
static bool cons_layout_radius(ARegion *region, const Sketch *sk, const SketchConstraint &c, ConsMark &m)
{
  const float px = UI_SCALE_FAC;
  const SketchEntity &e = sk->entities[c.entity_a];
  if (e.type != SKETCH_ENT_ARC || !session_idx_ok(sk, e.p0)) {
    return false;
  }
  const float *o = sk->points[e.p0].co;
  const float z = session_point_local_z(sk->points[e.p0]);
  float ang = 0.25f * float(M_PI);
  if (session_idx_ok(sk, e.p1) && session_idx_ok(sk, e.p2)) {
    ang = std::atan2(sk->points[e.p1].co[1] - o[1], sk->points[e.p1].co[0] - o[0]) + 0.5f * e.sweep;
  }
  const float rad = std::max(e.radius, 0.0f);
  const float rim_xy[2] = {o[0] + std::cos(ang) * rad, o[1] + std::sin(ang) * rad};
  float2 cpx, rpx;
  if (!cons_project(region, sk, o, z, cpx) || !cons_project(region, sk, rim_xy, z, rpx)) {
    return false;
  }
  const float2 d = rpx - cpx;
  const float len = math::length(d);
  if (len < 4.0f) {
    return false;
  }
  m.dim = CONS_DIM_RADIUS;
  m.a = cpx;
  m.b = rpx;
  char value[48];
  STRNCPY(value, m.text);
  SNPRINTF(m.text, "%s %s", (c.flag & SKETCH_CONS_DIAMETER) ? "⌀" : "R", value);
  /* The label starts past the rim along the leader, whichever way the leader points. */
  const int font = BLF_default();
  BLF_size(font, 12.0f * px);
  const float2 u = d / len;
  const float2 half(0.5f * BLF_width(font, m.text, strlen(m.text)) + 4.0f * px, 8.0f * px);
  const float reach = std::fabs(u.x) * half.x + std::fabs(u.y) * half.y;
  m.at = rpx + u * (reach + 10.0f * px);
  return true;
}

static void cons_layout_distance(ARegion *region,
                                 const Sketch *sk,
                                 const SketchConstraint &c,
                                 const float2 &centroid,
                                 ConsMark &m)
{
  const float px = UI_SCALE_FAC;
  const int pa = cons_sub_point(sk, c.entity_a, c.sub_a);
  const int pb = cons_sub_point(sk, c.entity_b, c.sub_b);
  float2 a, b;
  if (pa >= 0 && pb >= 0 && pa != pb && cons_point_px(region, sk, pa, a) &&
      cons_point_px(region, sk, pb, b))
  {
    /* A radius: one end is the center of the arc or circle the constraint is on. */
    for (const int ent : {c.entity_a, c.entity_b}) {
      if (ent < 0 || ent >= sk->entities_num || sk->entities[ent].type != SKETCH_ENT_ARC) {
        continue;
      }
      const int center = sk->entities[ent].p0;
      if (center != pa && center != pb) {
        continue;
      }
      const float2 cpx = (center == pa) ? a : b;
      const float2 rpx = (center == pa) ? b : a;
      const float2 d = rpx - cpx;
      const float len = math::length(d);
      if (len < 4.0f) {
        break;
      }
      m.dim = CONS_DIM_RADIUS;
      m.a = cpx;
      m.b = rpx;
      char value[48];
      STRNCPY(value, m.text);
      SNPRINTF(m.text, "R %s", value);
      /* The label starts past the rim along the leader, whichever way the leader points. */
      const int font = BLF_default();
      BLF_size(font, 12.0f * px);
      const float2 u = d / len;
      const float2 half(0.5f * BLF_width(font, m.text, strlen(m.text)) + 4.0f * px, 8.0f * px);
      const float reach = std::fabs(u.x) * half.x + std::fabs(u.y) * half.y;
      m.at = rpx + u * (reach + 10.0f * px);
      return;
    }
    if (c.flag & (SKETCH_CONS_ALONG_X | SKETCH_CONS_ALONG_Y)) {
      /* Horizontal or vertical between two points: from the first to the corner level with it. */
      const bool along_x = c.flag & SKETCH_CONS_ALONG_X;
      const float corner[2] = {along_x ? sk->points[pb].co[0] : sk->points[pa].co[0],
                               along_x ? sk->points[pa].co[1] : sk->points[pb].co[1]};
      float2 qpx;
      if (cons_project(region, sk, corner, session_point_local_z(sk->points[pa]), qpx) &&
          cons_aligned(m, a, qpx, centroid, 24.0f * px))
      {
        return;
      }
    }
    /* A length of one line, or between two points: aligned, beside the outer side. */
    else if (cons_aligned(m, a, b, centroid, 24.0f * px)) {
      return;
    }
  }
  /* A point to a line: the dimension runs along the perpendicular. */
  if (pa >= 0 && c.sub_b == SKETCH_SUB_BODY && c.entity_b >= 0 && c.entity_b < sk->entities_num &&
      sk->entities[c.entity_b].type == SKETCH_ENT_LINE)
  {
    const SketchEntity &ln = sk->entities[c.entity_b];
    if (session_idx_ok(sk, ln.p0) && session_idx_ok(sk, ln.p1) && session_idx_ok(sk, pa)) {
      const float *l0 = sk->points[ln.p0].co;
      const float *l1 = sk->points[ln.p1].co;
      const float *p = sk->points[pa].co;
      const float dx = l1[0] - l0[0];
      const float dy = l1[1] - l0[1];
      const float len2 = dx * dx + dy * dy;
      if (len2 > 1.0e-12f) {
        const float t = ((p[0] - l0[0]) * dx + (p[1] - l0[1]) * dy) / len2;
        const float foot[2] = {l0[0] + dx * t, l0[1] + dy * t};
        float2 fpx;
        if (cons_point_px(region, sk, pa, a) &&
            cons_project(region, sk, foot, session_point_local_z(sk->points[pa]), fpx) &&
            cons_aligned(m, a, fpx, centroid, 0.0f))
        {
          return;
        }
      }
    }
  }
  /* A point to an ellipse, a conic or a spline: along the perpendicular to its foot. */
  const bool a_body = c.sub_a == SKETCH_SUB_BODY;
  const int body = a_body ? c.entity_a : c.entity_b;
  const int ppt = a_body ? pb : pa;
  if ((c.sub_a == SKETCH_SUB_BODY) != (c.sub_b == SKETCH_SUB_BODY) && session_idx_ok(sk, ppt) && body >= 0 &&
      body < sk->entities_num &&
      ELEM(sk->entities[body].type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC, SKETCH_ENT_SPLINE))
  {
    SketchCurve sc;
    double t = 0.0;
    if (BKE_sketch_curve_build(sk, body, sc)) {
      BKE_sketch_curve_closest(sc, double2(sk->points[ppt].co[0], sk->points[ppt].co[1]), false, &t);
      const double2 f = sc.eval(t);
      const float foot[2] = {float(f.x), float(f.y)};
      float2 ppx, fpx;
      if (cons_point_px(region, sk, ppt, ppx) &&
          cons_project(region, sk, foot, session_point_local_z(sk->points[ppt]), fpx) &&
          cons_aligned(m, ppx, fpx, centroid, 0.0f))
      {
        return;
      }
    }
  }
  /* Anything else: the value beside the first entity. */
  float xy[2];
  float2 at;
  if (session_constraint_anchor(sk, c.entity_a, xy) && cons_project(region, sk, xy, 0.0f, at)) {
    m.at = at + float2(10.0f, 12.0f) * px;
  }
}

static bool cons_line_px(ARegion *region, const Sketch *sk, int ent, float2 &r_a, float2 &r_b)
{
  if (ent < 0 || ent >= sk->entities_num || sk->entities[ent].type != SKETCH_ENT_LINE) {
    return false;
  }
  const SketchEntity &e = sk->entities[ent];
  return cons_point_px(region, sk, e.p0, r_a) && cons_point_px(region, sk, e.p1, r_b);
}

static bool cons_layout_angle(ARegion *region, const Sketch *sk, const SketchConstraint &c, ConsMark &m)
{
  const float px = UI_SCALE_FAC;
  float2 a0, a1;
  if (c.entity_b < 0 && c.entity_a >= 0 && c.entity_a < sk->entities_num &&
      sk->entities[c.entity_a].type == SKETCH_ENT_SPLINE)
  {
    /* A spline's end direction: from the X axis to its tangent, at that end. */
    SketchCurve sc;
    if (!BKE_sketch_curve_build(sk, c.entity_a, sc)) {
      return false;
    }
    const double te = (c.sub_a == SKETCH_SUB_P1) ? sc.t1 : sc.t0;
    const double2 p = sc.eval(te);
    const double2 d = math::normalize(sc.tangent(te)) * std::max(sc.length * 0.1, 1.0e-6);
    const float end_xy[2] = {float(p.x), float(p.y)};
    const float x_xy[2] = {float(p.x + math::length(d)), float(p.y)};
    const float tan_xy[2] = {float(p.x + d.x), float(p.y + d.y)};
    float2 vertex, xpx, tpx;
    if (!cons_project(region, sk, end_xy, 0.0f, vertex) || !cons_project(region, sk, x_xy, 0.0f, xpx) ||
        !cons_project(region, sk, tan_xy, 0.0f, tpx))
    {
      return false;
    }
    const float2 da = xpx - vertex, db = tpx - vertex;
    if (math::length(da) < 1.0f || math::length(db) < 1.0f) {
      return false;
    }
    const float ang0 = std::atan2(da.y, da.x);
    float sweep = std::atan2(db.y, db.x) - ang0;
    while (sweep > float(M_PI)) {
      sweep -= 2.0f * float(M_PI);
    }
    while (sweep < -float(M_PI)) {
      sweep += 2.0f * float(M_PI);
    }
    m.dim = CONS_DIM_ANGLE;
    m.a = vertex;
    m.r = 34.0f * px;
    m.ang0 = ang0;
    m.ang1 = ang0 + sweep;
    const float mid = ang0 + 0.5f * sweep;
    m.at = vertex + float2(std::cos(mid), std::sin(mid)) * (m.r + 16.0f * px);
    return true;
  }
  if (!cons_line_px(region, sk, c.entity_a, a0, a1)) {
    return false;
  }
  float2 vertex, da, db;
  float2 b0, b1;
  if (c.entity_b < 0) {
    /* From the sketch X axis, at the start of the line. */
    const SketchEntity &e = sk->entities[c.entity_a];
    const float tip[2] = {sk->points[e.p0].co[0] + 1.0f, sk->points[e.p0].co[1]};
    float2 tip_px;
    if (!cons_project(region, sk, tip, session_point_local_z(sk->points[e.p0]), tip_px)) {
      return false;
    }
    vertex = a0;
    da = tip_px - a0;
    db = a1 - a0;
  }
  else if (cons_line_px(region, sk, c.entity_b, b0, b1)) {
    const float2 ta = a1 - a0;
    const float2 tb = b1 - b0;
    const float den = ta.x * tb.y - ta.y * tb.x;
    if (std::fabs(den) < 1.0e-6f) {
      return false;
    }
    const float2 o = b0 - a0;
    const float s = (o.x * tb.y - o.y * tb.x) / den;
    vertex = a0 + ta * s;
    if (c.flag & SKETCH_CONS_ANGLE_SECTOR_SET) {
      da = (c.flag & SKETCH_CONS_ANGLE_RAY_A_REVERSE) ? a0 - a1 : a1 - a0;
      db = (c.flag & SKETCH_CONS_ANGLE_RAY_B_REVERSE) ? b0 - b1 : b1 - b0;
    }
    else {
      /* Old dimensions have no stored sector; keep their endpoint-based placement. */
      da = (math::distance_squared(a0, vertex) > math::distance_squared(a1, vertex)) ? a0 - vertex :
                                                                                       a1 - vertex;
      db = (math::distance_squared(b0, vertex) > math::distance_squared(b1, vertex)) ? b0 - vertex :
                                                                                       b1 - vertex;
    }
  }
  else {
    return false;
  }
  if (math::length(da) < 1.0f || math::length(db) < 1.0f) {
    return false;
  }
  float ang0 = std::atan2(da.y, da.x);
  float ang1 = std::atan2(db.y, db.x);
  float sweep = ang1 - ang0;
  while (sweep > float(M_PI)) {
    sweep -= 2.0f * float(M_PI);
  }
  while (sweep < -float(M_PI)) {
    sweep += 2.0f * float(M_PI);
  }
  m.dim = CONS_DIM_ANGLE;
  m.a = vertex;
  m.r = 34.0f * px;
  m.ang0 = ang0;
  m.ang1 = ang0 + sweep;
  const float mid = ang0 + 0.5f * sweep;
  m.at = vertex + float2(std::cos(mid), std::sin(mid)) * (m.r + 16.0f * px);
  return true;
}

/** A dimension that shows while dimensions are hidden: picked, its box open, or on a picked curve. */
static bool cons_dim_forced(const Sketch *sk, int ci)
{
  const SketchSession *session = session_live;
  if (session == nullptr) {
    return false;
  }
  if (ci == session->active_cons || ci == session->edit_cons || ci == session->hover_cons ||
      session->blocked_cons.contains(ci))
  {
    return true;
  }
  const SketchConstraint &c = sk->constraints[ci];
  for (const int ent : session->sel) {
    if (ent >= 0 && (ent == c.entity_a || ent == c.entity_b)) {
      return true;
    }
  }
  return false;
}

/** Every mark of the sketch in region pixels. */
static void session_cons_layout(const bContext *C, ARegion *region, const Sketch *sk, Vector<ConsMark> &r_marks)
{
  r_marks.clear();
  if (region == nullptr || sk == nullptr || sk->constraints_num <= 0) {
    return;
  }
  const float px = UI_SCALE_FAC;
  /* The middle of the sketch on screen tells inside from outside. */
  float2 centroid(0.0f);
  int counted = 0;
  for (int i = 0; i < sk->points_num; i++) {
    float2 p;
    if (!(sk->points[i].flag & SKETCH_POINT_REF) && cons_point_px(region, sk, i, p)) {
      centroid += p;
      counted++;
    }
  }
  if (counted > 0) {
    centroid /= float(counted);
  }
  Vector<int> ent_slots(sk->entities_num, 0);
  Vector<int> pt_slots(sk->points_num, 0);

  auto add_icon_on = [&](int cons, int type, int ent) {
    if (!sketch_show_constraints || !cons_is_curve(sk, ent)) {
      return;
    }
    float2 base, step;
    if (!cons_curve_slot_base(region, sk, ent, centroid, base, step)) {
      return;
    }
    ConsMark m;
    m.cons = cons;
    m.kind = CONS_MARK_ICON;
    m.glyph = type;
    m.at = base + step * float(ent_slots[ent]++);
    m.half = float2(9.0f * px);
    r_marks.append(m);
  };
  auto add_at_point = [&](int cons, int type, int point, int kind) {
    if (!sketch_show_constraints) {
      return;
    }
    float2 p;
    if (!cons_point_px(region, sk, point, p)) {
      return;
    }
    ConsMark m;
    m.cons = cons;
    m.kind = kind;
    m.glyph = type;
    const int slot = pt_slots[point]++;
    if (kind == CONS_MARK_DOT) {
      /* All coincident marks of a point share the one dot. */
      if (slot > 0) {
        return;
      }
      m.at = p;
      m.half = float2(6.0f * px);
    }
    else {
      m.at = p + float2(14.0f + 20.0f * float(slot), 14.0f) * px;
      m.half = float2(9.0f * px);
    }
    r_marks.append(m);
  };

  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.flag & (SKETCH_CONS_GENERATED | SKETCH_CONS_HIDDEN)) {
      continue;
    }
    /* A size or a glyph on a hidden curve (C8) is hidden with it. */
    auto hidden = [&](int ent) {
      return ent >= 0 && ent < sk->entities_num && (sk->entities[ent].flag & SKETCH_ENT_HIDDEN);
    };
    if (hidden(c.entity_a) || hidden(c.entity_b)) {
      continue;
    }
    switch (c.type) {
      case SKETCH_CONS_HORIZONTAL:
      case SKETCH_CONS_VERTICAL:
        if (sk->entities[c.entity_a].type == SKETCH_ENT_POINT && c.entity_b >= 0 &&
            c.entity_b < sk->entities_num && sk->entities[c.entity_b].type == SKETCH_ENT_POINT)
        {
          /* Two points level or one above the other: the mark at each. */
          for (const int ent : {c.entity_a, c.entity_b}) {
            if (session_idx_ok(sk, sk->entities[ent].p0)) {
              add_at_point(i, c.type, sk->entities[ent].p0, CONS_MARK_ICON);
            }
          }
          break;
        }
        add_icon_on(i, c.type, c.entity_a);
        break;
      case SKETCH_CONS_PARALLEL:
      case SKETCH_CONS_PERPENDICULAR:
      case SKETCH_CONS_EQUAL:
      case SKETCH_CONS_TANGENT:
      case SKETCH_CONS_CONCENTRIC:
      case SKETCH_CONS_COLLINEAR:
      case SKETCH_CONS_SMOOTH:
        add_icon_on(i, c.type, c.entity_a);
        if (c.entity_b != c.entity_a) {
          add_icon_on(i, c.type, c.entity_b);
        }
        break;
      case SKETCH_CONS_COINCIDENT: {
        int p = cons_sub_point(sk, c.entity_a, c.sub_a);
        if (p < 0) {
          p = cons_sub_point(sk, c.entity_b, c.sub_b);
        }
        if (session_idx_ok(sk, p)) {
          add_at_point(i, c.type, p, CONS_MARK_DOT);
        }
        break;
      }
      case SKETCH_CONS_MIDPOINT:
      case SKETCH_CONS_SYMMETRIC: {
        if (c.type == SKETCH_CONS_SYMMETRIC && c.sub_a == SKETCH_SUB_BODY && c.sub_b == SKETCH_SUB_BODY) {
          /* Two curves, point by point: the mark on each. */
          add_icon_on(i, c.type, c.entity_a);
          add_icon_on(i, c.type, c.entity_b);
          break;
        }
        const int p = cons_sub_point(sk, c.entity_a, c.sub_a);
        if (session_idx_ok(sk, p)) {
          add_at_point(i, c.type, p, CONS_MARK_ICON);
        }
        if (c.type == SKETCH_CONS_SYMMETRIC) {
          const int q = cons_sub_point(sk, c.entity_b, c.sub_b);
          if (session_idx_ok(sk, q) && q != p) {
            add_at_point(i, c.type, q, CONS_MARK_ICON);
          }
        }
        break;
      }
      case SKETCH_CONS_RADIUS: {
        if (!sketch_show_dimensions && !cons_dim_forced(sk, i)) {
          break;
        }
        ConsMark m;
        m.cons = i;
        m.kind = CONS_MARK_DIM;
        m.glyph = c.type;
        session_constraint_text(C, sk, i, m.text, sizeof(m.text));
        if (cons_layout_radius(region, sk, c, m)) {
          r_marks.append(m);
        }
        break;
      }
      case SKETCH_CONS_DISTANCE:
      case SKETCH_CONS_ANGLE:
      case SKETCH_CONS_RATIO:
      case SKETCH_CONS_OFFSET:
      case SKETCH_CONS_CURVATURE: {
        if (!sketch_show_dimensions && !cons_dim_forced(sk, i)) {
          break;
        }
        ConsMark m;
        m.cons = i;
        m.kind = CONS_MARK_DIM;
        m.glyph = c.type;
        session_constraint_text(C, sk, i, m.text, sizeof(m.text));
        if (c.type == SKETCH_CONS_DISTANCE) {
          cons_layout_distance(region, sk, c, centroid, m);
        }
        else if (c.type == SKETCH_CONS_ANGLE && cons_layout_angle(region, sk, c, m)) {
          /* Placed. */
        }
        else {
          /* The offset value sits on the copy, the others on their first entity. */
          const int on = (c.type == SKETCH_CONS_OFFSET) ? c.entity_b : c.entity_a;
          float xy[2];
          float2 at;
          if (!session_constraint_anchor(sk, on, xy) || !cons_project(region, sk, xy, 0.0f, at)) {
            break;
          }
          const int slot = (on >= 0 && on < sk->entities_num) ? ent_slots[on]++ : 0;
          m.at = at + float2(10.0f, 12.0f + 16.0f * float(slot)) * px;
        }
        r_marks.append(m);
        break;
      }
      default:
        break;
    }
  }
}

/** A dimension's value is a view chip: its box is the chip's. */
static void cons_mark_text_box(ConsMark &m)
{
  m.half = 0.5f * ED_view_chip_size(m.text);
}

/** The constraint whose mark is under \a mval, or -1. */
static int session_constraint_at_pixel(const bContext *C, ARegion *region, const Sketch *sk, const int mval[2])
{
  Vector<ConsMark> marks;
  session_cons_layout(C, region, sk, marks);
  const float2 mouse{float(mval[0]), float(mval[1])};
  int best = -1;
  float best_d = 1.0e30f;
  for (ConsMark &m : marks) {
    const float2 d = math::abs(mouse - m.at);
    if ((m.kind == CONS_MARK_DIM) ? !ED_view_chip_hit(m.at, m.text, mouse) : (d.x > m.half.x || d.y > m.half.y)) {
      continue;
    }
    const float dist = math::length(d);
    if (dist < best_d) {
      best_d = dist;
      best = m.cons;
    }
  }
  return best;
}

/** The delete button of \a m: at the top right corner of its chip, icon or dot. */
static float2 cons_close_center(const ConsMark &m)
{
  const float px = UI_SCALE_FAC;
  if (m.kind == CONS_MARK_DIM) {
    return ED_view_chip_close_center(m.at, m.text);
  }
  if (m.kind == CONS_MARK_DOT) {
    return m.at + float2(9.0f, 9.0f) * px;
  }
  return m.at + float2(m.half.x + 5.0f * px, m.half.y + 1.0f * px);
}

/** \a mval on the delete button of constraint \a cons (on its first mark, where it is drawn). */
static bool session_constraint_close_at_pixel(
    const bContext *C, ARegion *region, const Sketch *sk, int cons, const int mval[2])
{
  if (cons < 0 || region == nullptr) {
    return false;
  }
  Vector<ConsMark> marks;
  session_cons_layout(C, region, sk, marks);
  const float2 mouse{float(mval[0]), float(mval[1])};
  for (ConsMark &m : marks) {
    if (m.cons != cons) {
      continue;
    }
    return ED_view_chip_close_hit(cons_close_center(m), mouse);
  }
  return false;
}

/* -------------------------------------------------------------------- */
/** \name Drawing
 * \{ */

static void cons_seg(uint pos, const float2 &a, const float2 &b)
{
  immVertex2f(pos, a.x, a.y);
  immVertex2f(pos, b.x, b.y);
}

/** A segment drawn as dashes of \a on pixels with \a gap between them, through \a seg. */
template<typename SegFn>
static void cons_dash(const float2 &a, const float2 &b, float on, float gap, SegFn seg)
{
  const float2 d = b - a;
  const float len = math::length(d);
  if (len <= on) {
    seg(a, b);
    return;
  }
  const float2 u = d / len;
  for (float t = 0.0f; t < len; t += on + gap) {
    seg(a + u * t, a + u * std::min(t + on, len));
  }
}

/** An arc as dashes, built from chords of at most \a on pixels. */
template<typename SegFn>
static void cons_dash_arc(
    const float2 &c, float r, float a0, float a1, float on, float gap, SegFn seg)
{
  const float sweep = a1 - a0;
  const float len = std::fabs(sweep) * r;
  if (len <= on || r <= 0.0f) {
    const int segs = 8;
    for (int s = 0; s < segs; s++) {
      const float t0 = a0 + sweep * (float(s) / float(segs));
      const float t1 = a0 + sweep * (float(s + 1) / float(segs));
      seg(c + float2(std::cos(t0), std::sin(t0)) * r, c + float2(std::cos(t1), std::sin(t1)) * r);
    }
    return;
  }
  const float da = on / r;
  const float step = (da + gap / r) * (sweep < 0.0f ? -1.0f : 1.0f);
  for (float t = a0; (step > 0.0f) ? (t < a1) : (t > a1); t += step) {
    const float t1 = (step > 0.0f) ? std::min(t + da, a1) : std::max(t + da, a1);
    const int segs = std::max(2, int(std::fabs(t1 - t) * r / 2.0f));
    for (int s = 0; s < segs; s++) {
      const float u0 = t + (t1 - t) * (float(s) / float(segs));
      const float u1 = t + (t1 - t) * (float(s + 1) / float(segs));
      seg(c + float2(std::cos(u0), std::sin(u0)) * r, c + float2(std::cos(u1), std::sin(u1)) * r);
    }
  }
}

/** An open arrowhead: a triangle outline with its tip at \a tip, its base \a size pixels along
 * \a dir (unit, from the tip into the line), and the same opening as the filled one. A reference
 * dimension uses these, as a drawing does. */
template<typename SegFn>
static void cons_arrow_open(const float2 &tip, const float2 &dir, float size, SegFn seg)
{
  const float2 u = dir * size;
  const float2 n = cons_perp(u) * 0.4f;
  const float2 base = tip + u;
  seg(tip, base + n);
  seg(tip, base - n);
  seg(base + n, base - n);
}

static void cons_circle_segs(uint pos, const float2 &c, float r, int segs)
{
  for (int s = 0; s < segs; s++) {
    const float a0 = float(s) / float(segs) * 2.0f * float(M_PI);
    const float a1 = float(s + 1) / float(segs) * 2.0f * float(M_PI);
    cons_seg(pos, c + float2(std::cos(a0), std::sin(a0)) * r, c + float2(std::cos(a1), std::sin(a1)) * r);
  }
}

/** Line pairs of a glyph inside a badge of half size `s` around \a c. */
static void cons_glyph(uint pos, int type, const float2 &c, float s)
{
  const float2 o = c;
  switch (type) {
    case SKETCH_CONS_HORIZONTAL:
      cons_seg(pos, o + float2(-s, 0.0f), o + float2(s, 0.0f));
      break;
    case SKETCH_CONS_VERTICAL:
      cons_seg(pos, o + float2(0.0f, -s), o + float2(0.0f, s));
      break;
    case SKETCH_CONS_PARALLEL:
      cons_seg(pos, o + float2(-s * 0.7f, -s), o + float2(s * 0.1f, s));
      cons_seg(pos, o + float2(-s * 0.1f, -s), o + float2(s * 0.7f, s));
      break;
    case SKETCH_CONS_PERPENDICULAR:
      cons_seg(pos, o + float2(0.0f, -s), o + float2(0.0f, s));
      cons_seg(pos, o + float2(-s, -s), o + float2(s, -s));
      break;
    case SKETCH_CONS_EQUAL:
      cons_seg(pos, o + float2(-s, s * 0.35f), o + float2(s, s * 0.35f));
      cons_seg(pos, o + float2(-s, -s * 0.35f), o + float2(s, -s * 0.35f));
      break;
    case SKETCH_CONS_TANGENT:
      cons_circle_segs(pos, o + float2(0.0f, s * 0.25f), s * 0.65f, 12);
      cons_seg(pos, o + float2(-s, -s * 0.4f), o + float2(s, -s * 0.4f));
      break;
    case SKETCH_CONS_CONCENTRIC:
      cons_circle_segs(pos, o, s * 0.4f, 10);
      cons_circle_segs(pos, o, s * 0.95f, 14);
      break;
    case SKETCH_CONS_MIDPOINT:
      cons_seg(pos, o + float2(-s, -s * 0.7f), o + float2(s, -s * 0.7f));
      cons_seg(pos, o + float2(s, -s * 0.7f), o + float2(0.0f, s * 0.8f));
      cons_seg(pos, o + float2(0.0f, s * 0.8f), o + float2(-s, -s * 0.7f));
      break;
    case SKETCH_CONS_SYMMETRIC:
      cons_seg(pos, o + float2(0.0f, -s), o + float2(0.0f, s));
      cons_seg(pos, o + float2(-s, s * 0.5f), o + float2(-s * 0.4f, 0.0f));
      cons_seg(pos, o + float2(-s * 0.4f, 0.0f), o + float2(-s, -s * 0.5f));
      cons_seg(pos, o + float2(s, s * 0.5f), o + float2(s * 0.4f, 0.0f));
      cons_seg(pos, o + float2(s * 0.4f, 0.0f), o + float2(s, -s * 0.5f));
      break;
    case SKETCH_CONS_SMOOTH:
      /* A curve with a dot on it: curvature continuity. */
      cons_circle_segs(pos, o + float2(0.0f, -s * 1.6f), s * 1.6f, 12);
      cons_circle_segs(pos, o, s * 0.25f, 6);
      break;
    case SKETCH_CONS_COLLINEAR:
      /* Two dashes on one slanted line. */
      cons_seg(pos, o + float2(-s, -s), o + float2(-s * 0.15f, -s * 0.15f));
      cons_seg(pos, o + float2(s * 0.15f, s * 0.15f), o + float2(s, s));
      cons_circle_segs(pos, o, s * 0.2f, 6);
      break;
    default:
      cons_seg(pos, o + float2(-s, -s), o + float2(s, s));
      cons_seg(pos, o + float2(-s, s), o + float2(s, -s));
      break;
  }
}

static void cons_mark_color(const SketchSession *session, const Sketch *sk, const ConsMark &m, float r_col[4])
{
  const int flag = sk->constraints[m.cons].flag;
  if ((flag & SKETCH_CONS_CONFLICT) || session->blocked_cons.contains(m.cons)) {
    copy_v4_fl4(r_col, 1.0f, 0.3f, 0.3f, 1.0f);
  }
  else if (flag & SKETCH_CONS_REDUNDANT) {
    copy_v4_fl4(r_col, 1.0f, 0.85f, 0.2f, 1.0f);
  }
  else if (m.cons == session->active_cons) {
    copy_v4_fl4(r_col, 0.35f, 0.85f, 1.0f, 1.0f);
  }
  else if (m.cons == session->hover_cons) {
    copy_v4_fl4(r_col, 0.75f, 0.95f, 1.0f, 1.0f);
  }
  else if (flag & SKETCH_CONS_REFERENCE) {
    copy_v4_fl4(r_col, 0.6f, 0.6f, 0.62f, 1.0f);
  }
  else {
    copy_v4_fl4(r_col, 0.88f, 0.88f, 0.88f, 1.0f);
  }
}

static void session_draw_constraints(const bContext *C, ARegion *region, const SketchSession *session, const Sketch *sk)
{
  if (region == nullptr || sk == nullptr) {
    return;
  }
  Vector<ConsMark> marks;
  session_cons_layout(C, region, sk, marks);
  const float px = UI_SCALE_FAC;
  const int ref_style = session_ref_style(C);
  /* The open value box shows what is being typed, as the number field of a Blender panel. */
  auto editing = [&](const ConsMark &m) { return m.kind == CONS_MARK_DIM && m.cons == session->edit_cons; };
  /* Where the caret goes, in characters from the start of the text; -1 at the end. */
  int caret = -1;
  for (ConsMark &m : marks) {
    if (editing(m) && session->expression_mode && session->expression_text[0] != '\0') {
      STRNCPY(m.text, session->expression_text);
      caret = std::clamp(session->expression_cursor, 0, int(strlen(m.text)));
    }
    else if (editing(m) && hasNumInput(&session->num) && session->num.str[0] != '\0') {
      /* The text as typed (units, an expression), not the "[text|] = value" of the header. */
      STRNCPY(m.text, session->num.str);
      caret = std::clamp(session->num.str_cur, 0, int(strlen(m.text)));
    }
  }
  /* For tests: where the marks are, in window pixels: x, y, constraint, kind, value box open, and
   * the center x, y of its delete button. A single -1 when there are none. */
  if (wmWindowManager *wm = CTX_wm_manager(C)) {
    IDProperty *props = wm->id.properties;
    const IDProperty *on = props ? IDP_GetPropertyFromGroup(props, "sketch_marks_report") : nullptr;
    if (on != nullptr && on->type == IDP_INT && IDP_int_get(on) != 0) {
      if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sketch_marks")) {
        IDP_FreeFromGroup(props, old);
      }
      constexpr int cols = 7;
      IDPropertyTemplate val{};
      val.array.len = std::max(int(marks.size()) * cols, 1);
      val.array.type = IDP_FLOAT;
      IDProperty *arr = IDP_New(IDP_ARRAY, &val, "sketch_marks");
      float *data = static_cast<float *>(IDP_array_voidp_get(arr));
      data[0] = -1.0f;
      const float2 origin(float(region->winrct.xmin), float(region->winrct.ymin));
      for (const int i : marks.index_range()) {
        ConsMark m = marks[i];
        if (m.kind == CONS_MARK_DIM) {
          cons_mark_text_box(m);
        }
        const float2 close = origin + cons_close_center(m);
        const float row[cols] = {origin.x + m.at.x, origin.y + m.at.y, float(m.cons), float(m.kind),
                                 editing(m) ? 1.0f : 0.0f, close.x, close.y};
        std::copy(row, row + cols, data + i * cols);
      }
      IDP_AddToGroup(props, arr);
      std::string mark_text;
      for (const ConsMark &mark : marks) {
        if (mark.kind == CONS_MARK_DIM) {
          mark_text += std::to_string(mark.cons) + "=" + mark.text + "\n";
        }
      }
      if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sketch_mark_text")) {
        IDP_FreeFromGroup(props, old);
      }
      IDP_AddToGroup(props,
                     bke::idprop::create("sketch_mark_text", StringRefNull(mark_text)).release());
    }
  }
  if (marks.is_empty()) {
    return;
  }

  GPU_matrix_push_projection();
  wmOrtho2_region_pixelspace(region);
  GPU_blend(GPU_BLEND_ALPHA);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);

  /* Dimension lines, then icon backgrounds, then glyphs and dots; the values are view chips. A
   * reference dimension — a size read off the geometry rather than set — is drawn as a drawing marks
   * one: dashed lines and open arrowheads, so it cannot be mistaken for a size the sketch holds. */
  GPU_line_width(1.0f);
  for (const ConsMark &m : marks) {
    if (m.kind != CONS_MARK_DIM || m.dim == CONS_DIM_TEXT) {
      continue;
    }
    float col[4];
    cons_mark_color(session, sk, m, col);
    col[3] = 0.85f;
    immUniformColor4fv(col);
    const int budget = 512;
    immBeginAtMost(GPU_PRIM_LINES, budget);
    int verts = 0;
    auto seg = [&](const float2 &a, const float2 &b) {
      if (verts + 2 <= budget) {
        cons_seg(pos, a, b);
        verts += 2;
      }
    };
    const bool reference = (sk->constraints[m.cons].flag & SKETCH_CONS_REFERENCE) != 0 &&
                           ref_style != SKETCH_REF_PLAIN;
    const float dash_on = 4.0f * px;
    const float dash_gap = 3.0f * px;
    auto line = [&](const float2 &a, const float2 &b) {
      if (reference) {
        cons_dash(a, b, dash_on, dash_gap, seg);
      }
      else {
        seg(a, b);
      }
    };
    if (m.dim == CONS_DIM_ALIGNED) {
      const float2 n_a = m.a2 - m.a;
      const float off = math::length(n_a);
      if (off > 1.0f) {
        /* Extension lines from just off each point to just past the dimension line. */
        const float2 n = n_a / off;
        seg(m.a + n * (3.0f * px), m.a2 + n * (4.0f * px));
        seg(m.b + n * (3.0f * px), m.b2 + n * (4.0f * px));
      }
      line(m.a2, m.b2);
      const float2 t = m.b2 - m.a2;
      const float tl = math::length(t);
      if (tl > 1.0f) {
        const float2 u = t / tl * (7.0f * px);
        const float2 n = cons_perp(u) * 0.4f;
        if (reference) {
          cons_arrow_open(m.a2, u / (7.0f * px), 7.0f * px, seg);
          cons_arrow_open(m.b2, -u / (7.0f * px), 7.0f * px, seg);
        }
        else {
          seg(m.a2, m.a2 + u + n);
          seg(m.a2, m.a2 + u - n);
          seg(m.b2, m.b2 - u + n);
          seg(m.b2, m.b2 - u - n);
        }
      }
    }
    else if (m.dim == CONS_DIM_RADIUS) {
      line(m.a, m.at);
      const float2 d = m.a - m.b;
      const float dl = math::length(d);
      if (dl > 1.0f) {
        const float2 u = d / dl * (7.0f * px);
        const float2 n = cons_perp(u) * 0.4f;
        if (reference) {
          cons_arrow_open(m.b, -d / dl, 7.0f * px, seg);
        }
        else {
          seg(m.b, m.b + u + n);
          seg(m.b, m.b + u - n);
        }
      }
    }
    else if (m.dim == CONS_DIM_ANGLE) {
      if (reference) {
        cons_dash_arc(m.a, m.r, m.ang0, m.ang1, dash_on, dash_gap, seg);
      }
      else {
        const int segs = 20;
        for (int s = 0; s < segs; s++) {
          const float t0 = m.ang0 + (m.ang1 - m.ang0) * float(s) / float(segs);
          const float t1 = m.ang0 + (m.ang1 - m.ang0) * float(s + 1) / float(segs);
          seg(m.a + float2(std::cos(t0), std::sin(t0)) * m.r,
              m.a + float2(std::cos(t1), std::sin(t1)) * m.r);
        }
      }
    }
    immEnd();
  }

  for (const ConsMark &m : marks) {
    if (m.kind != CONS_MARK_ICON) {
      continue;
    }
    const bool hot = m.cons == session->active_cons || m.cons == session->hover_cons;
    immUniformColor4f(0.1f, 0.1f, 0.12f, hot ? 0.95f : 0.8f);
    immRectf(pos, m.at.x - m.half.x, m.at.y - m.half.y, m.at.x + m.half.x, m.at.y + m.half.y);
  }

  GPU_line_width(1.5f);
  for (const ConsMark &m : marks) {
    if (m.kind == CONS_MARK_DIM) {
      continue;
    }
    float col[4];
    cons_mark_color(session, sk, m, col);
    immUniformColor4fv(col);
    if (m.kind == CONS_MARK_DOT) {
      const float r = 3.0f * px;
      immRectf(pos, m.at.x - r, m.at.y - r, m.at.x + r, m.at.y + r);
      continue;
    }
    /* At most two circles of 14 segments. */
    immBeginAtMost(GPU_PRIM_LINES, 64);
    cons_glyph(pos, m.glyph, m.at, 5.0f * px);
    immEnd();
  }
  immUnbindProgram();
  GPU_line_width(1.0f);

  /* Values: view chips, the text in the constraint's color; a conflict also gets the red rim. */
  for (const ConsMark &m : marks) {
    if (m.kind != CONS_MARK_DIM || m.text[0] == '\0') {
      continue;
    }
    ViewChipLook look;
    look.style = VIEW_CHIP_VALUE;
    look.hot = m.cons == session->active_cons || m.cons == session->hover_cons;
    look.warn = (sk->constraints[m.cons].flag & SKETCH_CONS_CONFLICT) || session->blocked_cons.contains(m.cons);
    /* A reference dimension reads a size off the geometry: an unfilled field, as a drawing shows.
     * Faded while the cursor is away, so a board full of them does not shout. */
    look.measured = (sk->constraints[m.cons].flag & SKETCH_CONS_REFERENCE) != 0 &&
                    ref_style != SKETCH_REF_PLAIN;
    if (look.measured && ref_style == SKETCH_REF_FADED && !look.hot) {
      look.enabled = false;
    }
    cons_mark_color(session, sk, m, look.text_color);
    look.editing = editing(m);
    look.caret = caret;
    ED_view_chip_draw_look(m.at, m.text, look);
  }
  /* The delete button of the hovered or picked constraint, on its first mark. */
  const int with_close[2] = {session->hover_cons,
                             (session->active_cons != session->hover_cons) ? session->active_cons : -1};
  for (const int cons : with_close) {
    if (cons < 0 || cons == session->edit_cons) {
      continue;
    }
    for (const ConsMark &m : marks) {
      if (m.cons == cons) {
        ED_view_chip_draw_close(cons_close_center(m), session->hover_close && cons == session->hover_cons);
        break;
      }
    }
  }
  GPU_blend(GPU_BLEND_NONE);
  GPU_matrix_pop_projection();
}

/** A small padlock on every point the user fixed. */
static void session_draw_pins(ARegion *region, const Sketch *sk)
{
  if (region == nullptr || sk == nullptr) {
    return;
  }
  Vector<float2> at;
  for (int i = 0; i < sk->points_num; i++) {
    float2 p;
    if ((sk->points[i].flag & SKETCH_POINT_PINNED) && cons_point_px(region, sk, i, p)) {
      at.append(p);
    }
  }
  if (at.is_empty()) {
    return;
  }
  const float s = 4.0f * UI_SCALE_FAC;
  GPU_matrix_push_projection();
  wmOrtho2_region_pixelspace(region);
  GPU_blend(GPU_BLEND_ALPHA);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  GPU_line_width(1.5f);
  for (const float2 &p : at) {
    /* Up and to the left of the point, clear of the coincident dot. */
    const float2 o = p + float2(-3.0f * s, 3.0f * s);
    immUniformColor4f(0.1f, 0.1f, 0.12f, 0.8f);
    immRectf(pos, o.x - 1.6f * s, o.y - 1.4f * s, o.x + 1.6f * s, o.y + 2.0f * s);
    immUniformColor4f(1.0f, 0.75f, 0.3f, 1.0f);
    immBeginAtMost(GPU_PRIM_LINES, 40);
    cons_seg(pos, o + float2(-s, -s), o + float2(s, -s));
    cons_seg(pos, o + float2(s, -s), o + float2(s, 0.2f * s));
    cons_seg(pos, o + float2(s, 0.2f * s), o + float2(-s, 0.2f * s));
    cons_seg(pos, o + float2(-s, 0.2f * s), o + float2(-s, -s));
    /* The shackle. */
    for (int k = 0; k < 6; k++) {
      const float a0 = float(M_PI) * float(k) / 6.0f;
      const float a1 = float(M_PI) * float(k + 1) / 6.0f;
      cons_seg(pos,
               o + float2(0.0f, 0.2f * s) + float2(std::cos(a0), std::sin(a0)) * (0.65f * s),
               o + float2(0.0f, 0.2f * s) + float2(std::cos(a1), std::sin(a1)) * (0.65f * s));
    }
    immEnd();
  }
  immUnbindProgram();
  GPU_line_width(1.0f);
  GPU_blend(GPU_BLEND_NONE);
  GPU_matrix_pop_projection();
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Editing
 * \{ */

/** Entities a constraint holds, for the highlight while it is hovered or picked. */
static bool session_cons_touches(const Sketch *sk, int cons, int ent)
{
  if (sk == nullptr || cons < 0 || cons >= sk->constraints_num) {
    return false;
  }
  const SketchConstraint &c = sk->constraints[cons];
  return c.entity_a == ent || c.entity_b == ent ||
         (BKE_sketch_constraint_pad_entity(c) && c._pad == ent);
}

/** Remove constraint \a index, and the construction point that only carried it. */
static void session_delete_constraint(Sketch *sk, int index)
{
  if (index < 0 || index >= sk->constraints_num) {
    return;
  }
  const SketchConstraint gone = sk->constraints[index];
  const int n = sk->constraints_num;
  memmove(sk->constraints + index,
          sk->constraints + index + 1,
          sizeof(SketchConstraint) * size_t(n - index - 1));
  if (sk->names != nullptr) {
    memmove(sk->names + size_t(index) * 64,
            sk->names + size_t(index + 1) * 64,
            size_t(n - index - 1) * 64);
  }
  sk->constraints_num = n - 1;
  Vector<int> carriers;
  for (const int ent : {gone.entity_a, gone.entity_b}) {
    if (ent < 0 || ent >= sk->entities_num) {
      continue;
    }
    const SketchEntity &e = sk->entities[ent];
    if (e.type != SKETCH_ENT_POINT || !(e.flag & SKETCH_ENT_CONSTRUCTION) ||
        (e.flag & SKETCH_ENT_REFERENCE))
    {
      continue;
    }
    bool used = false;
    for (int i = 0; i < sk->constraints_num && !used; i++) {
      used = session_cons_touches(sk, i, ent);
    }
    if (!used) {
      carriers.append_non_duplicates(ent);
    }
  }
  if (!carriers.is_empty()) {
    session_delete_entities(sk, carriers);
  }
}

static const char *session_cons_name(int type)
{
  switch (type) {
    case SKETCH_CONS_HORIZONTAL:
      return "水平";
    case SKETCH_CONS_VERTICAL:
      return "竖直";
    case SKETCH_CONS_PARALLEL:
      return "平行";
    case SKETCH_CONS_PERPENDICULAR:
      return "垂直";
    case SKETCH_CONS_EQUAL:
      return "相等";
    case SKETCH_CONS_TANGENT:
      return "相切";
    case SKETCH_CONS_CONCENTRIC:
      return "同心";
    case SKETCH_CONS_COINCIDENT:
      return "重合";
    case SKETCH_CONS_MIDPOINT:
      return "中点";
    case SKETCH_CONS_SYMMETRIC:
      return "对称";
    case SKETCH_CONS_ANGLE:
      return "角度";
    case SKETCH_CONS_RATIO:
      return "比例";
    case SKETCH_CONS_COLLINEAR:
      return "共线";
    case SKETCH_CONS_SMOOTH:
      return "光滑 G2";
    case SKETCH_CONS_OFFSET:
      return "偏移";
    case SKETCH_CONS_ELLIPSE_AXIS:
      return "椭圆轴";
    case SKETCH_CONS_RADIUS:
      return "半径";
    case SKETCH_CONS_POINT_ROTATE:
      return "绕中心旋转";
    case SKETCH_CONS_POINT_TRANSLATE:
      return "平移";
    default:
      return "尺寸";
  }
}

static wmOperatorStatus sketch_toggle_constraints_exec(bContext *C, wmOperator *op)
{
  const bool dims = RNA_enum_get(op->ptr, "what") == 1;
  bool &shown = dims ? sketch_show_dimensions : sketch_show_constraints;
  shown = !shown;
  if (session_live != nullptr) {
    session_note(session_live,
                 dims ? (shown ? "尺寸已显示" : "尺寸已隐藏，仍然生效；选中的线照样显示它的尺寸") :
                        (shown ? "约束图标已显示" : "约束图标已隐藏，仍然生效"));
    session_show_status(C, session_live);
    session_live->keep_status = false;
    if (session_live->region != nullptr) {
      ED_region_tag_redraw(session_live->region);
    }
  }
  WM_main_add_notifier(NC_SPACE | ND_SPACE_VIEW3D, nullptr);
  return OPERATOR_FINISHED;
}

void CURVE_OT_sketch_toggle_constraints(wmOperatorType *ot)
{
  ot->name = "Show Sketch Constraints";
  ot->idname = "CURVE_OT_sketch_toggle_constraints";
  ot->description =
      "Show or hide the constraint badges or the dimensions of sketches. Hidden ones still hold; "
      "a picked curve still shows its dimensions";
  ot->exec = sketch_toggle_constraints_exec;
  static const EnumPropertyItem what_items[] = {
      {0, "CONSTRAINTS", 0, "Constraint Badges", ""},
      {1, "DIMENSIONS", 0, "Dimensions", ""},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "what", what_items, 0, "What", "");
}

static wmOperatorStatus sketch_auto_ref_exec(bContext *C, wmOperator * /*op*/)
{
  IDProperty *props = IDP_EnsureProperties(&CTX_wm_manager(C)->id);
  const bool on = !session_auto_ref(C);
  if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sketch_auto_ref")) {
    IDP_FreeFromGroup(props, old);
  }
  IDP_AddToGroup(props, bke::idprop::create("sketch_auto_ref", int(on)).release());
  if (session_live != nullptr) {
    session_note(session_live,
                 on ? "画完就量：每条线、每个圆和弧带一个参考尺寸（只显示，不驱动形状）" :
                      "画完不再自动量；要尺寸自己按 D");
    session_show_status(C, session_live);
    session_live->keep_status = false;
    if (session_live->region != nullptr) {
      ED_region_tag_redraw(session_live->region);
    }
  }
  WM_main_add_notifier(NC_SPACE | ND_SPACE_VIEW3D, nullptr);
  return OPERATOR_FINISHED;
}

void CURVE_OT_sketch_auto_ref(wmOperatorType *ot)
{
  ot->name = "Measure What Is Drawn";
  ot->idname = "CURVE_OT_sketch_auto_ref";
  ot->description =
      "Show a reference size on each line, circle and arc as it is drawn. A reference size is read "
      "off the geometry and never drives it; typing a number as the shape is drawn still sets a "
      "driving size instead";
  ot->exec = sketch_auto_ref_exec;
}

static wmOperatorStatus sketch_ref_style_exec(bContext *C, wmOperator *op)
{
  IDProperty *props = IDP_EnsureProperties(&CTX_wm_manager(C)->id);
  const int style = RNA_enum_get(op->ptr, "style");
  if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sketch_ref_style")) {
    IDP_FreeFromGroup(props, old);
  }
  IDP_AddToGroup(props, bke::idprop::create("sketch_ref_style", style).release());
  if (session_live != nullptr) {
    session_note(session_live,
                 style == SKETCH_REF_PLAIN ?
                     "参考尺寸只保留括号和灰字" :
                     (style == SKETCH_REF_FADED ? "参考尺寸画成虚线；不碰它时变淡，指上去才实" :
                                                  "参考尺寸画成虚线和空心箭头，数值不填底色"));
    session_show_status(C, session_live);
    session_live->keep_status = false;
    if (session_live->region != nullptr) {
      ED_region_tag_redraw(session_live->region);
    }
  }
  WM_main_add_notifier(NC_SPACE | ND_SPACE_VIEW3D, nullptr);
  return OPERATOR_FINISHED;
}

void CURVE_OT_sketch_ref_style(wmOperatorType *ot)
{
  ot->name = "Reference Dimension Look";
  ot->idname = "CURVE_OT_sketch_ref_style";
  ot->description =
      "How a reference dimension — a size read off the geometry rather than set — is drawn: "
      "parentheses only, dashed with open arrowheads, or dashed and faded until pointed at";
  ot->exec = sketch_ref_style_exec;
  static const EnumPropertyItem style_items[] = {
      {SKETCH_REF_PLAIN, "PLAIN", 0, "括号 + 灰字", "Parentheses and gray text only"},
      {SKETCH_REF_DASHED, "DASHED", 0, "虚线 + 空心箭头", "Dashed line, open arrowheads, unfilled field"},
      {SKETCH_REF_FADED, "FADED", 0, "虚线，不碰时变淡", "The same, faded until the cursor is on it"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "style", style_items, SKETCH_REF_DASHED, "Style", "");
}

/** \} */
