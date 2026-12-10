/* 2D trim, fillet, offset, face workplane, and mesh boolean. Included after the session helpers. */

#include "editcurve_sketch_curves.inc"

static int session_uid(Sketch *sk, int ent);
static int session_ent_of_uid(const Sketch *sk, int uid);

static bool session_line_line_isect(const float a0[2],
                                    const float a1[2],
                                    const float b0[2],
                                    const float b1[2],
                                    float *r_t,
                                    float p[2])
{
  const float dax = a1[0] - a0[0];
  const float day = a1[1] - a0[1];
  const float dbx = b1[0] - b0[0];
  const float dby = b1[1] - b0[1];
  const float den = dax * dby - day * dbx;
  if (std::fabs(den) < 1.0e-10f) {
    return false;
  }
  const float ox = b0[0] - a0[0];
  const float oy = b0[1] - a0[1];
  const float t = (ox * dby - oy * dbx) / den;
  const float s = (ox * day - oy * dax) / den;
  if (t <= 1.0e-4f || t >= 1.0f - 1.0e-4f || s <= 1.0e-4f || s >= 1.0f - 1.0e-4f) {
    return false;
  }
  *r_t = t;
  p[0] = a0[0] + t * dax;
  p[1] = a0[1] + t * day;
  return true;
}

/* Hit used by trim. The curve being cut must be crossed in its interior.
 * The other curve may meet that point at an endpoint, which is what a previous trim leaves behind. */
static bool session_trim_cross_line(const float a0[2],
                                    const float a1[2],
                                    const float b0[2],
                                    const float b1[2],
                                    float *r_t,
                                    float p[2])
{
  const float dax = a1[0] - a0[0];
  const float day = a1[1] - a0[1];
  const float dbx = b1[0] - b0[0];
  const float dby = b1[1] - b0[1];
  const float den = dax * dby - day * dbx;
  if (std::fabs(den) < 1.0e-10f) {
    return false;
  }
  const float ox = b0[0] - a0[0];
  const float oy = b0[1] - a0[1];
  const float t = (ox * dby - oy * dbx) / den;
  const float s = (ox * day - oy * dax) / den;
  if (t <= 1.0e-5f || t >= 1.0f - 1.0e-5f || s < -1.0e-4f || s > 1.0f + 1.0e-4f) {
    return false;
  }
  *r_t = t;
  p[0] = a0[0] + t * dax;
  p[1] = a0[1] + t * day;
  return true;
}

static void session_line_circle_isect(const float a0[2],
                                      const float a1[2],
                                      const float c[2],
                                      float radius,
                                      std::vector<float> &ts,
                                      bool include_ends = false)
{
  const float dx = a1[0] - a0[0];
  const float dy = a1[1] - a0[1];
  const float fx = a0[0] - c[0];
  const float fy = a0[1] - c[1];
  const float a = dx * dx + dy * dy;
  const float b = 2.0f * (fx * dx + fy * dy);
  const float cc = fx * fx + fy * fy - radius * radius;
  const float disc = b * b - 4.0f * a * cc;
  if (a < 1.0e-12f || disc < 0.0f) {
    return;
  }
  const float root = std::sqrt(disc);
  const float t0 = (-b - root) / (2.0f * a);
  const float t1 = (-b + root) / (2.0f * a);
  const float lo = include_ends ? -1.0e-4f : 1.0e-4f;
  const float hi = include_ends ? 1.0f + 1.0e-4f : 1.0f - 1.0e-4f;
  if (t0 >= lo && t0 <= hi) {
    ts.push_back(std::clamp(t0, 0.0f, 1.0f));
  }
  if (t1 >= lo && t1 <= hi && std::fabs(t1 - t0) > 1.0e-4f) {
    ts.push_back(std::clamp(t1, 0.0f, 1.0f));
  }
}

static void session_drop_entity_constraints(Sketch *sk, int ent)
{
  std::vector<SketchConstraint> kept;
  std::vector<char> names;
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.entity_a == ent || c.entity_b == ent || c._pad == ent) {
      continue;
    }
    kept.push_back(c);
    if (sk->names != nullptr) {
      names.insert(names.end(), sk->names + size_t(i) * 64, sk->names + size_t(i + 1) * 64);
    }
  }
  if (sk->constraints != nullptr) {
    MEM_freeN(sk->constraints);
    sk->constraints = nullptr;
  }
  if (sk->names != nullptr) {
    MEM_freeN(sk->names);
    sk->names = nullptr;
  }
  sk->constraints_num = int(kept.size());
  if (!kept.empty()) {
    sk->constraints = MEM_calloc_arrayN<SketchConstraint>(kept.size(), __func__);
    memcpy(sk->constraints, kept.data(), sizeof(SketchConstraint) * kept.size());
  }
  if (!names.empty()) {
    sk->names = MEM_calloc_arrayN<char>(names.size(), __func__);
    memcpy(sk->names, names.data(), names.size());
  }
}

static float session_line_t(const Sketch *sk, int line, const float xy[2])
{
  const SketchEntity &e = sk->entities[line];
  const float *a = sk->points[e.p0].co;
  const float *b = sk->points[e.p1].co;
  const float dx = b[0] - a[0];
  const float dy = b[1] - a[1];
  const float len2 = dx * dx + dy * dy;
  if (len2 < 1.0e-12f) {
    return 0.0f;
  }
  return std::clamp(((xy[0] - a[0]) * dx + (xy[1] - a[1]) * dy) / len2, 0.0f, 1.0f);
}

static bool session_trim_line(Sketch *sk, int line, const float xy[2])
{
  const int keep0 = sk->entities[line].p0;
  const int keep1 = sk->entities[line].p1;
  const float ax = sk->points[keep0].co[0];
  const float ay = sk->points[keep0].co[1];
  const float bx = sk->points[keep1].co[0];
  const float by = sk->points[keep1].co[1];
  const float a[2] = {ax, ay};
  const float b[2] = {bx, by};
  const float z0 = session_point_local_z(sk->points[keep0]);
  const float z1 = session_point_local_z(sk->points[keep1]);
  const bool lift0 = (sk->points[keep0].flag & SKETCH_POINT_3D) != 0;
  const bool lift1 = (sk->points[keep1].flag & SKETCH_POINT_3D) != 0;
  std::vector<float> ts;
  for (int i = 0; i < sk->entities_num; i++) {
    if (i == line || (sk->entities[i].flag & SKETCH_ENT_CONSTRUCTION)) {
      continue;
    }
    const SketchEntity &o = sk->entities[i];
    if (o.type == SKETCH_ENT_LINE && o.p0 >= 0 && o.p1 >= 0) {
      float t = 0.0f;
      float p[2];
      if (session_trim_cross_line(a, b, sk->points[o.p0].co, sk->points[o.p1].co, &t, p)) {
        ts.push_back(t);
      }
    }
    else if (o.type == SKETCH_ENT_ARC && o.p0 >= 0) {
      std::vector<float> raw;
      session_line_circle_isect(a, b, sk->points[o.p0].co, o.radius, raw);
      const float *oc = sk->points[o.p0].co;
      for (float t : raw) {
        const float p[2] = {a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t};
        const float ang = std::atan2(p[1] - oc[1], p[0] - oc[0]);
        if (session_angle_on_arc(sk, o, ang)) {
          ts.push_back(t);
        }
      }
    }
  }
  {
    std::vector<SessionCut> cuts;
    session_curved_cuts(sk, line, cuts);
    for (const SessionCut &cut : cuts) {
      ts.push_back(float(cut.t));
    }
  }
  if (ts.empty()) {
    sk->entities[line].flag |= SKETCH_ENT_CONSTRUCTION;
    session_drop_entity_constraints(sk, line);
    return true;
  }
  std::sort(ts.begin(), ts.end());
  const float tc = session_line_t(sk, line, xy);
  float left = 0.0f;
  float right = 1.0f;
  for (float t : ts) {
    if (t < tc) {
      left = t;
    }
    else if (t > tc && right > t) {
      right = t;
    }
  }
  /* Reuse a point already sitting on this crossing so the next trim still sees it. */
  auto cut_point = [&](float t) {
    const float p[2] = {ax + (bx - ax) * t, ay + (by - ay) * t};
    const int near = session_nearest_point(sk, p, 1.0e-4f);
    if (near >= 0) {
      return near;
    }
    const float z = z0 + (z1 - z0) * t;
    return session_add_point(sk, p[0], p[1], 0, z, lift0 || lift1);
  };
  session_drop_entity_constraints(sk, line);
  sk->entities[line].flag |= SKETCH_ENT_CONSTRUCTION;
  /* Keep the coordinates. A new length or axis constraint would be solved back into a moved crossing. */
  if (left > 1.0e-3f) {
    const int p = cut_point(left);
    if (p != keep0) {
      session_add_entity(sk, SKETCH_ENT_LINE, keep0, p, -1, 0.0f, 0.0f);
    }
  }
  if (right < 1.0f - 1.0e-3f) {
    const int p = cut_point(right);
    if (p != keep1) {
      session_add_entity(sk, SKETCH_ENT_LINE, p, keep1, -1, 0.0f, 0.0f);
    }
  }
  return true;
}

struct SessionArcCut {
  float ang;
  int cutter;
};

static void session_collect_circle_cuts(const Sketch *sk, int circle, std::vector<SessionArcCut> &cuts)
{
  const SketchEntity &e = sk->entities[circle];
  const float *c = sk->points[e.p0].co;
  const float c0[2] = {c[0], c[1]};
  for (int i = 0; i < sk->entities_num; i++) {
    if (i == circle || (sk->entities[i].flag & SKETCH_ENT_CONSTRUCTION)) {
      continue;
    }
    const SketchEntity &o = sk->entities[i];
    if (o.type == SKETCH_ENT_LINE && o.p0 >= 0 && o.p1 >= 0) {
      std::vector<float> ts;
      session_line_circle_isect(sk->points[o.p0].co, sk->points[o.p1].co, c0, e.radius, ts, true);
      const float dx = sk->points[o.p1].co[0] - sk->points[o.p0].co[0];
      const float dy = sk->points[o.p1].co[1] - sk->points[o.p0].co[1];
      for (float t : ts) {
        const float p[2] = {sk->points[o.p0].co[0] + dx * t, sk->points[o.p0].co[1] + dy * t};
        cuts.push_back({std::atan2(p[1] - c[1], p[0] - c[0]), i});
      }
    }
    else if (o.type == SKETCH_ENT_ARC && o.p0 >= 0 && o.radius > 1.0e-8f) {
      const float *oc = sk->points[o.p0].co;
      const float dx = oc[0] - c[0];
      const float dy = oc[1] - c[1];
      const float d = std::hypot(dx, dy);
      const float r0 = e.radius;
      const float r1 = o.radius;
      if (d < 1.0e-8f || d > r0 + r1 || d < std::fabs(r0 - r1) - 1.0e-6f) {
        continue;
      }
      const float along = (r0 * r0 - r1 * r1 + d * d) / (2.0f * d);
      const float h2 = std::max(r0 * r0 - along * along, 0.0f);
      const float h = std::sqrt(h2);
      const float ux = dx / d;
      const float uy = dy / d;
      const float px = c[0] + along * ux;
      const float py = c[1] + along * uy;
      const float vx = -uy;
      const float vy = ux;
      const float hits[2][2] = {{px + vx * h, py + vy * h}, {px - vx * h, py - vy * h}};
      const int n = (h > 1.0e-5f) ? 2 : 1;
      for (int k = 0; k < n; k++) {
        const float other_ang = std::atan2(hits[k][1] - oc[1], hits[k][0] - oc[0]);
        if (!session_angle_on_arc(sk, o, other_ang)) {
          continue;
        }
        cuts.push_back({std::atan2(hits[k][1] - c[1], hits[k][0] - c[0]), i});
      }
    }
  }
  /* Ellipses, conics and splines: the parameter of a circle is the angle, as above. */
  std::vector<SessionCut> curved;
  session_curved_cuts(sk, circle, curved);
  for (const SessionCut &cut : curved) {
    cuts.push_back({float(cut.t), cut.cutter});
  }
}

static void session_collect_circle_angles(const Sketch *sk, int circle, std::vector<float> &angs)
{
  std::vector<SessionArcCut> cuts;
  session_collect_circle_cuts(sk, circle, cuts);
  for (const SessionArcCut &cut : cuts) {
    angs.push_back(cut.ang);
  }
}

static float session_ang_delta(float a, float b)
{
  constexpr float tau = 6.2831853f;
  float d = std::fabs(a - b);
  while (d > tau) {
    d -= tau;
  }
  return std::min(d, tau - d);
}

static int session_cutter_at_angle(const std::vector<SessionArcCut> &cuts, float ang)
{
  int best = -1;
  float best_d = 1.0e-3f;
  for (const SessionArcCut &cut : cuts) {
    const float d = session_ang_delta(cut.ang, ang);
    if (d <= best_d) {
      best_d = d;
      best = cut.cutter;
    }
  }
  return best;
}

static void session_bind_arc_cutter(Sketch *sk, int arc, int sub, int cutter)
{
  if (cutter < 0 || cutter >= sk->entities_num || cutter == arc) {
    return;
  }
  const int type = sk->entities[cutter].type;
  if (!ELEM(type, SKETCH_ENT_LINE, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC)) {
    return;
  }
  session_add_constraint(
      sk, SKETCH_CONS_COINCIDENT, arc, cutter, sub, SKETCH_SUB_BODY, 0.0f, nullptr);
}

static void session_link_arc_family(Sketch *sk, int arc);

static void session_bind_new_arc(Sketch *sk, int arc, const std::vector<SessionArcCut> &cuts)
{
  if (arc < 0 || arc >= sk->entities_num) {
    return;
  }
  const SketchEntity &e = sk->entities[arc];
  if (!session_idx_ok(sk, e.p0)) {
    return;
  }
  const float *c = sk->points[e.p0].co;
  if (session_idx_ok(sk, e.p1)) {
    const float ang = std::atan2(sk->points[e.p1].co[1] - c[1], sk->points[e.p1].co[0] - c[0]);
    session_bind_arc_cutter(sk, arc, SKETCH_SUB_P1, session_cutter_at_angle(cuts, ang));
  }
  if (session_idx_ok(sk, e.p2)) {
    const float ang = std::atan2(sk->points[e.p2].co[1] - c[1], sk->points[e.p2].co[0] - c[0]);
    session_bind_arc_cutter(sk, arc, SKETCH_SUB_P2, session_cutter_at_angle(cuts, ang));
  }
  session_link_arc_family(sk, arc);
}

static int session_arc_end_cutter(const Sketch *sk, int arc, int sub)
{
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.type != SKETCH_CONS_COINCIDENT) {
      continue;
    }
    if (c.entity_a == arc && c.sub_a == sub && c.sub_b == SKETCH_SUB_BODY) {
      return c.entity_b;
    }
    if (c.entity_b == arc && c.sub_b == sub && c.sub_a == SKETCH_SUB_BODY) {
      return c.entity_a;
    }
  }
  return -1;
}

static bool session_entity_is_cutter(const Sketch *sk, int ent)
{
  if (ent < 0 || ent >= sk->entities_num) {
    return false;
  }
  const int type = sk->entities[ent].type;
  return type == SKETCH_ENT_LINE || type == SKETCH_ENT_ARC;
}

static bool session_arc_has_cutter(const Sketch *sk, int arc)
{
  return session_entity_is_cutter(sk, session_arc_end_cutter(sk, arc, SKETCH_SUB_P1)) ||
         session_entity_is_cutter(sk, session_arc_end_cutter(sk, arc, SKETCH_SUB_P2));
}

static bool session_line_circle_points(const float a[2],
                                       const float b[2],
                                       const float c[2],
                                       float radius,
                                       float out[2][2],
                                       int *n)
{
  *n = 0;
  const float dx = b[0] - a[0];
  const float dy = b[1] - a[1];
  const float fx = a[0] - c[0];
  const float fy = a[1] - c[1];
  const float aa = dx * dx + dy * dy;
  const float bb = 2.0f * (fx * dx + fy * dy);
  const float cc = fx * fx + fy * fy - radius * radius;
  const float disc = bb * bb - 4.0f * aa * cc;
  if (aa < 1.0e-12f || disc < -1.0e-8f) {
    return false;
  }
  const float root = std::sqrt(std::max(disc, 0.0f));
  const float denom = 2.0f * aa;
  const float t0 = (-bb - root) / denom;
  const float t1 = (-bb + root) / denom;
  out[0][0] = a[0] + dx * t0;
  out[0][1] = a[1] + dy * t0;
  *n = 1;
  if (std::fabs(t1 - t0) > 1.0e-5f) {
    out[1][0] = a[0] + dx * t1;
    out[1][1] = a[1] + dy * t1;
    *n = 2;
  }
  return true;
}

static bool session_circle_circle_points(const float c0[2],
                                         float r0,
                                         const float c1[2],
                                         float r1,
                                         float out[2][2],
                                         int *n)
{
  *n = 0;
  const float dx = c1[0] - c0[0];
  const float dy = c1[1] - c0[1];
  const float dist = std::hypot(dx, dy);
  if (dist < 1.0e-8f || dist > r0 + r1 + 1.0e-5f || dist < std::fabs(r0 - r1) - 1.0e-5f) {
    return false;
  }
  const float along = (r0 * r0 - r1 * r1 + dist * dist) / (2.0f * dist);
  const float h2 = r0 * r0 - along * along;
  if (h2 < -1.0e-6f) {
    return false;
  }
  const float h = std::sqrt(std::max(h2, 0.0f));
  const float ux = dx / dist;
  const float uy = dy / dist;
  const float px = c0[0] + along * ux;
  const float py = c0[1] + along * uy;
  out[0][0] = px - h * uy;
  out[0][1] = py + h * ux;
  *n = 1;
  if (h > 1.0e-5f) {
    out[1][0] = px + h * uy;
    out[1][1] = py - h * ux;
    *n = 2;
  }
  return true;
}

static bool session_equal_exists(const Sketch *sk, int a, int b)
{
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.type != SKETCH_CONS_EQUAL) {
      continue;
    }
    if ((c.entity_a == a && c.entity_b == b) || (c.entity_a == b && c.entity_b == a)) {
      return true;
    }
  }
  return false;
}

static void session_link_arc_family(Sketch *sk, int arc)
{
  if (arc < 0 || arc >= sk->entities_num) {
    return;
  }
  const SketchEntity &src = sk->entities[arc];
  if (src.type != SKETCH_ENT_ARC || (src.flag & SKETCH_ENT_CONSTRUCTION) != 0 || src.p1 < 0) {
    return;
  }
  for (int i = 0; i < sk->entities_num; i++) {
    if (i == arc) {
      continue;
    }
    const SketchEntity &other = sk->entities[i];
    if (other.type != SKETCH_ENT_ARC || (other.flag & SKETCH_ENT_CONSTRUCTION) != 0 ||
        other.p0 != src.p0 || other.p1 < 0)
    {
      continue;
    }
    if (!session_equal_exists(sk, arc, i)) {
      session_add_constraint(sk, SKETCH_CONS_EQUAL, arc, i, 0, 0, 0.0f, nullptr);
    }
  }
}

static bool session_arc_family_has_point(const Sketch *sk, int arc, int point)
{
  if (arc < 0 || arc >= sk->entities_num || !session_idx_ok(sk, point)) {
    return false;
  }
  const SketchEntity &src = sk->entities[arc];
  if (src.type != SKETCH_ENT_ARC) {
    return false;
  }
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &other = sk->entities[i];
    if (other.type != SKETCH_ENT_ARC || (other.flag & SKETCH_ENT_CONSTRUCTION) != 0 ||
        other.p0 != src.p0)
    {
      continue;
    }
    if (point == other.p0 || point == other.p1 || point == other.p2) {
      return true;
    }
  }
  return false;
}

static bool session_radius_datum_is_end(const Sketch *sk, int arc, int anchor)
{
  if (!session_arc_family_has_point(sk, arc, anchor) || anchor == sk->entities[arc].p0) {
    return false;
  }
  return true;
}

static bool session_refit_arc_radius(Sketch *sk, int arc, float radius, int anchor)
{
  if (arc < 0 || arc >= sk->entities_num || radius < 1.0e-6f) {
    return false;
  }
  SketchEntity &e = sk->entities[arc];
  if (e.type != SKETCH_ENT_ARC || !session_idx_ok(sk, e.p0)) {
    return false;
  }
  if (e.p1 < 0 || e.p2 < 0) {
    session_set_radius(sk, arc, radius);
    return true;
  }
  std::vector<int> family;
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &other = sk->entities[i];
    if (other.type == SKETCH_ENT_ARC && (other.flag & SKETCH_ENT_CONSTRUCTION) == 0 &&
        other.p0 == e.p0 && other.p1 >= 0 && other.p2 >= 0)
    {
      family.push_back(i);
    }
  }
  bool any_cut = false;
  for (const int id : family) {
    if (session_arc_has_cutter(sk, id)) {
      any_cut = true;
    }
  }
  if (!any_cut) {
    for (const int id : family) {
      session_set_radius(sk, id, radius);
    }
    session_link_arc_family(sk, arc);
    return true;
  }
  int datum = -1;
  if (session_idx_ok(sk, anchor) && anchor != e.p0) {
    for (const int id : family) {
      if (anchor == sk->entities[id].p1 || anchor == sk->entities[id].p2) {
        datum = anchor;
        break;
      }
    }
  }
  float cxy[2] = {sk->points[e.p0].co[0], sk->points[e.p0].co[1]};
  if (datum >= 0) {
    float dx = cxy[0] - sk->points[datum].co[0];
    float dy = cxy[1] - sk->points[datum].co[1];
    float len = std::hypot(dx, dy);
    if (len < 1.0e-8f) {
      dx = 1.0f;
      dy = 0.0f;
      len = 1.0f;
    }
    cxy[0] = sk->points[datum].co[0] + dx / len * radius;
    cxy[1] = sk->points[datum].co[1] + dy / len * radius;
  }
  const float *center = cxy;
  auto place = [&](int point, int cutter, float out[2]) -> bool {
    if (!session_idx_ok(sk, point)) {
      return false;
    }
    if (point == datum) {
      out[0] = sk->points[point].co[0];
      out[1] = sk->points[point].co[1];
      return true;
    }
    const int ctype = (cutter >= 0 && cutter < sk->entities_num) ? sk->entities[cutter].type : -1;
    float hits[2][2];
    int n = 0;
    if (ctype == SKETCH_ENT_LINE) {
      const SketchEntity &ln = sk->entities[cutter];
      if (!session_idx_ok(sk, ln.p0) || !session_idx_ok(sk, ln.p1)) {
        return false;
      }
      if (!session_line_circle_points(
              sk->points[ln.p0].co, sk->points[ln.p1].co, center, radius, hits, &n))
      {
        return false;
      }
    }
    else if (ctype == SKETCH_ENT_ARC) {
      const SketchEntity &cut = sk->entities[cutter];
      if (!session_idx_ok(sk, cut.p0) || cut.radius < 1.0e-8f) {
        return false;
      }
      if (!session_circle_circle_points(
              center, radius, sk->points[cut.p0].co, cut.radius, hits, &n))
      {
        return false;
      }
      int best = -1;
      float best_d = 1.0e30f;
      for (int k = 0; k < n; k++) {
        const float ang = std::atan2(hits[k][1] - sk->points[cut.p0].co[1],
                                      hits[k][0] - sk->points[cut.p0].co[0]);
        if (!session_angle_on_arc(sk, cut, ang)) {
          continue;
        }
        const float d = len_v2v2(hits[k], sk->points[point].co);
        if (d < best_d) {
          best_d = d;
          best = k;
        }
      }
      if (best < 0) {
        return false;
      }
      out[0] = hits[best][0];
      out[1] = hits[best][1];
      return true;
    }
    else {
      float dx = sk->points[point].co[0] - center[0];
      float dy = sk->points[point].co[1] - center[1];
      float len = std::hypot(dx, dy);
      if (len < 1.0e-8f) {
        dx = 1.0f;
        dy = 0.0f;
        len = 1.0f;
      }
      out[0] = center[0] + dx / len * radius;
      out[1] = center[1] + dy / len * radius;
      return true;
    }
    int best = 0;
    float best_d = len_v2v2(hits[0], sk->points[point].co);
    for (int k = 1; k < n; k++) {
      const float d = len_v2v2(hits[k], sk->points[point].co);
      if (d < best_d) {
        best_d = d;
        best = k;
      }
    }
    out[0] = hits[best][0];
    out[1] = hits[best][1];
    return true;
  };
  struct SessionArcPlace {
    int arc;
    float q1[2];
    float q2[2];
    float sweep;
  };
  std::vector<SessionArcPlace> placed;
  placed.reserve(family.size());
  constexpr float tau = 6.2831853f;
  for (const int id : family) {
    const SketchEntity &src = sk->entities[id];
    float q1[2], q2[2];
    const int cut0 = session_arc_end_cutter(sk, id, SKETCH_SUB_P1);
    const int cut1 = session_arc_end_cutter(sk, id, SKETCH_SUB_P2);
    if (!place(src.p1, cut0, q1) || !place(src.p2, cut1, q2) || len_v2v2(q1, q2) < 1.0e-5f) {
      return false;
    }
    const float a0 = std::atan2(q1[1] - center[1], q1[0] - center[0]);
    const float a1 = std::atan2(q2[1] - center[1], q2[0] - center[0]);
    float rel = a1 - a0;
    while (rel - src.sweep > tau * 0.5f) {
      rel -= tau;
    }
    while (src.sweep - rel > tau * 0.5f) {
      rel += tau;
    }
    SessionArcPlace item;
    item.arc = id;
    item.q1[0] = q1[0];
    item.q1[1] = q1[1];
    item.q2[0] = q2[0];
    item.q2[1] = q2[1];
    item.sweep = rel;
    placed.push_back(item);
  }
  if (datum >= 0) {
    sk->points[e.p0].co[0] = cxy[0];
    sk->points[e.p0].co[1] = cxy[1];
  }
  for (const SessionArcPlace &item : placed) {
    SketchEntity &dst = sk->entities[item.arc];
    sk->points[dst.p1].co[0] = item.q1[0];
    sk->points[dst.p1].co[1] = item.q1[1];
    sk->points[dst.p2].co[0] = item.q2[0];
    sk->points[dst.p2].co[1] = item.q2[1];
    dst.sweep = item.sweep;
    session_set_radius(sk, item.arc, radius);
  }
  session_link_arc_family(sk, arc);
  return true;
}

static int session_add_arc_span(Sketch *sk, int center, float radius, float z, bool as_3d, float a0, float sweep)
{
  const float *c = sk->points[center].co;
  const int p1 = session_add_point(
      sk, c[0] + std::cos(a0) * radius, c[1] + std::sin(a0) * radius, 0, z, as_3d);
  const float a1 = a0 + sweep;
  const int p2 = session_add_point(
      sk, c[0] + std::cos(a1) * radius, c[1] + std::sin(a1) * radius, 0, z, as_3d);
  const int arc = session_add_entity(sk, SKETCH_ENT_ARC, center, p1, p2, radius, sweep);
  char name[32];
  SNPRINTF(name, "radius%d", arc);
  session_add_constraint(sk, SKETCH_CONS_DISTANCE, arc, arc, SKETCH_SUB_P0, SKETCH_SUB_P1, radius, name);
  return arc;
}

static bool session_trim_arc(Sketch *sk, int ent, const float xy[2])
{
  const int center = sk->entities[ent].p0;
  const float radius = sk->entities[ent].radius;
  const float sweep = sk->entities[ent].sweep;
  const bool full = sk->entities[ent].p1 < 0;
  const float cx = sk->points[center].co[0];
  const float cy = sk->points[center].co[1];
  const float z = session_point_local_z(sk->points[center]);
  const bool as_3d = (sk->points[center].flag & SKETCH_POINT_3D) != 0;
  std::vector<SessionArcCut> cuts;
  session_collect_circle_cuts(sk, ent, cuts);
  for (SessionArcCut &cut : cuts) {
    cut.ang = session_wrap_tau(cut.ang);
  }
  std::sort(cuts.begin(), cuts.end(), [](const SessionArcCut &a, const SessionArcCut &b) {
    return a.ang < b.ang;
  });
  {
    std::vector<SessionArcCut> compact;
    for (const SessionArcCut &cut : cuts) {
      if (!compact.empty() && std::fabs(compact.back().ang - cut.ang) < 1.0e-3f) {
        const bool have_line = sk->entities[compact.back().cutter].type == SKETCH_ENT_LINE;
        const bool new_line = sk->entities[cut.cutter].type == SKETCH_ENT_LINE;
        if (!have_line && new_line) {
          compact.back() = cut;
        }
        continue;
      }
      compact.push_back(cut);
    }
    cuts.swap(compact);
  }
  std::vector<float> angs;
  angs.reserve(cuts.size());
  for (const SessionArcCut &cut : cuts) {
    angs.push_back(cut.ang);
  }
  const float click = session_wrap_tau(std::atan2(xy[1] - cy, xy[0] - cx));
  const float a0 = full ? 0.0f :
                         std::atan2(sk->points[sk->entities[ent].p1].co[1] - cy,
                                    sk->points[sk->entities[ent].p1].co[0] - cx);
  float click_rel = std::atan2(xy[1] - cy, xy[0] - cx) - a0;
  constexpr float tau = 6.2831853f;
  if (sweep >= 0.0f) {
    while (click_rel < -1.0e-4f) {
      click_rel += tau;
    }
    while (click_rel >= tau) {
      click_rel -= tau;
    }
  }
  else {
    while (click_rel > 1.0e-4f) {
      click_rel -= tau;
    }
    while (click_rel <= -tau) {
      click_rel += tau;
    }
  }
  if (full) {
    if (angs.size() < 2) {
      sk->entities[ent].flag |= SKETCH_ENT_CONSTRUCTION;
      session_drop_entity_constraints(sk, ent);
      return true;
    }
    int hit = 0;
    for (int i = 0; i < int(angs.size()); i++) {
      const float a = angs[size_t(i)];
      const float b = (i + 1 < int(angs.size())) ? angs[size_t(i + 1)] : angs[0] + 6.2831853f;
      float c = click;
      if (c < a) {
        c += 6.2831853f;
      }
      if (c >= a && c <= b) {
        hit = i;
        break;
      }
    }
    const float gap_end = (hit + 1 < int(angs.size())) ? angs[size_t(hit + 1)] :
                                                         angs[0] + 6.2831853f;
    const float gap_start = angs[size_t(hit)];
    const float keep = (gap_start + 6.2831853f) - gap_end;
    session_drop_entity_constraints(sk, ent);
    sk->entities[ent].flag |= SKETCH_ENT_CONSTRUCTION;
    if (keep > 1.0e-3f && keep < 6.2831853f - 1.0e-3f) {
      const float start = std::fmod(gap_end, 6.2831853f);
      const int arc = session_add_arc_span(sk, center, radius, z, as_3d, start, keep);
      session_bind_new_arc(sk, arc, cuts);
    }
    return true;
  }
  std::vector<float> ts;
  for (float ang : angs) {
    float rel = ang - a0;
    constexpr float tau = 6.2831853f;
    if (sweep >= 0.0f) {
      while (rel < -1.0e-4f) {
        rel += tau;
      }
      while (rel >= tau) {
        rel -= tau;
      }
      if (rel > 1.0e-4f && rel < sweep - 1.0e-4f) {
        ts.push_back(rel / sweep);
      }
    }
    else {
      while (rel > 1.0e-4f) {
        rel -= tau;
      }
      while (rel <= -tau) {
        rel += tau;
      }
      if (rel < -1.0e-4f && rel > sweep + 1.0e-4f) {
        ts.push_back(rel / sweep);
      }
    }
  }
  if (ts.empty()) {
    sk->entities[ent].flag |= SKETCH_ENT_CONSTRUCTION;
    session_drop_entity_constraints(sk, ent);
    return true;
  }
  std::sort(ts.begin(), ts.end());
  const float tc = (std::fabs(sweep) > 1.0e-8f) ? std::clamp(click_rel / sweep, 0.0f, 1.0f) : 0.0f;
  float left = 0.0f;
  float right = 1.0f;
  for (float t : ts) {
    if (t < tc) {
      left = t;
    }
    else if (t > tc && right > t) {
      right = t;
    }
  }
  const int old_center = center;
  session_drop_entity_constraints(sk, ent);
  sk->entities[ent].flag |= SKETCH_ENT_CONSTRUCTION;
  if (left > 1.0e-3f) {
    const int arc = session_add_arc_span(sk, old_center, radius, z, as_3d, a0, sweep * left);
    session_bind_new_arc(sk, arc, cuts);
  }
  if (right < 1.0f - 1.0e-3f) {
    const int arc = session_add_arc_span(
        sk, old_center, radius, z, as_3d, a0 + sweep * right, sweep * (1.0f - right));
    session_bind_new_arc(sk, arc, cuts);
  }
  return true;
}

static bool session_trim_entity(Sketch *sk, int ent, const float xy[2])
{
  if (ent < 0 || ent >= sk->entities_num) {
    return false;
  }
  const SketchEntity &e = sk->entities[ent];
  const int uid = e.uid;
  const int before = sk->entities_num;
  if (e.type == SKETCH_ENT_LINE && e.p0 >= 0 && e.p1 >= 0) {
    const bool ok = session_trim_line(sk, ent, xy);
    session_pass_uid_to_new(sk, uid, before);
    return ok;
  }
  if (e.type == SKETCH_ENT_ARC && e.p0 >= 0) {
    const bool ok = session_trim_arc(sk, ent, xy);
    session_pass_uid_to_new(sk, uid, before);
    return ok;
  }
  if (ELEM(e.type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC)) {
    return session_trim_curve(sk, ent, xy);
  }
  return false;
}

static bool session_fillet_general(Sketch *sk, int ent_a, int ent_b, float radius, int *r_why)
{
  if (r_why != nullptr) {
    *r_why = 2;
  }
  if (ent_a < 0 || ent_b < 0 || ent_a == ent_b || radius < 1.0e-5f) {
    return false;
  }
  auto ends = [](const SketchEntity &e, int out[2]) -> int {
    if (e.type == SKETCH_ENT_LINE && e.p0 >= 0 && e.p1 >= 0) {
      out[0] = e.p0;
      out[1] = e.p1;
      return 2;
    }
    if (e.type == SKETCH_ENT_ARC && e.p1 >= 0 && e.p2 >= 0 && e.radius > 1.0e-6f) {
      out[0] = e.p1;
      out[1] = e.p2;
      return 2;
    }
    return 0;
  };
  int ea_ids[2], eb_ids[2];
  if (ends(sk->entities[ent_a], ea_ids) != 2 || ends(sk->entities[ent_b], eb_ids) != 2) {
    if (r_why != nullptr) {
      *r_why = 1;
    }
    return false;
  }
  auto same_end = [](const int a[2], const int b[2]) {
    return a[0] == b[0] || a[0] == b[1] || a[1] == b[0] || a[1] == b[1];
  };
  if (!same_end(ea_ids, eb_ids)) {
    float best = 1.0e30f;
    int bi = 0;
    int bj = 0;
    float scale = 1.0e-3f;
    for (int i = 0; i < 2; i++) {
      for (int j = 0; j < 2; j++) {
        if (!session_idx_ok(sk, ea_ids[i]) || !session_idx_ok(sk, eb_ids[j])) {
          continue;
        }
        const float d = len_v2v2(sk->points[ea_ids[i]].co, sk->points[eb_ids[j]].co);
        if (d < best) {
          best = d;
          bi = i;
          bj = j;
        }
      }
    }
    const SketchEntity &sa = sk->entities[ent_a];
    const SketchEntity &sb = sk->entities[ent_b];
    if (sa.type == SKETCH_ENT_LINE && session_idx_ok(sk, sa.p0) && session_idx_ok(sk, sa.p1)) {
      scale = std::max(scale, len_v2v2(sk->points[sa.p0].co, sk->points[sa.p1].co));
    }
    else if (sa.type == SKETCH_ENT_ARC) {
      scale = std::max(scale, sa.radius);
    }
    if (sb.type == SKETCH_ENT_LINE && session_idx_ok(sk, sb.p0) && session_idx_ok(sk, sb.p1)) {
      scale = std::max(scale, len_v2v2(sk->points[sb.p0].co, sk->points[sb.p1].co));
    }
    else if (sb.type == SKETCH_ENT_ARC) {
      scale = std::max(scale, sb.radius);
    }
    if (best <= std::max(1.0e-4f, scale * 0.02f)) {
      const int keep = ea_ids[bi];
      SketchEntity &eb = sk->entities[ent_b];
      if (eb.type == SKETCH_ENT_LINE) {
        if (bj == 0) {
          eb.p0 = keep;
        }
        else {
          eb.p1 = keep;
        }
      }
      else if (bj == 0) {
        eb.p1 = keep;
      }
      else {
        eb.p2 = keep;
      }
      ends(sk->entities[ent_b], eb_ids);
    }
  }
  int shared = -1;
  if (ea_ids[0] == eb_ids[0] || ea_ids[0] == eb_ids[1]) {
    shared = ea_ids[0];
  }
  else if (ea_ids[1] == eb_ids[0] || ea_ids[1] == eb_ids[1]) {
    shared = ea_ids[1];
  }
  else {
    if (r_why != nullptr) {
      *r_why = 1;
    }
    return false;
  }
  struct Corner {
    bool arc;
    int slot;
    int far;
    float dir[2];
    float avail;
    float center[2];
    float radius;
    float sweep_sign;
  };
  auto load = [&](int ent, Corner *o) -> bool {
    const SketchEntity &e = sk->entities[ent];
    const float *p = sk->points[shared].co;
    if (e.type == SKETCH_ENT_LINE) {
      o->arc = false;
      o->slot = (e.p0 == shared) ? 0 : 1;
      o->far = (e.p0 == shared) ? e.p1 : e.p0;
      if (!session_idx_ok(sk, o->far)) {
        return false;
      }
      const float dx = sk->points[o->far].co[0] - p[0];
      const float dy = sk->points[o->far].co[1] - p[1];
      o->avail = std::hypot(dx, dy);
      if (o->avail < 1.0e-6f) {
        return false;
      }
      o->dir[0] = dx / o->avail;
      o->dir[1] = dy / o->avail;
      return true;
    }
    if (e.type != SKETCH_ENT_ARC || e.p0 == shared || !session_idx_ok(sk, e.p0)) {
      return false;
    }
    o->arc = true;
    o->slot = (e.p1 == shared) ? 1 : 2;
    o->far = (e.p1 == shared) ? e.p2 : e.p1;
    o->radius = e.radius;
    o->sweep_sign = (e.sweep >= 0.0f) ? 1.0f : -1.0f;
    o->center[0] = sk->points[e.p0].co[0];
    o->center[1] = sk->points[e.p0].co[1];
    o->avail = std::fabs(e.sweep) * e.radius;
    const float rx = p[0] - o->center[0];
    const float ry = p[1] - o->center[1];
    const float rl = std::hypot(rx, ry);
    if (rl < 1.0e-6f || o->avail < 1.0e-6f) {
      return false;
    }
    float tx = -ry / rl;
    float ty = rx / rl;
    float sign = o->sweep_sign;
    if (o->slot == 2) {
      sign = -sign;
    }
    o->dir[0] = tx * sign;
    o->dir[1] = ty * sign;
    return true;
  };
  Corner ca, cb;
  if (!load(ent_a, &ca) || !load(ent_b, &cb)) {
    return false;
  }
  if (!ca.arc && !cb.arc) {
    return false;
  }
  const float p[2] = {sk->points[shared].co[0], sk->points[shared].co[1]};
  constexpr float tau = 6.2831853f;
  auto signed_delta = [&](float from, float to, float sign) {
    float d = to - from;
    if (sign >= 0.0f) {
      while (d < 0.0f) {
        d += tau;
      }
      while (d >= tau) {
        d -= tau;
      }
    }
    else {
      while (d > 0.0f) {
        d -= tau;
      }
      while (d <= -tau) {
        d += tau;
      }
    }
    return d;
  };
  auto on_arc = [&](const Corner &c, const float t[2], float *trim) -> bool {
    const float walk = (c.slot == 2) ? -c.sweep_sign : c.sweep_sign;
    const float span = signed_delta(std::atan2(p[1] - c.center[1], p[0] - c.center[0]),
                                    std::atan2(sk->points[c.far].co[1] - c.center[1],
                                               sk->points[c.far].co[0] - c.center[0]),
                                    walk);
    const float rel = signed_delta(std::atan2(p[1] - c.center[1], p[0] - c.center[0]),
                                   std::atan2(t[1] - c.center[1], t[0] - c.center[0]),
                                   walk);
    const float span_abs = std::fabs(span);
    const float rel_abs = std::fabs(rel);
    if (span_abs < 1.0e-3f || rel * span <= 0.0f || rel_abs <= 1.0e-3f ||
        rel_abs >= span_abs - 1.0e-3f)
    {
      return false;
    }
    *trim = rel_abs * c.radius;
    return *trim < c.avail - 1.0e-4f;
  };
  auto touch = [&](const float c[2], float big_r, const float f[2], float fr, float t[2]) -> bool {
    const float dx = f[0] - c[0];
    const float dy = f[1] - c[1];
    const float d = std::hypot(dx, dy);
    if (d < 1.0e-8f) {
      return false;
    }
    float best = 1.0e30f;
    for (int s = -1; s <= 1; s += 2) {
      const float tx = c[0] + float(s) * dx / d * big_r;
      const float ty = c[1] + float(s) * dy / d * big_r;
      const float err = std::fabs(std::hypot(tx - f[0], ty - f[1]) - fr);
      if (err < best) {
        best = err;
        t[0] = tx;
        t[1] = ty;
      }
    }
    return best < fr * 0.08f + 1.0e-3f;
  };
  float best_score = 1.0e30f;
  float best_ta[2], best_tb[2], best_f[2];
  float best_sweep = 0.0f;
  bool best_int_a = false;
  bool best_int_b = false;
  bool found = false;
  auto consider = [&](const float f[2], const float ta[2], const float tb[2], float score, bool int_a, bool int_b) {
    const float a0 = std::atan2(ta[1] - f[1], ta[0] - f[0]);
    const float to_b = std::atan2(tb[1] - f[1], tb[0] - f[0]);
    const float ccw = signed_delta(a0, to_b, 1.0f);
    const float cw = signed_delta(a0, to_b, -1.0f);
    auto mid_gap = [&](float sweep) {
      const float ang = a0 + sweep * 0.5f;
      const float mx = f[0] + std::cos(ang) * radius;
      const float my = f[1] + std::sin(ang) * radius;
      return std::hypot(mx - p[0], my - p[1]);
    };
    const float sweep = (mid_gap(ccw) <= mid_gap(cw)) ? ccw : cw;
    if (std::fabs(sweep) < 1.0e-3f || std::fabs(sweep) > 5.5f) {
      return;
    }
    const float bx = ca.dir[0] + cb.dir[0];
    const float by = ca.dir[1] + cb.dir[1];
    float rank = score;
    if (std::hypot(bx, by) > 1.0e-4f && (f[0] - p[0]) * bx + (f[1] - p[1]) * by <= 0.0f) {
      rank += 1.0e6f;
    }
    if (!(rank < best_score)) {
      return;
    }
    best_score = rank;
    best_sweep = sweep;
    best_int_a = int_a;
    best_int_b = int_b;
    copy_v2_v2(best_ta, ta);
    copy_v2_v2(best_tb, tb);
    copy_v2_v2(best_f, f);
    found = true;
  };
  auto circ_hits = [&](const float c0[2], float r0, const float c1[2], float r1, float hit[2][2]) -> int {
    const float dx = c1[0] - c0[0];
    const float dy = c1[1] - c0[1];
    const float d = std::hypot(dx, dy);
    if (d < 1.0e-6f || d > r0 + r1 + 1.0e-5f || d < std::fabs(r0 - r1) - 1.0e-5f) {
      return 0;
    }
    const float along = (r0 * r0 - r1 * r1 + d * d) / (2.0f * d);
    const float h = std::sqrt(std::max(r0 * r0 - along * along, 0.0f));
    const float ux = dx / d;
    const float uy = dy / d;
    const float px = c0[0] + along * ux;
    const float py = c0[1] + along * uy;
    if (h < 1.0e-5f) {
      hit[0][0] = px;
      hit[0][1] = py;
      return 1;
    }
    hit[0][0] = px - uy * h;
    hit[0][1] = py + ux * h;
    hit[1][0] = px + uy * h;
    hit[1][1] = py - ux * h;
    return 2;
  };
  if (ca.arc != cb.arc) {
    const Corner &line = ca.arc ? cb : ca;
    const Corner &arc = ca.arc ? ca : cb;
    const float n[2] = {-line.dir[1], line.dir[0]};
    const float rhos[2] = {arc.radius + radius, std::fabs(arc.radius - radius)};
    for (float rho : rhos) {
      if (rho < 1.0e-5f) {
        continue;
      }
      for (int s = -1; s <= 1; s += 2) {
        const float vx = p[0] + float(s) * radius * n[0] - arc.center[0];
        const float vy = p[1] + float(s) * radius * n[1] - arc.center[1];
        const float bq = 2.0f * (vx * line.dir[0] + vy * line.dir[1]);
        const float cq = vx * vx + vy * vy - rho * rho;
        const float disc = bq * bq - 4.0f * cq;
        if (disc < -1.0e-6f) {
          continue;
        }
        const float root = std::sqrt(std::max(disc, 0.0f));
        const float ts[2] = {(-bq - root) * 0.5f, (-bq + root) * 0.5f};
        for (float tlin : ts) {
          if (tlin <= 1.0e-4f || tlin >= line.avail - 1.0e-4f) {
            continue;
          }
          const float f[2] = {p[0] + float(s) * radius * n[0] + line.dir[0] * tlin,
                              p[1] + float(s) * radius * n[1] + line.dir[1] * tlin};
          const float tline[2] = {p[0] + line.dir[0] * tlin, p[1] + line.dir[1] * tlin};
          float tarc[2];
          float trim_arc = 0.0f;
          if (!touch(arc.center, arc.radius, f, radius, tarc) || !on_arc(arc, tarc, &trim_arc)) {
            continue;
          }
          const float ta_xy[2] = {ca.arc ? tarc[0] : tline[0], ca.arc ? tarc[1] : tline[1]};
          const float tb_xy[2] = {ca.arc ? tline[0] : tarc[0], ca.arc ? tline[1] : tarc[1]};
          const bool arc_internal = std::fabs(rho - (arc.radius + radius)) >
                                    std::fabs(rho - std::fabs(arc.radius - radius));
          consider(f, ta_xy, tb_xy, tlin + trim_arc, ca.arc ? arc_internal : false, ca.arc ? false : arc_internal);
        }
      }
    }
  }
  else {
    const float rho_a[2] = {ca.radius + radius, std::fabs(ca.radius - radius)};
    const float rho_b[2] = {cb.radius + radius, std::fabs(cb.radius - radius)};
    for (float ra : rho_a) {
      if (ra < 1.0e-5f) {
        continue;
      }
      for (float rb : rho_b) {
        if (rb < 1.0e-5f) {
          continue;
        }
        float hits[2][2];
        const int n = circ_hits(ca.center, ra, cb.center, rb, hits);
        for (int h = 0; h < n; h++) {
          float ta[2], tb[2];
          float trim_a = 0.0f;
          float trim_b = 0.0f;
          if (!touch(ca.center, ca.radius, hits[h], radius, ta) || !on_arc(ca, ta, &trim_a) ||
              !touch(cb.center, cb.radius, hits[h], radius, tb) || !on_arc(cb, tb, &trim_b))
          {
            continue;
          }
          const bool int_a = std::fabs(ra - (ca.radius + radius)) >
                             std::fabs(ra - std::fabs(ca.radius - radius));
          const bool int_b = std::fabs(rb - (cb.radius + radius)) >
                             std::fabs(rb - std::fabs(cb.radius - radius));
          consider(hits[h], ta, tb, trim_a + trim_b, int_a, int_b);
        }
      }
    }
  }
  if (!found) {
    return false;
  }
  const float lift = session_point_local_z(sk->points[shared]);
  const bool as_3d = (sk->points[shared].flag & SKETCH_POINT_3D) != 0;
  const int pta = session_add_point(sk, best_ta[0], best_ta[1], 0, lift, as_3d);
  const int ptb = session_add_point(sk, best_tb[0], best_tb[1], 0, lift, as_3d);
  const int pc = session_add_point(sk, best_f[0], best_f[1], 0, lift, as_3d);
  auto retarget = [&](int ent, const Corner &c, int npt) {
    SketchEntity &e = sk->entities[ent];
    if (!c.arc) {
      if (c.slot == 0) {
        e.p0 = npt;
      }
      else {
        e.p1 = npt;
      }
      session_sync_line_length(sk, ent);
      return;
    }
    if (c.slot == 1) {
      e.p1 = npt;
    }
    else {
      e.p2 = npt;
    }
    if (!session_idx_ok(sk, e.p0) || !session_idx_ok(sk, e.p1) || !session_idx_ok(sk, e.p2)) {
      return;
    }
    const float a0 = std::atan2(sk->points[e.p1].co[1] - sk->points[e.p0].co[1],
                                sk->points[e.p1].co[0] - sk->points[e.p0].co[0]);
    const float a1 = std::atan2(sk->points[e.p2].co[1] - sk->points[e.p0].co[1],
                                sk->points[e.p2].co[0] - sk->points[e.p0].co[0]);
    e.sweep = signed_delta(a0, a1, c.sweep_sign);
  };
  retarget(ent_a, ca, pta);
  retarget(ent_b, cb, ptb);
  const int arc = session_add_entity(sk, SKETCH_ENT_ARC, pc, pta, ptb, radius, best_sweep);
  char name[32];
  SNPRINTF(name, "fillet%d", arc);
  session_add_constraint(sk, SKETCH_CONS_DISTANCE, arc, arc, SKETCH_SUB_P0, SKETCH_SUB_P1, radius, name);
  const int cta = session_add_constraint(sk, SKETCH_CONS_TANGENT, ent_a, arc, 0, 0, 0.0f, nullptr);
  const int ctb = session_add_constraint(sk, SKETCH_CONS_TANGENT, ent_b, arc, 0, 0, 0.0f, nullptr);
  if (best_int_a) {
    sk->constraints[cta].flag |= SKETCH_CONS_TANGENT_INTERNAL;
  }
  if (best_int_b) {
    sk->constraints[ctb].flag |= SKETCH_CONS_TANGENT_INTERNAL;
  }
  if (r_why != nullptr) {
    *r_why = 0;
  }
  return true;
}

/** A placed fillet radius: not one, placed, or the new radius does not fit on the lines. */
enum {
  FILLET_PLACE_SKIP = 0,
  FILLET_PLACE_OK = 1,
  FILLET_PLACE_NO_FIT = 2,
};

/** The two lines tangent to fillet arc \a arc, when that is all it is tangent to. */
static bool session_fillet_tangent_lines(const Sketch *sk, int arc, int r_lines[2])
{
  int count = 0;
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &con = sk->constraints[i];
    if (con.type != SKETCH_CONS_TANGENT) {
      continue;
    }
    int other = -1;
    if (con.entity_a == arc) {
      other = con.entity_b;
    }
    else if (con.entity_b == arc) {
      other = con.entity_a;
    }
    else {
      continue;
    }
    if (other < 0 || other >= sk->entities_num || sk->entities[other].type != SKETCH_ENT_LINE) {
      return false;
    }
    if (count == 2 && other != r_lines[0] && other != r_lines[1]) {
      return false;
    }
    if (count < 2 && (count == 0 || other != r_lines[0])) {
      r_lines[count++] = other;
    }
  }
  return count == 2;
}

/**
 * Where fillet arc \a arc sits at \a radius on the same two lines, far ends unmoved.
 * Nothing is written. \return #FILLET_PLACE_OK, #FILLET_PLACE_SKIP or #FILLET_PLACE_NO_FIT.
 */
static int session_fillet_recut_target(const Sketch *sk,
                                       int arc,
                                       float radius,
                                       int &r_line_a,
                                       int &r_line_b,
                                       float r_ta[2],
                                       float r_tb[2],
                                       float r_center[2],
                                       float &r_sweep)
{
  if (arc < 0 || arc >= sk->entities_num || !(radius > 1.0e-5f)) {
    return FILLET_PLACE_NO_FIT;
  }
  const SketchEntity &fillet = sk->entities[arc];
  int lines[2];
  if (fillet.type != SKETCH_ENT_ARC || fillet.p0 < 0 || fillet.p1 < 0 || fillet.p2 < 0 ||
      !session_fillet_tangent_lines(sk, arc, lines))
  {
    return FILLET_PLACE_SKIP;
  }
  const int ta = fillet.p1;
  const int tb = fillet.p2;
  auto owns = [&](int line, int point) {
    const SketchEntity &line_ent = sk->entities[line];
    return line_ent.p0 == point || line_ent.p1 == point;
  };
  const int line_a = owns(lines[0], ta) ? lines[0] : (owns(lines[1], ta) ? lines[1] : -1);
  const int line_b = owns(lines[0], tb) ? lines[0] : (owns(lines[1], tb) ? lines[1] : -1);
  if (line_a < 0 || line_b < 0 || line_a == line_b) {
    return FILLET_PLACE_SKIP;
  }
  const int far_a = (sk->entities[line_a].p0 == ta) ? sk->entities[line_a].p1 : sk->entities[line_a].p0;
  const int far_b = (sk->entities[line_b].p0 == tb) ? sk->entities[line_b].p1 : sk->entities[line_b].p0;
  if (!session_idx_ok(sk, ta) || !session_idx_ok(sk, tb) || !session_idx_ok(sk, fillet.p0) ||
      !session_idx_ok(sk, far_a) || !session_idx_ok(sk, far_b))
  {
    return FILLET_PLACE_NO_FIT;
  }
  /* A locked tangent point or center cannot slide along the line. */
  auto locked = [&](int point) {
    return (sk->points[point].flag & (SKETCH_POINT_LOCK_X | SKETCH_POINT_LOCK_Y)) != 0;
  };
  if (locked(ta) || locked(tb) || locked(fillet.p0)) {
    return FILLET_PLACE_NO_FIT;
  }
  const float *a0 = sk->points[ta].co;
  const float *a1 = sk->points[far_a].co;
  const float *b0 = sk->points[tb].co;
  const float *b1 = sk->points[far_b].co;
  const float dax = a1[0] - a0[0];
  const float day = a1[1] - a0[1];
  const float dbx = b1[0] - b0[0];
  const float dby = b1[1] - b0[1];
  const float den = dax * dby - day * dbx;
  const float span = std::hypot(dax, day) * std::hypot(dbx, dby);
  if (!(span > 1.0e-12f) || std::fabs(den) < 1.0e-8f * span) {
    return FILLET_PLACE_NO_FIT;
  }
  const float ox = b0[0] - a0[0];
  const float oy = b0[1] - a0[1];
  const float t = (ox * dby - oy * dbx) / den;
  const float corner[2] = {a0[0] + t * dax, a0[1] + t * day};
  float da[2] = {a1[0] - corner[0], a1[1] - corner[1]};
  float db[2] = {b1[0] - corner[0], b1[1] - corner[1]};
  const float la = std::hypot(da[0], da[1]);
  const float lb = std::hypot(db[0], db[1]);
  const float along_a = (a0[0] - corner[0]) * da[0] + (a0[1] - corner[1]) * da[1];
  const float along_b = (b0[0] - corner[0]) * db[0] + (b0[1] - corner[1]) * db[1];
  if (!(la > 1.0e-6f) || !(lb > 1.0e-6f) || !(along_a > 0.0f) || !(along_b > 0.0f)) {
    return FILLET_PLACE_NO_FIT;
  }
  da[0] /= la;
  da[1] /= la;
  db[0] /= lb;
  db[1] /= lb;
  const float dot = std::clamp(da[0] * db[0] + da[1] * db[1], -1.0f, 1.0f);
  const float theta = std::acos(dot);
  if (theta < 1.0e-3f || theta > 3.14159265f - 1.0e-3f) {
    return FILLET_PLACE_NO_FIT;
  }
  const float tangent = radius / std::tan(theta * 0.5f);
  if (!(tangent < la) || !(tangent < lb)) {
    return FILLET_PLACE_NO_FIT;
  }
  r_ta[0] = corner[0] + da[0] * tangent;
  r_ta[1] = corner[1] + da[1] * tangent;
  r_tb[0] = corner[0] + db[0] * tangent;
  r_tb[1] = corner[1] + db[1] * tangent;
  float bis[2] = {da[0] + db[0], da[1] + db[1]};
  const float bl = std::hypot(bis[0], bis[1]);
  if (!(bl > 1.0e-8f)) {
    return FILLET_PLACE_NO_FIT;
  }
  bis[0] /= bl;
  bis[1] /= bl;
  const float center_d = radius / std::sin(theta * 0.5f);
  r_center[0] = corner[0] + bis[0] * center_d;
  r_center[1] = corner[1] + bis[1] * center_d;
  const float a0_ang = std::atan2(r_ta[1] - r_center[1], r_ta[0] - r_center[0]);
  const float a1_ang = std::atan2(r_tb[1] - r_center[1], r_tb[0] - r_center[0]);
  float sweep = a1_ang - a0_ang;
  if (sweep > 3.14159265f) {
    sweep -= 6.2831853f;
  }
  if (sweep < -3.14159265f) {
    sweep += 6.2831853f;
  }
  r_line_a = line_a;
  r_line_b = line_b;
  r_sweep = sweep;
  return FILLET_PLACE_OK;
}

/**
 * Put the line fillet of radius dimension \a arc, and every line fillet held equal to it, back on
 * those lines at \a radius. The far end of each line stays, so the corner is cut again instead of
 * the two lines being translated. A driving length on a cut line follows the new cut, as it does
 * when the fillet is first made: left alone it would pull the tangent point back.
 */
static int session_place_fillet_radius(Sketch *sk, int arc, float radius)
{
  Vector<int> group;
  group.append(arc);
  for (int n = 0; n < group.size(); n++) {
    for (int i = 0; i < sk->constraints_num; i++) {
      const SketchConstraint &con = sk->constraints[i];
      if (con.type != SKETCH_CONS_EQUAL) {
        continue;
      }
      int other = -1;
      if (con.entity_a == group[n]) {
        other = con.entity_b;
      }
      else if (con.entity_b == group[n]) {
        other = con.entity_a;
      }
      if (other < 0 || other >= sk->entities_num || sk->entities[other].type != SKETCH_ENT_ARC ||
          group.contains(other))
      {
        continue;
      }
      group.append(other);
    }
  }
  struct Target {
    int arc;
    int line_a;
    int line_b;
    float ta[2];
    float tb[2];
    float center[2];
    float sweep;
  };
  Vector<Target> targets;
  for (const int one : group) {
    Target target;
    target.arc = one;
    const int kind = session_fillet_recut_target(
        sk, one, radius, target.line_a, target.line_b, target.ta, target.tb, target.center, target.sweep);
    if (kind == FILLET_PLACE_SKIP) {
      if (one == arc) {
        return FILLET_PLACE_SKIP;
      }
      continue;
    }
    if (kind != FILLET_PLACE_OK) {
      return FILLET_PLACE_NO_FIT;
    }
    targets.append(target);
  }
  if (targets.is_empty()) {
    return FILLET_PLACE_SKIP;
  }
  Vector<int> lines;
  for (const Target &target : targets) {
    SketchEntity &fillet = sk->entities[target.arc];
    copy_v2_v2(sk->points[fillet.p1].co, target.ta);
    copy_v2_v2(sk->points[fillet.p2].co, target.tb);
    copy_v2_v2(sk->points[fillet.p0].co, target.center);
    fillet.radius = radius;
    fillet.sweep = target.sweep;
    lines.append_non_duplicates(target.line_a);
    lines.append_non_duplicates(target.line_b);
  }
  for (const int line : lines) {
    session_sync_line_length(sk, line);
  }
  return FILLET_PLACE_OK;
}

/** Arc whose center-to-start distance is \a ci, when that arc is a fillet of two lines. -1 otherwise. */
static int session_line_fillet_radius_arc(const Sketch *sk, int ci)
{
  if (sk == nullptr || ci < 0 || ci >= sk->constraints_num) {
    return -1;
  }
  const SketchConstraint &con = sk->constraints[ci];
  if (con.type != SKETCH_CONS_DISTANCE || con.entity_a != con.entity_b || con.entity_a < 0 ||
      con.entity_a >= sk->entities_num ||
      !ELEM(con.sub_a, SKETCH_SUB_P0, SKETCH_SUB_P1) ||
      !ELEM(con.sub_b, SKETCH_SUB_P0, SKETCH_SUB_P1) || con.sub_a == con.sub_b)
  {
    return -1;
  }
  const int arc = con.entity_a;
  int lines[2];
  int ignored_a = 0;
  int ignored_b = 0;
  float ignored_ta[2], ignored_tb[2], ignored_c[2];
  float ignored_sweep = 0.0f;
  if (session_fillet_recut_target(sk,
                                  arc,
                                  std::max(con.value, 1.0e-3f),
                                  ignored_a,
                                  ignored_b,
                                  ignored_ta,
                                  ignored_tb,
                                  ignored_c,
                                  ignored_sweep) == FILLET_PLACE_SKIP ||
      !session_fillet_tangent_lines(sk, arc, lines))
  {
    return -1;
  }
  return arc;
}

static bool session_fillet_lines(Sketch *sk, int line_a, int line_b, float radius, int *r_why)
{
  if (r_why != nullptr) {
    *r_why = 2;
  }
  if (line_a < 0 || line_b < 0 || radius < 1.0e-5f) {
    return false;
  }
  if (ELEM(sk->entities[line_a].type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC) ||
      ELEM(sk->entities[line_b].type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC))
  {
    const bool ok = session_fillet_curves(sk, line_a, line_b, radius);
    if (r_why != nullptr) {
      *r_why = ok ? 0 : 2;
    }
    return ok;
  }
  SketchEntity &a = sk->entities[line_a];
  SketchEntity &b = sk->entities[line_b];
  if (a.type != SKETCH_ENT_LINE || b.type != SKETCH_ENT_LINE) {
    return session_fillet_general(sk, line_a, line_b, radius, r_why);
  }
  int shared = -1;
  int a_far = -1;
  int b_far = -1;
  if (a.p0 == b.p0 || a.p0 == b.p1) {
    shared = a.p0;
    a_far = a.p1;
  }
  else if (a.p1 == b.p0 || a.p1 == b.p1) {
    shared = a.p1;
    a_far = a.p0;
  }
  else {
    if (r_why != nullptr) {
      *r_why = 1;
    }
    return false;
  }
  b_far = (b.p0 == shared) ? b.p1 : b.p0;
  float da[2] = {sk->points[a_far].co[0] - sk->points[shared].co[0],
                 sk->points[a_far].co[1] - sk->points[shared].co[1]};
  float db[2] = {sk->points[b_far].co[0] - sk->points[shared].co[0],
                 sk->points[b_far].co[1] - sk->points[shared].co[1]};
  const float la = std::hypot(da[0], da[1]);
  const float lb = std::hypot(db[0], db[1]);
  if (la < 1.0e-6f || lb < 1.0e-6f) {
    return false;
  }
  da[0] /= la;
  da[1] /= la;
  db[0] /= lb;
  db[1] /= lb;
  const float dot = std::clamp(da[0] * db[0] + da[1] * db[1], -1.0f, 1.0f);
  const float theta = std::acos(dot);
  if (theta < 1.0e-3f || theta > 3.14159265f - 1.0e-3f) {
    return false;
  }
  const float tangent = radius / std::tan(theta * 0.5f);
  if (tangent >= la || tangent >= lb) {
    return false;
  }
  const float lift = session_point_local_z(sk->points[shared]);
  const bool as_3d = (sk->points[shared].flag & SKETCH_POINT_3D) != 0;
  const int ta = session_add_point(sk,
                                   sk->points[shared].co[0] + da[0] * tangent,
                                   sk->points[shared].co[1] + da[1] * tangent,
                                   0,
                                   lift,
                                   as_3d);
  const int tb = session_add_point(sk,
                                   sk->points[shared].co[0] + db[0] * tangent,
                                   sk->points[shared].co[1] + db[1] * tangent,
                                   0,
                                   lift,
                                   as_3d);
  if (a.p0 == shared) {
    a.p0 = ta;
  }
  else {
    a.p1 = ta;
  }
  if (b.p0 == shared) {
    b.p0 = tb;
  }
  else {
    b.p1 = tb;
  }
  session_sync_line_length(sk, line_a);
  session_sync_line_length(sk, line_b);
  float bis[2] = {da[0] + db[0], da[1] + db[1]};
  const float bl = std::hypot(bis[0], bis[1]);
  bis[0] /= bl;
  bis[1] /= bl;
  const float center_d = radius / std::sin(theta * 0.5f);
  const int center = session_add_point(sk,
                                       sk->points[shared].co[0] + bis[0] * center_d,
                                       sk->points[shared].co[1] + bis[1] * center_d,
                                       0,
                                       lift,
                                       as_3d);
  float a0 = std::atan2(sk->points[ta].co[1] - sk->points[center].co[1],
                        sk->points[ta].co[0] - sk->points[center].co[0]);
  float a1 = std::atan2(sk->points[tb].co[1] - sk->points[center].co[1],
                        sk->points[tb].co[0] - sk->points[center].co[0]);
  float sweep = a1 - a0;
  if (sweep > 3.14159265f) {
    sweep -= 6.2831853f;
  }
  if (sweep < -3.14159265f) {
    sweep += 6.2831853f;
  }
  const int arc = session_add_entity(sk, SKETCH_ENT_ARC, center, ta, tb, radius, sweep);
  char name[32];
  SNPRINTF(name, "fillet%d", arc);
  session_add_constraint(sk, SKETCH_CONS_DISTANCE, arc, arc, SKETCH_SUB_P0, SKETCH_SUB_P1, radius, name);
  session_add_constraint(sk, SKETCH_CONS_TANGENT, line_a, arc, 0, 0, 0.0f, nullptr);
  session_add_constraint(sk, SKETCH_CONS_TANGENT, line_b, arc, 0, 0, 0.0f, nullptr);
  return true;
}

/* Defined below with the loop offset's links: a single curve's offset keeps its own. */
static void sketch_offset_curve_link_add(Object *ob,
                                         const int src,
                                         const int copy,
                                         const int rim,
                                         const float extra,
                                         const float dir[2]);

/* 36.6, in editcurve_sketch_b_offset.inc. */
static int session_offset_loose(Sketch *sk, int ent, const float side_xy[2], float distance);

static bool session_offset_entity(Sketch *sk,
                                  int ent,
                                  const float xy[2],
                                  float distance,
                                  Object *sketch_ob = nullptr,
                                  float fit_tol = 0.0f,
                                  bool loose = false)
{
  const SketchEntity &e = sk->entities[ent];
  if (loose && e.type == SKETCH_ENT_SPLINE) {
    return session_offset_loose(sk, ent, xy, distance) >= 0;
  }
  if (ELEM(e.type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC)) {
    return session_offset_curve(sk, ent, xy, distance, fit_tol) >= 0;
  }
  if (e.type == SKETCH_ENT_ARC && e.p0 >= 0 && e.radius > 1.0e-6f) {
    const float *c = sk->points[e.p0].co;
    const float dist_c = len_v2v2(c, xy);
    const float extra = (dist_c >= e.radius) ? distance : -distance;
    const float nr = e.radius + extra;
    if (nr < 1.0e-4f) {
      return false;
    }
    float dir[2] = {xy[0] - c[0], xy[1] - c[1]};
    const float dl = std::hypot(dir[0], dir[1]);
    if (dl < 1.0e-8f) {
      dir[0] = 1.0f;
      dir[1] = 0.0f;
    }
    else {
      dir[0] /= dl;
      dir[1] /= dl;
    }
    const float z = session_point_local_z(sk->points[e.p0]);
    const bool as_3d = (sk->points[e.p0].flag & SKETCH_POINT_3D) != 0;
    const int copy = session_add_entity(sk, SKETCH_ENT_ARC, e.p0, -1, -1, nr, 0.0f);
    const int rim = session_add_point(sk, c[0] + dir[0] * nr, c[1] + dir[1] * nr, 0, z, as_3d);
    const int rim_ent = session_add_entity(sk, SKETCH_ENT_POINT, rim, -1, -1, 0.0f, 0.0f);
    sk->entities[rim_ent].flag |= SKETCH_ENT_CONSTRUCTION;
    char name[32];
    SNPRINTF(name, "offset%d", copy);
    session_add_constraint(
        sk, SKETCH_CONS_DISTANCE, ent, rim_ent, SKETCH_SUB_BODY, SKETCH_SUB_P0, extra, name);
    session_add_constraint(
        sk, SKETCH_CONS_COINCIDENT, rim_ent, copy, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, nullptr);
    sketch_offset_curve_link_add(sketch_ob, ent, copy, rim, extra, dir);
    return true;
  }
  if (e.type != SKETCH_ENT_LINE || e.p0 < 0 || e.p1 < 0) {
    return false;
  }
  float dx = sk->points[e.p1].co[0] - sk->points[e.p0].co[0];
  float dy = sk->points[e.p1].co[1] - sk->points[e.p0].co[1];
  const float len = std::hypot(dx, dy);
  if (len < 1.0e-8f) {
    return false;
  }
  float nx = -dy / len;
  float ny = dx / len;
  const float side = (xy[0] - sk->points[e.p0].co[0]) * nx + (xy[1] - sk->points[e.p0].co[1]) * ny;
  if (side < 0.0f) {
    nx = -nx;
    ny = -ny;
  }
  const float z0 = session_point_local_z(sk->points[e.p0]);
  const float z1 = session_point_local_z(sk->points[e.p1]);
  const bool lift0 = (sk->points[e.p0].flag & SKETCH_POINT_3D) != 0;
  const bool lift1 = (sk->points[e.p1].flag & SKETCH_POINT_3D) != 0;
  const int q0 = session_add_point(
      sk, sk->points[e.p0].co[0] + nx * distance, sk->points[e.p0].co[1] + ny * distance, 0, z0, lift0);
  const int q1 = session_add_point(
      sk, sk->points[e.p1].co[0] + nx * distance, sk->points[e.p1].co[1] + ny * distance, 0, z1, lift1);
  const int copy = session_add_entity(sk, SKETCH_ENT_LINE, q0, q1, -1, 0.0f, 0.0f);
  session_add_constraint(sk, SKETCH_CONS_PARALLEL, ent, copy, 0, 0, 0.0f, nullptr);
  char name[32];
  SNPRINTF(name, "offset%d", copy);
  /* The solver measures the distance to the left of the original line, signed. */
  session_add_constraint(sk,
                         SKETCH_CONS_DISTANCE,
                         ent,
                         copy,
                         SKETCH_SUB_BODY,
                         SKETCH_SUB_P0,
                         (side < 0.0f) ? -distance : distance,
                         name);
  return true;
}

/** What #sketch_plane_from_ray put the sketch plane on. */
struct SketchFacePick {
  Object *host = nullptr;
  /** Sheet face, zero on a mesh. */
  int face_id = 0;
  /** The plane is the exact plane of the face, not a tangent plane of a curved one. */
  bool planar = false;
};

/**
 * Put the sketch plane of `sketch_ob` on the first face the world-space ray meets: a sheet
 * face, on its exact plane or the tangent plane at the hit, or a face of an evaluated mesh.
 * The sketch normal points out of the face and X runs along its nearest straight edge.
 */
static bool sketch_plane_from_ray(bContext *C,
                                  const Object *sketch_ob,
                                  Sketch *sk,
                                  const float orig[3],
                                  const float dir[3],
                                  SketchFacePick *r_pick)
{
  float best_t = 1.0e30f;
  float3 best_co(0.0f), best_no(0.0f, 0.0f, 1.0f), best_x(1.0f, 0.0f, 0.0f);
  bool found = false;
  bool has_x = false;
  *r_pick = SketchFacePick();
  Depsgraph *depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
  CTX_DATA_BEGIN (C, Object *, ob, visible_objects) {
    if (ob == sketch_ob || ob->data == nullptr) {
      continue;
    }
    if (ob->type == OB_SURF) {
      SheetFaceHit hit;
      if (ed_sheet_ray_face(ob, orig, dir, &hit) && hit.t < best_t) {
        best_t = hit.t;
        best_co = float3(hit.co);
        best_no = float3(hit.normal);
        best_x = float3(hit.edge_dir);
        has_x = hit.has_edge_dir;
        r_pick->host = ob;
        r_pick->face_id = hit.face_id;
        r_pick->planar = hit.planar;
        found = true;
      }
      continue;
    }
    if (ob->type != OB_MESH) {
      continue;
    }
    const Object *ob_eval = DEG_get_evaluated(depsgraph, ob);
    const Mesh *mesh = (ob_eval != nullptr) ? BKE_object_get_evaluated_mesh(ob_eval) : nullptr;
    if (mesh == nullptr) {
      mesh = id_cast<const Mesh *>(ob->data);
    }
    const Span<float3> verts = mesh->vert_positions();
    const Span<int> corners = mesh->corner_verts();
    const Span<int3> tris = mesh->corner_tris();
    const float4x4 world = ob->object_to_world();
    for (const int3 &tri : tris) {
      const float3 w0 = math::transform_point(world, verts[corners[tri[0]]]);
      const float3 w1 = math::transform_point(world, verts[corners[tri[1]]]);
      const float3 w2 = math::transform_point(world, verts[corners[tri[2]]]);
      float lambda = 0.0f;
      if (!isect_ray_tri_v3(orig, dir, w0, w1, w2, &lambda, nullptr) || lambda <= 0.0f ||
          lambda >= best_t)
      {
        continue;
      }
      const float3 n = math::cross(w1 - w0, w2 - w0);
      if (math::length_squared(n) < 1.0e-20f) {
        continue;
      }
      best_t = lambda;
      best_co = float3(orig) + float3(dir) * lambda;
      best_no = math::normalize(n);
      has_x = false;
      *r_pick = SketchFacePick();
      r_pick->host = ob;
      r_pick->planar = true;
      found = true;
    }
  }
  CTX_DATA_END;
  if (!found) {
    return false;
  }
  if (!has_x) {
    const float3 up = (std::fabs(best_no.z) > 0.9f) ? float3(1.0f, 0.0f, 0.0f) :
                                                      float3(0.0f, 0.0f, 1.0f);
    best_x = math::normalize(math::cross(up, best_no));
  }
  const float3 y = math::normalize(math::cross(best_no, best_x));
  float4x4 world_basis = float4x4::identity();
  world_basis.x_axis() = best_x;
  world_basis.y_axis() = y;
  world_basis.z_axis() = best_no;
  world_basis.location() = best_co;
  /* #Sketch.basis is in the local space of the sketch object. */
  const float4x4 local = math::invert(sketch_ob->object_to_world()) * world_basis;
  copy_m4_m4(sk->basis, local.ptr());
  return true;
}

/**
 * Keep the sheet body a sketch was put on with the sketch, so an extrude later finds it among
 * other bodies that touch the plane. A mesh face forgets it.
 */
static void sketch_note_host(Object *sketch_ob, const SketchFacePick &pick)
{
  ID *id = static_cast<ID *>(sketch_ob->data);
  IDProperty *props = IDP_EnsureProperties(id);
  if (props == nullptr) {
    return;
  }
  for (const char *name : {"sketch_host", "sketch_host_face", "sketch_host_curved"}) {
    if (IDProperty *have = IDP_GetPropertyFromGroup(props, name)) {
      IDP_FreeFromGroup(props, have);
    }
  }
  if (pick.face_id == 0 || pick.host == nullptr) {
    return;
  }
  IDPropertyTemplate val{};
  val.id = &pick.host->id;
  IDP_AddToGroup(props, IDP_New(IDP_ID, &val, "sketch_host"));
  IDPropertyTemplate face{};
  face.i = pick.face_id;
  IDP_AddToGroup(props, IDP_New(IDP_INT, &face, "sketch_host_face"));
  IDPropertyTemplate curved{};
  curved.i = pick.planar ? 0 : 1;
  IDP_AddToGroup(props, IDP_New(IDP_INT, &curved, "sketch_host_curved"));
}

/** The sheet body #sketch_note_host kept, or null. */
static Object *sketch_noted_host(const Object *sketch_ob)
{
  const ID *id = static_cast<const ID *>(sketch_ob->data);
  if (id->properties == nullptr) {
    return nullptr;
  }
  const IDProperty *prop = IDP_GetPropertyTypeFromGroup(id->properties, "sketch_host", IDP_ID);
  ID *host = (prop != nullptr) ? IDP_ID_get(prop) : nullptr;
  return (host != nullptr && GS(host->name) == ID_OB) ? id_cast<Object *>(host) : nullptr;
}

static bool session_attach_face(bContext *C,
                                SketchSession *session,
                                Sketch *sk,
                                const wmEvent *event,
                                SketchFacePick *r_pick)
{
  ARegion *region = CTX_wm_region(C);
  if (region == nullptr) {
    return false;
  }
  float ray_start[3], ray_dir[3];
  const float mval[2] = {float(event->mval[0]), float(event->mval[1])};
  ED_view3d_win_to_ray(region, mval, ray_start, ray_dir);
  if (!sketch_plane_from_ray(C, session->ob, sk, ray_start, ray_dir, r_pick)) {
    return false;
  }
  if (r_pick->face_id != 0) {
    session->host = r_pick->host;
  }
  /* Where the plane came from: the face it was taken off, #plane_face zero on a mesh face. */
  sk->plane_kind = SKETCH_PLANE_KIND_FACE;
  sk->plane_axis = 0;
  sk->plane_face = r_pick->face_id;
  sketch_note_host(session->ob, *r_pick);
  return true;
}

static bool session_circle_through(const float a[2], const float b[2], const float c[2], float center[2], float *radius)
{
  const float d = 2.0f * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
  if (std::fabs(d) < 1.0e-8f) {
    return false;
  }
  const float a2 = a[0] * a[0] + a[1] * a[1];
  const float b2 = b[0] * b[0] + b[1] * b[1];
  const float c2 = c[0] * c[0] + c[1] * c[1];
  center[0] = (a2 * (b[1] - c[1]) + b2 * (c[1] - a[1]) + c2 * (a[1] - b[1])) / d;
  center[1] = (a2 * (c[0] - b[0]) + b2 * (a[0] - c[0]) + c2 * (b[0] - a[0])) / d;
  *radius = std::hypot(a[0] - center[0], a[1] - center[1]);
  return *radius > 1.0e-6f;
}

static float session_sweep_via(const float center[2], const float a[2], const float b[2], const float via[2])
{
  constexpr float tau = 6.2831853f;
  const float a0 = std::atan2(a[1] - center[1], a[0] - center[0]);
  auto ccw = [&](const float p[2]) {
    float d = std::atan2(p[1] - center[1], p[0] - center[0]) - a0;
    while (d < 0.0f) {
      d += tau;
    }
    while (d >= tau) {
      d -= tau;
    }
    return d;
  };
  const float ab = ccw(b);
  const float av = ccw(via);
  if (av <= ab + 1.0e-4f) {
    return ab;
  }
  return ab - tau;
}

static int session_add_full_circle(Sketch *sk, float cx, float cy, float radius, float z, bool as_3d)
{
  const int center = session_add_point(sk, cx, cy, 0, z, as_3d);
  const int circle = session_add_entity(sk, SKETCH_ENT_ARC, center, -1, -1, radius, 0.0f);
  session_add_radius(sk, circle, radius, false);
  return circle;
}

/**
 * Room for \a count spline knots at the end of #Sketch.knots, filled with even values from 0 to 1
 * (a clamped vector when it is long enough to be one). \return The index of the first.
 */
static int session_push_knots(Sketch *sk, int count, const float *values = nullptr)
{
  const int base = sk->knots_num;
  float *knots = MEM_calloc_arrayN<float>(size_t(base + count), __func__);
  if (base > 0 && sk->knots != nullptr) {
    memcpy(knots, sk->knots, sizeof(float) * size_t(base));
    MEM_freeN(sk->knots);
  }
  for (int i = 0; i < count; i++) {
    knots[base + i] = values ? values[i] : float(i) / float(std::max(count - 1, 1));
  }
  sk->knots = knots;
  sk->knots_num = base + count;
  return base;
}

static int session_push_spline(Sketch *sk, const int *ids, int count, int order)
{
  if (count < 2) {
    return -1;
  }
  const int base = sk->extra_pts_num;
  const size_t capacity = sk->extra_pts ? MEM_allocN_len(sk->extra_pts) / sizeof(int) : 0;
  if (size_t(base + count) > capacity) {
    int *grown = MEM_calloc_arrayN<int>(
        std::max(size_t(base + count), std::max(capacity * 2, size_t(32))), __func__);
    if (base > 0) {
      memcpy(grown, sk->extra_pts, sizeof(int) * size_t(base));
    }
    MEM_SAFE_FREE(sk->extra_pts);
    sk->extra_pts = grown;
  }
  int *extra = sk->extra_pts;
  for (int i = 0; i < count; i++) {
    extra[base + i] = ids[i];
  }
  sk->extra_pts = extra;
  sk->extra_pts_num = base + count;
  const int ent = session_add_entity(sk, SKETCH_ENT_SPLINE, base, count, -1, 0.0f, 0.0f);
  sk->entities[ent]._pad = std::max(order, 2);
  return ent;
}

static bool session_chamfer_lines(Sketch *sk, int line_a, int line_b, float dist)
{
  if (line_a < 0 || line_b < 0 || line_a == line_b || dist < 1.0e-5f) {
    return false;
  }
  SketchEntity &a = sk->entities[line_a];
  SketchEntity &b = sk->entities[line_b];
  if (a.type != SKETCH_ENT_LINE || b.type != SKETCH_ENT_LINE) {
    return false;
  }
  int shared = -1;
  int a_far = -1;
  if (a.p0 == b.p0 || a.p0 == b.p1) {
    shared = a.p0;
    a_far = a.p1;
  }
  else if (a.p1 == b.p0 || a.p1 == b.p1) {
    shared = a.p1;
    a_far = a.p0;
  }
  else {
    return false;
  }
  const int b_far = (b.p0 == shared) ? b.p1 : b.p0;
  if (!session_idx_ok(sk, shared) || !session_idx_ok(sk, a_far) || !session_idx_ok(sk, b_far)) {
    return false;
  }
  float da[2] = {sk->points[a_far].co[0] - sk->points[shared].co[0],
                 sk->points[a_far].co[1] - sk->points[shared].co[1]};
  float db[2] = {sk->points[b_far].co[0] - sk->points[shared].co[0],
                 sk->points[b_far].co[1] - sk->points[shared].co[1]};
  const float la = std::hypot(da[0], da[1]);
  const float lb = std::hypot(db[0], db[1]);
  if (dist >= la || dist >= lb || la < 1.0e-6f || lb < 1.0e-6f) {
    return false;
  }
  da[0] /= la;
  da[1] /= la;
  db[0] /= lb;
  db[1] /= lb;
  const float lift = session_point_local_z(sk->points[shared]);
  const bool as_3d = (sk->points[shared].flag & SKETCH_POINT_3D) != 0;
  const int ta = session_add_point(sk,
                                   sk->points[shared].co[0] + da[0] * dist,
                                   sk->points[shared].co[1] + da[1] * dist,
                                   0,
                                   lift,
                                   as_3d);
  const int tb = session_add_point(sk,
                                   sk->points[shared].co[0] + db[0] * dist,
                                   sk->points[shared].co[1] + db[1] * dist,
                                   0,
                                   lift,
                                   as_3d);
  if (a.p0 == shared) {
    a.p0 = ta;
  }
  else {
    a.p1 = ta;
  }
  if (b.p0 == shared) {
    b.p0 = tb;
  }
  else {
    b.p1 = tb;
  }
  session_sync_line_length(sk, line_a);
  session_sync_line_length(sk, line_b);
  const int cut = session_add_entity(sk, SKETCH_ENT_LINE, ta, tb, -1, 0.0f, 0.0f);
  char name[32];
  SNPRINTF(name, "chamfer%d", cut);
  session_add_constraint(sk, SKETCH_CONS_DISTANCE, cut, cut, SKETCH_SUB_P0, SKETCH_SUB_P1, len_v2v2(sk->points[ta].co, sk->points[tb].co), name);
  return true;
}

/** Fraction at a distance measured along the curve from one of its ends. */
static bool session_curve_distance_fraction(const SketchCurve &curve,
                                            bool at_end,
                                            double distance,
                                            double &r_fraction)
{
  Vector<double2> points;
  Vector<double> params;
  BKE_sketch_curve_sample(curve, std::max(1.0e-9, curve.length * 1.0e-7), points, &params);
  double travelled = 0.0;
  for (int k = 1; k < points.size(); k++) {
    const int prev = at_end ? int(points.size()) - k : k - 1;
    const int next = at_end ? prev - 1 : k;
    const double length = math::distance(points[prev], points[next]);
    if (length > 0.0 && travelled + length >= distance) {
      const double share = (distance - travelled) / length;
      r_fraction = curve.span_frac(params[prev] + (params[next] - params[prev]) * share);
      return r_fraction > 1.0e-7 && r_fraction < 1.0 - 1.0e-7;
    }
    travelled += length;
  }
  return false;
}

/** Remove constraints on the cut-away corner; retain a circular radius size as a radius. */
static void session_chamfer_detach_end(Sketch *sk, int ent, bool at_end)
{
  const SketchEntity &entity = sk->entities[ent];
  const bool circular = ELEM(entity.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE);
  const int sub = circular ? (at_end ? SKETCH_SUB_P2 : SKETCH_SUB_P1) :
                             (at_end ? SKETCH_SUB_P1 : SKETCH_SUB_P0);
  int kept = 0;
  for (int i = 0; i < sk->constraints_num; i++) {
    SketchConstraint con = sk->constraints[i];
    const bool radius_size = entity.type == SKETCH_ENT_ARC &&
                             con.type == SKETCH_CONS_DISTANCE && con.entity_a == ent &&
                             con.entity_b == ent &&
                             ((con.sub_a == SKETCH_SUB_P0 && con.sub_b == sub) ||
                              (con.sub_b == SKETCH_SUB_P0 && con.sub_a == sub)) &&
                             !(con.flag & (SKETCH_CONS_ALONG_X | SKETCH_CONS_ALONG_Y));
    if (radius_size) {
      con.type = SKETCH_CONS_RADIUS;
      con.entity_b = -1;
      con.sub_a = con.sub_b = 0;
    }
    else if ((ELEM(con.type,
                   SKETCH_CONS_DISTANCE,
                   SKETCH_CONS_COINCIDENT,
                   SKETCH_CONS_SYMMETRIC,
                   SKETCH_CONS_SMOOTH) &&
              ((con.entity_a == ent && con.sub_a == sub) ||
               (con.entity_b == ent && con.sub_b == sub))) ||
             (con.type == SKETCH_CONS_MIDPOINT && con.entity_b == ent))
    {
      continue;
    }
    sk->constraints[kept] = con;
    if (sk->names != nullptr && kept != i) {
      memcpy(sk->names + size_t(kept) * 64, sk->names + size_t(i) * 64, 64);
    }
    kept++;
  }
  sk->constraints_num = kept;
}

/**
 * Trim any two open curves back by an equal arc length and join them with a straight chamfer.
 * The caller publishes only success: a failed trim or solve discards this temporary sketch.
 */
static bool session_chamfer_curves(Sketch *sk, int a, int b, float distance)
{
  SketchCurve ca, cb;
  if (a == b || !(distance > 1.0e-5f) || !session_curve(sk, a, ca) ||
      !session_curve(sk, b, cb) || ca.closed() || cb.closed() ||
      session_arc_span_referenced(sk, a) || session_arc_span_referenced(sk, b))
  {
    return false;
  }
  bool end_a, end_b;
  session_near_ends(sk, a, b, end_a, end_b);
  const int pa = session_curve_end_point(sk, a, end_a);
  const int pb = session_curve_end_point(sk, b, end_b);
  if (pa < 0 || pb < 0 ||
      len_v2v2(sk->points[pa].co, sk->points[pb].co) >
          1.0e-5f * std::max(1.0f, float(std::min(ca.length, cb.length))))
  {
    return false;
  }
  double fa, fb;
  if (!session_curve_distance_fraction(ca, end_a, distance, fa) ||
      !session_curve_distance_fraction(cb, end_b, distance, fb) ||
      math::distance(ca.eval(ca.at_frac(fa)), cb.eval(cb.at_frac(fb))) < 1.0e-6)
  {
    return false;
  }
  const int uid_a = session_uid(sk, a), uid_b = session_uid(sk, b);
  auto cut_back = [&](int uid, const SketchCurve &curve, double fraction, bool at_end) {
    const int ent = session_ent_of_uid(sk, uid);
    if (ent < 0) {
      return false;
    }
    session_chamfer_detach_end(sk, ent, at_end);
    if (sk->entities[ent].type == SKETCH_ENT_LINE) {
      const int old_end = session_curve_end_point(sk, ent, at_end);
      const double2 point = curve.eval(curve.at_frac(fraction));
      const int next = session_add_point(sk,
                                        float(point.x),
                                        float(point.y),
                                        0,
                                        session_point_local_z(sk->points[old_end]),
                                        sk->points[old_end].flag & SKETCH_POINT_3D);
      (at_end ? sk->entities[ent].p1 : sk->entities[ent].p0) = next;
      session_sync_line_length(sk, ent);
      return true;
    }
    const std::pair<double, double> part = at_end ? std::pair(0.0, fraction) :
                                                  std::pair(fraction, 1.0);
    return !session_curve_keep_parts(sk, ent, Span(&part, 1)).is_empty();
  };
  if (!cut_back(uid_a, ca, fa, end_a) || !cut_back(uid_b, cb, fb, end_b)) {
    return false;
  }
  a = session_ent_of_uid(sk, uid_a);
  b = session_ent_of_uid(sk, uid_b);
  if (a < 0 || b < 0) {
    return false;
  }
  const int p = session_curve_end_point(sk, a, end_a);
  const int q = session_curve_end_point(sk, b, end_b);
  const int bridge = session_add_entity(sk, SKETCH_ENT_LINE, p, q, -1, 0.0f, 0.0f);
  char name[32];
  SNPRINTF(name, "chamfer%d", bridge);
  session_add_constraint(sk,
                         SKETCH_CONS_DISTANCE,
                         bridge,
                         bridge,
                         SKETCH_SUB_P0,
                         SKETCH_SUB_P1,
                         len_v2v2(sk->points[p].co, sk->points[q].co),
                         name);
  SketchSolveResult info;
  return BKE_sketch_solve(sk, &info, nullptr);
}

static void session_line_hits(const Sketch *sk, int line, std::vector<float> &ts, bool infinite)
{
  const SketchEntity &e = sk->entities[line];
  const float *a = sk->points[e.p0].co;
  const float *b = sk->points[e.p1].co;
  for (int i = 0; i < sk->entities_num; i++) {
    if (i == line || (sk->entities[i].flag & SKETCH_ENT_CONSTRUCTION)) {
      continue;
    }
    const SketchEntity &o = sk->entities[i];
    if (o.type == SKETCH_ENT_LINE && session_idx_ok(sk, o.p0) && session_idx_ok(sk, o.p1)) {
      const float dax = b[0] - a[0];
      const float day = b[1] - a[1];
      const float dbx = sk->points[o.p1].co[0] - sk->points[o.p0].co[0];
      const float dby = sk->points[o.p1].co[1] - sk->points[o.p0].co[1];
      const float den = dax * dby - day * dbx;
      if (std::fabs(den) < 1.0e-10f) {
        continue;
      }
      const float ox = sk->points[o.p0].co[0] - a[0];
      const float oy = sk->points[o.p0].co[1] - a[1];
      const float t = (ox * dby - oy * dbx) / den;
      const float s = (ox * day - oy * dax) / den;
      if (s <= 1.0e-4f || s >= 1.0f - 1.0e-4f) {
        continue;
      }
      if (!infinite && (t <= 1.0e-4f || t >= 1.0f - 1.0e-4f)) {
        continue;
      }
      ts.push_back(t);
    }
    else if (o.type == SKETCH_ENT_ARC && session_idx_ok(sk, o.p0) && o.radius > 1.0e-8f) {
      std::vector<float> raw;
      const float p0[2] = {a[0], a[1]};
      const float p1[2] = {a[0] + (b[0] - a[0]) * 4.0f, a[1] + (b[1] - a[1]) * 4.0f};
      const float origin[2] = {a[0] - (b[0] - a[0]) * 4.0f, a[1] - (b[1] - a[1]) * 4.0f};
      session_line_circle_isect(infinite ? origin : p0, infinite ? p1 : b, sk->points[o.p0].co, o.radius, raw, true);
      const float dx = b[0] - a[0];
      const float dy = b[1] - a[1];
      const float len2 = dx * dx + dy * dy;
      if (len2 < 1.0e-12f) {
        continue;
      }
      for (float u : raw) {
        const float px = (infinite ? origin[0] : a[0]) + ((infinite ? p1[0] : b[0]) - (infinite ? origin[0] : a[0])) * u;
        const float py = (infinite ? origin[1] : a[1]) + ((infinite ? p1[1] : b[1]) - (infinite ? origin[1] : a[1])) * u;
        const float ang = std::atan2(py - sk->points[o.p0].co[1], px - sk->points[o.p0].co[0]);
        if (!session_angle_on_arc(sk, o, ang)) {
          continue;
        }
        ts.push_back(((px - a[0]) * dx + (py - a[1]) * dy) / len2);
      }
    }
  }
  /* Ellipses, conics and splines, along the line extended when asked. */
  std::vector<SessionCut> curved;
  session_curved_cuts(sk, line, curved, infinite);
  for (const SessionCut &cut : curved) {
    if (infinite || (cut.t > 1.0e-4 && cut.t < 1.0 - 1.0e-4)) {
      ts.push_back(float(cut.t));
    }
  }
}

static bool session_extend_line(Sketch *sk, int line, const float xy[2])
{
  SketchEntity &e = sk->entities[line];
  if (e.type != SKETCH_ENT_LINE || !session_idx_ok(sk, e.p0) || !session_idx_ok(sk, e.p1)) {
    return false;
  }
  const float *a = sk->points[e.p0].co;
  const float *b = sk->points[e.p1].co;
  const float dx = b[0] - a[0];
  const float dy = b[1] - a[1];
  const float len2 = dx * dx + dy * dy;
  if (len2 < 1.0e-12f) {
    return false;
  }
  const float tclick = ((xy[0] - a[0]) * dx + (xy[1] - a[1]) * dy) / len2;
  std::vector<float> ts;
  session_line_hits(sk, line, ts, true);
  float best = tclick;
  float best_abs = 1.0e30f;
  const bool forward = tclick >= 0.5f;
  for (float t : ts) {
    if (forward && t > 1.0f + 1.0e-4f && std::fabs(t - tclick) < best_abs) {
      best = t;
      best_abs = std::fabs(t - tclick);
    }
    else if (!forward && t < -1.0e-4f && std::fabs(t - tclick) < best_abs) {
      best = t;
      best_abs = std::fabs(t - tclick);
    }
  }
  if (!(best_abs < 1.0e29f)) {
    best = tclick;
  }
  const int end = forward ? e.p1 : e.p0;
  sk->points[end].co[0] = a[0] + dx * best;
  sk->points[end].co[1] = a[1] + dy * best;
  session_sync_line_length(sk, line);
  return true;
}

static bool session_split_line_parts(Sketch *sk, int line);

static bool session_split_line(Sketch *sk, int line)
{
  const int uid = sk->entities[line].uid;
  const int before = sk->entities_num;
  const bool ok = session_split_line_parts(sk, line);
  session_pass_uid_to_new(sk, uid, before);
  return ok;
}

static bool session_split_line_parts(Sketch *sk, int line)
{
  SketchEntity &e = sk->entities[line];
  if (e.type != SKETCH_ENT_LINE || !session_idx_ok(sk, e.p0) || !session_idx_ok(sk, e.p1)) {
    return false;
  }
  std::vector<float> ts;
  session_line_hits(sk, line, ts, false);
  if (ts.empty()) {
    return false;
  }
  ts.push_back(0.0f);
  ts.push_back(1.0f);
  std::sort(ts.begin(), ts.end());
  ts.erase(std::unique(ts.begin(), ts.end(), [](float p, float q) { return std::fabs(p - q) < 1.0e-4f; }), ts.end());
  const float ax = sk->points[e.p0].co[0];
  const float ay = sk->points[e.p0].co[1];
  const float bx = sk->points[e.p1].co[0];
  const float by = sk->points[e.p1].co[1];
  const float z = session_point_local_z(sk->points[e.p0]);
  const bool as_3d = (sk->points[e.p0].flag & SKETCH_POINT_3D) != 0;
  const int p0 = e.p0;
  const int p1 = e.p1;
  session_drop_entity_constraints(sk, line);
  sk->entities[line].flag |= SKETCH_ENT_CONSTRUCTION;
  auto at = [&](float t) {
    if (t <= 1.0e-4f) {
      return p0;
    }
    if (t >= 1.0f - 1.0e-4f) {
      return p1;
    }
    const float p[2] = {ax + (bx - ax) * t, ay + (by - ay) * t};
    const int near = session_nearest_point(sk, p, 1.0e-4f);
    if (near >= 0) {
      return near;
    }
    return session_add_point(sk, p[0], p[1], 0, z, as_3d);
  };
  for (int i = 0; i < int(ts.size()) - 1; i++) {
    const int qa = at(ts[size_t(i)]);
    const int qb = at(ts[size_t(i + 1)]);
    if (qa != qb) {
      session_add_entity(sk, SKETCH_ENT_LINE, qa, qb, -1, 0.0f, 0.0f);
    }
  }
  return true;
}

static bool session_inf_isect(const float a[2], const float da[2], const float b[2], const float db[2], float p[2])
{
  const float den = da[0] * db[1] - da[1] * db[0];
  if (std::fabs(den) < 1.0e-10f) {
    return false;
  }
  const float t = ((b[0] - a[0]) * db[1] - (b[1] - a[1]) * db[0]) / den;
  p[0] = a[0] + t * da[0];
  p[1] = a[1] + t * da[1];
  return true;
}

static int session_tangent_circle(Sketch *sk, int ia, int ib, float radius, const float hint[2], float z, bool as_3d)
{
  if (ia < 0 || ib < 0 || ia == ib || ia >= sk->entities_num || ib >= sk->entities_num || radius < 1.0e-5f) {
    return -1;
  }
  const SketchEntity &ea = sk->entities[ia];
  const SketchEntity &eb = sk->entities[ib];
  struct Cand {
    float c[2];
    bool in_a;
    bool in_b;
  };
  std::vector<Cand> cands;
  auto push = [&](float x, float y, bool in_a, bool in_b) {
    cands.push_back({{x, y}, in_a, in_b});
  };
  auto line_frame = [&](const SketchEntity &e, float p[2], float d[2], float n[2]) -> bool {
    if (e.type != SKETCH_ENT_LINE || !session_idx_ok(sk, e.p0) || !session_idx_ok(sk, e.p1)) {
      return false;
    }
    p[0] = sk->points[e.p0].co[0];
    p[1] = sk->points[e.p0].co[1];
    d[0] = sk->points[e.p1].co[0] - p[0];
    d[1] = sk->points[e.p1].co[1] - p[1];
    const float len = std::hypot(d[0], d[1]);
    if (len < 1.0e-8f) {
      return false;
    }
    d[0] /= len;
    d[1] /= len;
    n[0] = -d[1];
    n[1] = d[0];
    return true;
  };
  if (ea.type == SKETCH_ENT_LINE && eb.type == SKETCH_ENT_LINE) {
    float pa[2], da[2], na[2], pb[2], db[2], nb[2];
    if (!line_frame(ea, pa, da, na) || !line_frame(eb, pb, db, nb)) {
      return -1;
    }
    for (int sa = -1; sa <= 1; sa += 2) {
      for (int sb = -1; sb <= 1; sb += 2) {
        const float oa[2] = {pa[0] + na[0] * float(sa) * radius, pa[1] + na[1] * float(sa) * radius};
        const float ob[2] = {pb[0] + nb[0] * float(sb) * radius, pb[1] + nb[1] * float(sb) * radius};
        float hit[2];
        if (session_inf_isect(oa, da, ob, db, hit)) {
          push(hit[0], hit[1], false, false);
        }
      }
    }
  }
  else if ((ea.type == SKETCH_ENT_LINE && eb.type == SKETCH_ENT_ARC) ||
           (eb.type == SKETCH_ENT_LINE && ea.type == SKETCH_ENT_ARC))
  {
    const bool a_line = ea.type == SKETCH_ENT_LINE;
    const SketchEntity &ln = a_line ? ea : eb;
    const SketchEntity &arc = a_line ? eb : ea;
    float p[2], d[2], n[2];
    if (!line_frame(ln, p, d, n) || !session_idx_ok(sk, arc.p0) || arc.radius < 1.0e-6f) {
      return -1;
    }
    const float *c = sk->points[arc.p0].co;
    for (int s = -1; s <= 1; s += 2) {
      const float o[2] = {p[0] + n[0] * float(s) * radius, p[1] + n[1] * float(s) * radius};
      const float farp[2] = {o[0] + d[0] * 64.0f, o[1] + d[1] * 64.0f};
      const float back[2] = {o[0] - d[0] * 64.0f, o[1] - d[1] * 64.0f};
      const float radii[2] = {arc.radius + radius, std::fabs(arc.radius - radius)};
      for (int k = 0; k < 2; k++) {
        if (radii[k] < 1.0e-5f) {
          continue;
        }
        std::vector<float> ts;
        session_line_circle_isect(back, farp, c, radii[k], ts, true);
        for (float t : ts) {
          const bool internal = k == 1;
          const float x = back[0] + (farp[0] - back[0]) * t;
          const float y = back[1] + (farp[1] - back[1]) * t;
          if (a_line) {
            push(x, y, false, internal);
          }
          else {
            push(x, y, internal, false);
          }
        }
      }
    }
  }
  else if (ea.type == SKETCH_ENT_ARC && eb.type == SKETCH_ENT_ARC && session_idx_ok(sk, ea.p0) &&
           session_idx_ok(sk, eb.p0))
  {
    const float *c0 = sk->points[ea.p0].co;
    const float *c1 = sk->points[eb.p0].co;
    const float radii_a[2] = {ea.radius + radius, std::fabs(ea.radius - radius)};
    const float radii_b[2] = {eb.radius + radius, std::fabs(eb.radius - radius)};
    const float dx = c1[0] - c0[0];
    const float dy = c1[1] - c0[1];
    const float dist = std::hypot(dx, dy);
    if (dist < 1.0e-6f) {
      return -1;
    }
    for (int ka = 0; ka < 2; ka++) {
      for (int kb = 0; kb < 2; kb++) {
        const float r0 = radii_a[ka];
        const float r1 = radii_b[kb];
        if (r0 < 1.0e-5f || r1 < 1.0e-5f || dist > r0 + r1 + 1.0e-4f || dist < std::fabs(r0 - r1) - 1.0e-4f) {
          continue;
        }
        const float along = (r0 * r0 - r1 * r1 + dist * dist) / (2.0f * dist);
        const float h = std::sqrt(std::max(r0 * r0 - along * along, 0.0f));
        const float ux = dx / dist;
        const float uy = dy / dist;
        const int hits = (h < 1.0e-5f) ? 1 : 2;
        for (int hi = 0; hi < hits; hi++) {
          const float side = (hi == 0) ? -1.0f : 1.0f;
          push(c0[0] + along * ux - uy * h * side, c0[1] + along * uy + ux * h * side, ka == 1, kb == 1);
        }
      }
    }
  }
  else {
    return -1;
  }
  if (cands.empty()) {
    return -1;
  }
  const Cand *best = &cands[0];
  float best_d = len_v2v2(best->c, hint);
  for (const Cand &cand : cands) {
    const float d = len_v2v2(cand.c, hint);
    if (d < best_d) {
      best = &cand;
      best_d = d;
    }
  }
  const int circle = session_add_full_circle(sk, best->c[0], best->c[1], radius, z, as_3d);
  const int ta = session_add_constraint(sk, SKETCH_CONS_TANGENT, ia, circle, 0, 0, 0.0f, nullptr);
  const int tb = session_add_constraint(sk, SKETCH_CONS_TANGENT, ib, circle, 0, 0, 0.0f, nullptr);
  if (best->in_a) {
    sk->constraints[ta].flag |= SKETCH_CONS_TANGENT_INTERNAL;
  }
  if (best->in_b) {
    sk->constraints[tb].flag |= SKETCH_CONS_TANGENT_INTERNAL;
  }
  return circle;
}

static bool session_outgoing_tangent(const Sketch *sk, int ent, int end_pt, float tng[2])
{
  if (ent < 0 || ent >= sk->entities_num || !session_idx_ok(sk, end_pt)) {
    return false;
  }
  const SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1)) {
    const int other = (end_pt == e.p1) ? e.p0 : (end_pt == e.p0) ? e.p1 : -1;
    if (other < 0) {
      return false;
    }
    tng[0] = sk->points[end_pt].co[0] - sk->points[other].co[0];
    tng[1] = sk->points[end_pt].co[1] - sk->points[other].co[1];
  }
  else if (e.type == SKETCH_ENT_ARC && session_idx_ok(sk, e.p0) && e.radius > 1.0e-6f &&
           (end_pt == e.p1 || end_pt == e.p2))
  {
    const float rx = sk->points[end_pt].co[0] - sk->points[e.p0].co[0];
    const float ry = sk->points[end_pt].co[1] - sk->points[e.p0].co[1];
    const float sign = (e.sweep >= 0.0f) ? 1.0f : -1.0f;
    const float travel_x = -ry * sign;
    const float travel_y = rx * sign;
    if (end_pt == e.p2) {
      tng[0] = travel_x;
      tng[1] = travel_y;
    }
    else {
      tng[0] = -travel_x;
      tng[1] = -travel_y;
    }
  }
  else {
    return false;
  }
  const float len = std::hypot(tng[0], tng[1]);
  if (len < 1.0e-8f) {
    return false;
  }
  tng[0] /= len;
  tng[1] /= len;
  return true;
}

static bool session_tangent_arc_geom(const Sketch *sk,
                                    int ent,
                                    int end_pt,
                                    const float aim[2],
                                    float center[2],
                                    float *radius,
                                    float *sweep)
{
  if (!session_idx_ok(sk, end_pt)) {
    return false;
  }
  float tng[2];
  if (!session_outgoing_tangent(sk, ent, end_pt, tng)) {
    return false;
  }
  const float *s = sk->points[end_pt].co;
  const float vx = aim[0] - s[0];
  const float vy = aim[1] - s[1];
  const float n[2] = {-tng[1], tng[0]};
  const float denom = 2.0f * (vx * n[0] + vy * n[1]);
  if (std::fabs(denom) < 1.0e-8f) {
    return false;
  }
  const float r = (vx * vx + vy * vy) / denom;
  if (std::fabs(r) < 1.0e-5f) {
    return false;
  }
  center[0] = s[0] + n[0] * r;
  center[1] = s[1] + n[1] * r;
  *radius = std::fabs(r);
  const float a0 = std::atan2(s[1] - center[1], s[0] - center[0]);
  const float a1 = std::atan2(aim[1] - center[1], aim[0] - center[0]);
  float d = a1 - a0;
  constexpr float tau = 6.2831853f;
  while (d > 3.14159265f) {
    d -= tau;
  }
  while (d < -3.14159265f) {
    d += tau;
  }
  if (r > 0.0f && d < 0.0f) {
    d += tau;
  }
  if (r < 0.0f && d > 0.0f) {
    d -= tau;
  }
  *sweep = d;
  return std::fabs(d) > 1.0e-3f && std::fabs(d) < tau - 1.0e-3f;
}

/** One curve of a closed chain, in the order the chain runs. */
struct SketchChainPiece {
  int ent;
  /** Runs from its p1 to its p0 (a line) or from its end to its start (an arc). */  bool reversed;
};

/** The two end points of a line or an arc, start first. False for anything else. */
static bool session_curve_ends(const Sketch *sk, const int ent, int &r_a, int &r_b)
{
  const SketchEntity &e = sk->entities[ent];
  if ((e.flag & SKETCH_ENT_CONSTRUCTION) != 0) {
    return false;
  }
  if (e.type == SKETCH_ENT_LINE) {
    r_a = e.p0;
    r_b = e.p1;
  }
  else if (e.type == SKETCH_ENT_ARC && e.p1 >= 0 && e.p2 >= 0) {
    r_a = e.p1;
    r_b = e.p2;
  }
  else {
    return false;
  }
  return session_idx_ok(sk, r_a) && session_idx_ok(sk, r_b);
}

/**
 * The closed chain of lines and arcs through `ent`, in order. Curves meet where they share
 * a point or where their points coincide. False for an open chain or one that branches.
 */
static bool session_closed_chain(const Sketch *sk, const int ent, Vector<SketchChainPiece> &r_chain)
{
  r_chain.clear();
  int a = -1, b = -1;
  if (!session_curve_ends(sk, ent, a, b)) {
    return false;
  }
  auto same = [&](const int p, const int q) {
    return p == q || len_v2v2(sk->points[p].co, sk->points[q].co) < 1.0e-5f;
  };
  Vector<bool> used(sk->entities_num, false);
  used[ent] = true;
  r_chain.append({ent, false});
  const int start = a;
  int at = b;
  for (int guard = 0; guard < sk->entities_num; guard++) {
    if (same(at, start) && r_chain.size() >= 2) {
      return true;
    }
    int next = -1, next_end = -1, count = 0;
    bool next_rev = false;
    for (int i = 0; i < sk->entities_num; i++) {
      int p = -1, q = -1;
      if (used[i] || !session_curve_ends(sk, i, p, q)) {
        continue;
      }
      if (same(p, at) || same(q, at)) {
        count++;
        next = i;
        next_rev = !same(p, at);
        next_end = next_rev ? p : q;
      }
    }
    /* A third curve at the corner could close the chain another way: ambiguous. */
    if (count != 1) {
      return false;
    }
    used[next] = true;
    r_chain.append({next, next_rev});
    at = next_end;
  }
  return false;
}

/** A chain piece moved to the left of the way it runs. */
struct SketchOffsetPiece {
  bool arc = false;
  float2 a = float2(0.0f), b = float2(0.0f);
  /** Arc: center and radius after the offset. */
  float2 c = float2(0.0f);
  float r = 0.0f;
  /** Sign of the source arc's sweep, so a preview samples the same way. */
  float sweep = 0.0f;
};

static float2 session_perp(const float2 &v)
{
  return float2(-v.y, v.x);
}

/** The crossing of two offset pieces closest to `guess`, or `guess` when they miss. */
static float2 session_offset_corner(const SketchOffsetPiece &p,
                                    const SketchOffsetPiece &q,
                                    const float2 &guess)
{
  Vector<float2> hits;
  if (!p.arc && !q.arc) {
    const float2 u = math::normalize(p.b - p.a);
    const float2 v = math::normalize(q.b - q.a);
    const float den = u.x * v.y - u.y * v.x;
    if (std::fabs(den) > 1.0e-6f) {
      const float2 w = q.a - p.a;
      hits.append(p.a + u * ((w.x * v.y - w.y * v.x) / den));
    }
  }
  else if (p.arc != q.arc) {
    const SketchOffsetPiece &l = p.arc ? q : p;
    const SketchOffsetPiece &c = p.arc ? p : q;
    const float2 u = math::normalize(l.b - l.a);
    const float2 f = l.a - c.c;
    const float bq = math::dot(f, u);
    const float disc = bq * bq - (math::dot(f, f) - c.r * c.r);
    if (disc >= 0.0f) {
      const float s = std::sqrt(disc);
      hits.append(l.a + u * (-bq - s));
      hits.append(l.a + u * (-bq + s));
    }
  }
  else {
    const float d = math::distance(p.c, q.c);
    if (d > 1.0e-7f && d <= p.r + q.r && d >= std::fabs(p.r - q.r)) {
      const float x = (d * d + p.r * p.r - q.r * q.r) / (2.0f * d);
      const float h = std::sqrt(std::max(p.r * p.r - x * x, 0.0f));
      const float2 u = (q.c - p.c) / d;
      hits.append(p.c + u * x + session_perp(u) * h);
      hits.append(p.c + u * x - session_perp(u) * h);
    }
  }
  float2 best = guess;
  float best_d = 1.0e30f;
  for (const float2 &h : hits) {
    if (math::distance(h, guess) < best_d) {
      best_d = math::distance(h, guess);
      best = h;
    }
  }
  return best;
}

/* -------------------------------------------------------------------- */
/** \name Offsets that follow their source
 *
 * An offset ring of a chain stays tied to the curves it was made from: the solver holds each
 * offset curve at its distance, so a chain that moves takes its offset with it. A chain whose
 * *shape* changes (a referenced face outline after its face grew) moves the offset's corners
 * along with the ones of the source, which the solver alone does not do -- the ring would keep
 * its old places and its distance would drift. `sketch_offset_links` next to the sketch keeps,
 * per corner, the source point and the offset point it was put on, so #session_links_refresh
 * moves the ring by as much as its source corner moved and then lets the solver settle the
 * exact distance. Points are found by index and checked against the place they were last put
 * at, which survives the refresh moving the fixed source points before this runs.
 * \{ */

static constexpr const char *SKETCH_OFFSET_LINKS_GROUP = "sketch_offset_links";

static IDProperty *sketch_offset_links(Object *ob, bool ensure)
{
  ID *id = static_cast<ID *>(ob->data);
  IDProperty *sys = ensure ? IDP_ID_system_properties_ensure(id) : IDP_ID_system_properties_get(id);
  if (sys == nullptr) {
    return nullptr;
  }
  IDProperty *links = IDP_GetPropertyTypeFromGroup(sys, SKETCH_OFFSET_LINKS_GROUP, IDP_GROUP);
  if (links == nullptr && ensure) {
    links = bke::idprop::create_group(SKETCH_OFFSET_LINKS_GROUP).release();
    IDP_AddToGroup(sys, links);
  }
  return links;
}

/** Remember that the offset corner \a ring was put one step from the source corner \a src. */
static void sketch_offset_link_add(Object *ob,
                                   const int *src,
                                   const int *ring,
                                   const float *src_place,
                                   const float *ring_place,
                                   const int count)
{
  if (ob == nullptr || count <= 0) {
    return;
  }
  IDProperty *links = sketch_offset_links(ob, true);
  if (links == nullptr) {
    return;
  }
  char name[32];
  for (int n = BLI_listbase_count(&links->data.group);; n++) {
    SNPRINTF(name, "offset%d", n);
    if (IDP_GetPropertyFromGroup(links, name) == nullptr) {
      break;
    }
  }
  IDProperty *link = bke::idprop::create_group(name).release();
  IDP_AddToGroup(link, bke::idprop::create("src", Span<int>(src, count)).release());
  IDP_AddToGroup(link, bke::idprop::create("ring", Span<int>(ring, count)).release());
  IDP_AddToGroup(link, bke::idprop::create("src_place", Span<float>(src_place, 2 * count)).release());
  IDP_AddToGroup(link, bke::idprop::create("ring_place", Span<float>(ring_place, 2 * count)).release());
  IDP_AddToGroup(links, link);
}

/** Move every linked offset corner by as much as its source corner moved. \return The number of
 * corners that moved, or -1 when nothing is linked. */
static int sketch_offset_links_refresh(Object *ob, Sketch *sk, int *r_lost)
{
  if (r_lost != nullptr) {
    *r_lost = 0;
  }
  IDProperty *links = sketch_offset_links(ob, false);
  if (links == nullptr || BLI_listbase_is_empty(&links->data.group)) {
    return -1;
  }
  int moved = 0;
  Vector<IDProperty *> stale;
  for (IDProperty &link_ref : links->data.group) {
    IDProperty *link = &link_ref;
    IDProperty *src = IDP_GetPropertyTypeFromGroup(link, "src", IDP_ARRAY);
    IDProperty *ring = IDP_GetPropertyTypeFromGroup(link, "ring", IDP_ARRAY);
    IDProperty *src_place = IDP_GetPropertyTypeFromGroup(link, "src_place", IDP_ARRAY);
    IDProperty *ring_place = IDP_GetPropertyTypeFromGroup(link, "ring_place", IDP_ARRAY);
    if (src == nullptr || ring == nullptr || src_place == nullptr || ring_place == nullptr) {
      /* A single-curve offset's link, or one from an older file: not a corner map. */
      continue;
    }
    if (src->len != ring->len || src_place->len != 2 * src->len ||
        ring_place->len != 2 * ring->len)
    {
      stale.append(link);
      continue;
    }
    const int *srcs = static_cast<const int *>(IDP_array_voidp_get(src));
    const int *rings = static_cast<const int *>(IDP_array_voidp_get(ring));
    float *srcs_at = static_cast<float *>(IDP_array_voidp_get(src_place));
    float *rings_at = static_cast<float *>(IDP_array_voidp_get(ring_place));
    bool gone = false;
    for (int k = 0; k < src->len && !gone; k++) {
      if (!session_idx_ok(sk, srcs[k]) || !session_idx_ok(sk, rings[k])) {
        gone = true;
      }
    }
    if (gone) {
      /* Points were deleted: the ring is no longer this source's offset. */
      stale.append(link);
      if (r_lost != nullptr) {
        (*r_lost)++;
      }
      continue;
    }
    for (int k = 0; k < src->len; k++) {
      float *sa = srcs_at + 2 * k;
      float *ra = rings_at + 2 * k;
      const float *sc = sk->points[srcs[k]].co;
      const float *rc = sk->points[rings[k]].co;
      /* The ring corner goes exactly as far as the source corner did. A ring corner the user
       * moved by hand keeps that place and takes the source's move from there. */
      if (len_v2v2(sc, sa) > 1.0e-6f) {
        copy_v2_v2(sk->points[rings[k]].co, rc + (float2(sc) - float2(sa)));
        moved++;
      }
      copy_v2_v2(sa, sc);
      copy_v2_v2(ra, sk->points[rings[k]].co);
    }
  }
  for (IDProperty *link : stale) {
    IDP_FreeFromGroup(links, link);
  }
  return moved;
}

/** A single curve's offset that follows its source: the copy's radius is its source's plus the
 * signed distance the user asked for. The rim point, which carries the distance to the source
 * and the coincidence with the copy, moves with it. */
static void sketch_offset_curve_link_add(Object *ob,
                                         const int src,
                                         const int copy,
                                         const int rim,
                                         const float extra,
                                         const float dir[2])
{
  if (ob == nullptr) {
    return;
  }
  IDProperty *links = sketch_offset_links(ob, true);
  if (links == nullptr) {
    return;
  }
  char name[32];
  for (int n = BLI_listbase_count(&links->data.group);; n++) {
    SNPRINTF(name, "curve%d", n);
    if (IDP_GetPropertyFromGroup(links, name) == nullptr) {
      break;
    }
  }
  IDProperty *link = bke::idprop::create_group(name).release();
  IDP_AddToGroup(link, bke::idprop::create("src_ent", src).release());
  IDP_AddToGroup(link, bke::idprop::create("copy_ent", copy).release());
  IDP_AddToGroup(link, bke::idprop::create("rim", rim).release());
  IDP_AddToGroup(link, bke::idprop::create("extra", extra).release());
  IDP_AddToGroup(link, bke::idprop::create("dir", Span<float>(dir, 2)).release());
  IDP_AddToGroup(links, link);
}

/** Give every linked single-curve offset the radius of its source plus the distance, and put its
 * rim on the new radius along the way it was made. */
static int sketch_offset_curve_links_refresh(Object *ob, Sketch *sk, int *r_lost)
{
  if (r_lost != nullptr) {
    *r_lost = 0;
  }
  IDProperty *links = sketch_offset_links(ob, false);
  if (links == nullptr || BLI_listbase_is_empty(&links->data.group)) {
    return -1;
  }
  int moved = 0;
  Vector<IDProperty *> stale;
  for (IDProperty &link_ref : links->data.group) {
    IDProperty *link = &link_ref;
    const IDProperty *src = IDP_GetPropertyTypeFromGroup(link, "src_ent", IDP_INT);
    const IDProperty *copy = IDP_GetPropertyTypeFromGroup(link, "copy_ent", IDP_INT);
    const IDProperty *rim = IDP_GetPropertyTypeFromGroup(link, "rim", IDP_INT);
    const IDProperty *extra = IDP_GetPropertyTypeFromGroup(link, "extra", IDP_FLOAT);
    const IDProperty *dir = IDP_GetPropertyTypeFromGroup(link, "dir", IDP_ARRAY);
    if (src == nullptr || copy == nullptr || extra == nullptr || dir == nullptr || dir->len != 2) {
      continue;
    }
    const int s = IDP_int_get(src), c = IDP_int_get(copy);
    if (s < 0 || s >= sk->entities_num || c < 0 || c >= sk->entities_num) {
      stale.append(link);
      if (r_lost != nullptr) {
        (*r_lost)++;
      }
      continue;
    }
    SketchEntity &cs = sk->entities[c];
    SketchEntity &ss = sk->entities[s];
    const float want = ss.radius + IDP_float_get(extra);
    if (cs.type != SKETCH_ENT_ARC || want < 1.0e-4f) {
      stale.append(link);
      if (r_lost != nullptr) {
        (*r_lost)++;
      }
      continue;
    }
    if (std::fabs(cs.radius - want) > 1.0e-6f) {
      cs.radius = want;
      moved++;
    }
    if (rim != nullptr && session_idx_ok(sk, IDP_int_get(rim)) && session_idx_ok(sk, ss.p0) &&
        ss.p0 >= 0)
    {
      const float *d = static_cast<const float *>(IDP_array_voidp_get(dir));
      const float *center = sk->points[ss.p0].co;
      float2 on(center[0] + d[0] * want, center[1] + d[1] * want);
      if (len_v2v2(sk->points[IDP_int_get(rim)].co, on) > 1.0e-6f) {
        copy_v2_v2(sk->points[IDP_int_get(rim)].co, on);
        moved++;
      }
    }
  }
  for (IDProperty *link : stale) {
    IDP_FreeFromGroup(links, link);
  }
  return moved;
}

/** Where the corners of a linked ring are, after a solve moved them: the source's places as they
 * are now, and the ring's as the source plus the offset each corner kept. */
static void sketch_offset_links_settle(Object *ob, const Sketch *sk)
{
  IDProperty *links = sketch_offset_links(ob, false);
  if (links == nullptr) {
    return;
  }
  for (IDProperty &link_ref : links->data.group) {
    IDProperty *src = IDP_GetPropertyTypeFromGroup(&link_ref, "src", IDP_ARRAY);
    IDProperty *ring = IDP_GetPropertyTypeFromGroup(&link_ref, "ring", IDP_ARRAY);
    IDProperty *src_place = IDP_GetPropertyTypeFromGroup(&link_ref, "src_place", IDP_ARRAY);
    IDProperty *ring_place = IDP_GetPropertyTypeFromGroup(&link_ref, "ring_place", IDP_ARRAY);
    if (src == nullptr || ring == nullptr || src_place == nullptr || ring_place == nullptr ||
        src->len != ring->len || src_place->len != 2 * src->len ||
        ring_place->len != 2 * ring->len)
    {
      continue;
    }
    const int *srcs = static_cast<const int *>(IDP_array_voidp_get(src));
    const int *rings = static_cast<const int *>(IDP_array_voidp_get(ring));
    float *srcs_at = static_cast<float *>(IDP_array_voidp_get(src_place));
    float *rings_at = static_cast<float *>(IDP_array_voidp_get(ring_place));
    for (int k = 0; k < src->len; k++) {
      if (!session_idx_ok(const_cast<Sketch *>(sk), srcs[k]) ||
          !session_idx_ok(const_cast<Sketch *>(sk), rings[k]))
      {
        continue;
      }
      const float *sc = sk->points[srcs[k]].co;
      const float *rc = sk->points[rings[k]].co;
      /* The offset this corner keeps is what the solve gave it, so a later refresh moves the
       * ring by as much as the source and no more. */
      copy_v2_v2(srcs_at + 2 * k, sc);
      copy_v2_v2(rings_at + 2 * k, rc);
    }
  }
}

/** \} */

/** A closed offset whose corners are not extended to a point: round, smooth or chamfer. */
static bool session_offset_styled(Sketch *sk,
                                  const Span<SketchChainPiece> chain,
                                  const Span<SketchOffsetPiece> pieces,
                                  const Span<float2> corner,
                                  const Span<int> corner_idx,
                                  const Span<bool> smooth_at,
                                  float d,
                                  int corner_mode)
{
  const int n = int(chain.size());
  if (n < 2 || pieces.size() != n || corner.size() != n) {
    return false;
  }
  auto lift = [&](int src, float2 p) {
    const SketchPoint &old = sk->points[corner_idx[src]];
    return session_add_point(sk, p.x, p.y, 0, session_point_local_z(old), (old.flag & SKETCH_POINT_3D) != 0);
  };
  Vector<int> share(n, -1);
  for (int k = 0; k < n; k++) {
    if (smooth_at[k]) {
      share[k] = lift(k, pieces[k].a);
    }
  }
  Vector<int> a_pt(n, -1), b_pt(n, -1);
  for (int k = 0; k < n; k++) {
    const int next = (k + 1) % n;
    a_pt[k] = smooth_at[k] ? share[k] : lift(k, pieces[k].a);
    b_pt[k] = smooth_at[next] ? share[next] : lift(next, pieces[k].b);
  }
  char group[32] = "";
  bool shown = false;
  auto hold = [&](int orig, int copy, float value) {
    if (group[0] == '\0') {
      SNPRINTF(group, "offset%d", copy);
    }
    const int id = session_add_constraint(sk, SKETCH_CONS_OFFSET, orig, copy, 0, 0, value, group);
    if (shown && id >= 0) {
      sk->constraints[id].flag |= SKETCH_CONS_HIDDEN;
    }
    shown = true;
  };
  for (int k = 0; k < n; k++) {
    const int orig = chain[k].ent;
    const SketchEntity e = sk->entities[orig];
    const int start = chain[k].reversed ? b_pt[k] : a_pt[k];
    const int end = chain[k].reversed ? a_pt[k] : b_pt[k];
    if (e.type == SKETCH_ENT_LINE) {
      const int copy = session_add_entity(sk, SKETCH_ENT_LINE, start, end, -1, 0.0f, 0.0f);
      hold(orig, copy, chain[k].reversed ? -d : d);
    }
    else if (e.type == SKETCH_ENT_ARC) {
      const SketchOffsetPiece &op = pieces[k];
      const float2 s0(sk->points[e.p1].co);
      const float a0 = std::atan2(s0.y - op.c.y, s0.x - op.c.x);
      const float am = a0 + e.sweep * 0.5f;
      const float2 via = op.c + float2(std::cos(am), std::sin(am)) * op.r;
      const float sweep = session_sweep_via(op.c, sk->points[start].co, sk->points[end].co, via);
      const int copy = session_add_entity(sk, SKETCH_ENT_ARC, e.p0, start, end, op.r, sweep);
      hold(orig, copy, op.r - e.radius);
    }
  }
  const float rad = std::fabs(d);
  for (int k = 0; k < n; k++) {
    if (smooth_at[k]) {
      continue;
    }
    const int prev = (k + n - 1) % n;
    const int pa = b_pt[prev];
    const int pb = a_pt[k];
    if (pa < 0 || pb < 0 || pa == pb) {
      continue;
    }
    const float2 P(sk->points[pa].co);
    const float2 Q(sk->points[pb].co);
    if (math::distance(P, Q) < 1.0e-5f) {
      continue;
    }
    if (corner_mode == 3) {
      session_add_entity(sk, SKETCH_ENT_LINE, pa, pb, -1, 0.0f, 0.0f);
    }
    else if (corner_mode == 1 && rad > 1.0e-5f) {
      const float2 c = corner[k];
      const float2 mid = P + Q - c * 2.0f;
      if (math::length(mid) < 1.0e-8f) {
        session_add_entity(sk, SKETCH_ENT_LINE, pa, pb, -1, 0.0f, 0.0f);
        continue;
      }
      const float2 via = c + math::normalize(mid) * rad;
      const int center = lift(k, c);
      const float sweep = session_sweep_via(c, P, Q, via);
      session_add_entity(sk, SKETCH_ENT_ARC, center, pa, pb, rad, sweep);
    }
    else {
      auto tangent_end = [&](int piece) {
        const SketchOffsetPiece &op = pieces[piece];
        float2 t = op.arc ? float2(-(op.b.y - op.c.y), op.b.x - op.c.x) : (op.b - op.a);
        if (math::length(t) < 1.0e-8f) {
          return float2(1.0f, 0.0f);
        }
        t = math::normalize(t);
        if (math::dot(t, op.b - op.a) < 0.0f) {
          t = -t;
        }
        return t;
      };
      auto tangent_start = [&](int piece) {
        const SketchOffsetPiece &op = pieces[piece];
        float2 t = op.arc ? float2(-(op.a.y - op.c.y), op.a.x - op.c.x) : (op.b - op.a);
        if (math::length(t) < 1.0e-8f) {
          return float2(1.0f, 0.0f);
        }
        t = math::normalize(t);
        if (math::dot(t, op.b - op.a) < 0.0f) {
          t = -t;
        }
        return t;
      };
      const float gap = math::distance(P, Q);
      const float2 t0 = tangent_end(prev);
      const float2 t1 = tangent_start(k);
      const int c1 = lift(k, P + t0 * (gap / 3.0f));
      const int c2 = lift(k, Q - t1 * (gap / 3.0f));
      const int ids[4] = {pa, c1, c2, pb};
      session_push_spline(sk, ids, 4, 4);
    }
  }
  return true;
}

/** Both crossings of two offset pieces. Empty when a line misses a circle. */
static void session_offset_hits(const SketchOffsetPiece &p, const SketchOffsetPiece &q, Vector<float2> &hits)
{
  hits.clear();
  if (!p.arc && !q.arc) {
    const float2 u = math::normalize(p.b - p.a);
    const float2 v = math::normalize(q.b - q.a);
    const float den = u.x * v.y - u.y * v.x;
    if (std::fabs(den) > 1.0e-6f) {
      const float2 w = q.a - p.a;
      hits.append(p.a + u * ((w.x * v.y - w.y * v.x) / den));
    }
  }
  else if (p.arc != q.arc) {
    const SketchOffsetPiece &l = p.arc ? q : p;
    const SketchOffsetPiece &c = p.arc ? p : q;
    const float2 u = math::normalize(l.b - l.a);
    const float2 f = l.a - c.c;
    const float bq = math::dot(f, u);
    const float disc = bq * bq - (math::dot(f, f) - c.r * c.r);
    if (disc >= 0.0f) {
      const float s = std::sqrt(disc);
      hits.append(l.a + u * (-bq - s));
      hits.append(l.a + u * (-bq + s));
    }
  }
  else {
    const float d = math::distance(p.c, q.c);
    if (d > 1.0e-7f && d <= p.r + q.r && d >= std::fabs(p.r - q.r)) {
      const float x = (d * d + p.r * p.r - q.r * q.r) / (2.0f * d);
      const float h = std::sqrt(std::max(p.r * p.r - x * x, 0.0f));
      const float2 u = (q.c - p.c) / d;
      hits.append(p.c + u * x + session_perp(u) * h);
      hits.append(p.c + u * x - session_perp(u) * h);
    }
  }
}

/** Signed distance of `p` to the left of the directed line `a` to `b`. */
static float session_left_of_line(const float2 &a, const float2 &b, const float2 &p)
{
  const float2 d = b - a;
  const float len = math::length(d);
  if (len < 1.0e-12f) {
    return 0.0f;
  }
  return (d.x * (p.y - a.y) - d.y * (p.x - a.x)) / len;
}

/**
 * Offset the outer loop of the region that contains `xy`.
 *
 * A region can be closed by curves that only touch: a circle has no endpoints, and a tangent
 * line's ends lie on that circle without being those endpoints. The face is still a loop of
 * spans. Those spans are offset the way a chain is: lines stay parallel, arcs keep the same
 * center, and a corner is where the offset curves meet. Inward, because `xy` is inside the
 * region. False when the arc would shrink away or a line would turn back on itself.
 */
static void session_offset_push(Vector<float2> &pts, const float2 &p)
{
  if (!pts.is_empty() && math::distance(pts.last(), p) < 1.0e-5f) {
    return;
  }
  pts.append(p);
}

/** Samples one offset piece from \a from to \a to. An arc follows #SketchOffsetPiece.sweep. */
static void session_offset_span(const SketchOffsetPiece &op,
                                const float2 &from,
                                const float2 &to,
                                Vector<float2> &pts)
{
  if (!op.arc || op.r < 1.0e-6f) {
    session_offset_push(pts, from);
    session_offset_push(pts, to);
    return;
  }
  const float a0 = std::atan2(from.y - op.c.y, from.x - op.c.x);
  const float a1 = std::atan2(to.y - op.c.y, to.x - op.c.x);
  float raw = a1 - a0;
  constexpr float tau = 6.2831853f;
  if (op.sweep >= 0.0f) {
    while (raw <= 1.0e-4f) {
      raw += tau;
    }
  }
  else {
    while (raw >= -1.0e-4f) {
      raw -= tau;
    }
  }
  const int n = std::clamp(int(std::fabs(raw) / tau * 48.0f) + 1, 1, 64);
  session_offset_push(pts, from);
  for (int i = 1; i < n; i++) {
    const float t = a0 + raw * (float(i) / float(n));
    session_offset_push(pts, op.c + float2(std::cos(t), std::sin(t)) * op.r);
  }
  session_offset_push(pts, to);
}

/** The closed offset whose corners were extended to \a moved. Does not change the sketch. */
static void session_offset_preview_closed(const Span<SketchOffsetPiece> pieces,
                                         const Span<float2> moved,
                                         Vector<float2> &r_pts)
{
  r_pts.clear();
  const int n = int(moved.size());
  if (n < 2 || pieces.size() != n) {
    return;
  }
  for (int k = 0; k < n; k++) {
    session_offset_span(pieces[k], moved[k], moved[(k + 1) % n], r_pts);
  }
}

/** Round, smooth or chamfer corners, sampled the way #session_offset_styled builds them. */
static void session_offset_preview_styled(const Span<SketchOffsetPiece> pieces,
                                         const Span<float2> corner,
                                         const Span<bool> smooth_at,
                                         float d,
                                         int corner_mode,
                                         Vector<float2> &r_pts)
{
  r_pts.clear();
  const int n = int(pieces.size());
  const float rad = std::fabs(d);
  if (n < 2 || corner.size() != n || smooth_at.size() != n) {
    return;
  }
  auto tangent_end = [&](int piece) {
    const SketchOffsetPiece &op = pieces[piece];
    float2 t = op.arc ? float2(-(op.b.y - op.c.y), op.b.x - op.c.x) : (op.b - op.a);
    if (math::length(t) < 1.0e-8f) {
      return float2(1.0f, 0.0f);
    }
    t = math::normalize(t);
    if (math::dot(t, op.b - op.a) < 0.0f) {
      t = -t;
    }
    return t;
  };
  auto tangent_start = [&](int piece) {
    const SketchOffsetPiece &op = pieces[piece];
    float2 t = op.arc ? float2(-(op.a.y - op.c.y), op.a.x - op.c.x) : (op.b - op.a);
    if (math::length(t) < 1.0e-8f) {
      return float2(1.0f, 0.0f);
    }
    t = math::normalize(t);
    if (math::dot(t, op.b - op.a) < 0.0f) {
      t = -t;
    }
    return t;
  };
  for (int k = 0; k < n; k++) {
    session_offset_span(pieces[k], pieces[k].a, pieces[k].b, r_pts);
    const int next = (k + 1) % n;
    if (smooth_at[next]) {
      continue;
    }
    const float2 P = pieces[k].b;
    const float2 Q = pieces[next].a;
    if (math::distance(P, Q) < 1.0e-5f) {
      continue;
    }
    if (corner_mode == 3) {
      session_offset_push(r_pts, Q);
    }
    else if (corner_mode == 1 && rad > 1.0e-5f) {
      const float2 mid = P + Q - corner[next] * 2.0f;
      if (math::length(mid) < 1.0e-8f) {
        session_offset_push(r_pts, Q);
        continue;
      }
      const float2 via = corner[next] + math::normalize(mid) * rad;
      const float a0 = std::atan2(P.y - corner[next].y, P.x - corner[next].x);
      const float am = std::atan2(via.y - corner[next].y, via.x - corner[next].x);
      float turn = am - a0;
      constexpr float tau = 6.2831853f;
      while (turn > 3.14159265f) {
        turn -= tau;
      }
      while (turn < -3.14159265f) {
        turn += tau;
      }
      SketchOffsetPiece arc;
      arc.arc = true;
      arc.c = corner[next];
      arc.r = rad;
      arc.sweep = (turn >= 0.0f) ? 1.0f : -1.0f;
      session_offset_span(arc, P, Q, r_pts);
    }
    else {
      const float gap = math::distance(P, Q);
      const float2 c1 = P + tangent_end(k) * (gap / 3.0f);
      const float2 c2 = Q - tangent_start(next) * (gap / 3.0f);
      for (int s = 1; s <= 8; s++) {
        const float t = float(s) / 8.0f;
        const float u = 1.0f - t;
        const float2 p = P * (u * u * u) + c1 * (3.0f * u * u * t) + c2 * (3.0f * u * t * t) +
                         Q * (t * t * t);
        session_offset_push(r_pts, p);
      }
    }
  }
}

static bool session_offset_region(Sketch *sk,
                                  const float xy[2],
                                  const float distance,
                                  Object *sketch_ob,
                                  Vector<float2> *r_preview = nullptr)
{
  if (!(distance > 1.0e-8f)) {
    return false;
  }
  SketchRegions *regions = BKE_sketch_regions_new(sk);
  if (regions == nullptr || regions->region_num < 1) {
    BKE_sketch_regions_free(regions);
    return false;
  }
  const int region = BKE_sketch_region_at(sk, regions, xy[0], xy[1]);
  if (region < 0) {
    BKE_sketch_regions_free(regions);
    return false;
  }
  const int loop = regions->region_loops[region];
  const int s0 = regions->loop_spans[loop];
  const int s1 = regions->loop_spans[loop + 1];
  const int n = s1 - s0;
  if (n < 1) {
    BKE_sketch_regions_free(regions);
    return false;
  }

  struct Piece {
    int ent = -1;
    bool line = false;
    float2 a = float2(0.0f);
    float2 b = float2(0.0f);
    float2 c = float2(0.0f);
    float radius = 0.0f;
    float t0 = 0.0f;
    float t1 = 0.0f;
    int center = -1;
    SketchOffsetPiece off;
  };
  Vector<Piece> pcs(n);
  for (int i = 0; i < n; i++) {
    const SketchRegionSpan &span = regions->spans[s0 + i];
    SketchCurve curve;
    if (span.entity < 0 || !BKE_sketch_curve_build(sk, span.entity, curve)) {
      BKE_sketch_regions_free(regions);
      return false;
    }
    Piece &pc = pcs[i];
    pc.ent = span.entity;
    pc.t0 = span.t0;
    pc.t1 = span.t1;
    const double2 a = curve.eval(double(span.t0));
    const double2 b = curve.eval(double(span.t1));
    pc.a = float2(float(a.x), float(a.y));
    pc.b = float2(float(b.x), float(b.y));
    if (curve.type == SKETCH_CURVE_LINE) {
      pc.line = true;
    }
    else if (curve.type == SKETCH_CURVE_CIRCLE) {
      pc.c = float2(float(curve.c.x), float(curve.c.y));
      pc.radius = float(curve.rx);
      pc.center = sk->entities[span.entity].p0;
      const bool whole = curve.periodic &&
                         std::fabs(std::fabs(double(span.t1) - double(span.t0)) - curve.period) <
                             1.0e-3 * std::max(curve.period, 1.0);
      if (n == 1 && whole) {
        const int ent = span.entity;
        BKE_sketch_regions_free(regions);
        return session_offset_entity(sk, ent, xy, distance, sketch_ob);
      }
    }
    else {
      BKE_sketch_regions_free(regions);
      return false;
    }
  }
  BKE_sketch_regions_free(regions);

  /* The trace welds a corner that the span ends only approach. Project that one point back
   * onto each curve so a tangent line and its arc still meet after the offset. */
  Vector<float2> corner(n);
  for (int k = 0; k < n; k++) {
    const Piece &prev = pcs[(k + n - 1) % n];
    corner[k] = (math::distance(prev.b, pcs[k].a) <= 0.05f) ? (prev.b + pcs[k].a) * 0.5f : pcs[k].a;
  }
  for (int k = 0; k < n; k++) {
    Piece &pc = pcs[k];
    const float2 ca = corner[k];
    const float2 cb = corner[(k + 1) % n];
    if (pc.line) {
      const SketchEntity &e = sk->entities[pc.ent];
      const float2 p0(sk->points[e.p0].co);
      const float2 p1(sk->points[e.p1].co);
      const float2 dir = p1 - p0;
      const float len2 = math::dot(dir, dir);
      auto on_line = [&](const float2 &p) {
        if (len2 < 1.0e-12f) {
          return p0;
        }
        return p0 + dir * (math::dot(p - p0, dir) / len2);
      };
      pc.a = on_line(ca);
      pc.b = on_line(cb);
    }
    else {
      const float2 ua = ca - pc.c;
      const float2 ub = cb - pc.c;
      if (math::length(ua) < 1.0e-8f || math::length(ub) < 1.0e-8f) {
        return false;
      }
      pc.a = pc.c + math::normalize(ua) * pc.radius;
      pc.b = pc.c + math::normalize(ub) * pc.radius;
    }
  }

  /* Outer loops run counter-clockwise, so the left of each span is the inside. */
  float area = 0.0f;
  for (int k = 0; k < n; k++) {
    const float2 &p = pcs[k].a;
    const float2 &q = pcs[(k + 1) % n].a;
    area += p.x * q.y - q.x * p.y;
  }
  const float step = (area >= 0.0f) ? distance : -distance;

  for (Piece &pc : pcs) {
    SketchOffsetPiece &op = pc.off;
    if (pc.line) {
      const float2 dir = pc.b - pc.a;
      if (math::length(dir) < 1.0e-8f) {
        return false;
      }
      const float2 nrm = session_perp(math::normalize(dir));
      op.a = pc.a + nrm * step;
      op.b = pc.b + nrm * step;
    }
    else {
      const float run = pc.t1 - pc.t0;
      op.arc = true;
      op.c = pc.c;
      op.sweep = run;
      op.r = (run > 0.0f) ? pc.radius - step : pc.radius + step;
      if (op.r < 1.0e-4f) {
        return false;
      }
      const float2 ua = pc.a - pc.c;
      const float2 ub = pc.b - pc.c;
      if (math::length(ua) < 1.0e-8f || math::length(ub) < 1.0e-8f) {
        return false;
      }
      op.a = pc.c + math::normalize(ua) * op.r;
      op.b = pc.c + math::normalize(ub) * op.r;
    }
  }

  /* A tangent line and its arc leave the old contact when one grows and the other steps
   * inward. The corner is the crossing that stays on the arc's span, not the far one. */
  Vector<float2> moved(n);
  auto hit_score = [](const Piece &pc, const float2 &hit) -> float {
    if (pc.line) {
      return 0.0f;
    }
    const float mid = (pc.t0 + pc.t1) * 0.5f;
    const float ang = std::atan2(hit.y - pc.c.y, hit.x - pc.c.x);
    return session_ang_delta(mid, ang);
  };
  for (int k = 0; k < n; k++) {
    const Piece &prev_pc = pcs[(k + n - 1) % n];
    const Piece &next_pc = pcs[k];
    const float2 guess = (prev_pc.off.b + next_pc.off.a) * 0.5f;
    if (math::distance(prev_pc.off.b, next_pc.off.a) < 1.0e-3f) {
      moved[k] = guess;
      continue;
    }
    Vector<float2> hits;
    session_offset_hits(prev_pc.off, next_pc.off, hits);
    if (hits.is_empty()) {
      return false;
    }
    float best = 1.0e30f;
    float2 pick = hits[0];
    for (const float2 &hit : hits) {
      const float score = hit_score(prev_pc, hit) + hit_score(next_pc, hit);
      if (score < best) {
        best = score;
        pick = hit;
      }
    }
    moved[k] = pick;
  }
  for (int k = 0; k < n; k++) {
    if (pcs[k].line &&
        math::dot(moved[(k + 1) % n] - moved[k], pcs[k].b - pcs[k].a) <= 0.0f)
    {
      return false;
    }
  }

  if (r_preview != nullptr) {
    Vector<SketchOffsetPiece> pieces(n);
    for (int k = 0; k < n; k++) {
      pieces[k] = pcs[k].off;
    }
    session_offset_preview_closed(pieces, moved, *r_preview);
    return true;
  }

  Vector<int> pts(n);
  for (int k = 0; k < n; k++) {
    const int ref = pcs[k].line ? sk->entities[pcs[k].ent].p0 : pcs[k].center;
    const SketchPoint &old = sk->points[ref];
    pts[k] = session_add_point(
        sk, moved[k].x, moved[k].y, 0, session_point_local_z(old), (old.flag & SKETCH_POINT_3D) != 0);
  }

  char group[32] = "";
  bool shown = false;
  auto hold = [&](int orig, int copy, float value) {
    if (group[0] == '\0') {
      SNPRINTF(group, "offset%d", copy);
    }
    const int id = session_add_constraint(sk, SKETCH_CONS_OFFSET, orig, copy, 0, 0, value, group);
    /* The source line only touches the circle, so a solved offset fights that tangent.
     * The distance stays visible, and the arc equations hold the new corners. */
    if (id >= 0) {
      sk->constraints[id].flag |= SKETCH_CONS_REFERENCE;
      if (shown) {
        sk->constraints[id].flag |= SKETCH_CONS_HIDDEN;
      }
    }
    shown = true;
  };

  Vector<int> srcs, rings;
  Vector<float> src_place, ring_place;
  for (int k = 0; k < n; k++) {
    const int orig = pcs[k].ent;
    const SketchEntity e = sk->entities[orig];
    const int pa = pts[k];
    const int pb = pts[(k + 1) % n];
    if (pcs[k].line) {
      const int copy = session_add_entity(sk, SKETCH_ENT_LINE, pa, pb, -1, 0.0f, 0.0f);
      const float2 p0(sk->points[e.p0].co);
      const float2 p1(sk->points[e.p1].co);
      hold(orig, copy, session_left_of_line(p0, p1, moved[k]));
      int src = -1;
      if (math::distance(p0, pcs[k].a) < 1.0e-3f) {
        src = e.p0;
      }
      else if (math::distance(p1, pcs[k].a) < 1.0e-3f) {
        src = e.p1;
      }
      if (src >= 0) {
        srcs.append(src);
        rings.append(pa);
        src_place.append(sk->points[src].co[0]);
        src_place.append(sk->points[src].co[1]);
        ring_place.append(moved[k].x);
        ring_place.append(moved[k].y);
      }
    }
    else {
      const float2 c(sk->points[pcs[k].center].co);
      const float mid = (pcs[k].t0 + pcs[k].t1) * 0.5f;
      const float center[2] = {c.x, c.y};
      const float via[2] = {c.x + std::cos(mid) * pcs[k].off.r, c.y + std::sin(mid) * pcs[k].off.r};
      const float sweep = session_sweep_via(center, sk->points[pa].co, sk->points[pb].co, via);
      const int copy = session_add_entity(
          sk, SKETCH_ENT_ARC, pcs[k].center, pa, pb, pcs[k].off.r, sweep);
      hold(orig, copy, pcs[k].off.r - e.radius);
    }
  }
  if (sketch_ob != nullptr && !srcs.is_empty()) {
    sketch_offset_link_add(
        sketch_ob, srcs.data(), rings.data(), src_place.data(), ring_place.data(), int(srcs.size()));
  }
  return true;
}

/**
 * Offset the whole closed chain through `ent` by `distance`: inward when `xy` is inside the
 * chain, else outward. Lines stay parallel to theirs at a named distance, arcs keep their
 * center, and corners go where the offset curves cross. \a corner_mode 1 rounds the gap, 2 fills
 * it with a smooth cubic, 3 chamfers it; 0 extends the sides to a point. False when there is no
 * closed chain or an arc would shrink away. The ring remembers its source corners in
 * `sketch_offset_links` when \a sketch_ob is given, so it follows a source that changes shape.
 */
static bool session_offset_loop(Sketch *sk,
                                const int ent,
                                const float xy[2],
                                const float distance,
                                Object *sketch_ob = nullptr,
                                int corner_mode = 0,
                                Vector<float2> *r_preview = nullptr)
{
  Vector<SketchChainPiece> chain;
  if (!session_closed_chain(sk, ent, chain)) {
    return false;
  }
  const int n = int(chain.size());
  /* Corner k starts piece k. A polygon through the curves tells the inside. */
  Vector<int> corner_idx(n);
  Vector<float2> corner(n);
  Vector<float2> poly;
  for (int k = 0; k < n; k++) {
    const SketchEntity &e = sk->entities[chain[k].ent];
    int a = -1, b = -1;
    session_curve_ends(sk, chain[k].ent, a, b);
    corner_idx[k] = chain[k].reversed ? b : a;
    corner[k] = float2(sk->points[corner_idx[k]].co);
    poly.append(corner[k]);
    if (e.type == SKETCH_ENT_ARC) {
      const float2 c(sk->points[e.p0].co);
      const float run = chain[k].reversed ? -e.sweep : e.sweep;
      const float a0 = std::atan2(corner[k].y - c.y, corner[k].x - c.x);
      for (int s = 1; s < 8; s++) {
        const float t = a0 + run * float(s) / 8.0f;
        poly.append(c + float2(std::cos(t), std::sin(t)) * e.radius);
      }
    }
  }
  float area = 0.0f;
  bool inside = false;
  for (int i = 0, j = int(poly.size()) - 1; i < poly.size(); j = i++) {
    area += poly[j].x * poly[i].y - poly[i].x * poly[j].y;
    if (((poly[i].y > xy[1]) != (poly[j].y > xy[1])) &&
        (xy[0] < (poly[j].x - poly[i].x) * (xy[1] - poly[i].y) / (poly[j].y - poly[i].y) +
                     poly[i].x))
    {
      inside = !inside;
    }
  }
  /* The left of a counterclockwise chain is its inside. */
  const float d = ((area > 0.0f) == inside) ? distance : -distance;

  Vector<SketchOffsetPiece> pieces(n);
  for (int k = 0; k < n; k++) {
    const SketchEntity &e = sk->entities[chain[k].ent];
    SketchOffsetPiece &op = pieces[k];
    const float2 a = corner[k];
    const float2 b = corner[(k + 1) % n];
    if (e.type == SKETCH_ENT_LINE) {
      const float2 nrm = session_perp(math::normalize(b - a));
      op.a = a + nrm * d;
      op.b = b + nrm * d;
    }
    else {
      op.arc = true;
      op.c = float2(sk->points[e.p0].co);
      const float run = chain[k].reversed ? -e.sweep : e.sweep;
      op.sweep = run;
      /* Running counterclockwise, the center is on the left. */
      op.r = (run > 0.0f) ? e.radius - d : e.radius + d;
      if (op.r < 1.0e-4f) {
        return false;
      }
      op.a = op.c + math::normalize(a - op.c) * op.r;
      op.b = op.c + math::normalize(b - op.c) * op.r;
    }
  }
  Vector<float2> moved(n);
  /* Corner k, between piece k - 1 and piece k, is smooth. */
  Vector<bool> smooth_at(n, false);
  for (int k = 0; k < n; k++) {
    const SketchOffsetPiece &prev = pieces[(k + n - 1) % n];
    const SketchOffsetPiece &next = pieces[k];
    const float2 guess = (prev.b + next.a) * 0.5f;
    /* Tangent curves stay tangent: their offsets meet where both moved to. */
    const bool smooth = math::distance(prev.b, next.a) < 1.0e-5f;
    smooth_at[k] = smooth;
    moved[k] = smooth ? guess : session_offset_corner(prev, next, guess);
  }
  if (corner_mode != 0) {
    if (r_preview != nullptr) {
      session_offset_preview_styled(pieces, corner, smooth_at, d, corner_mode, *r_preview);
      return true;
    }
    return session_offset_styled(sk, chain, pieces, corner, corner_idx, smooth_at, d, corner_mode);
  }
  /* An offset past the middle turns lines around; that is no offset of the loop. */
  for (int k = 0; k < n; k++) {
    if (sk->entities[chain[k].ent].type == SKETCH_ENT_LINE &&
        math::dot(moved[(k + 1) % n] - moved[k], corner[(k + 1) % n] - corner[k]) <= 0.0f)
    {
      return false;
    }
  }
  if (r_preview != nullptr) {
    session_offset_preview_closed(pieces, moved, *r_preview);
    return true;
  }
  Vector<int> pts(n);
  for (int k = 0; k < n; k++) {
    const float2 p = moved[k];
    const SketchPoint &old = sk->points[corner_idx[k]];
    const float z = session_point_local_z(old);
    const bool as_3d = (old.flag & SKETCH_POINT_3D) != 0;
    pts[k] = session_add_point(sk, p.x, p.y, 0, z, as_3d);
  }
  /* One offset constraint per piece, all named after the first copy: the first is shown as the
   * dimension, typing a new value there moves every piece (see #session_apply_number). */
  char group[32] = "";
  bool shown = false;
  auto hold = [&](int orig, int copy, float value) {
    if (group[0] == '\0') {
      SNPRINTF(group, "offset%d", copy);
    }
    const int id = session_add_constraint(sk, SKETCH_CONS_OFFSET, orig, copy, 0, 0, value, group);
    if (shown) {
      sk->constraints[id].flag |= SKETCH_CONS_HIDDEN;
    }
    shown = true;
  };
  for (int k = 0; k < n; k++) {
    const int orig = chain[k].ent;
    const SketchEntity e = sk->entities[orig];
    const int pa = pts[k];
    const int pb = pts[(k + 1) % n];
    /* The copy runs the way its original does. */
    const int start = chain[k].reversed ? pb : pa;
    const int end = chain[k].reversed ? pa : pb;
    if (e.type == SKETCH_ENT_LINE) {
      const int copy = session_add_entity(sk, SKETCH_ENT_LINE, start, end, -1, 0.0f, 0.0f);
      /* The solver measures the distance to the left of the original line, signed. */
      hold(orig, copy, chain[k].reversed ? -d : d);
    }
    else {
      const SketchOffsetPiece &op = pieces[k];
      const float2 s0(sk->points[e.p1].co);
      const float a0 = std::atan2(s0.y - op.c.y, s0.x - op.c.x);
      const float am = a0 + e.sweep * 0.5f;
      const float2 via = op.c + float2(std::cos(am), std::sin(am)) * op.r;
      const float sweep = session_sweep_via(op.c, sk->points[start].co, sk->points[end].co, via);
      const int copy = session_add_entity(sk, SKETCH_ENT_ARC, e.p0, start, end, op.r, sweep);
      /* Same center. Where a line runs into the arc smoothly, the offset line already puts the
       * end of the arc and so its radius; saying the radius again is a double root that keeps
       * the solve from converging. Otherwise the radius follows the original's. */
      auto line_smooth = [&](int corner, int piece) {
        return smooth_at[corner] && sk->entities[chain[piece].ent].type == SKETCH_ENT_LINE;
      };
      if (!line_smooth(k, (k + n - 1) % n) && !line_smooth((k + 1) % n, (k + 1) % n)) {
        hold(orig, copy, op.r - e.radius);
      }
    }
  }
  /* The ring remembers the corner each of its own was put on, so it follows a source outline
   * that changes shape. Arcs share their center with the source and take their radius through
   * the offset constraint instead, so only the corners of line pieces go in. */
  if (sketch_ob != nullptr && n > 0) {
    Vector<int> srcs, rings;
    Vector<float> src_place, ring_place;
    for (int k = 0; k < n; k++) {
      if (sk->entities[chain[k].ent].type != SKETCH_ENT_LINE) {
        continue;
      }
      srcs.append(corner_idx[k]);
      rings.append(pts[k]);
      const float *sc = sk->points[corner_idx[k]].co;
      const float *rc = sk->points[pts[k]].co;
      src_place.append(sc[0]);
      src_place.append(sc[1]);
      ring_place.append(rc[0]);
      ring_place.append(rc[1]);
    }
    sketch_offset_link_add(
        sketch_ob, srcs.data(), rings.data(), src_place.data(), ring_place.data(), int(srcs.size()));
  }
  return true;
}

