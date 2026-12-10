/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Contact constraints on any curve: a point on a spline or a conic, tangency and perpendicularity
 * of ellipses, conics, splines and everything else. Where the curves touch is not known ahead, so
 * the contact parameters are solver variables of their own, kept from one solve to the next.
 * Included inside namespace blender::bke::sketch_detail, after the assembler.
 */

#pragma once

enum ContactKind {
  CONTACT_NONE = 0,
  /** A point on a spline or a conic. Parameter: on the curve. */
  CONTACT_ON,
  /** A line tangent to a curve. Parameter: on the curve. */
  CONTACT_LINE_TAN,
  /** Two curves tangent. Parameters: on each. */
  CONTACT_TAN,
  /** A line perpendicular to a curve where they meet. Parameter: on the curve. */
  CONTACT_LINE_PERP,
  /** Two curves perpendicular where they meet. Parameters: on each. */
  CONTACT_PERP,
  /** The end of a spline tangent to a curve. Parameter: on the curve, at the foot of the end. */
  CONTACT_END_TAN,
  /** The ends of two splines tangent where they meet. No parameter. */
  CONTACT_ENDS_TAN,
  /**
   * A point at a signed distance from an ellipse, a conic or a spline, measured at the foot of
   * its perpendicular. Parameter: the foot, on the curve; kept in #SketchConstraint._pad, since
   * #SketchConstraint.value is the distance.
   */
  CONTACT_DIST,
  /**
   * Curvature continuity (G2) where the end of curve #a meets curve #b: at a parameter on #b, the
   * foot of that end, or at an end of #b (#b_tip). Only the curvatures; the shared point and the
   * tangent are constraints of their own. Parameter (when not at an end of #b): kept in
   * #SketchConstraint._pad, since #SketchConstraint.value is the side the old closed form bends to.
   */
  CONTACT_SMOOTH,
};

struct Contact {
  int kind = CONTACT_NONE;
  int params = 0;
  /** The line, or the first curve. */
  int a = -1;
  /** The curve, or the second. */
  int b = -1;
  /** The point of #CONTACT_ON. */
  int point = -1;
  /** Which end of the spline of #CONTACT_END_TAN (#a), and of #b for #CONTACT_ENDS_TAN. */
  bool at_end = false;
  bool b_at_end = false;
  /** #CONTACT_SMOOTH at an end of #b rather than at a parameter on it. */
  bool b_tip = false;
  /** The distance of #CONTACT_DIST. */
  double value = 0.0;
};

inline bool contact_curve_type(int type)
{
  return ELEM(type, SKETCH_ENT_LINE, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC, SKETCH_ENT_SPLINE);
}

/**
 * Whether \a sub names an end of curve \a e, and which (\a r_at_end): open splines and conics run
 * from #SKETCH_SUB_P0 to #SKETCH_SUB_P1, arcs and elliptical arcs from #SKETCH_SUB_P1 to
 * #SKETCH_SUB_P2.
 */
inline bool contact_end_of(const SketchEntity &e, int sub, bool *r_at_end)
{
  if ((e.type == SKETCH_ENT_SPLINE && !(e.flag & SKETCH_ENT_CYCLIC)) || e.type == SKETCH_ENT_CONIC) {
    *r_at_end = sub == SKETCH_SUB_P1;
    return ELEM(sub, SKETCH_SUB_P0, SKETCH_SUB_P1);
  }
  if (ELEM(e.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE) && e.p1 >= 0 && e.p2 >= 0) {
    *r_at_end = sub == SKETCH_SUB_P2;
    return ELEM(sub, SKETCH_SUB_P1, SKETCH_SUB_P2);
  }
  return false;
}

/** What contact, if any, constraint \a c needs. Constraints the closed forms cover give none. */
inline Contact contact_of(const Sketch *sk, const SketchConstraint &c)
{
  Contact k;
  if (c.entity_a < 0 || c.entity_a >= sk->entities_num || c.entity_b < 0 || c.entity_b >= sk->entities_num) {
    return k;
  }
  const SketchEntity &ea = sk->entities[c.entity_a];
  const SketchEntity &eb = sk->entities[c.entity_b];
  if (c.type == SKETCH_CONS_COINCIDENT) {
    const bool a_body = c.sub_a == SKETCH_SUB_BODY, b_body = c.sub_b == SKETCH_SUB_BODY;
    if (a_body == b_body) {
      return k;
    }
    const int body = a_body ? c.entity_a : c.entity_b;
    const int type = sk->entities[body].type;
    if (!ELEM(type, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC)) {
      return k;
    }
    if (!resolve_point(sk, a_body ? c.entity_b : c.entity_a, a_body ? c.sub_b : c.sub_a, &k.point)) {
      return k;
    }
    k.kind = CONTACT_ON;
    k.params = 1;
    k.b = body;
    return k;
  }
  if (c.type == SKETCH_CONS_DISTANCE) {
    const bool a_body = c.sub_a == SKETCH_SUB_BODY, b_body = c.sub_b == SKETCH_SUB_BODY;
    if (a_body == b_body) {
      return k;
    }
    const int body = a_body ? c.entity_a : c.entity_b;
    if (!ELEM(sk->entities[body].type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC)) {
      return k;
    }
    if (!resolve_point(sk, a_body ? c.entity_b : c.entity_a, a_body ? c.sub_b : c.sub_a, &k.point)) {
      return k;
    }
    k.kind = CONTACT_DIST;
    k.params = 1;
    k.b = body;
    k.value = double(c.value);
    return k;
  }
  if (!contact_curve_type(ea.type) || !contact_curve_type(eb.type)) {
    return k;
  }
  const bool a_line = ea.type == SKETCH_ENT_LINE, b_line = eb.type == SKETCH_ENT_LINE;
  const bool a_arc = ea.type == SKETCH_ENT_ARC, b_arc = eb.type == SKETCH_ENT_ARC;
  if (c.type == SKETCH_CONS_SMOOTH) {
    /* The closed form: a spline end on a line or a circle, whose curvature is the same all along. */
    if (ea.type == SKETCH_ENT_SPLINE && (b_line || b_arc)) {
      return k;
    }
    if (!contact_end_of(ea, c.sub_a, &k.at_end)) {
      return k;
    }
    if (c.sub_b != SKETCH_SUB_BODY) {
      if (!contact_end_of(eb, c.sub_b, &k.b_at_end)) {
        return k;
      }
      k.b_tip = true;
    }
    k.kind = CONTACT_SMOOTH;
    k.params = k.b_tip ? 0 : 1;
    k.a = c.entity_a;
    k.b = c.entity_b;
    return k;
  }
  if (c.type == SKETCH_CONS_TANGENT && ELEM(ea.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE) &&
      ELEM(c.sub_a, SKETCH_SUB_P1, SKETCH_SUB_P2) && !b_line && !b_arc && c.sub_b == SKETCH_SUB_BODY &&
      contact_end_of(ea, c.sub_a, &k.at_end))
  {
    /* The end of an arc or an elliptical arc along an ellipse, a conic or a spline (G1 of the
     * curvature commands). Tangents elsewhere name the center, P0. */
    k.kind = CONTACT_END_TAN;
    k.params = 1;
    k.a = c.entity_a;
    k.b = c.entity_b;
    return k;
  }
  if (c.type == SKETCH_CONS_TANGENT) {
    const bool a_end = ea.type == SKETCH_ENT_SPLINE && c.sub_a != SKETCH_SUB_BODY;
    const bool b_end = eb.type == SKETCH_ENT_SPLINE && c.sub_b != SKETCH_SUB_BODY && !a_end;
    /* The closed forms: line and circle, two circles, a spline end and a line or a circle. */
    if ((a_line && b_arc) || (a_arc && b_line) || (a_arc && b_arc) || (a_end && (b_line || b_arc))) {
      return k;
    }
    if (a_line && b_line) {
      return k;
    }
    if (a_end && eb.type == SKETCH_ENT_SPLINE && c.sub_b != SKETCH_SUB_BODY) {
      k.kind = CONTACT_ENDS_TAN;
      k.a = c.entity_a;
      k.b = c.entity_b;
      k.at_end = c.sub_a == SKETCH_SUB_P1;
      k.b_at_end = c.sub_b == SKETCH_SUB_P1;
      return k;
    }
    if (a_end || b_end) {
      k.kind = CONTACT_END_TAN;
      k.params = 1;
      k.a = a_end ? c.entity_a : c.entity_b;
      k.b = a_end ? c.entity_b : c.entity_a;
      k.at_end = (a_end ? c.sub_a : c.sub_b) == SKETCH_SUB_P1;
      return k;
    }
    if (a_line || b_line) {
      k.kind = CONTACT_LINE_TAN;
      k.params = 1;
      k.a = a_line ? c.entity_a : c.entity_b;
      k.b = a_line ? c.entity_b : c.entity_a;
      return k;
    }
    k.kind = CONTACT_TAN;
    k.params = 2;
    k.a = c.entity_a;
    k.b = c.entity_b;
    return k;
  }
  if (c.type == SKETCH_CONS_PERPENDICULAR) {
    if (a_line && b_line) {
      return k;
    }
    if (a_line || b_line) {
      k.kind = CONTACT_LINE_PERP;
      k.params = 1;
      k.a = a_line ? c.entity_a : c.entity_b;
      k.b = a_line ? c.entity_b : c.entity_a;
      return k;
    }
    k.kind = CONTACT_PERP;
    k.params = 2;
    k.a = c.entity_a;
    k.b = c.entity_b;
    return k;
  }
  return k;
}

/** A distance keeps its value; its one parameter goes where others keep their second. */
inline bool contact_value_is_param(const SketchConstraint &c)
{
  return !ELEM(c.type, SKETCH_CONS_DISTANCE, SKETCH_CONS_SMOOTH);
}

inline double contact_param_get(const SketchConstraint &c, int which)
{
  if (which == 0 && contact_value_is_param(c)) {
    return double(c.value);
  }
  if (which == 1 && !contact_value_is_param(c)) {
    return 0.0;
  }
  float v = 0.0f;
  std::memcpy(&v, &c._pad, sizeof(v));
  return std::isfinite(v) ? double(v) : 0.0;
}

inline void contact_param_set(SketchConstraint &c, int which, double v)
{
  if (which == 1 && !contact_value_is_param(c)) {
    return;
  }
  if (which == 0 && contact_value_is_param(c)) {
    c.value = float(v);
  }
  else {
    const float f = float(v);
    std::memcpy(&c._pad, &f, sizeof(f));
  }
}

/** Start values for the contact parameters: the nearest points, from the sketch as it is. */
inline void contact_start(const Sketch *sk, const Contact &k, double r_t[2])
{
  r_t[0] = r_t[1] = 0.0;
  SketchCurve a, b;
  const bool b_ok = BKE_sketch_curve_build(sk, k.b, b);
  const bool a_ok = k.a >= 0 && BKE_sketch_curve_build(sk, k.a, a);
  if (!b_ok) {
    return;
  }
  switch (k.kind) {
    case CONTACT_ON:
    case CONTACT_DIST: {
      const double2 p(sk->points[k.point].co[0], sk->points[k.point].co[1]);
      BKE_sketch_curve_closest(b, p, false, &r_t[0]);
      break;
    }
    case CONTACT_LINE_TAN:
    case CONTACT_LINE_PERP: {
      if (!a_ok) {
        break;
      }
      double t0 = 0.0, t1 = 0.0;
      const double d0 = BKE_sketch_curve_closest(b, a.a, false, &t0);
      const double d1 = BKE_sketch_curve_closest(b, a.b, false, &t1);
      r_t[0] = (d0 <= d1) ? t0 : t1;
      if (k.kind == CONTACT_LINE_TAN && std::min(d0, d1) > 1.0e-3 * std::max(b.length, 1.0e-9)) {
        /* Neither end on the curve: the point of the curve nearest the line. */
        double best = 1.0e300;
        for (int i = 0; i <= 128; i++) {
          const double t = b.at_frac(double(i) / 128.0);
          const double2 q = b.eval(t);
          const double2 d = a.b - a.a;
          const double off = std::fabs(d.x * (q.y - a.a.y) - d.y * (q.x - a.a.x)) / std::max(a.length, 1.0e-300);
          if (off < best) {
            best = off;
            r_t[0] = t;
          }
        }
      }
      break;
    }
    case CONTACT_TAN:
    case CONTACT_PERP: {
      if (!a_ok) {
        break;
      }
      double best = 1.0e300;
      for (int i = 0; i <= 64; i++) {
        const double ta = a.at_frac(double(i) / 64.0);
        double tb = 0.0;
        const double d = BKE_sketch_curve_closest(b, a.eval(ta), false, &tb);
        if (d < best) {
          best = d;
          r_t[0] = ta;
          r_t[1] = tb;
        }
      }
      break;
    }
    case CONTACT_END_TAN:
    case CONTACT_SMOOTH: {
      if (!a_ok) {
        break;
      }
      BKE_sketch_curve_closest(b, k.at_end ? a.end() : a.start(), false, &r_t[0]);
      break;
    }
    default:
      break;
  }
}

/** A curve at a parameter, with how its point and first derivative move with each variable. */
struct CurveJet {
  double2 p{0.0, 0.0};
  double2 d1{0.0, 0.0};
  double2 d2{0.0, 0.0};
  /** Variable kind: 0 x of a point, 1 y of a point, 2 radius, 3 second radius, 4 rotation. */
  struct Sens {
    int kind;
    int index;
    double2 dp;
    double2 dd;
  };
  std::vector<Sens> sens;
};

inline SketchGeomSrc contact_src(const Assembler &as)
{
  SketchGeomSrc src;
  src.sk = as.sk;
  src.x = as.work->x.data();
  src.y = as.work->y.data();
  src.rad = as.work->rad.data();
  src.ry = as.work->ry.data();
  src.rot = as.work->rot.data();
  return src;
}

inline bool curve_jet(const Assembler &as, int ent, double t, CurveJet &r)
{
  const SketchGeomSrc src = contact_src(as);
  SketchCurve c;
  if (!BKE_sketch_curve_build(src, ent, c)) {
    return false;
  }
  c.derivs(t, r.p, r.d1, r.d2);
  r.sens.clear();
  const SketchEntity &e = as.sk->entities[ent];
  auto add = [&](int kind, int index, double2 dp, double2 dd) { r.sens.push_back({kind, index, dp, dd}); };
  switch (e.type) {
    case SKETCH_ENT_LINE:
      add(0, e.p0, {1.0 - t, 0.0}, {-1.0, 0.0});
      add(1, e.p0, {0.0, 1.0 - t}, {0.0, -1.0});
      add(0, e.p1, {t, 0.0}, {1.0, 0.0});
      add(1, e.p1, {0.0, t}, {0.0, 1.0});
      return true;
    case SKETCH_ENT_ARC:
    case SKETCH_ENT_ELLIPSE: {
      const double cr = std::cos(c.rot), sr = std::sin(c.rot);
      const double ct = std::cos(t), st = std::sin(t);
      auto R = [&](double u, double v) -> double2 { return {u * cr - v * sr, u * sr + v * cr}; };
      auto dR = [&](double u, double v) -> double2 { return {-u * sr - v * cr, u * cr - v * sr}; };
      add(0, e.p0, {1.0, 0.0}, {0.0, 0.0});
      add(1, e.p0, {0.0, 1.0}, {0.0, 0.0});
      if (e.type == SKETCH_ENT_ARC) {
        add(2, ent, {ct, st}, {-st, ct});
      }
      else {
        add(2, ent, R(ct, 0.0), R(-st, 0.0));
        add(3, ent, R(0.0, st), R(0.0, ct));
        add(4, ent, dR(c.rx * ct, c.ry * st), dR(-c.rx * st, c.ry * ct));
      }
      return true;
    }
    case SKETCH_ENT_SPLINE: {
      const int n = e.p1;
      double N[64], dN[64];
      if (n > 64 || !BKE_sketch_spline_basis_at(as.sk, e, t, N, dN)) {
        return false;
      }
      for (int i = 0; i < n; i++) {
        if (N[i] == 0.0 && dN[i] == 0.0) {
          continue;
        }
        const int p = as.sk->extra_pts[e.p0 + i];
        add(0, p, {N[i], 0.0}, {dN[i], 0.0});
        add(1, p, {0.0, N[i]}, {0.0, dN[i]});
      }
      return true;
    }
    case SKETCH_ENT_CONIC: {
      /* Rational: by small steps on its three points and its weight. */
      const int pts[3] = {e.p0, e.p2, e.p1};
      auto rebuilt = [&](int which, double delta, double2 &r_p, double2 &r_d) {
        SketchCurve q = c;
        if (which < 6) {
          double2 &cp = q.cp[which / 2];
          (which % 2 == 0 ? cp.x : cp.y) += delta;
        }
        else {
          q.w[1] += delta;
        }
        q.update();
        double2 dd2;
        q.derivs(t, r_p, r_d, dd2);
      };
      for (int which = 0; which < 7; which++) {
        const double h = 1.0e-7 * std::max(1.0, c.length);
        double2 pu, du, pd, dd;
        rebuilt(which, h, pu, du);
        rebuilt(which, -h, pd, dd);
        const double2 dp = (pu - pd) / (2.0 * h), ddv = (du - dd) / (2.0 * h);
        if (which < 6) {
          add(which % 2, pts[which / 2], dp, ddv);
        }
        else {
          add(2, ent, dp, ddv);
        }
      }
      return true;
    }
    default:
      return false;
  }
}

/** Add \a d to the column of a variable of a jet. */
inline void contact_put(Assembler &as, int kind, int index, double d)
{
  switch (kind) {
    case 0:
      as.px(index, d);
      break;
    case 1:
      as.py(index, d);
      break;
    case 2:
      as.rr(index, d);
      break;
    case 3:
      as.rry(index, d);
      break;
    case 4:
      as.rrot(index, d);
      break;
  }
}

/** Add \a d to the column of variable \a var, a contact parameter. */
inline void contact_put_var(Assembler &as, int var, double d)
{
  if (var >= 0 && d != 0.0) {
    as.row[size_t(var)] += d;
  }
}

/**
 * One residual \a f of inputs q: jets (each four values, point and first derivative), then plain
 * points (two values each). The gradient of f in q comes from small steps; the chain rule takes it
 * to the variables.
 */
struct ContactInputs {
  const CurveJet *jets[2] = {nullptr, nullptr};
  int jet_vars[2] = {-1, -1};
  int jet_num = 0;
  int points[2] = {-1, -1};
  int point_num = 0;
};

template<typename Fn> inline void contact_commit(Assembler &as, const ContactInputs &in, double scale, Fn f)
{
  double q[12] = {};
  int m = 0;
  for (int j = 0; j < in.jet_num; j++) {
    q[m++] = in.jets[j]->p.x;
    q[m++] = in.jets[j]->p.y;
    q[m++] = in.jets[j]->d1.x;
    q[m++] = in.jets[j]->d1.y;
  }
  for (int j = 0; j < in.point_num; j++) {
    q[m++] = as.work->x[size_t(in.points[j])];
    q[m++] = as.work->y[size_t(in.points[j])];
  }
  const double r0 = f(q);
  double g[12] = {};
  for (int k = 0; k < m; k++) {
    const double keep = q[k];
    const double h = 1.0e-7 * std::max({std::fabs(keep), scale, 1.0e-6});
    q[k] = keep + h;
    const double up = f(q);
    q[k] = keep - h;
    const double down = f(q);
    q[k] = keep;
    g[k] = (up - down) / (2.0 * h);
  }
  int o = 0;
  for (int j = 0; j < in.jet_num; j++) {
    const CurveJet &J = *in.jets[j];
    for (const CurveJet::Sens &s : J.sens) {
      contact_put(as, s.kind, s.index, g[o] * s.dp.x + g[o + 1] * s.dp.y + g[o + 2] * s.dd.x + g[o + 3] * s.dd.y);
    }
    contact_put_var(as, in.jet_vars[j], g[o] * J.d1.x + g[o + 1] * J.d1.y + g[o + 2] * J.d2.x + g[o + 3] * J.d2.y);
    o += 4;
  }
  for (int j = 0; j < in.point_num; j++) {
    as.px(in.points[j], g[o]);
    as.py(in.points[j], g[o + 1]);
    o += 2;
  }
  as.commit(r0);
}

/** Spline \a ent runs at angle \a angle (radians from the X axis) at its start or \a at_end. */
inline bool eq_spline_end_angle(Assembler &as, int ent, bool at_end, double angle, double scale)
{
  SketchCurve spline;
  CurveJet j;
  if (!BKE_sketch_curve_build(contact_src(as), ent, spline) ||
      !curve_jet(as, ent, at_end ? spline.t1 : spline.t0, j))
  {
    return false;
  }
  ContactInputs in;
  in.jets[0] = &j;
  in.jet_num = 1;
  const double ux = std::cos(angle), uy = std::sin(angle);
  /* The signed angle from the wanted direction to the tangent: one root, not the reversed one. */
  contact_commit(as, in, scale, [&](const double *q) {
    return std::atan2(ux * q[3] - uy * q[2], ux * q[2] + uy * q[3]) * scale;
  });
  return true;
}

/** A solver variable a curve reads; kinds as in #CurveJet::Sens. */
struct ContactVar {
  int kind;
  int index;
};

/** Every variable curve \a ent reads: its points, radii and rotation. */
inline void contact_curve_vars(const Sketch *sk, int ent, std::vector<ContactVar> &r_vars)
{
  const SketchEntity &e = sk->entities[ent];
  auto add = [&](int kind, int index) {
    for (const ContactVar &v : r_vars) {
      if (v.kind == kind && v.index == index) {
        return;
      }
    }
    r_vars.push_back({kind, index});
  };
  auto point = [&](int p) {
    if (p >= 0 && p < sk->points_num) {
      add(0, p);
      add(1, p);
    }
  };
  switch (e.type) {
    case SKETCH_ENT_LINE:
      point(e.p0);
      point(e.p1);
      break;
    case SKETCH_ENT_ARC:
    case SKETCH_ENT_ELLIPSE:
    case SKETCH_ENT_CONIC:
      point(e.p0);
      point(e.p1);
      point(e.p2);
      add(2, ent);
      if (e.type != SKETCH_ENT_CONIC) {
        add(3, ent);
      }
      if (e.type == SKETCH_ENT_ELLIPSE) {
        add(4, ent);
      }
      break;
    case SKETCH_ENT_SPLINE:
      if (sk->extra_pts != nullptr && e.p0 >= 0 && e.p0 + e.p1 <= sk->extra_pts_num) {
        for (int k = 0; k < e.p1; k++) {
          point(sk->extra_pts[e.p0 + k]);
        }
      }
      break;
    default:
      break;
  }
}

inline int contact_var_column(const Assembler &as, const ContactVar &v)
{
  switch (v.kind) {
    case 0:
      return as.vars->px[size_t(v.index)];
    case 1:
      return as.vars->py[size_t(v.index)];
    case 2:
      return as.vars->rad[size_t(v.index)];
    case 3:
      return as.vars->ry[size_t(v.index)];
    case 4:
      return as.vars->rot[size_t(v.index)];
  }
  return -1;
}

/**
 * Up to two residuals \a f of curves \a ents (read through the geometry source it is given) and
 * of contact parameter \a t, with derivatives by small steps on every variable those curves read.
 * For equations that need more than a point and a first derivative, such as curvature, or a
 * parameter that moves with the points, such as the end of an arc. False when \a f fails as it is.
 */
template<typename Fn>
inline bool contact_commit_steps(
    Assembler &as, std::initializer_list<int> ents, int t_var, double t, int rows, double scale, Fn f)
{
  std::vector<double> wx = as.work->x, wy = as.work->y, wr = as.work->rad, wry = as.work->ry, wrot = as.work->rot;
  SketchGeomSrc src;
  src.sk = as.sk;
  src.x = wx.data();
  src.y = wy.data();
  src.rad = wr.data();
  src.ry = wry.data();
  src.rot = wrot.data();
  double r0[2] = {0.0, 0.0};
  if (!f(src, t, r0)) {
    return false;
  }
  std::vector<ContactVar> vs;
  for (const int ent : ents) {
    contact_curve_vars(as.sk, ent, vs);
  }
  std::vector<std::pair<int, double>> grad[2];
  auto value_of = [&](const ContactVar &v) -> double & {
    switch (v.kind) {
      case 0:
        return wx[size_t(v.index)];
      case 1:
        return wy[size_t(v.index)];
      case 2:
        return wr[size_t(v.index)];
      case 3:
        return wry[size_t(v.index)];
      default:
        return wrot[size_t(v.index)];
    }
  };
  for (const ContactVar &v : vs) {
    const int col = contact_var_column(as, v);
    if (col < 0) {
      continue;
    }
    double &val = value_of(v);
    const double keep = val;
    /* Angles (a rotation, the sweep of an arc) by a fixed step, lengths by one in scale. */
    const bool angle = v.kind == 4 || (v.kind == 3 && as.sk->entities[v.index].type == SKETCH_ENT_ARC);
    const double h = 1.0e-7 * (angle ? 1.0 : std::max({std::fabs(keep), scale, 1.0e-6}));
    double up[2] = {0.0, 0.0}, down[2] = {0.0, 0.0};
    val = keep + h;
    const bool ok_up = f(src, t, up);
    val = keep - h;
    const bool ok_down = f(src, t, down);
    val = keep;
    if (!ok_up || !ok_down) {
      continue;
    }
    for (int r = 0; r < rows; r++) {
      grad[r].push_back({col, (up[r] - down[r]) / (2.0 * h)});
    }
  }
  if (t_var >= 0) {
    const double h = 1.0e-7 * std::max(std::fabs(t), 1.0);
    double up[2] = {0.0, 0.0}, down[2] = {0.0, 0.0};
    if (f(src, t + h, up) && f(src, t - h, down)) {
      for (int r = 0; r < rows; r++) {
        grad[r].push_back({t_var, (up[r] - down[r]) / (2.0 * h)});
      }
    }
  }
  for (int r = 0; r < rows; r++) {
    for (const std::pair<int, double> &g : grad[r]) {
      as.row[size_t(g.first)] += g.second;
    }
    as.commit(r0[r]);
  }
  return true;
}

/** The point, first and second derivatives of \a c at its start or \a at_end. */
inline void contact_end_derivs(const SketchCurve &c, bool at_end, double2 &r_p, double2 &r_d1, double2 &r_d2)
{
  c.derivs(at_end ? c.t1 : c.t0, r_p, r_d1, r_d2);
}

/** Signed curvature from the first and second derivatives; false where the curve stops. */
inline bool contact_curvature(const double2 &d1, const double2 &d2, double *r_k)
{
  const double l = std::hypot(d1.x, d1.y);
  if (!(l > 1.0e-12)) {
    return false;
  }
  *r_k = (d1.x * d2.y - d1.y * d2.x) / (l * l * l);
  return true;
}

/** The equations of a contact. \a vars are its parameter variables (-1 when held), \a t their values. */
inline bool eq_contact(Assembler &as, const Contact &k, const int vars[2], const double t[2], double scale)
{
  const Sketch *sk = as.sk;
  auto unit_cross = [](double ax, double ay, double bx, double by) {
    const double l = std::max(std::hypot(ax, ay) * std::hypot(bx, by), 1.0e-300);
    return (ax * by - ay * bx) / l;
  };
  auto unit_dot = [](double ax, double ay, double bx, double by) {
    const double l = std::max(std::hypot(ax, ay) * std::hypot(bx, by), 1.0e-300);
    return (ax * bx + ay * by) / l;
  };
  switch (k.kind) {
    case CONTACT_ON: {
      CurveJet jb;
      if (!curve_jet(as, k.b, t[0], jb)) {
        return false;
      }
      for (int axis = 0; axis < 2; axis++) {
        const double pv = axis == 0 ? as.work->x[size_t(k.point)] : as.work->y[size_t(k.point)];
        if (axis == 0) {
          as.px(k.point, 1.0);
        }
        else {
          as.py(k.point, 1.0);
        }
        for (const CurveJet::Sens &s : jb.sens) {
          contact_put(as, s.kind, s.index, -(axis == 0 ? s.dp.x : s.dp.y));
        }
        contact_put_var(as, vars[0], -(axis == 0 ? jb.d1.x : jb.d1.y));
        as.commit(pv - (axis == 0 ? jb.p.x : jb.p.y));
      }
      return true;
    }
    case CONTACT_DIST: {
      CurveJet jb;
      if (!curve_jet(as, k.b, t[0], jb)) {
        return false;
      }
      ContactInputs in;
      in.jets[0] = &jb;
      in.jet_vars[0] = vars[0];
      in.jet_num = 1;
      in.points[0] = k.point;
      in.point_num = 1;
      /* q: curve point, curve tangent, the point. The foot: the offset is along the normal. */
      contact_commit(as, in, scale, [](const double *q) {
        const double l = std::max(std::hypot(q[2], q[3]), 1.0e-300);
        return ((q[4] - q[0]) * q[2] + (q[5] - q[1]) * q[3]) / l;
      });
      /* Positive on the right of the way the curve runs: outside a counter-clockwise ellipse, as
       * outside a circle. */
      const double want = k.value;
      contact_commit(as, in, scale, [want](const double *q) {
        const double l = std::max(std::hypot(q[2], q[3]), 1.0e-300);
        return ((q[4] - q[0]) * q[3] - (q[5] - q[1]) * q[2]) / l - want;
      });
      return true;
    }
    case CONTACT_LINE_TAN:
    case CONTACT_LINE_PERP: {
      const SketchEntity &line = sk->entities[k.a];
      CurveJet jb;
      if (!curve_jet(as, k.b, t[0], jb)) {
        return false;
      }
      ContactInputs in;
      in.jets[0] = &jb;
      in.jet_vars[0] = vars[0];
      in.jet_num = 1;
      in.points[0] = line.p0;
      in.points[1] = line.p1;
      in.point_num = 2;
      /* q: curve point, curve tangent, line start, line end. */
      contact_commit(as, in, scale, [&](const double *q) {
        const double lx = q[6] - q[4], ly = q[7] - q[5];
        const double l = std::max(std::hypot(lx, ly), 1.0e-300);
        return (lx * (q[1] - q[5]) - ly * (q[0] - q[4])) / l;
      });
      const bool tan = k.kind == CONTACT_LINE_TAN;
      contact_commit(as, in, scale, [&](const double *q) {
        const double lx = q[6] - q[4], ly = q[7] - q[5];
        return (tan ? unit_cross(lx, ly, q[2], q[3]) : unit_dot(lx, ly, q[2], q[3])) * scale;
      });
      return true;
    }
    case CONTACT_TAN:
    case CONTACT_PERP: {
      CurveJet ja, jb;
      if (!curve_jet(as, k.a, t[0], ja) || !curve_jet(as, k.b, t[1], jb)) {
        return false;
      }
      ContactInputs in;
      in.jets[0] = &ja;
      in.jets[1] = &jb;
      in.jet_vars[0] = vars[0];
      in.jet_vars[1] = vars[1];
      in.jet_num = 2;
      contact_commit(as, in, scale, [](const double *q) { return q[0] - q[4]; });
      contact_commit(as, in, scale, [](const double *q) { return q[1] - q[5]; });
      const bool tan = k.kind == CONTACT_TAN;
      contact_commit(as, in, scale, [&](const double *q) {
        return (tan ? unit_cross(q[2], q[3], q[6], q[7]) : unit_dot(q[2], q[3], q[6], q[7])) * scale;
      });
      return true;
    }
    case CONTACT_ENDS_TAN: {
      SketchCurve sa, sb;
      const SketchGeomSrc src = contact_src(as);
      if (!BKE_sketch_curve_build(src, k.a, sa) || !BKE_sketch_curve_build(src, k.b, sb)) {
        return false;
      }
      CurveJet ja, jb;
      if (!curve_jet(as, k.a, k.at_end ? sa.t1 : sa.t0, ja) || !curve_jet(as, k.b, k.b_at_end ? sb.t1 : sb.t0, jb)) {
        return false;
      }
      ContactInputs in;
      in.jets[0] = &ja;
      in.jets[1] = &jb;
      in.jet_num = 2;
      contact_commit(as, in, scale, [&](const double *q) { return unit_cross(q[2], q[3], q[6], q[7]) * scale; });
      return true;
    }
    case CONTACT_SMOOTH: {
      /* Which way the curves run against each other where they meet: the curvature of one read
       * the other way round changes sign. Taken as the curves are, held through the steps. */
      SketchCurve ca, cb;
      const SketchGeomSrc now = contact_src(as);
      if (!BKE_sketch_curve_build(now, k.a, ca) || !BKE_sketch_curve_build(now, k.b, cb)) {
        return false;
      }
      double2 p, da, db, d2;
      contact_end_derivs(ca, k.at_end, p, da, d2);
      if (k.b_tip) {
        contact_end_derivs(cb, k.b_at_end, p, db, d2);
      }
      else {
        cb.derivs(t[0], p, db, d2);
      }
      const double sense = (da.x * db.x + da.y * db.y < 0.0) ? -1.0 : 1.0;
      const Contact kk = k;
      auto residuals = [kk, sense, scale](const SketchGeomSrc &src, double tb, double *r) {
        SketchCurve a, b;
        if (!BKE_sketch_curve_build(src, kk.a, a) || !BKE_sketch_curve_build(src, kk.b, b)) {
          return false;
        }
        double2 pa, a1, a2, pb, b1, b2;
        contact_end_derivs(a, kk.at_end, pa, a1, a2);
        if (kk.b_tip) {
          contact_end_derivs(b, kk.b_at_end, pb, b1, b2);
        }
        else {
          b.derivs(tb, pb, b1, b2);
        }
        double ka = 0.0, kb = 0.0;
        if (!contact_curvature(a1, a2, &ka) || !contact_curvature(b1, b2, &kb)) {
          return false;
        }
        /* The curvatures, times the size; before them, at a parameter on b, that it is the foot
         * of a's end. */
        const double dk = (ka - sense * kb) * scale;
        if (kk.b_tip) {
          r[0] = dk;
          return true;
        }
        const double lb = std::hypot(b1.x, b1.y);
        r[0] = ((pa.x - pb.x) * b1.x + (pa.y - pb.y) * b1.y) / lb;
        r[1] = dk;
        return true;
      };
      return contact_commit_steps(as, {k.a, k.b}, vars[0], t[0], k.b_tip ? 1 : 2, scale, residuals);
    }
    case CONTACT_END_TAN: {
      if (ELEM(sk->entities[k.a].type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE)) {
        /* The end of an arc: its parameter moves with the end point, so by steps on everything. */
        const Contact kk = k;
        auto residuals = [kk, scale, unit_cross](const SketchGeomSrc &src, double tb, double *r) {
          SketchCurve a, b;
          if (!BKE_sketch_curve_build(src, kk.a, a) || !BKE_sketch_curve_build(src, kk.b, b)) {
            return false;
          }
          double2 pa, a1, a2, pb, b1, b2;
          contact_end_derivs(a, kk.at_end, pa, a1, a2);
          b.derivs(tb, pb, b1, b2);
          const double lb = std::max(std::hypot(b1.x, b1.y), 1.0e-300);
          r[0] = ((pa.x - pb.x) * b1.x + (pa.y - pb.y) * b1.y) / lb;
          r[1] = unit_cross(a1.x, a1.y, b1.x, b1.y) * scale;
          return true;
        };
        return contact_commit_steps(as, {k.a, k.b}, vars[0], t[0], 2, scale, residuals);
      }
      SketchCurve spline;
      if (!BKE_sketch_curve_build(contact_src(as), k.a, spline)) {
        return false;
      }
      CurveJet ja, jb;
      if (!curve_jet(as, k.a, k.at_end ? spline.t1 : spline.t0, ja) || !curve_jet(as, k.b, t[0], jb)) {
        return false;
      }
      ContactInputs in;
      in.jets[0] = &ja;
      in.jets[1] = &jb;
      in.jet_vars[0] = -1;
      in.jet_vars[1] = vars[0];
      in.jet_num = 2;
      /* The parameter on the other curve is the foot of the spline's end. */
      contact_commit(as, in, scale, [](const double *q) {
        const double l = std::max(std::hypot(q[6], q[7]), 1.0e-300);
        return ((q[0] - q[4]) * q[6] + (q[1] - q[5]) * q[7]) / l;
      });
      contact_commit(as, in, scale, [&](const double *q) { return unit_cross(q[2], q[3], q[6], q[7]) * scale; });
      return true;
    }
    default:
      return false;
  }
}
