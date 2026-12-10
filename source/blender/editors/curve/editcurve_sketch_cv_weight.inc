/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, 35.4: control point weights. A control point weighs #SketchPoint.weight; a spline with
 * a point that weighs other than 1 is rational, which the evaluator, the solver's spline basis and
 * the writer follow. Here: the weight command, and arcs, circles, ellipses and conics as exact
 * rational quadratic splines (35.5 finished: a circle as a control-point curve is a circle).
 * Included at the top of editcurve_sketch_cv_edit.inc.
 */

/**
 * The exact rational quadratic spline of circle, arc, ellipse, elliptical arc or conic \a c (entity
 * \a e): its controls from the start of the drawn span, their weights, and its own knots (empty
 * for one span). A turn is cut into spans of at most a quarter, each a rational quadratic whose
 * middle control is the corner of the tangents and weighs the cosine of half the span; an ellipse
 * is the image of a circle, with the same weights. \a r_closed for a whole circle or ellipse, then
 * the controls are the period's (the knots too, one more than the controls). False for others.
 */
static bool session_conic_rational(const SketchCurve &c,
                                   const SketchEntity &e,
                                   Vector<double2> &r_ctrl,
                                   Vector<double> &r_w,
                                   Vector<float> &r_knots,
                                   bool &r_closed)
{
  r_ctrl.clear();
  r_w.clear();
  r_knots.clear();
  r_closed = false;
  if (e.type == SKETCH_ENT_CONIC) {
    if (c.type != SKETCH_CURVE_SPLINE || c.cp.size() != 3 || c.w.size() != 3) {
      return false;
    }
    r_ctrl = {c.cp[0], c.cp[1], c.cp[2]};
    r_w = {c.w[0], c.w[1], c.w[2]};
    return true;
  }
  if (!ELEM(c.type, SKETCH_CURVE_CIRCLE, SKETCH_CURVE_ELLIPSE) || !ELEM(e.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE)) {
    return false;
  }
  const double sweep = c.t1 - c.t0;
  if (!(std::fabs(sweep) > 1.0e-9)) {
    return false;
  }
  r_closed = c.closed();
  /* The sweep is a float: 270 degrees is three quarters, not a hair over. */
  const int k = std::max(1, int(std::ceil(std::fabs(sweep) / (0.5 * M_PI) - 1.0e-5)));
  const double d = sweep / double(k);
  const double cr = std::cos(c.rot), sr = std::sin(c.rot);
  /* The point of the unit circle's image at angle \a a, \a scale out from the center. */
  auto at = [&](const double a, const double scale) {
    const double x = c.rx * std::cos(a) * scale, y = c.ry * std::sin(a) * scale;
    return c.c + double2(x * cr - y * sr, x * sr + y * cr);
  };
  const double corner_w = std::cos(0.5 * std::fabs(d));
  if (r_closed) {
    /* Period: the corner of the last span, then on the curve and corner in turn (see the knots). */
    r_ctrl.append(at(c.t0 - 0.5 * d, 1.0 / corner_w));
    r_w.append(corner_w);
    for (int i = 0; i < k; i++) {
      r_ctrl.append(at(c.t0 + d * double(i), 1.0));
      r_w.append(1.0);
      if (i + 1 < k) {
        r_ctrl.append(at(c.t0 + d * (double(i) + 0.5), 1.0 / corner_w));
        r_w.append(corner_w);
      }
    }
    /* u[0..n], n = 2k: 0, 0, 1/k, 1/k, ..., (k-1)/k, (k-1)/k, 1. */
    r_knots.append(0.0f);
    for (int i = 0; i < k; i++) {
      r_knots.append(float(double(i) / double(k)));
      if (i > 0) {
        r_knots.append(float(double(i) / double(k)));
      }
    }
    r_knots.append(1.0f);
    return int(r_knots.size()) == int(r_ctrl.size()) + 1;
  }
  for (int i = 0; i < k; i++) {
    if (i == 0) {
      r_ctrl.append(at(c.t0, 1.0));
      r_w.append(1.0);
    }
    r_ctrl.append(at(c.t0 + d * (double(i) + 0.5), 1.0 / corner_w));
    r_w.append(corner_w);
    r_ctrl.append(at(c.t0 + d * double(i + 1), 1.0));
    r_w.append(1.0);
  }
  if (k > 1) {
    for (int i = 0; i < 3; i++) {
      r_knots.append(0.0f);
    }
    for (int i = 1; i < k; i++) {
      r_knots.append(float(double(i) / double(k)));
      r_knots.append(float(double(i) / double(k)));
    }
    for (int i = 0; i < 3; i++) {
      r_knots.append(1.0f);
    }
  }
  return true;
}

/** The control point \a p shapes a control-point curve (not a through-point one): that curve. */
static int session_weight_curve(const Sketch *sk, const int p)
{
  bool fit = false;
  const int ent = (p >= 0) ? session_curve_of_point(sk, p, &fit) : -1;
  return (ent >= 0 && !fit && sk->entities[ent].type == SKETCH_ENT_SPLINE) ? ent : -1;
}

/** Point \a p weighs \a w, solved again. */
static void session_weight_apply(bContext *C, SketchSession *session, Sketch *sk, const int p, const float w)
{
  session_set_weight(sk, p, double(w));
  session->active_line = session_weight_curve(sk, p);
  session_publish(C, session, sk);
  session_solve(C, session, sk, true);
  char note[160];
  SNPRINTF(note, "控制点权值 %.4g（大于 1 把曲线拉近这个点，小于 1 推远；曲线成了有理曲线）", w);
  session_note(session, note);
}

/**
 * A number typed after the weight command was picked from the menu with a control point picked:
 * its weight, as it is typed (each key gives the number so far, so "0." waits for more). The point
 * stays the one being weighed until the picks change. \return False when nothing waits for one.
 */
static bool session_weight_take_number(bContext *C, SketchSession *session, Sketch *sk, const float value)
{
  const int p = session->weight_edit;
  if (p < 0 || session->phase != 0 || session->active_cons >= 0) {
    return false;
  }
  if (p >= sk->points_num || session_weight_curve(sk, p) < 0) {
    session->weight_edit = -1;
    return false;
  }
  if (!(value >= 0.01f && value <= 100.0f)) {
    if (value > 100.0f) {
      session_note(session, "权值要在 0.01 到 100 之间");
      session->keep_status = true;
    }
    return true;
  }
  session_weight_apply(C, session, sk, p, value);
  session->weight_edit = p;
  session->keep_status = true;
  return true;
}

/** The weight command: the picked control point weighs the typed number. */
static bool session_run_cv_weight(bContext *C, SketchSession *session, Sketch *sk, const int cmd, const float xy[2], const float tol)
{
  if (cmd != SKETCH_KM_CURVE_WEIGHT) {
    return false;
  }
  const bool typed = hasNumInput(&session->num);
  const float value = typed ? float(session->num.val[0]) : 0.0f;
  session_num_reset(session);
  session->weight_edit = -1;
  const int p = session_picked_point(session, sk, xy, tol);
  if (p < 0 || session_weight_curve(sk, p) < 0) {
    session_note(session, "权值：选控制点曲线上的一个控制点（通过点曲线先转成控制点曲线）");
    return true;
  }
  if (!typed) {
    session->weight_edit = p;
    char note[128];
    SNPRINTF(note, "打数字改这个控制点的权值（现在 %.4g）", BKE_sketch_point_weight(sk->points[p]));
    session_note(session, note);
    return true;
  }
  if (!(value >= 0.01f && value <= 100.0f)) {
    session_note(session, "权值要在 0.01 到 100 之间");
    return true;
  }
  session_weight_apply(C, session, sk, p, value);
  return true;
}
