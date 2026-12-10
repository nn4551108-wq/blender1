/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 *
 * Sketch curve geometry shared by drawing, picking, snapping, the modify tools, regions, the
 * solver and the NURBS writer: one evaluator for every kind of sketch curve, and one intersector
 * for every pair of them.
 *
 * Each curve has its own parameter `t`:
 * - line: 0 at #SketchEntity.p0, 1 at #SketchEntity.p1, unbounded when extended;
 * - circle, arc, ellipse, elliptical arc: the angle in the curve's own axes, in radians;
 * - conic and spline: 0 at the start and 1 at the end of the spline (one period when closed).
 * The drawn span runs from #SketchCurve.t0 to #SketchCurve.t1; a clockwise arc has t1 < t0.
 */

#include "BLI_math_vector_types.hh"
#include "BLI_vector.hh"

#include "DNA_sketch_types.h"

namespace blender {

/**
 * Where curve geometry is read from: the sketch itself, or arrays of working values (the solver's
 * variables) indexed like the sketch's points and entities.
 */
struct SketchGeomSrc {
  const ::Sketch *sk = nullptr;
  const double *x = nullptr;
  const double *y = nullptr;
  const double *rad = nullptr;
  const double *ry = nullptr;
  const double *rot = nullptr;
  /** Sparse working-value overrides used when probing one pattern layout derivative. */
  const int *point_override_index = nullptr;
  const double2 *point_override_co = nullptr;
  int point_override_num = 0;
  const int *entity_override_index = nullptr;
  const double *entity_override_radius = nullptr;
  const double *entity_override_radius_y = nullptr;
  const double *entity_override_rotation = nullptr;
  int entity_override_num = 0;

  double2 co(int point) const;
  double radius(int ent) const;
  double radius_y(int ent) const;
  double rotation(int ent) const;
};

enum SketchCurveType {
  SKETCH_CURVE_NONE = 0,
  SKETCH_CURVE_LINE = 1,
  SKETCH_CURVE_CIRCLE = 2,
  SKETCH_CURVE_ELLIPSE = 3,
  /** A conic or a spline: a (rational) B-spline. */
  SKETCH_CURVE_SPLINE = 4,
};

/** One rational Bezier piece of a curve, up to degree 7, with the parameter range of the curve it covers. */
struct SketchBezier {
  int degree = 1;
  /** Up to degree 9: a G4 blend curve (round 4, 38.4). */
  double2 p[10];
  double w[10] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
  double ta = 0.0;
  double tb = 1.0;

  double2 eval(double u) const;
};

struct SketchCurve {
  int type = SKETCH_CURVE_NONE;
  int entity = -1;
  /** The parameter wraps round: a circle, an ellipse or a closed spline. */
  bool periodic = false;
  /** Drawn span. For periodic curves drawn whole, `t1 - t0` is the period. */
  double t0 = 0.0;
  double t1 = 1.0;
  /** Parameter length of one turn of a periodic curve. */
  double period = 0.0;
  /** Approximate length of the drawn span. */
  double length = 0.0;

  /** Line. */
  double2 a{0.0, 0.0};
  double2 b{0.0, 0.0};
  /** Circle (radius #rx) and ellipse. */
  double2 c{0.0, 0.0};
  double rx = 0.0;
  double ry = 0.0;
  double rot = 0.0;

  /**
   * Spline: degree, control points (a closed spline repeats its first #degree points at the end),
   * weights (empty when all are 1) and the full knot vector. Parameter t maps linearly onto the
   * knot domain [#knots[degree], #knots[size - 1 - degree]].
   */
  int degree = 0;
  Vector<double2> cp;
  Vector<double> w;
  Vector<double> knots;
  /** Bezier pieces of a spline over its whole knot domain. Filled by #update. */
  Vector<SketchBezier> pieces;

  /** After filling a spline's control data by hand: build its pieces, span and length. */
  void update();

  bool valid() const
  {
    return type != SKETCH_CURVE_NONE;
  }

  /** The drawn span is a closed loop: a whole circle, ellipse or closed spline. */
  bool closed() const;

  double2 eval(double t) const;
  /** Point, first and second derivatives with respect to t. */
  void derivs(double t, double2 &r_p, double2 &r_d1, double2 &r_d2) const;
  double2 tangent(double t) const;
  /** Signed curvature, positive when the curve turns left. */
  double curvature(double t) const;

  /**
   * Where \a t falls along the drawn span: 0 at #t0, 1 at #t1. On a periodic curve, a parameter
   * off the span counts from the nearer end, so the result is below 0 or above 1.
   */
  double span_frac(double t) const;
  /** The parameter at fraction \a f of the drawn span. */
  double at_frac(double f) const;
  /** On the drawn span, give or take \a tol in length. */
  bool on_span(double t, double tol) const;

  double2 start() const
  {
    return eval(t0);
  }
  double2 end() const
  {
    return eval(t1);
  }
};

/** Build the curve of entity \a ent. False for points, construction-less checks are the caller's. */
bool BKE_sketch_curve_build(const SketchGeomSrc &src, int ent, SketchCurve &r_curve);
bool BKE_sketch_curve_build(const ::Sketch *sk, int ent, SketchCurve &r_curve);

/**
 * The knot vector of spline entity \a ent: its own knots from #Sketch.knots, or even ones.
 * Open: n + order clamped knots. Closed: the n + 2 * degree + 1 knots of the unwrapped periodic
 * spline, whose control points are the n points followed by the first `degree` again.
 */
bool BKE_sketch_spline_knots(const ::Sketch *sk, const SketchEntity &e, Vector<double> &r_knots);
int BKE_sketch_spline_order(const SketchEntity &e);

/** The weight of point \a p as a control point; a stored 0 is 1 (#SketchPoint.weight). */
inline double BKE_sketch_point_weight(const SketchPoint &p)
{
  return (p.weight > 0.0f) ? double(p.weight) : 1.0;
}
/** Spline entity \a e has a control point that weighs other than 1: it is rational. */
bool BKE_sketch_spline_weighted(const ::Sketch *sk, const SketchEntity &e);

/**
 * The basis of spline entity \a ent at parameter \a t (0 to 1, a period for a closed spline):
 * \a r_basis gets one weight per control point (n values; the wrapped ones of a closed spline are
 * added onto the points they repeat). Optionally the first derivative's weights with respect to t.
 * For a rational spline these are the rational basis R and its derivative: still linear in the
 * control points, since the weights are fixed.
 */
bool BKE_sketch_spline_basis_at(
    const ::Sketch *sk, const SketchEntity &e, double t, double *r_basis, double *r_basis_d1);

/** The rational Bezier pieces of the drawn span, or of the span stretched by \a extend_len at both
 * free ends (lines straight on, arcs and ellipses round to the whole curve, splines along their end
 * polynomials). */
void BKE_sketch_curve_beziers(const SketchCurve &c, double extend_len, Vector<SketchBezier> &r_pieces);

/**
 * The exact rational Bezier pieces from parameter \a ta to \a tb, in that direction (so reversed
 * when tb < ta). A periodic curve may run past its seam.
 */
void BKE_sketch_curve_range_beziers(const SketchCurve &c, double ta, double tb, Vector<SketchBezier> &r_pieces);

/** The same piece one degree higher. */
SketchBezier BKE_sketch_bezier_elevate(const SketchBezier &bz);

/** Points along the drawn span, no further than \a max_err from the curve. Includes both ends. */
void BKE_sketch_curve_sample(const SketchCurve &c,
                             double max_err,
                             Vector<double2> &r_points,
                             Vector<double> *r_params = nullptr);

/**
 * The nearest point of the curve to \a p. On the drawn span only, or (\a extend) anywhere along the
 * extended curve. Returns the distance and writes the parameter.
 */
double BKE_sketch_curve_closest(const SketchCurve &c, const double2 &p, bool extend, double *r_t);

/** Parameters on the drawn span where the tangent passes through \a p (tangent lines from p). */
void BKE_sketch_curve_tangent_points(const SketchCurve &c, const double2 &p, Vector<double> &r_ts);
/** Parameters on the drawn span where the normal passes through \a p (feet of perpendiculars). */
void BKE_sketch_curve_normal_points(const SketchCurve &c, const double2 &p, Vector<double> &r_ts);

struct SketchCurveHit {
  double ta = 0.0;
  double tb = 0.0;
  double2 co{0.0, 0.0};
  /** The curves touch rather than cross. */
  bool tangent = false;
};

enum {
  /** Extend the first or second curve: lines endless, arcs to whole circles, splines on. */
  SKETCH_ISECT_EXTEND_A = 1 << 0,
  SKETCH_ISECT_EXTEND_B = 1 << 1,
};

/**
 * Where two curves meet, within \a tol. Hits are on the drawn spans unless extended, sorted by
 * the first curve's span fraction. Overlapping runs (collinear lines, coincident arcs) give their
 * end points.
 */
void BKE_sketch_curve_intersect(const SketchCurve &a,
                                const SketchCurve &b,
                                double tol,
                                int flag,
                                Vector<SketchCurveHit> &r_hits);

/** Where a spline crosses itself. #SketchCurveHit.ta < tb. */
void BKE_sketch_curve_self_intersect(const SketchCurve &c, double tol, Vector<SketchCurveHit> &r_hits);

/** Axis-aligned bounds of the drawn span. */
void BKE_sketch_curve_bounds(const SketchCurve &c, double2 &r_min, double2 &r_max);

/** Checks of the evaluator and the intersector, for #BKE_sketch_selftest. */
bool BKE_sketch_geom_selftest(char *err, size_t err_len);

}  // namespace blender
