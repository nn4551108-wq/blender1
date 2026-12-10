/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 *
 * One ruler for every seam of a model: how two NURBS surfaces meet along a seam, in double
 * precision, at G0 to G3.
 *
 * - G0: the distance between the two sides.
 * - G1: the angle between their normals.
 * - G2: the difference of the normal curvatures across the seam, along the direction in the
 *   tangent plane that crosses it.
 * - G3: the difference of the rate of that curvature along the same direction (dk/ds of the
 *   section of each surface by the plane of the normal and that direction), from the third
 *   derivatives.
 *
 * All four are geometric: two surfaces that are one surface parameterised differently measure
 * zero. Each comes with its largest value and where along the seam it is.
 *
 * Control points are floats: a distance under #Measure::floor is their quantisation, not shape.
 */

#include "BLI_math_matrix_types.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"

namespace blender {
struct Curve;
struct Nurb;
}  // namespace blender

namespace blender::bke::nurbs_seam {

/** One side of a seam: a surface and the matrix that takes it to world space. */
struct Side {
  const Nurb *nu = nullptr;
  double4x4 to_world = double4x4::identity();
};

/** Where the seam is on each side at one place along it, in each surface's own parameters. */
struct UVPair {
  double2 a;
  double2 b;
};

/** The largest value of one measure and where it is. */
struct Peak {
  /** -1 when not measured. */
  double value = -1.0;
  /** Fraction of the seam's length from its start. */
  double at = 0.0;
  /** World position on the first side. */
  double3 co = double3(0.0);
};

struct Measure {
  /**
   * Distance; normal angle (radians); curvature difference (1 / length); curvature-rate
   * difference (1 / length^2). G1 to G3 leave out the corner zones (#Options::corner_zones).
   */
  Peak g[4];
  /** The largest normal angle in the corner zones (radians); -1 when no corner disagrees. */
  double corner = -1.0;
  double length = 0.0;
  /** The float quantisation floor of the distance, world units. */
  double floor = 0.0;
  /** How many places along the seam were measured. */
  int samples = 0;
};

/** What a seam may be off by, in world units. */
struct Tolerance {
  double distance = 0.0;
  double angle = 0.0;
  /**
   * The band width over which a normal may turn by #angle from a curvature difference. The
   * curvature tolerance is `angle / L` and the rate tolerance `2 angle / L^2`.
   */
  double ref_length = 0.0;

  double curvature() const
  {
    return ref_length > 0.0 ? angle / ref_length : 0.0;
  }
  double rate() const
  {
    return ref_length > 0.0 ? 2.0 * angle / (ref_length * ref_length) : 0.0;
  }
  /** The tolerance of measure \a k (0 to 3) of #Measure::g. */
  double of(const int k, const double floor) const
  {
    switch (k) {
      case 0:
        return distance > floor ? distance : floor;
      case 1:
        return angle;
      case 2:
        return curvature();
      default:
        return rate();
    }
  }
};

/**
 * The highest G^k whose measures, and all below it, are within \a tol. -1 when the distance is
 * over it; 0 when the first side is a curve and only the distance was measured.
 */
int level(const Measure &m, const Tolerance &tol);

struct Options {
  /** Evenly spaced places along the seam, before the ends, the knots and the peaks add more. */
  int samples = 64;
  /**
   * A corner whose faces disagree (the angle at an end of the seam is over #corner_angle) cannot
   * be met from both sides. Its zone runs from that end until the angle is within it, at most a
   * third of the seam, and G1 to G3 do not count there.
   */
  bool corner_zones = true;
  double corner_angle = 0.017453292519943295;
};

/**
 * Measure the seam that runs through \a path, at least two places in order along it. Between
 * them the parameters are interpolated on both sides, then the second side is projected onto
 * the point of the first. A cyclic direction may be unwrapped beyond its domain.
 */
bool measure_uv(const Side &a, const Side &b, Span<UVPair> path, const Options &opt, Measure &r);

/**
 * Measure along world points \a pts on the seam: both sides are found by projection. Without
 * \a a (a curve edge), only the distance of the points to \a b.
 */
bool measure_points(
    const Side *a, const Side &b, Span<double3> pts, const Options &opt, Measure &r);

/** The world size of the float ulp of the largest control point coordinate of \a nu. */
double quantisation_floor(const Nurb *nu, const double4x4 &to_world);

/** \a mm millimetres in the units of a scene whose unit is \a unit_scale metres. */
double mm_to_units(double mm, double unit_scale);
/** 0.001 mm in such a scene. */
double default_distance(double unit_scale);
/** 0.05 degrees, in radians. */
double default_angle();

/**
 * The tolerance of a seam between surfaces of \a cu_a and \a cu_b (either may be null) with roles
 * \a role_a and \a role_b: the stricter distance and angle of the two curves, and the shorter
 * reference length of the two roles; the main surface's when neither role asks for curvature.
 */
Tolerance seam_tolerance(
    const Curve *cu_a, const Curve *cu_b, int role_a, int role_b, double unit_scale);

/**
 * The level a seam between roles \a role_a and \a role_b must reach: -1 (measured, not judged)
 * when either has no role, 0 when either is a flange, 1 when either is a fillet, else the higher
 * of the two. \a raise (an edge's own continuity, -1 for none) lifts it, \a cap (what the edge's
 * marks allow, 3 for none) bounds it.
 */
int required_level(int role_a, int role_b, int raise, int cap);

}  // namespace blender::bke::nurbs_seam
