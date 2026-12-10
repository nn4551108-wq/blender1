/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 *
 * The quality convention of a NURBS surface: what its knot vectors say about its own continuity,
 * what role it has, and the continuity that role asks for. Nothing here moves a point.
 *
 * Without an interior knot a direction is one polynomial or rational segment, and then control
 * rows map one to one onto cross-boundary derivatives. An interior knot of multiplicity `m` in
 * degree `p` keeps only C^(p-m) there, and an edit of one control row reaches into the next span.
 * The report says which of the two a surface is, and the role says whether that is acceptable.
 */

#include <cstddef>

namespace blender {
struct Curve;
struct Main;
struct Nurb;
struct Object;
}  // namespace blender

namespace blender::bke::nurbs_quality {

/** #KnotDirection::min_c of a direction with no interior knot. */
constexpr int c_infinite = 99;

/** What the knot vector of one parameter direction says. */
struct KnotDirection {
  int degree = 0;
  int points = 0;
  bool cyclic = false;
  /** Polynomial spans in the domain. One is a single segment. */
  int spans = 0;
  /** Distinct interior knots. The seam of a cyclic direction is taken as smooth, not counted. */
  int interior = 0;
  /** Largest multiplicity of an interior knot; zero without one. */
  int max_multiplicity = 0;
  /**
   * Parametric continuity C^k at the worst interior knot, #c_infinite without one and -1 where the
   * surface breaks apart. A surface may be smoother than this says: the numbers are about the
   * parameterisation, and a rational arc of several spans is exact for any of them.
   */
  int min_c = c_infinite;
};

struct KnotReport {
  KnotDirection u, v;
  /** Weights differ: a control row is then not a plain cross-boundary derivative. */
  bool rational = false;
  /** False when the surface has no usable knot vectors; the rest is then empty. */
  bool valid = false;

  /** One span in each direction, neither of them cyclic. */
  bool single_segment() const
  {
    return valid && u.spans == 1 && v.spans == 1 && !u.cyclic && !v.cyclic;
  }
  bool has_interior_knots() const
  {
    return u.interior > 0 || v.interior > 0;
  }
  int min_c() const
  {
    return u.min_c < v.min_c ? u.min_c : v.min_c;
  }
};

/** \return False when \a nu is not a surface with valid knot vectors. */
bool knot_report(const Nurb *nu, KnotReport &r_report);

/**
 * The continuity G^k a role asks of its surface and of its seams: main surface and transition 2,
 * highlight 3, fillet 1, flange 0. -1 for no role (#CU_SURF_ROLE_UNSET): such a surface is
 * measured but never judged, so old files do not turn red.
 */
int role_required(int role);
/** English name of a role, for reports. */
const char *role_name(int role);
/**
 * Length in millimetres over which a normal may turn by the angle tolerance, behind the
 * curvature and curvature-rate tolerances of a seam: main surface and transition 100, highlight
 * 30. Zero where no curvature is asked (fillet, flange, unset). Placeholder values until they
 * are tuned on real models; #bke::nurbs_seam::seam_tolerance takes them to scene units.
 */
float role_ref_length(int role);

enum class Status {
  Ok,
  /** The surface has interior knots. */
  Warning,
  /** Its role asks for more continuity than its knots can give. */
  Fail,
};

struct Quality {
  KnotReport knots;
  int role = 0;
  /** #role_required of the role. */
  int required = -1;
  /**
   * The surface is an analytic carrier (plane, cylinder, cone, sphere, torus). Its knots are
   * then its exact representation and say nothing against its smoothness.
   */
  bool exact = false;
  Status status = Status::Ok;
};

/** Judge \a nu: interior knots warn, a role that asks for more than C^k allows fails. */
Quality evaluate(const Nurb *nu, int role, bool exact);

/** One line about \a q, for the status bar and the console. */
void describe(const Quality &q, char *dst, size_t dst_maxncpy);

/**
 * Whether surface \a nu_index of \a cu lies on an analytic carrier of its sheet.
 */
bool surface_is_exact(const Curve *cu, int nu_index);

/**
 * The role of surface \a nu_index of \a ob. In order: its sheet face, the construction step that
 * made it (looked up in \a bmain when given), the role of the curve. The first one that is set
 * answers; #CU_SURF_ROLE_UNSET when none is.
 */
int role_get(const Main *bmain, const Object *ob, int nu_index);

/**
 * Set the role of surface \a nu_index of \a ob. Every sheet face on it takes the role, the
 * construction step that made it records it too (so a replay keeps it), and a surface with no
 * face puts it on the curve. \return False when there is no such surface.
 */
bool role_set(Main *bmain, Object *ob, int nu_index, int role);

}  // namespace blender::bke::nurbs_quality
