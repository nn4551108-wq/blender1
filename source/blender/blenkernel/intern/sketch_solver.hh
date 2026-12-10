/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Numeric 2D sketch solver. Included by `sketch.cc`. The equations and the
 * Jacobian are analytic; a damped Gauss-Newton iteration (Levenberg-Marquardt)
 * drives the free coordinates and radii.
 */

#pragma once

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "DNA_sketch_types.h"

#include "BLI_math_vector.hh"

#include "BKE_sketch.hh"
#include "BKE_sketch_geom.hh"
#include "BKE_sketch_pattern.hh"
#include "BLI_expr_pylike_eval.hh"

namespace blender::bke {

constexpr double sketch_pi = 3.14159265358979323846;

struct SketchSolveInfo {
  int iterations = 0;
  int dof = 0;
  int equations = 0;
  double max_residual = 0.0;
  bool converged = false;
  int rank = 0;
  int redundant_num = 0;
  int conflict_num = 0;
  int redundant[16] = {};
  int conflict[16] = {};
  /** 1 when that point still has an unlocked coordinate that was not a pivot. Not stored on the point. */
  std::vector<char> point_free;
  /** 1 when the entity uses a free point, or its radius or rotation was not a pivot. */
  std::vector<char> entity_free;
};

inline double sketch_wrap_pi(double a)
{
  constexpr double pi = sketch_pi;
  constexpr double two_pi = 2.0 * sketch_pi;
  if (a <= pi && a >= -pi) {
    return a;
  }
  a = std::fmod(a + pi, two_pi);
  if (a < 0.0) {
    a += two_pi;
  }
  return a - pi;
}

struct SketchBuf {
  std::vector<SketchPoint> points;
  std::vector<SketchEntity> entities;
  std::vector<SketchConstraint> constraints;
  std::vector<int> extra_pts;
  std::vector<float> knots;
  std::vector<char> names;
  std::vector<int> pattern_data;
  Sketch sk{};

  SketchBuf()
  {
    sk.arc_resolution = 16;
    sk.preset = SKETCH_PRESET_CUSTOM;
    for (int i = 0; i < 4; i++) {
      sk.basis[i][i] = 1.0f;
    }
  }

  void sync()
  {
    if (names.size() < constraints.size() * 64) {
      names.resize(constraints.size() * 64, 0);
    }
    sk.points = points.empty() ? nullptr : points.data();
    sk.entities = entities.empty() ? nullptr : entities.data();
    sk.constraints = constraints.empty() ? nullptr : constraints.data();
    sk.extra_pts = extra_pts.empty() ? nullptr : extra_pts.data();
    sk.knots = knots.empty() ? nullptr : knots.data();
    sk.knots_num = int(knots.size());
    sk.names = names.empty() ? nullptr : names.data();
    sk.pattern_data = pattern_data.empty() ? nullptr : pattern_data.data();
    sk.pattern_data_num = int(pattern_data.size());
    sk.points_num = int(points.size());
    sk.entities_num = int(entities.size());
    sk.constraints_num = int(constraints.size());
    sk.extra_pts_num = int(extra_pts.size());
  }

  void set_constraint_name(int constraint, const char *name)
  {
    sync();
    if (constraint < 0 || constraint >= int(constraints.size())) {
      return;
    }
    char *dst = names.data() + size_t(constraint) * 64;
    std::fill(dst, dst + 64, 0);
    if (name != nullptr) {
      std::strncpy(dst, name, 63);
    }
  }

  void clear_geometry()
  {
    points.clear();
    entities.clear();
    constraints.clear();
    extra_pts.clear();
    knots.clear();
    names.clear();
    sync();
  }

  int add_point(float x, float y, int flag)
  {
    SketchPoint p{};
    p.co[0] = x;
    p.co[1] = y;
    p.flag = flag;
    points.push_back(p);
    sync();
    return int(points.size()) - 1;
  }

  int add_line(int p0, int p1, int flag)
  {
    SketchEntity e{};
    e.type = SKETCH_ENT_LINE;
    e.flag = flag;
    e.p0 = p0;
    e.p1 = p1;
    e.p2 = -1;
    entities.push_back(e);
    sync();
    return int(entities.size()) - 1;
  }

  int add_arc(int center, int start, int end, float sweep, float radius, int flag)
  {
    float rad = radius;
    if (!(rad > 0.0f) && center >= 0 && start >= 0 && center < int(points.size()) &&
        start < int(points.size()))
    {
      const double dx = double(points[start].co[0]) - double(points[center].co[0]);
      const double dy = double(points[start].co[1]) - double(points[center].co[1]);
      rad = float(std::hypot(dx, dy));
    }
    if (!(rad > 1.0e-8f)) {
      rad = 1.0e-4f;
    }
    SketchEntity e{};
    e.type = SKETCH_ENT_ARC;
    e.flag = flag;
    e.p0 = center;
    e.p1 = start;
    e.p2 = end;
    e.radius = rad;
    e.sweep = sweep;
    entities.push_back(e);
    sync();
    return int(entities.size()) - 1;
  }

  int add_circle(int center, float radius, int flag)
  {
    SketchEntity e{};
    e.type = SKETCH_ENT_ARC;
    e.flag = flag;
    e.p0 = center;
    e.p1 = -1;
    e.p2 = -1;
    e.radius = radius > 1.0e-8f ? radius : 1.0e-4f;
    e.sweep = 0.0f;
    entities.push_back(e);
    sync();
    return int(entities.size()) - 1;
  }

  int add_point_entity(int point, int flag)
  {
    SketchEntity e{};
    e.type = SKETCH_ENT_POINT;
    e.flag = flag;
    e.p0 = point;
    e.p1 = -1;
    e.p2 = -1;
    entities.push_back(e);
    sync();
    return int(entities.size()) - 1;
  }

  int add_constraint(
      int type, int a, int b, int sub_a, int sub_b, float value, int flag)
  {
    SketchConstraint c{};
    c.type = type;
    c.flag = flag;
    c.entity_a = a;
    c.entity_b = b;
    c.sub_a = sub_a;
    c.sub_b = sub_b;
    c.value = value;
    constraints.push_back(c);
    sync();
    return int(constraints.size()) - 1;
  }
};

inline bool sketch_build_rectangle(SketchBuf &buf, float width, float height, int resolution)
{
  if (!(width > 1.0e-6f) || !(height > 1.0e-6f)) {
    return false;
  }
  const float basis[4][4] = {{buf.sk.basis[0][0],
                               buf.sk.basis[0][1],
                               buf.sk.basis[0][2],
                               buf.sk.basis[0][3]},
                              {buf.sk.basis[1][0],
                               buf.sk.basis[1][1],
                               buf.sk.basis[1][2],
                               buf.sk.basis[1][3]},
                              {buf.sk.basis[2][0],
                               buf.sk.basis[2][1],
                               buf.sk.basis[2][2],
                               buf.sk.basis[2][3]},
                              {buf.sk.basis[3][0],
                               buf.sk.basis[3][1],
                               buf.sk.basis[3][2],
                               buf.sk.basis[3][3]}};
  buf.clear_geometry();
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      buf.sk.basis[i][j] = basis[i][j];
    }
  }
  const int p0 = buf.add_point(0.0f, 0.0f, SKETCH_POINT_FIXED);
  const int p1 = buf.add_point(width, 0.0f, 0);
  const int p2 = buf.add_point(width, height, 0);
  const int p3 = buf.add_point(0.0f, height, 0);
  const int bottom = buf.add_line(p0, p1, 0);
  const int right = buf.add_line(p1, p2, 0);
  const int top = buf.add_line(p2, p3, 0);
  const int left = buf.add_line(p3, p0, 0);
  buf.set_constraint_name(
      buf.add_constraint(
          SKETCH_CONS_DISTANCE, bottom, bottom, SKETCH_SUB_P0, SKETCH_SUB_P1, width, 0),
      "width");
  buf.set_constraint_name(
      buf.add_constraint(
          SKETCH_CONS_DISTANCE, right, right, SKETCH_SUB_P0, SKETCH_SUB_P1, height, 0),
      "height");
  buf.add_constraint(SKETCH_CONS_DISTANCE, top, top, SKETCH_SUB_P0, SKETCH_SUB_P1, width, 0);
  buf.add_constraint(SKETCH_CONS_DISTANCE, left, left, SKETCH_SUB_P0, SKETCH_SUB_P1, height, 0);
  buf.add_constraint(SKETCH_CONS_ANGLE, bottom, -1, 0, 0, 0.0f, 0);
  buf.add_constraint(
      SKETCH_CONS_ANGLE, bottom, right, 0, 0, float(sketch_pi * 0.5), 0);
  buf.sk.preset = SKETCH_PRESET_RECTANGLE;
  buf.sk.param_width = width;
  buf.sk.param_height = height;
  buf.sk.param_radius = 0.0f;
  buf.sk.arc_resolution = resolution > 0 ? resolution : 16;
  buf.sync();
  return true;
}

inline bool sketch_build_circle(SketchBuf &buf, float radius, int resolution)
{
  if (!(radius > 1.0e-6f)) {
    return false;
  }
  const float basis_keep[4][4] = {{buf.sk.basis[0][0],
                                    buf.sk.basis[0][1],
                                    buf.sk.basis[0][2],
                                    buf.sk.basis[0][3]},
                                   {buf.sk.basis[1][0],
                                    buf.sk.basis[1][1],
                                    buf.sk.basis[1][2],
                                    buf.sk.basis[1][3]},
                                   {buf.sk.basis[2][0],
                                    buf.sk.basis[2][1],
                                    buf.sk.basis[2][2],
                                    buf.sk.basis[2][3]},
                                   {buf.sk.basis[3][0],
                                    buf.sk.basis[3][1],
                                    buf.sk.basis[3][2],
                                    buf.sk.basis[3][3]}};
  buf.clear_geometry();
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      buf.sk.basis[i][j] = basis_keep[i][j];
    }
  }
  const int center = buf.add_point(0.0f, 0.0f, SKETCH_POINT_FIXED);
  const int rim = buf.add_point(radius, 0.0f, 0);
  const int circle = buf.add_circle(center, radius, 0);
  const int rim_ent = buf.add_point_entity(rim, SKETCH_ENT_CONSTRUCTION);
  buf.set_constraint_name(buf.add_constraint(SKETCH_CONS_DISTANCE,
                                             circle,
                                             rim_ent,
                                             SKETCH_SUB_P0,
                                             SKETCH_SUB_P0,
                                             radius,
                                             0),
                          "radius");
  buf.add_constraint(
      SKETCH_CONS_COINCIDENT, rim_ent, circle, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, 0);
  buf.sk.preset = SKETCH_PRESET_CIRCLE;
  buf.sk.param_width = 0.0f;
  buf.sk.param_height = 0.0f;
  buf.sk.param_radius = radius;
  buf.sk.arc_resolution = resolution > 0 ? resolution : 16;
  buf.sync();
  return true;
}

inline bool sketch_build_slot(SketchBuf &buf,
                              float width,
                              float radius,
                              int resolution,
                              const char **r_err)
{
  if (!(radius > 1.0e-6f) || !(width > 2.0f * radius + 1.0e-6f)) {
    if (r_err != nullptr) {
      *r_err = "Slot width must be longer than the two end caps";
    }
    return false;
  }
  const float basis_keep[4][4] = {{buf.sk.basis[0][0],
                                    buf.sk.basis[0][1],
                                    buf.sk.basis[0][2],
                                    buf.sk.basis[0][3]},
                                   {buf.sk.basis[1][0],
                                    buf.sk.basis[1][1],
                                    buf.sk.basis[1][2],
                                    buf.sk.basis[1][3]},
                                   {buf.sk.basis[2][0],
                                    buf.sk.basis[2][1],
                                    buf.sk.basis[2][2],
                                    buf.sk.basis[2][3]},
                                   {buf.sk.basis[3][0],
                                    buf.sk.basis[3][1],
                                    buf.sk.basis[3][2],
                                    buf.sk.basis[3][3]}};
  buf.clear_geometry();
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      buf.sk.basis[i][j] = basis_keep[i][j];
    }
  }

  const float sweep = float(sketch_pi);
  const float length = width - 2.0f * radius;
  const float a_right = -0.5f * sweep;
  const float a_left = 0.5f * sweep;
  const auto polar = [&](float cx, float cy, float ang) {
    return std::pair<float, float>(cx + radius * std::cos(ang), cy + radius * std::sin(ang));
  };
  const auto right_s = polar(length, 0.0f, a_right);
  const auto right_e = polar(length, 0.0f, a_right + sweep);
  const auto left_s = polar(0.0f, 0.0f, a_left);
  const auto left_e = polar(0.0f, 0.0f, a_left + sweep);

  /* 0 left center, 1 right center, 2 left-arc end, 3 right-arc start,
   * 4 right-arc end, 5 left-arc start, 6 coincident copy of 3, 7 concentric copy of 1. */
  buf.add_point(0.0f, 0.0f, SKETCH_POINT_FIXED);
  buf.add_point(length, 0.0f, 0);
  buf.add_point(left_e.first, left_e.second, 0);
  buf.add_point(right_s.first, right_s.second, 0);
  buf.add_point(right_e.first, right_e.second, 0);
  buf.add_point(left_s.first, left_s.second, 0);
  buf.add_point(right_s.first, right_s.second, 0);
  buf.add_point(length, 0.0f, 0);

  const int bottom = buf.add_line(2, 3, 0);
  const int top = buf.add_line(4, 5, 0);
  const int right = buf.add_arc(1, 3, 4, sweep, radius, 0);
  const int left = buf.add_arc(0, 5, 2, sweep, radius, 0);
  const int guide = buf.add_circle(7, radius, SKETCH_ENT_CONSTRUCTION);
  const int dup = buf.add_point_entity(6, SKETCH_ENT_CONSTRUCTION);

  buf.add_constraint(
      SKETCH_CONS_DISTANCE, right, left, SKETCH_SUB_P0, SKETCH_SUB_P0, length, 0);
  buf.add_constraint(SKETCH_CONS_EQUAL, right, left, 0, 0, 0.0f, 0);
  buf.add_constraint(
      SKETCH_CONS_DISTANCE, right, right, SKETCH_SUB_P0, SKETCH_SUB_P1, radius, 0);
  buf.add_constraint(SKETCH_CONS_ANGLE, bottom, -1, 0, 0, 0.0f, 0);
  buf.add_constraint(SKETCH_CONS_TANGENT, bottom, right, 0, 0, 0.0f, 0);
  buf.add_constraint(SKETCH_CONS_TANGENT, bottom, left, 0, 0, 0.0f, 0);
  buf.add_constraint(SKETCH_CONS_TANGENT, top, right, 0, 0, 0.0f, 0);
  buf.add_constraint(SKETCH_CONS_TANGENT, top, left, 0, 0, 0.0f, 0);
  buf.add_constraint(
      SKETCH_CONS_COINCIDENT, dup, right, SKETCH_SUB_P0, SKETCH_SUB_P1, 0.0f, 0);
  buf.add_constraint(SKETCH_CONS_CONCENTRIC, guide, right, 0, 0, 0.0f, 0);
  buf.add_constraint(SKETCH_CONS_EQUAL, guide, right, 0, 0, 0.0f, 0);

  buf.sk.preset = SKETCH_PRESET_SLOT;
  buf.sk.param_width = width;
  buf.sk.param_height = 0.0f;
  buf.sk.param_radius = radius;
  buf.sk.arc_resolution = resolution > 0 ? resolution : 16;
  buf.sync();
  return true;
}

namespace sketch_detail {

using sketch_pattern::PatternRecord;
using sketch_pattern::PatternPlacement;
using sketch_pattern::pattern_entity_uid;
using sketch_pattern::pattern_instance_count;
using sketch_pattern::sketch_pattern_records;
using sketch_pattern::sketch_pattern_is_array;

struct PointGradient {
  int var = -1;
  double dx = 0.0;
  double dy = 0.0;
};

struct ScalarGradient {
  int var = -1;
  double d = 0.0;
};

struct Vars {
  std::vector<int> px;
  std::vector<int> py;
  std::vector<int> rad;
  std::vector<int> ry;
  std::vector<int> rot;
  /** Contact parameters of each constraint, see sketch_contact.hh. */
  std::vector<int> par0;
  std::vector<int> par1;
  std::vector<int> pattern_value;
  std::vector<int> pattern_value_b;
  std::vector<int> pattern_angle;
  std::vector<int> pattern_angle_b;
  int n = 0;
};

struct Working {
  std::vector<double> x;
  std::vector<double> y;
  std::vector<double> rad;
  std::vector<double> ry;
  std::vector<double> rot;
  std::vector<double> par0;
  std::vector<double> par1;
  std::vector<std::vector<PointGradient>> point_gradient;
  std::vector<std::vector<ScalarGradient>> rad_gradient;
  std::vector<std::vector<ScalarGradient>> ry_gradient;
  std::vector<std::vector<ScalarGradient>> rot_gradient;
  std::vector<char> gradient_point_needed;
  std::vector<char> gradient_entity_needed;
  std::vector<PatternRecord> patterns;
  std::shared_ptr<const std::unordered_map<int, int>> entity_index;
  bool patterns_valid = true;
};

inline void apply_patterns(const Sketch *sk, const Vars &vars, Working &work);

struct System {
  int n = 0;
  double scale = 1.0;
  std::vector<double> residual;
  std::vector<double> jacobian;
  /** Constraint index that owns each residual row. -1 is an internal arc equation. */
  std::vector<int> row_constraint;
};

inline bool is_circle(const SketchEntity &e)
{
  return e.type == SKETCH_ENT_ARC && e.p1 < 0;
}

inline bool is_proper_arc(const SketchEntity &e)
{
  return e.type == SKETCH_ENT_ARC && e.p1 >= 0 && e.p2 >= 0;
}

inline const char *sketch_validate(const Sketch *sk)
{
  if (sk == nullptr) {
    return "Sketch is missing";
  }
  if (sk->points_num < 0 || sk->entities_num < 0 || sk->constraints_num < 0) {
    return "Sketch has a negative count";
  }
  if (sk->points_num > sketch_pattern::pattern_max_geometry ||
      sk->entities_num > sketch_pattern::pattern_max_geometry || sk->constraints_num > 4096)
  {
    return "Sketch exceeds the geometry or constraint resource budget";
  }
  if (sk->points_num > 0 && sk->points == nullptr) {
    return "Sketch is missing its points";
  }
  if (sk->entities_num > 0 && sk->entities == nullptr) {
    return "Sketch is missing its entities";
  }
  if (sk->constraints_num > 0 && sk->constraints == nullptr) {
    return "Sketch is missing its constraints";
  }
  for (int i = 0; i < sk->points_num; i++) {
    if (sk->points[i].pattern_source < 0 ||
        sk->points[i].pattern_source > i)
    {
      return "Sketch array point must reference an earlier seed point";
    }
    if (!std::isfinite(sk->points[i].co[0]) || !std::isfinite(sk->points[i].co[1])) {
      return "Sketch point is not finite";
    }
  }
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (!std::isfinite(e.radius) || !std::isfinite(e.sweep)) {
      return "Sketch entity has a non-finite parameter";
    }
    auto point_ok = [&](int p, bool required) -> bool {
      if (p < 0) {
        return !required;
      }
      return p < sk->points_num;
    };
    if (e.type == SKETCH_ENT_POINT) {
      if (!point_ok(e.p0, true)) {
        return "Sketch point entity references a missing point";
      }
    }
    else if (e.type == SKETCH_ENT_LINE) {
      if (!point_ok(e.p0, true) || !point_ok(e.p1, true)) {
        return "Sketch line references a missing point";
      }
    }
    else if (e.type == SKETCH_ENT_ARC) {
      if (!point_ok(e.p0, true)) {
        return "Sketch arc references a missing center";
      }
      if (e.p1 >= 0 || e.p2 >= 0) {
        if (!point_ok(e.p1, true) || !point_ok(e.p2, true)) {
          return "Sketch arc references a missing endpoint";
        }
        if (std::fabs(e.sweep) < 1.0e-6 || std::fabs(e.sweep) > 2.0 * sketch_pi + 1.0e-3) {
          return "Sketch arc sweep must be between 0 and a full turn";
        }
      }
    }
    else if (e.type == SKETCH_ENT_ELLIPSE) {
      if (!point_ok(e.p0, true) || !(e.radius > 0.0f) || !(e.sweep > 0.0f)) {
        return "Sketch ellipse needs a center and two positive radii";
      }
    }
    else if (e.type == SKETCH_ENT_CONIC) {
      if (!point_ok(e.p0, true) || !point_ok(e.p1, true) || !point_ok(e.p2, true) ||
          !(e.radius > 0.0f))
      {
        return "Sketch conic needs two endpoints, a shoulder control, and a positive weight";
      }
    }
    else if (e.type == SKETCH_ENT_SPLINE) {
      if (e.p1 < 2 || e.p0 < 0 || sk->extra_pts == nullptr ||
          int64_t(e.p0) + e.p1 > sk->extra_pts_num) {
        return "Sketch spline control points are missing";
      }
      for (int k = 0; k < e.p1; k++) {
        const int p = sk->extra_pts[e.p0 + k];
        if (p < 0 || p >= sk->points_num) {
          return "Sketch spline references a missing point";
        }
      }
    }
    else {
      return "Sketch entity type is unknown";
    }
  }
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (!std::isfinite(c.value)) {
      return "Sketch constraint value is not finite";
    }
    if (c.type < SKETCH_CONS_DISTANCE || c.type > SKETCH_CONS_POINT_TRANSLATE) {
      return "Sketch constraint type is unknown";
    }
    if (c.entity_a < 0 || c.entity_a >= sk->entities_num) {
      return "Sketch constraint references a missing entity";
    }
    const bool optional_b = (c.type == SKETCH_CONS_ANGLE || c.type == SKETCH_CONS_HORIZONTAL ||
                             c.type == SKETCH_CONS_VERTICAL || c.type == SKETCH_CONS_CURVATURE ||
                             c.type == SKETCH_CONS_ARRAY_LINEAR || c.type == SKETCH_CONS_RADIUS) &&
                            c.entity_b < 0;
    if (c.type == SKETCH_CONS_RADIUS && sk->entities[c.entity_a].type != SKETCH_ENT_ARC) {
      return "Sketch radius dimension is not on a circle or arc";
    }
    if (!optional_b) {
      if (c.entity_b < 0 || c.entity_b >= sk->entities_num) {
        return "Sketch constraint references a missing entity";
      }
    }
    if (c.type == SKETCH_CONS_SYMMETRIC) {
      if (c._pad < 0 || c._pad >= sk->entities_num) {
        return "Sketch symmetric constraint is missing its mirror line";
      }
    }
    if (c.type == SKETCH_CONS_POINT_ROTATE) {
      if (c._pad < 0 || c._pad >= sk->entities_num ||
          !ELEM(sk->entities[c._pad].type, SKETCH_ENT_POINT, SKETCH_ENT_ARC))
      {
        return "Sketch point rotation is missing its center";
      }
    }
    if (c.type == SKETCH_CONS_POINT_TRANSLATE) {
      if (c._pad < 0 || c._pad >= sk->entities_num || sk->entities[c._pad].type != SKETCH_ENT_LINE) {
        return "Sketch point translation is missing its step line";
      }
    }
    if (c.type == SKETCH_CONS_DISTANCE && c.sub_a != SKETCH_SUB_BODY &&
        c.sub_b != SKETCH_SUB_BODY && c.value < 0.0f &&
        !(c.flag & (SKETCH_CONS_ALONG_X | SKETCH_CONS_ALONG_Y)))
    {
      return "Distance between points cannot be negative";
    }
  }
  return nullptr;
}

/** \a c holds the sweep (an angle on the arc alone) or the length (its body to itself) of an arc. */
inline bool sketch_arc_size_constraint(const Sketch *sk, const SketchConstraint &c)
{
  if (c.entity_a < 0 || c.entity_a >= sk->entities_num) {
    return false;
  }
  const SketchEntity &e = sk->entities[c.entity_a];
  if (e.type != SKETCH_ENT_ARC || e.p1 < 0 || e.p2 < 0) {
    return false;
  }
  return (c.type == SKETCH_CONS_ANGLE && c.entity_b < 0) ||
         (c.type == SKETCH_CONS_DISTANCE && c.entity_b == c.entity_a && c.sub_a == SKETCH_SUB_BODY &&
          c.sub_b == SKETCH_SUB_BODY);
}

inline void build_vars_base(const Sketch *sk, Vars &vars)
{
  vars.px.assign(size_t(sk->points_num), -1);
  vars.py.assign(size_t(sk->points_num), -1);
  vars.rad.assign(size_t(sk->entities_num), -1);
  vars.ry.assign(size_t(sk->entities_num), -1);
  vars.rot.assign(size_t(sk->entities_num), -1);
  vars.n = 0;
  for (int i = 0; i < sk->points_num; i++) {
    const int flag = sk->points[i].flag;
    const bool derived = sk->points[i].pattern_source > 0;
    if (!derived && (flag & SKETCH_POINT_LOCK_X) == 0) {
      vars.px[size_t(i)] = vars.n++;
    }
    if (!derived && (flag & SKETCH_POINT_LOCK_Y) == 0) {
      vars.py[size_t(i)] = vars.n++;
    }
  }
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    const bool derived = e.pattern_source_uid > 0;
    if (!derived &&
        (e.type == SKETCH_ENT_ARC || e.type == SKETCH_ENT_ELLIPSE || e.type == SKETCH_ENT_CONIC) &&
        (e.flag & SKETCH_ENT_RADIUS_FIXED) == 0)
    {
      vars.rad[size_t(i)] = vars.n++;
    }
    if (!derived && e.type == SKETCH_ENT_ELLIPSE && (e.flag & SKETCH_ENT_RY_FIXED) == 0) {
      vars.ry[size_t(i)] = vars.n++;
    }
    if (!derived && e.type == SKETCH_ENT_ELLIPSE && (e.flag & SKETCH_ENT_ROT_FIXED) == 0) {
      vars.rot[size_t(i)] = vars.n++;
    }
  }
  /* An arc keeps the sweep it was drawn with, unless a dimension holds its sweep or its length:
   * then the sweep is a variable that dimension sets. */
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.entity_a < 0 || c.entity_a >= sk->entities_num ||
        sk->entities[c.entity_a].pattern_source_uid > 0 || vars.ry[size_t(c.entity_a)] >= 0 ||
        (c.flag & SKETCH_CONS_REFERENCE) || !sketch_arc_size_constraint(sk, c))
    {
      continue;
    }
    vars.ry[size_t(c.entity_a)] = vars.n++;
  }
  /* A conic keeps its weight as drawn, unless a rho dimension holds it. */
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.type == SKETCH_CONS_RATIO && c.entity_a == c.entity_b && c.entity_a >= 0 &&
        c.entity_a < sk->entities_num && sk->entities[c.entity_a].type == SKETCH_ENT_CONIC &&
        sk->entities[c.entity_a].pattern_source_uid == 0 &&
        (c.flag & SKETCH_CONS_REFERENCE) == 0 && vars.rad[size_t(c.entity_a)] < 0)
    {
      vars.rad[size_t(c.entity_a)] = vars.n++;
    }
  }
}

inline void capture_base(const Sketch *sk, Working &w)
{
  w.x.resize(size_t(sk->points_num));
  w.y.resize(size_t(sk->points_num));
  w.rad.resize(size_t(sk->entities_num));
  w.ry.resize(size_t(sk->entities_num));
  w.rot.resize(size_t(sk->entities_num));
  for (int i = 0; i < sk->points_num; i++) {
    w.x[size_t(i)] = sk->points[i].co[0];
    w.y[size_t(i)] = sk->points[i].co[1];
  }
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    w.rad[size_t(i)] = e.radius;
    w.ry[size_t(i)] = e.sweep;
    float rot = 0.0f;
    if (e.type == SKETCH_ENT_ELLIPSE) {
      std::memcpy(&rot, &e._pad, sizeof(rot));
    }
    w.rot[size_t(i)] = rot;
  }
}

inline void apply_dof(const Sketch *sk, const Vars &vars, const std::vector<double> &dof, Working &w)
{
  for (int i = 0; i < int(vars.px.size()); i++) {
    if (vars.px[size_t(i)] >= 0) {
      w.x[size_t(i)] = dof[size_t(vars.px[size_t(i)])];
    }
    if (vars.py[size_t(i)] >= 0) {
      w.y[size_t(i)] = dof[size_t(vars.py[size_t(i)])];
    }
  }
  for (int i = 0; i < int(vars.rad.size()); i++) {
    if (vars.rad[size_t(i)] >= 0) {
      w.rad[size_t(i)] = dof[size_t(vars.rad[size_t(i)])];
    }
    if (vars.ry[size_t(i)] >= 0) {
      w.ry[size_t(i)] = dof[size_t(vars.ry[size_t(i)])];
    }
    if (vars.rot[size_t(i)] >= 0) {
      w.rot[size_t(i)] = dof[size_t(vars.rot[size_t(i)])];
    }
  }
  for (int i = 0; i < int(vars.par0.size()); i++) {
    if (vars.par0[size_t(i)] >= 0) {
      w.par0[size_t(i)] = dof[size_t(vars.par0[size_t(i)])];
    }
    if (vars.par1[size_t(i)] >= 0) {
      w.par1[size_t(i)] = dof[size_t(vars.par1[size_t(i)])];
    }
  }
  for (int i = 0; i < int(w.patterns.size()); i++) {
    if (i < int(vars.pattern_value.size()) && vars.pattern_value[size_t(i)] >= 0) {
      w.patterns[size_t(i)].value = dof[size_t(vars.pattern_value[size_t(i)])];
    }
    if (i < int(vars.pattern_value_b.size()) && vars.pattern_value_b[size_t(i)] >= 0) {
      w.patterns[size_t(i)].value_b = dof[size_t(vars.pattern_value_b[size_t(i)])];
    }
    if (i < int(vars.pattern_angle.size()) && vars.pattern_angle[size_t(i)] >= 0) {
      w.patterns[size_t(i)].angle = dof[size_t(vars.pattern_angle[size_t(i)])];
    }
    if (i < int(vars.pattern_angle_b.size()) && vars.pattern_angle_b[size_t(i)] >= 0) {
      w.patterns[size_t(i)].angle_b = dof[size_t(vars.pattern_angle_b[size_t(i)])];
    }
  }
  apply_patterns(sk, vars, w);
}

inline void gather_dof(const Vars &vars, const Working &w, std::vector<double> &dof)
{
  dof.assign(size_t(vars.n), 0.0);
  for (int i = 0; i < int(vars.px.size()); i++) {
    if (vars.px[size_t(i)] >= 0) {
      dof[size_t(vars.px[size_t(i)])] = w.x[size_t(i)];
    }
    if (vars.py[size_t(i)] >= 0) {
      dof[size_t(vars.py[size_t(i)])] = w.y[size_t(i)];
    }
  }
  for (int i = 0; i < int(vars.rad.size()); i++) {
    if (vars.rad[size_t(i)] >= 0) {
      dof[size_t(vars.rad[size_t(i)])] = w.rad[size_t(i)];
    }
    if (vars.ry[size_t(i)] >= 0) {
      dof[size_t(vars.ry[size_t(i)])] = w.ry[size_t(i)];
    }
    if (vars.rot[size_t(i)] >= 0) {
      dof[size_t(vars.rot[size_t(i)])] = w.rot[size_t(i)];
    }
  }
  for (int i = 0; i < int(vars.par0.size()); i++) {
    if (vars.par0[size_t(i)] >= 0) {
      dof[size_t(vars.par0[size_t(i)])] = w.par0[size_t(i)];
    }
    if (vars.par1[size_t(i)] >= 0) {
      dof[size_t(vars.par1[size_t(i)])] = w.par1[size_t(i)];
    }
  }
  for (int i = 0; i < int(w.patterns.size()); i++) {
    if (i < int(vars.pattern_value.size()) && vars.pattern_value[size_t(i)] >= 0) {
      dof[size_t(vars.pattern_value[size_t(i)])] = w.patterns[size_t(i)].value;
    }
    if (i < int(vars.pattern_value_b.size()) && vars.pattern_value_b[size_t(i)] >= 0) {
      dof[size_t(vars.pattern_value_b[size_t(i)])] = w.patterns[size_t(i)].value_b;
    }
    if (i < int(vars.pattern_angle.size()) && vars.pattern_angle[size_t(i)] >= 0) {
      dof[size_t(vars.pattern_angle[size_t(i)])] = w.patterns[size_t(i)].angle;
    }
    if (i < int(vars.pattern_angle_b.size()) && vars.pattern_angle_b[size_t(i)] >= 0) {
      dof[size_t(vars.pattern_angle_b[size_t(i)])] = w.patterns[size_t(i)].angle_b;
    }
  }
}

inline void clamp_radii(const Sketch *sk, const Vars &vars, Working &w, std::vector<double> &dof)
{
  for (int i = 0; i < sk->entities_num; i++) {
    const int type = sk->entities[i].type;
    if (type != SKETCH_ENT_ARC && type != SKETCH_ENT_ELLIPSE && type != SKETCH_ENT_CONIC) {
      continue;
    }
    if (w.rad[size_t(i)] < 1.0e-8) {
      w.rad[size_t(i)] = 1.0e-8;
      if (vars.rad[size_t(i)] >= 0) {
        dof[size_t(vars.rad[size_t(i)])] = w.rad[size_t(i)];
      }
    }
    if (type == SKETCH_ENT_ELLIPSE && w.ry[size_t(i)] < 1.0e-8) {
      w.ry[size_t(i)] = 1.0e-8;
      if (vars.ry[size_t(i)] >= 0) {
        dof[size_t(vars.ry[size_t(i)])] = w.ry[size_t(i)];
      }
    }
  }
}

inline double sketch_characteristic_scale(const Sketch *sk, const Working &w)
{
  double m = 0.0;
  for (int i = 0; i < sk->points_num; i++) {
    m = std::max(m, std::hypot(w.x[size_t(i)], w.y[size_t(i)]));
  }
  for (int i = 0; i < sk->entities_num; i++) {
    m = std::max(m, std::fabs(w.rad[size_t(i)]));
  }
  for (const PatternRecord &pattern : w.patterns) {
    if (ELEM(pattern.type, SKETCH_PATTERN_LINEAR, SKETCH_PATTERN_RECT, SKETCH_PATTERN_CURVE)) {
      m = std::max(m, std::fabs(pattern.value));
      m = std::max(m, std::fabs(pattern.value_b));
    }
  }
  for (int i = 0; i < sk->constraints_num; i++) {
    /* Contact parameters are not lengths; a distance keeps its own value and its parameter apart. */
    if ((sk->constraints[i].flag & SKETCH_CONS_PARAM_SET) && sk->constraints[i].type != SKETCH_CONS_DISTANCE) {
      continue;
    }
    m = std::max(m, std::fabs(double(sk->constraints[i].value)));
  }
  return std::max(m, 1.0e-4);
}

inline bool resolve_point(const Sketch *sk, int ent, int sub, int *r_pi)
{
  if (ent < 0 || ent >= sk->entities_num || r_pi == nullptr) {
    return false;
  }
  const SketchEntity &e = sk->entities[ent];
  int p = -1;
  if (sub == SKETCH_SUB_P0) {
    p = e.p0;
  }
  else if (sub == SKETCH_SUB_P1) {
    p = e.p1;
  }
  else if (sub == SKETCH_SUB_P2) {
    p = e.p2;
  }
  else {
    return false;
  }
  if (p < 0 || p >= sk->points_num) {
    return false;
  }
  *r_pi = p;
  return true;
}

struct Assembler {
  const Sketch *sk = nullptr;
  const Vars *vars = nullptr;
  const Working *work = nullptr;
  System *sys = nullptr;
  std::vector<double> row;
  int constraint = -1;

  void begin()
  {
    std::fill(row.begin(), row.end(), 0.0);
  }

  void commit(double residual)
  {
    sys->residual.push_back(residual);
    sys->jacobian.insert(sys->jacobian.end(), row.begin(), row.end());
    sys->row_constraint.push_back(constraint);
    begin();
  }

  void px(int pi, double d)
  {
    if (pi < 0 || pi >= sk->points_num || d == 0.0) {
      return;
    }
    if (work->point_gradient.size() == size_t(sk->points_num) &&
        !work->point_gradient[size_t(pi)].empty())
    {
      for (const PointGradient &g : work->point_gradient[size_t(pi)]) {
        row[size_t(g.var)] += d * g.dx;
      }
    }
    else if (vars->px[size_t(pi)] >= 0) {
      row[size_t(vars->px[size_t(pi)])] += d;
    }
  }

  void py(int pi, double d)
  {
    if (pi < 0 || pi >= sk->points_num || d == 0.0) {
      return;
    }
    if (work->point_gradient.size() == size_t(sk->points_num) &&
        !work->point_gradient[size_t(pi)].empty())
    {
      for (const PointGradient &g : work->point_gradient[size_t(pi)]) {
        row[size_t(g.var)] += d * g.dy;
      }
    }
    else if (vars->py[size_t(pi)] >= 0) {
      row[size_t(vars->py[size_t(pi)])] += d;
    }
  }

  void rr(int ent, double d)
  {
    if (ent < 0 || ent >= sk->entities_num || d == 0.0) {
      return;
    }
    if (work->rad_gradient.size() == size_t(sk->entities_num) &&
        !work->rad_gradient[size_t(ent)].empty())
    {
      for (const ScalarGradient &g : work->rad_gradient[size_t(ent)]) {
        row[size_t(g.var)] += d * g.d;
      }
    }
    else if (vars->rad[size_t(ent)] >= 0) {
      row[size_t(vars->rad[size_t(ent)])] += d;
    }
  }

  void rry(int ent, double d)
  {
    if (ent < 0 || ent >= sk->entities_num || d == 0.0) {
      return;
    }
    if (work->ry_gradient.size() == size_t(sk->entities_num) &&
        !work->ry_gradient[size_t(ent)].empty())
    {
      for (const ScalarGradient &g : work->ry_gradient[size_t(ent)]) {
        row[size_t(g.var)] += d * g.d;
      }
    }
    else if (vars->ry[size_t(ent)] >= 0) {
      row[size_t(vars->ry[size_t(ent)])] += d;
    }
  }

  void rrot(int ent, double d)
  {
    if (ent < 0 || ent >= sk->entities_num || d == 0.0) {
      return;
    }
    if (work->rot_gradient.size() == size_t(sk->entities_num) &&
        !work->rot_gradient[size_t(ent)].empty())
    {
      for (const ScalarGradient &g : work->rot_gradient[size_t(ent)]) {
        row[size_t(g.var)] += d * g.d;
      }
    }
    else if (vars->rot[size_t(ent)] >= 0) {
      row[size_t(vars->rot[size_t(ent)])] += d;
    }
  }
};

#include "sketch_contact.hh"

inline void build_vars(const Sketch *sk, Vars &vars)
{
  build_vars_base(sk, vars);
  vars.par0.assign(size_t(sk->constraints_num), -1);
  vars.par1.assign(size_t(sk->constraints_num), -1);
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.flag & SKETCH_CONS_REFERENCE) {
      continue;
    }
    const Contact k = contact_of(sk, c);
    if (k.params >= 1) {
      vars.par0[size_t(i)] = vars.n++;
    }
    if (k.params >= 2) {
      vars.par1[size_t(i)] = vars.n++;
    }
  }
  const std::vector<PatternRecord> patterns = sketch_pattern_records(sk);
  /* Array parameters are feature inputs, edited by rebuilding the feature in the session. They
   * are not unconstrained solver DOFs: a coincidence on a copy must move the seed or its path,
   * never silently rewrite spacing, total angle, or the curve fill mode. The -1 entries also make
   * the placement Jacobian skip finite differences across discrete layout branches. */
  vars.pattern_value.assign(patterns.size(), -1);
  vars.pattern_value_b.assign(patterns.size(), -1);
  vars.pattern_angle.assign(patterns.size(), -1);
  vars.pattern_angle_b.assign(patterns.size(), -1);
}

inline void capture(const Sketch *sk, Working &w)
{
  capture_base(sk, w);
  w.patterns = sketch_pattern_records(sk);
  auto entity_index = std::make_shared<std::unordered_map<int, int>>();
  entity_index->reserve(size_t(sk->entities_num));
  for (int ent = 0; ent < sk->entities_num; ent++) {
    if (sk->entities[ent].uid > 0) {
      entity_index->emplace(sk->entities[ent].uid, ent);
    }
  }
  w.entity_index = std::move(entity_index);
  w.par0.assign(size_t(sk->constraints_num), 0.0);
  w.par1.assign(size_t(sk->constraints_num), 0.0);
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    const Contact k = contact_of(sk, c);
    if (k.kind == CONTACT_NONE) {
      continue;
    }
    if (c.flag & SKETCH_CONS_PARAM_SET) {
      w.par0[size_t(i)] = contact_param_get(c, 0);
      w.par1[size_t(i)] = contact_param_get(c, 1);
    }
    else {
      double t[2];
      contact_start(sk, k, t);
      w.par0[size_t(i)] = t[0];
      w.par1[size_t(i)] = t[1];
    }
  }
}

inline void pattern_entity_points(const Sketch *sk, const SketchEntity &e, std::vector<int> &r_points)
{
  r_points.clear();
  auto add = [&](const int p) {
    if (p >= 0 && p < sk->points_num) {
      r_points.push_back(p);
    }
  };
  if (e.type == SKETCH_ENT_SPLINE) {
    for (int i = 0; i < e.p1 && e.p0 + i < sk->extra_pts_num; i++) {
      add(sk->extra_pts[e.p0 + i]);
    }
  }
  else {
    add(e.p0);
    add(e.p1);
    add(e.p2);
  }
}

inline bool pattern_placements(const Sketch *sk,
                               const PatternRecord &pattern,
                               const Working &work,
                               const std::vector<int> &seed_entities,
                               std::vector<PatternPlacement> &r_placements)
{
  const SketchGeomSrc src{sk, work.x.data(), work.y.data(), work.rad.data(), work.ry.data(), work.rot.data()};
  return sketch_pattern::pattern_placements(
      sk, pattern, src, seed_entities, r_placements, false, work.entity_index.get());
}

inline void pattern_add_point_gradient(std::vector<PointGradient> &gradient,
                                      const int var,
                                      const double dx,
                                      const double dy)
{
  if (var < 0 || (dx == 0.0 && dy == 0.0)) {
    return;
  }
  for (PointGradient &g : gradient) {
    if (g.var == var) {
      g.dx += dx;
      g.dy += dy;
      return;
    }
  }
  gradient.push_back({var, dx, dy});
}

inline void pattern_add_scalar_gradient(std::vector<ScalarGradient> &gradient,
                                        const int var,
                                        const double d)
{
  if (var < 0 || d == 0.0) {
    return;
  }
  for (ScalarGradient &g : gradient) {
    if (g.var == var) {
      g.d += d;
      return;
    }
  }
  gradient.push_back({var, d});
}

inline void pattern_add_unique(std::vector<int> &values, const int value)
{
  if (value >= 0 && std::find(values.begin(), values.end(), value) == values.end()) {
    values.push_back(value);
  }
}

inline int center_point(const Sketch *sk, int ent);

inline void pattern_add_entity_variables(const Sketch *sk,
                                        const Working &work,
                                        const int ent,
                                        const bool parameters,
                                        std::vector<int> &r_variables)
{
  if (ent < 0 || ent >= sk->entities_num) {
    return;
  }
  std::vector<int> points;
  pattern_entity_points(sk, sk->entities[ent], points);
  for (const int p : points) {
    for (const PointGradient &g : work.point_gradient[size_t(p)]) {
      pattern_add_unique(r_variables, g.var);
    }
  }
  if (parameters) {
    for (const ScalarGradient &g : work.rad_gradient[size_t(ent)]) {
      pattern_add_unique(r_variables, g.var);
    }
    for (const ScalarGradient &g : work.ry_gradient[size_t(ent)]) {
      pattern_add_unique(r_variables, g.var);
    }
    for (const ScalarGradient &g : work.rot_gradient[size_t(ent)]) {
      pattern_add_unique(r_variables, g.var);
    }
  }
}

struct PatternProbeGeometry {
  std::vector<int> point_index;
  std::vector<double2> point_co;
  std::vector<int> entity_index;
  std::vector<double> radius;
  std::vector<double> radius_y;
  std::vector<double> rotation;
  SketchGeomSrc source;
};

inline void pattern_probe_entities(const Sketch *sk,
                                   const PatternRecord &pattern,
                                   std::vector<int> &r_entities,
                                   std::vector<int> &r_points)
{
  r_entities.clear();
  r_points.clear();
  auto add_entity = [&](const int ent) {
    if (ent < 0 || ent >= sk->entities_num) {
      return;
    }
    pattern_add_unique(r_entities, ent);
    std::vector<int> points;
    pattern_entity_points(sk, sk->entities[ent], points);
    for (const int point : points) {
      pattern_add_unique(r_points, point);
    }
  };
  if (pattern.type == SKETCH_PATTERN_LINEAR || pattern.type == SKETCH_PATTERN_RECT) {
    add_entity(pattern_entity_uid(sk, pattern.axis_uid));
    if (pattern.type == SKETCH_PATTERN_RECT) {
      add_entity(pattern_entity_uid(sk, pattern.axis_b_uid));
    }
  }
  else if (pattern.type == SKETCH_PATTERN_POLAR || pattern.type == SKETCH_PATTERN_CURVE) {
    add_entity(pattern_entity_uid(sk, pattern.axis_uid));
    if (pattern.type == SKETCH_PATTERN_CURVE) {
      for (const int uid : pattern.seeds) {
        add_entity(pattern_entity_uid(sk, uid));
      }
    }
  }
}

inline PatternProbeGeometry pattern_probe_geometry(const Sketch *sk,
                                                   const Working &work,
                                                   const std::vector<int> &probe_points,
                                                   const std::vector<int> &probe_entities,
                                                   const int var,
                                                   const double delta)
{
  PatternProbeGeometry probe;
  for (const int point : probe_points) {
    double dx = 0.0, dy = 0.0;
    for (const PointGradient &gradient : work.point_gradient[size_t(point)]) {
      if (gradient.var == var) {
        dx += gradient.dx;
        dy += gradient.dy;
      }
    }
    if (dx != 0.0 || dy != 0.0) {
      probe.point_index.push_back(point);
      probe.point_co.emplace_back(work.x[size_t(point)] + delta * dx,
                                  work.y[size_t(point)] + delta * dy);
    }
  }
  for (const int ent : probe_entities) {
    double dr = 0.0, dry = 0.0, drot = 0.0;
    for (const ScalarGradient &gradient : work.rad_gradient[size_t(ent)]) {
      if (gradient.var == var) {
        dr += gradient.d;
      }
    }
    for (const ScalarGradient &gradient : work.ry_gradient[size_t(ent)]) {
      if (gradient.var == var) {
        dry += gradient.d;
      }
    }
    for (const ScalarGradient &gradient : work.rot_gradient[size_t(ent)]) {
      if (gradient.var == var) {
        drot += gradient.d;
      }
    }
    if (dr != 0.0 || dry != 0.0 || drot != 0.0) {
      probe.entity_index.push_back(ent);
      probe.radius.push_back(work.rad[size_t(ent)] + delta * dr);
      probe.radius_y.push_back(work.ry[size_t(ent)] + delta * dry);
      probe.rotation.push_back(work.rot[size_t(ent)] + delta * drot);
    }
  }
  probe.source = {sk,
                  work.x.data(),
                  work.y.data(),
                  work.rad.data(),
                  work.ry.data(),
                  work.rot.data()};
  probe.source.point_override_index = probe.point_index.data();
  probe.source.point_override_co = probe.point_co.data();
  probe.source.point_override_num = int(probe.point_index.size());
  probe.source.entity_override_index = probe.entity_index.data();
  probe.source.entity_override_radius = probe.radius.data();
  probe.source.entity_override_radius_y = probe.radius_y.data();
  probe.source.entity_override_rotation = probe.rotation.data();
  probe.source.entity_override_num = int(probe.entity_index.size());
  return probe;
}

inline void pattern_used_variables(const Sketch *sk,
                                   const Vars &vars,
                                   const Working &work,
                                   const PatternRecord &pattern,
                                   const int record_index,
                                   std::vector<int> &r_variables)
{
  r_variables.clear();
  auto add_uid = [&](const int uid, const bool parameters) {
    const int ent = pattern_entity_uid(sk, uid);
    pattern_add_entity_variables(sk, work, ent, parameters, r_variables);
  };
  if (pattern.type == SKETCH_PATTERN_LINEAR || pattern.type == SKETCH_PATTERN_RECT) {
    add_uid(pattern.axis_uid, false);
    if (pattern.type == SKETCH_PATTERN_RECT) {
      add_uid(pattern.axis_b_uid, false);
    }
  }
  else if (pattern.type == SKETCH_PATTERN_POLAR) {
    const int axis = pattern_entity_uid(sk, pattern.axis_uid);
    if (axis >= 0) {
      const int p = center_point(sk, axis);
      if (p >= 0 && p < sk->points_num) {
        for (const PointGradient &g : work.point_gradient[size_t(p)]) {
          pattern_add_unique(r_variables, g.var);
        }
      }
    }
  }
  else if (pattern.type == SKETCH_PATTERN_CURVE) {
    add_uid(pattern.axis_uid, true);
    for (const int uid : pattern.seeds) {
      add_uid(uid, true);
    }
  }
  if (record_index < int(vars.pattern_value.size())) {
    pattern_add_unique(r_variables, vars.pattern_value[size_t(record_index)]);
  }
  if (record_index < int(vars.pattern_value_b.size())) {
    pattern_add_unique(r_variables, vars.pattern_value_b[size_t(record_index)]);
  }
  if (record_index < int(vars.pattern_angle.size())) {
    pattern_add_unique(r_variables, vars.pattern_angle[size_t(record_index)]);
  }
  if (record_index < int(vars.pattern_angle_b.size())) {
    pattern_add_unique(r_variables, vars.pattern_angle_b[size_t(record_index)]);
  }
}

struct PatternPlacementGradient {
  int var = -1;
  double dc = 0.0;
  double ds = 0.0;
  double dtx = 0.0;
  double dty = 0.0;
};

inline void pattern_placement_gradients(
    const Sketch *sk,
    const Vars &vars,
    const Working &work,
    const PatternRecord &pattern,
    const int record_index,
    const std::vector<int> &seeds,
    const std::vector<PatternPlacement> &base,
    std::vector<std::vector<PatternPlacementGradient>> &r_gradients)
{
  r_gradients.assign(base.size(), {});
  std::vector<int> candidates;
  pattern_used_variables(sk, vars, work, pattern, record_index, candidates);
  std::vector<int> probe_entities, probe_points;
  pattern_probe_entities(sk, pattern, probe_entities, probe_points);
  for (const int var : candidates) {
    if (var < 0) {
      continue;
    }
    double magnitude = 1.0;
    for (const int point : probe_points) {
      magnitude = std::max(magnitude,
                           std::max(std::fabs(work.x[size_t(point)]),
                                    std::fabs(work.y[size_t(point)])));
    }
    for (const int ent : probe_entities) {
      magnitude = std::max(magnitude, std::fabs(work.rad[size_t(ent)]));
      magnitude = std::max(magnitude, std::fabs(work.ry[size_t(ent)]));
      magnitude = std::max(magnitude, std::fabs(work.rot[size_t(ent)]));
    }
    const double eps = 1.0e-6 * magnitude;
    PatternProbeGeometry plus = pattern_probe_geometry(
        sk, work, probe_points, probe_entities, var, eps);
    PatternProbeGeometry minus = pattern_probe_geometry(
        sk, work, probe_points, probe_entities, var, -eps);
    std::vector<PatternPlacement> p_plus, p_minus;
    const bool ok_plus = sketch_pattern::pattern_placements(sk,
                                                            pattern,
                                                            plus.source,
                                                            seeds,
                                                            p_plus,
                                                            false,
                                                            work.entity_index.get());
    const bool ok_minus = sketch_pattern::pattern_placements(sk,
                                                             pattern,
                                                             minus.source,
                                                             seeds,
                                                             p_minus,
                                                             false,
                                                             work.entity_index.get());
    if (!ok_plus || !ok_minus || p_plus.size() != base.size() || p_minus.size() != base.size()) {
      continue;
    }
    const double inv = 0.5 / eps;
    for (int copy = 1; copy < int(base.size()); copy++) {
      const PatternPlacement &a = p_plus[size_t(copy)];
      const PatternPlacement &b = p_minus[size_t(copy)];
      r_gradients[size_t(copy)].push_back({var,
                                           (a.c - b.c) * inv,
                                           (a.s - b.s) * inv,
                                           (a.tx - b.tx) * inv,
                                           (a.ty - b.ty) * inv});
    }
  }
}

inline void pattern_copy_scalar(std::vector<ScalarGradient> &destination,
                                const std::vector<ScalarGradient> &source)
{
  destination = source;
}

inline void apply_patterns(const Sketch *sk, const Vars &vars, Working &work)
{
  work.patterns_valid = true;
  if (sk == nullptr || work.patterns.empty()) {
    return;
  }
  work.point_gradient.assign(size_t(sk->points_num), {});
  work.rad_gradient.assign(size_t(sk->entities_num), {});
  work.ry_gradient.assign(size_t(sk->entities_num), {});
  work.rot_gradient.assign(size_t(sk->entities_num), {});
  work.gradient_point_needed.assign(size_t(sk->points_num), 0);
  work.gradient_entity_needed.assign(size_t(sk->entities_num), 0);
  std::unordered_map<int, int> by_uid;
  by_uid.reserve(size_t(sk->entities_num));
  for (int ent = 0; ent < sk->entities_num; ent++) {
    if (sk->entities[ent].uid > 0) {
      by_uid.emplace(sk->entities[ent].uid, ent);
    }
  }
  auto entity_of_uid = [&](const int uid) {
    const auto found = by_uid.find(uid);
    return found == by_uid.end() ? -1 : found->second;
  };
  std::function<void(int)> mark_point_needed;
  std::function<void(int)> mark_entity_needed;
  mark_point_needed = [&](const int point) {
    if (point < 0 || point >= sk->points_num ||
        work.gradient_point_needed[size_t(point)])
    {
      return;
    }
    work.gradient_point_needed[size_t(point)] = 1;
    const int source = sk->points[point].pattern_source - 1;
    if (source >= 0) {
      mark_point_needed(source);
    }
  };
  mark_entity_needed = [&](const int ent) {
    if (ent < 0 || ent >= sk->entities_num ||
        work.gradient_entity_needed[size_t(ent)])
    {
      return;
    }
    work.gradient_entity_needed[size_t(ent)] = 1;
    const int source = entity_of_uid(sk->entities[ent].pattern_source_uid);
    if (source >= 0) {
      mark_entity_needed(source);
    }
    std::vector<int> points;
    pattern_entity_points(sk, sk->entities[ent], points);
    for (const int point : points) {
      mark_point_needed(point);
    }
  };
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &constraint = sk->constraints[i];
    mark_entity_needed(constraint.entity_a);
    mark_entity_needed(constraint.entity_b);
    if (BKE_sketch_constraint_pad_entity(constraint)) {
      mark_entity_needed(constraint._pad);
    }
  }
  for (int ent = 0; ent < sk->entities_num; ent++) {
    if (sk->entities[ent].pattern_source_uid == 0 &&
        (is_proper_arc(sk->entities[ent]) || sk->entities[ent].type == SKETCH_ENT_ELLIPSE))
    {
      mark_entity_needed(ent);
    }
  }
  for (const PatternRecord &pattern : work.patterns) {
    if (!sketch_pattern_is_array(pattern.type)) {
      continue;
    }
    mark_entity_needed(entity_of_uid(pattern.axis_uid));
    mark_entity_needed(entity_of_uid(pattern.axis_b_uid));
    for (const int uid : pattern.seeds) {
      mark_entity_needed(entity_of_uid(uid));
    }
  }
  for (int p = 0; p < sk->points_num; p++) {
    if (work.gradient_point_needed[size_t(p)]) {
      pattern_add_point_gradient(work.point_gradient[size_t(p)], vars.px[size_t(p)], 1.0, 0.0);
      pattern_add_point_gradient(work.point_gradient[size_t(p)], vars.py[size_t(p)], 0.0, 1.0);
    }
  }
  for (int ent = 0; ent < sk->entities_num; ent++) {
    if (work.gradient_entity_needed[size_t(ent)]) {
      pattern_add_scalar_gradient(work.rad_gradient[size_t(ent)], vars.rad[size_t(ent)], 1.0);
      pattern_add_scalar_gradient(work.ry_gradient[size_t(ent)], vars.ry[size_t(ent)], 1.0);
      pattern_add_scalar_gradient(work.rot_gradient[size_t(ent)], vars.rot[size_t(ent)], 1.0);
    }
  }
  for (int ri = 0; ri < int(work.patterns.size()); ri++) {
    const PatternRecord &pattern = work.patterns[size_t(ri)];
    if (!sketch_pattern_is_array(pattern.type)) {
      continue;
    }
    std::vector<int> seeds;
    for (const int uid : pattern.seeds) {
      const int ent = entity_of_uid(uid);
      if (ent >= 0) {
        seeds.push_back(ent);
      }
    }
    if (seeds.empty() || seeds.size() != pattern.seeds.size()) {
      work.patterns_valid = false;
      return;
    }
    std::vector<PatternPlacement> placements;
    if (!pattern_placements(sk, pattern, work, seeds, placements)) {
      work.patterns_valid = false;
      return;
    }
    /* Differentiate all placements once per seed/path variable. Doing this inside the copy loop
     * repeated a full arc-length solve for every copy, making curve arrays quadratic in count. */
    std::vector<std::vector<PatternPlacementGradient>> transform_gradients;
    pattern_placement_gradients(
        sk, vars, work, pattern, ri, seeds, placements, transform_gradients);
    for (const std::pair<int, int> &made : pattern.made) {
      const int copy_index = made.second;
      if (copy_index <= 0) {
        continue;
      }
      if (copy_index >= int(placements.size())) {
        work.patterns_valid = false;
        return;
      }
      const int copy_ent = entity_of_uid(made.first);
      if (copy_ent < 0 || sk->entities[copy_ent].pattern_source_uid <= 0 ||
          sk->entities[copy_ent].pattern_copy != copy_index)
      {
        work.patterns_valid = false;
        return;
      }
      const int source_ent = entity_of_uid(sk->entities[copy_ent].pattern_source_uid);
      if (source_ent < 0) {
        work.patterns_valid = false;
        return;
      }
      const PatternPlacement &placement = placements[size_t(copy_index)];
      const std::vector<PatternPlacementGradient> &transform_gradient =
          transform_gradients[size_t(copy_index)];
      std::vector<int> copy_points;
      pattern_entity_points(sk, sk->entities[copy_ent], copy_points);
      for (const int q : copy_points) {
        const SketchPoint &point = sk->points[q];
        const int source = point.pattern_source - 1;
        if (source < 0 || source >= sk->points_num || point.pattern_copy != copy_index) {
          continue;
        }
        const double px = work.x[size_t(source)];
        const double py = work.y[size_t(source)];
        work.x[size_t(q)] = placement.c * px - placement.s * py + placement.tx;
        work.y[size_t(q)] = placement.s * px + placement.c * py + placement.ty;
        if (!work.gradient_point_needed[size_t(q)]) {
          continue;
        }
        std::vector<PointGradient> &destination = work.point_gradient[size_t(q)];
        destination.clear();
        for (const PointGradient &source_gradient : work.point_gradient[size_t(source)]) {
          pattern_add_point_gradient(destination,
                                     source_gradient.var,
                                     placement.c * source_gradient.dx - placement.s * source_gradient.dy,
                                     placement.s * source_gradient.dx + placement.c * source_gradient.dy);
        }
        for (const PatternPlacementGradient &g : transform_gradient) {
          pattern_add_point_gradient(destination,
                                     g.var,
                                     g.dc * px - g.ds * py + g.dtx,
                                     g.ds * px + g.dc * py + g.dty);
        }
      }
      work.rad[size_t(copy_ent)] = work.rad[size_t(source_ent)];
      work.ry[size_t(copy_ent)] = work.ry[size_t(source_ent)];
      work.rot[size_t(copy_ent)] = work.rot[size_t(source_ent)] + std::atan2(placement.s, placement.c);
      if (work.gradient_entity_needed[size_t(copy_ent)]) {
        pattern_copy_scalar(work.rad_gradient[size_t(copy_ent)], work.rad_gradient[size_t(source_ent)]);
        pattern_copy_scalar(work.ry_gradient[size_t(copy_ent)], work.ry_gradient[size_t(source_ent)]);
        work.rot_gradient[size_t(copy_ent)] = work.rot_gradient[size_t(source_ent)];
        for (const PatternPlacementGradient &g : transform_gradient) {
          pattern_add_scalar_gradient(work.rot_gradient[size_t(copy_ent)],
                                      g.var,
                                      placement.c * g.ds - placement.s * g.dc);
        }
      }
    }
  }
}

inline double sketch_solver_point_z(const Sketch *sk, int index)
{
  for (int depth = 0; depth < sk->points_num; depth++) {
    const int source = sk->points[index].pattern_source - 1;
    if (source < 0 || source >= index) {
      break;
    }
    index = source;
  }
  const SketchPoint &p = sk->points[index];
  if ((p.flag & SKETCH_POINT_3D) == 0) {
    return 0.0;
  }
  float z = 0.0f;
  std::memcpy(&z, &p._pad, sizeof(z));
  return double(z);
}

inline void eq_point_distance(Assembler &as, int a, int b, double target)
{
  const double dx = as.work->x[size_t(b)] - as.work->x[size_t(a)];
  const double dy = as.work->y[size_t(b)] - as.work->y[size_t(a)];
  /* Z is an explicit lift, not a solver variable. The length is still the 3D length. */
  const double dz = sketch_solver_point_z(as.sk, b) - sketch_solver_point_z(as.sk, a);
  const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (len < 1.0e-12) {
    as.commit(-target);
    return;
  }
  const double inv = 1.0 / len;
  as.px(a, -dx * inv);
  as.py(a, -dy * inv);
  as.px(b, dx * inv);
  as.py(b, dy * inv);
  as.commit(len - target);
}

inline void line_point_derivs(double lx,
                              double ly,
                              double qx,
                              double qy,
                              double px,
                              double py,
                              double &dist,
                              double &d_lx,
                              double &d_ly,
                              double &d_qx,
                              double &d_qy,
                              double &d_px,
                              double &d_py)
{
  const double dx = qx - lx;
  const double dy = qy - ly;
  const double rx = px - lx;
  const double ry = py - ly;
  const double cross = dx * ry - dy * rx;
  const double len2 = dx * dx + dy * dy;
  const double len = std::sqrt(len2);
  if (len < 1.0e-12) {
    dist = 0.0;
    d_lx = d_ly = d_qx = d_qy = d_px = d_py = 0.0;
    return;
  }
  dist = cross / len;
  const double inv_len = 1.0 / len;
  const double inv_len3 = inv_len / len2;
  auto part = [&](double dc, double dlen2) {
    return dc * inv_len - cross * dlen2 * 0.5 * inv_len3;
  };
  d_lx = part(dy - ry, -2.0 * dx);
  d_ly = part(rx - dx, -2.0 * dy);
  d_qx = part(ry, 2.0 * dx);
  d_qy = part(-rx, 2.0 * dy);
  d_px = part(-dy, 0.0);
  d_py = part(dx, 0.0);
}

inline void eq_point_line_distance(Assembler &as,
                                   int line_ent,
                                   int point,
                                   double target,
                                   double scale_div)
{
  const SketchEntity &line = as.sk->entities[line_ent];
  const int p0 = line.p0;
  const int p1 = line.p1;
  double dist, d_lx, d_ly, d_qx, d_qy, d_px, d_py;
  line_point_derivs(as.work->x[size_t(p0)],
                    as.work->y[size_t(p0)],
                    as.work->x[size_t(p1)],
                    as.work->y[size_t(p1)],
                    as.work->x[size_t(point)],
                    as.work->y[size_t(point)],
                    dist,
                    d_lx,
                    d_ly,
                    d_qx,
                    d_qy,
                    d_px,
                    d_py);
  const double s = scale_div;
  as.px(p0, d_lx / s);
  as.py(p0, d_ly / s);
  as.px(p1, d_qx / s);
  as.py(p1, d_qy / s);
  as.px(point, d_px / s);
  as.py(point, d_py / s);
  as.commit((dist - target) / s);
}

inline void eq_radial(Assembler &as, int center, int point, int arc_ent, double extra, bool use_radius)
{
  const double dx = as.work->x[size_t(point)] - as.work->x[size_t(center)];
  const double dy = as.work->y[size_t(point)] - as.work->y[size_t(center)];
  const double len = std::hypot(dx, dy);
  const double rad = use_radius ? as.work->rad[size_t(arc_ent)] : 0.0;
  if (len < 1.0e-12) {
    as.rr(arc_ent, use_radius ? -1.0 : 0.0);
    as.commit(-rad - extra);
    return;
  }
  const double inv = 1.0 / len;
  as.px(center, -dx * inv);
  as.py(center, -dy * inv);
  as.px(point, dx * inv);
  as.py(point, dy * inv);
  if (use_radius) {
    as.rr(arc_ent, -1.0);
  }
  as.commit(len - rad - extra);
}

inline void eq_angle_x(Assembler &as, int line_ent, double target, double scale)
{
  const SketchEntity &line = as.sk->entities[line_ent];
  const int p0 = line.p0;
  const int p1 = line.p1;
  const double dx = as.work->x[size_t(p1)] - as.work->x[size_t(p0)];
  const double dy = as.work->y[size_t(p1)] - as.work->y[size_t(p0)];
  const double len2 = dx * dx + dy * dy;
  if (len2 < 1.0e-24) {
    as.commit(scale);
    return;
  }
  const double ang = std::atan2(dy, dx);
  const double inv = 1.0 / len2;
  const double d_dx = -dy * inv;
  const double d_dy = dx * inv;
  as.px(p0, -d_dx * scale);
  as.py(p0, -d_dy * scale);
  as.px(p1, d_dx * scale);
  as.py(p1, d_dy * scale);
  as.commit(sketch_wrap_pi(ang - target) * scale);
}

/** Horizontal or vertical without forcing the line to point right or up. */
inline void eq_axis_lock(Assembler &as, int line_ent, bool vertical)
{
  const SketchEntity &line = as.sk->entities[line_ent];
  const int p0 = line.p0;
  const int p1 = line.p1;
  if (vertical) {
    as.px(p0, -1.0);
    as.px(p1, 1.0);
    as.commit(as.work->x[size_t(p1)] - as.work->x[size_t(p0)]);
  }
  else {
    as.py(p0, -1.0);
    as.py(p1, 1.0);
    as.commit(as.work->y[size_t(p1)] - as.work->y[size_t(p0)]);
  }
}

/** Point \a b minus point \a a along X (\a axis 0) or Y (1) is \a target. */
inline void eq_axis_offset(Assembler &as, int a, int b, int axis, double target)
{
  if (axis == 0) {
    as.px(a, -1.0);
    as.px(b, 1.0);
    as.commit(as.work->x[size_t(b)] - as.work->x[size_t(a)] - target);
  }
  else {
    as.py(a, -1.0);
    as.py(b, 1.0);
    as.commit(as.work->y[size_t(b)] - as.work->y[size_t(a)] - target);
  }
}

inline void eq_angle_lines(Assembler &as, int ent_a, int ent_b, double target, double scale)
{
  const SketchEntity &a = as.sk->entities[ent_a];
  const SketchEntity &b = as.sk->entities[ent_b];
  const double ax = as.work->x[size_t(a.p1)] - as.work->x[size_t(a.p0)];
  const double ay = as.work->y[size_t(a.p1)] - as.work->y[size_t(a.p0)];
  const double bx = as.work->x[size_t(b.p1)] - as.work->x[size_t(b.p0)];
  const double by = as.work->y[size_t(b.p1)] - as.work->y[size_t(b.p0)];
  const double cross = ax * by - ay * bx;
  const double dot = ax * bx + ay * by;
  const double den = cross * cross + dot * dot;
  if (den < 1.0e-24) {
    as.commit(scale);
    return;
  }
  const double ang = std::atan2(cross, dot);
  const double dang_dcross = dot / den;
  const double dang_ddot = -cross / den;
  const double d_ax = dang_dcross * by + dang_ddot * bx;
  const double d_ay = dang_dcross * (-bx) + dang_ddot * by;
  const double d_bx = dang_dcross * (-ay) + dang_ddot * ax;
  const double d_by = dang_dcross * ax + dang_ddot * ay;
  as.px(a.p0, -d_ax * scale);
  as.py(a.p0, -d_ay * scale);
  as.px(a.p1, d_ax * scale);
  as.py(a.p1, d_ay * scale);
  as.px(b.p0, -d_bx * scale);
  as.py(b.p0, -d_by * scale);
  as.px(b.p1, d_bx * scale);
  as.py(b.p1, d_by * scale);
  as.commit(sketch_wrap_pi(ang - target) * scale);
}

/** The sweep of arc \a arc_ent, counter-clockwise from its start to its end, in (0, 2 pi]. */
inline double sketch_arc_sweep_now(const double ux, const double uy, const double vx, const double vy)
{
  double ang = std::atan2(ux * vy - uy * vx, ux * vx + uy * vy);
  if (ang <= 1.0e-12) {
    ang += 2.0 * M_PI;
  }
  return ang;
}

/**
 * The sweep of arc \a arc_ent, or with \a length its arc length: radius times sweep. The sweep is
 * the arc's own variable here (see #sketch_arc_size_constraint); its internal equations put the
 * end point there.
 */
inline void eq_arc_sweep(Assembler &as, int arc_ent, double target, double scale, bool length)
{
  const double sweep = as.work->ry[size_t(arc_ent)];
  if (length) {
    const double r = as.work->rad[size_t(arc_ent)];
    as.rr(arc_ent, sweep * scale);
    as.rry(arc_ent, r * scale);
    as.commit((r * sweep - target) * scale);
  }
  else {
    as.rry(arc_ent, scale);
    as.commit((sweep - target) * scale);
  }
}

inline void eq_tangent_line_circle(Assembler &as, int line_ent, int arc_ent, double scale)
{
  const SketchEntity &line = as.sk->entities[line_ent];
  const SketchEntity &arc = as.sk->entities[arc_ent];
  const int shared = (line.p0 == arc.p1 || line.p0 == arc.p2) ? line.p0 :
                     (line.p1 == arc.p1 || line.p1 == arc.p2) ? line.p1 : -1;
  if (shared >= 0) {
    /* The arc's internal equation already puts this endpoint on its circle. Squared
     * line-to-center distance minus radius squared then has a dependent Jacobian at
     * tangency. Use the line perpendicular to the shared endpoint's radius instead. */
    const double lx = as.work->x[size_t(line.p1)] - as.work->x[size_t(line.p0)];
    const double ly = as.work->y[size_t(line.p1)] - as.work->y[size_t(line.p0)];
    const double rx = as.work->x[size_t(shared)] - as.work->x[size_t(arc.p0)];
    const double ry = as.work->y[size_t(shared)] - as.work->y[size_t(arc.p0)];
    const double ll = lx * lx + ly * ly;
    const double rr = rx * rx + ry * ry;
    if (ll < 1.0e-24 || rr < 1.0e-24) {
      as.commit(scale);
      return;
    }
    const double inv = scale / std::sqrt(ll * rr);
    const double dot = lx * rx + ly * ry;
    const double dlx = (rx - dot * lx / ll) * inv;
    const double dly = (ry - dot * ly / ll) * inv;
    const double drx = (lx - dot * rx / rr) * inv;
    const double dry = (ly - dot * ry / rr) * inv;
    as.px(line.p0, -dlx);
    as.py(line.p0, -dly);
    as.px(line.p1, dlx);
    as.py(line.p1, dly);
    as.px(arc.p0, -drx);
    as.py(arc.p0, -dry);
    as.px(shared, drx);
    as.py(shared, dry);
    as.commit(dot * inv);
    return;
  }
  double dist, d_lx, d_ly, d_qx, d_qy, d_px, d_py;
  line_point_derivs(as.work->x[size_t(line.p0)],
                    as.work->y[size_t(line.p0)],
                    as.work->x[size_t(line.p1)],
                    as.work->y[size_t(line.p1)],
                    as.work->x[size_t(arc.p0)],
                    as.work->y[size_t(arc.p0)],
                    dist,
                    d_lx,
                    d_ly,
                    d_qx,
                    d_qy,
                    d_px,
                    d_py);
  const double rad = as.work->rad[size_t(arc_ent)];
  const double inv_s = 1.0 / scale;
  const double d_dist2 = 2.0 * dist;
  as.px(line.p0, d_dist2 * d_lx * inv_s);
  as.py(line.p0, d_dist2 * d_ly * inv_s);
  as.px(line.p1, d_dist2 * d_qx * inv_s);
  as.py(line.p1, d_dist2 * d_qy * inv_s);
  as.px(arc.p0, d_dist2 * d_px * inv_s);
  as.py(arc.p0, d_dist2 * d_py * inv_s);
  as.rr(arc_ent, -2.0 * rad * inv_s);
  as.commit((dist * dist - rad * rad) * inv_s);
}

inline void eq_tangent_circles(Assembler &as, int a, int b, bool internal, double scale)
{
  const int ca = as.sk->entities[a].p0;
  const int cb = as.sk->entities[b].p0;
  const double dx = as.work->x[size_t(cb)] - as.work->x[size_t(ca)];
  const double dy = as.work->y[size_t(cb)] - as.work->y[size_t(ca)];
  const double r1 = as.work->rad[size_t(a)];
  const double r2 = as.work->rad[size_t(b)];
  const double gap = internal ? (r1 - r2) : (r1 + r2);
  const double inv_s = 1.0 / scale;
  as.px(ca, -2.0 * dx * inv_s);
  as.py(ca, -2.0 * dy * inv_s);
  as.px(cb, 2.0 * dx * inv_s);
  as.py(cb, 2.0 * dy * inv_s);
  as.rr(a, -2.0 * gap * inv_s);
  as.rr(b, -2.0 * gap * (internal ? -1.0 : 1.0) * inv_s);
  as.commit((dx * dx + dy * dy - gap * gap) * inv_s);
}

inline void eq_coincident(Assembler &as, int a, int b)
{
  as.px(a, 1.0);
  as.px(b, -1.0);
  as.commit(as.work->x[size_t(a)] - as.work->x[size_t(b)]);
  as.py(a, 1.0);
  as.py(b, -1.0);
  as.commit(as.work->y[size_t(a)] - as.work->y[size_t(b)]);
}

#include "sketch_relations.hh"

inline void eq_arc_internal(Assembler &as, int ent, double scale)
{
  const SketchEntity &e = as.sk->entities[ent];
  const int c = e.p0;
  const int s = e.p1;
  const int t = e.p2;
  const double sx = as.work->x[size_t(s)] - as.work->x[size_t(c)];
  const double sy = as.work->y[size_t(s)] - as.work->y[size_t(c)];
  const double ex = as.work->x[size_t(t)] - as.work->x[size_t(c)];
  const double ey = as.work->y[size_t(t)] - as.work->y[size_t(c)];
  const double rad = as.work->rad[size_t(ent)];
  const double dist = std::hypot(sx, sy);
  if (dist < 1.0e-12) {
    as.rr(ent, -1.0);
    as.commit(-rad);
  }
  else {
    const double inv = 1.0 / dist;
    as.px(c, -sx * inv);
    as.py(c, -sy * inv);
    as.px(s, sx * inv);
    as.py(s, sy * inv);
    as.rr(ent, -1.0);
    as.commit(dist - rad);
  }

  /* The drawn sweep, or the solved one when a dimension holds the sweep or the length. */
  double sweep = as.work->ry[size_t(ent)];
  if (as.vars->ry[size_t(ent)] < 0) {
    /* A stored quarter/half turn has float precision. Keep its exact angle when
     * enforcing endpoint tangency, rather than a tiny incompatible wedge. */
    const double quarter_turn = std::round(sweep / M_PI_2) * M_PI_2;
    if (float(quarter_turn) == e.sweep) {
      sweep = quarter_turn;
    }
  }
  const double ssw = std::sin(sweep);
  const double csw = std::cos(sweep);
  const double cross = sx * ey - sy * ex;
  const double dot = sx * ex + sy * ey;
  const double inv_s = 1.0 / scale;

  as.px(s, ey * inv_s);
  as.py(s, -ex * inv_s);
  as.px(t, -sy * inv_s);
  as.py(t, sx * inv_s);
  as.px(c, (-ey + sy) * inv_s);
  as.py(c, (ex - sx) * inv_s);
  as.rr(ent, -2.0 * ssw * rad * inv_s);
  as.rry(ent, -csw * rad * rad * inv_s);
  as.commit((cross - ssw * rad * rad) * inv_s);

  as.px(s, ex * inv_s);
  as.py(s, ey * inv_s);
  as.px(t, sx * inv_s);
  as.py(t, sy * inv_s);
  as.px(c, -(sx + ex) * inv_s);
  as.py(c, -(sy + ey) * inv_s);
  as.rr(ent, -2.0 * csw * rad * inv_s);
  as.rry(ent, ssw * rad * rad * inv_s);
  as.commit((dot - csw * rad * rad) * inv_s);
}

/**
 * The first three control points at one end of a spline, from that end inward, and the factor
 * (p - 1) / p * u_{p+1} / u_{p+2} of its end curvature: the result curve is a clamped uniform
 * B-spline, whose signed end curvature is that factor times cross(P1 - P0, P2 - P1) / |P1 - P0|^3.
 */
inline bool spline_end(const Sketch *sk, int ent, bool at_end, int r_p[3], double *r_factor)
{
  const SketchEntity &e = sk->entities[ent];
  const int n = e.p1;
  if (e.type != SKETCH_ENT_SPLINE || n < 2 || sk->extra_pts == nullptr || e.p0 < 0 ||
      e.p0 + n > sk->extra_pts_num || (e.flag & SKETCH_ENT_CYCLIC))
  {
    return false;
  }
  for (int k = 0; k < 3; k++) {
    const int i = std::min(k, n - 1);
    r_p[k] = sk->extra_pts[e.p0 + (at_end ? n - 1 - i : i)];
  }
  const int order = BKE_sketch_spline_order(e);
  const int p = order - 1;
  if (r_factor != nullptr) {
    /* The first two knot gaps from that end. A single span is a Bezier curve: both gaps are the
     * whole span. */
    Vector<double> U;
    double ratio = (n == order) ? 1.0 : 0.5;
    if (BKE_sketch_spline_knots(sk, e, U) && n > order) {
      const double h1 = at_end ? U[n] - U[n - 1] : U[p + 1] - U[p];
      const double h12 = at_end ? U[n] - U[n - 2] : U[p + 2] - U[p];
      ratio = (h12 > 0.0) ? h1 / h12 : 0.5;
    }
    *r_factor = (p >= 2) ? double(p - 1) / double(p) * ratio : 0.0;
    /* A rational spline (35.4): the weights come out of the cross product as w0 w2 / w1^2. */
    if (p >= 2 && n >= 3) {
      const double w0 = BKE_sketch_point_weight(sk->points[r_p[0]]);
      const double w1 = BKE_sketch_point_weight(sk->points[r_p[1]]);
      const double w2 = BKE_sketch_point_weight(sk->points[r_p[2]]);
      *r_factor *= w0 * w2 / (w1 * w1);
    }
  }
  return true;
}

/**
 * The variables a spline-end equation reads: the first three controls from that end, and the
 * two points and the radius of the other curve. Residuals are taken by small steps on them.
 */
struct SplineEndVars {
  int pts[5] = {-1, -1, -1, -1, -1};
  int arc = -1;
  double v[11] = {};
};

inline bool spline_end_vars(const Assembler &as, int spline, bool at_end, int other, SplineEndVars &r_vars)
{
  int p[3];
  if (!spline_end(as.sk, spline, at_end, p, nullptr)) {
    return false;
  }
  const SketchEntity &o = as.sk->entities[other];
  if (o.type != SKETCH_ENT_LINE && o.type != SKETCH_ENT_ARC) {
    return false;
  }
  r_vars.pts[0] = p[0];
  r_vars.pts[1] = p[1];
  r_vars.pts[2] = p[2];
  /* A line by its two ends, an arc by its center (twice) and its radius. */
  r_vars.pts[3] = o.p0;
  r_vars.pts[4] = (o.type == SKETCH_ENT_LINE) ? o.p1 : o.p0;
  r_vars.arc = (o.type == SKETCH_ENT_ARC) ? other : -1;
  for (int k = 0; k < 5; k++) {
    r_vars.v[2 * k] = as.work->x[size_t(r_vars.pts[k])];
    r_vars.v[2 * k + 1] = as.work->y[size_t(r_vars.pts[k])];
  }
  r_vars.v[10] = (r_vars.arc >= 0) ? as.work->rad[size_t(r_vars.arc)] : 0.0;
  return true;
}

/** Commit \a residual of the variables with derivatives by central differences. */
template<typename Fn> inline void spline_end_commit(Assembler &as, SplineEndVars &vars, double scale, Fn residual)
{
  const double r0 = residual(vars.v);
  const double h = 1.0e-7 * std::max(scale, 1.0);
  for (int k = 0; k < 11; k++) {
    if (k == 10 && vars.arc < 0) {
      break;
    }
    const double keep = vars.v[k];
    vars.v[k] = keep + h;
    const double up = residual(vars.v);
    vars.v[k] = keep - h;
    const double down = residual(vars.v);
    vars.v[k] = keep;
    const double d = (up - down) / (2.0 * h);
    if (k == 10) {
      as.rr(vars.arc, d);
    }
    else if (k % 2 == 0) {
      as.px(vars.pts[k / 2], d);
    }
    else {
      as.py(vars.pts[k / 2], d);
    }
  }
  as.commit(r0);
}

/**
 * The end tangent of a spline along a line, or across the radius of an arc at that end: the sine
 * (or cosine) of the angle between them, so a handle shrunk to nothing is no way out of it.
 */
inline bool eq_spline_end_tangent(Assembler &as, int spline, bool at_end, int other, double scale)
{
  SplineEndVars vars;
  if (!spline_end_vars(as, spline, at_end, other, vars)) {
    return false;
  }
  const bool arc = vars.arc >= 0;
  spline_end_commit(as, vars, scale, [&](const double *w) {
    const double tx = w[2] - w[0];
    const double ty = w[3] - w[1];
    /* Along the line, or from the arc's center to the spline's end. */
    const double ox = arc ? w[0] - w[6] : w[8] - w[6];
    const double oy = arc ? w[1] - w[7] : w[9] - w[7];
    const double den = std::max(std::hypot(tx, ty) * std::hypot(ox, oy), 1.0e-18);
    return (arc ? (tx * ox + ty * oy) : (tx * oy - ty * ox)) / den * scale;
  });
  return true;
}

/**
 * Curvature continuity at a spline end: the curvature there minus the line's zero or the arc's
 * sign / radius, as a curvature times the sketch scale.
 */
inline bool eq_spline_smooth(Assembler &as, int spline, bool at_end, int other, double sign, double scale)
{
  int p[3];
  double factor = 0.0;
  if (!spline_end(as.sk, spline, at_end, p, &factor) || as.sk->entities[spline].p1 < 3) {
    return false;
  }
  SplineEndVars vars;
  if (!spline_end_vars(as, spline, at_end, other, vars)) {
    return false;
  }
  const bool arc = vars.arc >= 0;
  /* Read from the far end the tangent turns round, and the sign of the curvature with it. */
  const double dir = at_end ? -1.0 : 1.0;
  spline_end_commit(as, vars, scale, [&](const double *w) {
    const double ax = w[2] - w[0];
    const double ay = w[3] - w[1];
    const double bx = w[4] - w[2];
    const double by = w[5] - w[3];
    const double la = std::max(std::hypot(ax, ay), 1.0e-9);
    const double k = factor * (ax * by - ay * bx) * dir / (la * la * la);
    const double target = arc ? sign / std::max(w[10], 1.0e-9) : 0.0;
    return (k - target) * scale;
  });
  return true;
}

/**
 * A point on an ellipse: (sqrt((u / rx)^2 + (v / ry)^2) - 1) * sqrt(rx ry), with u, v the point
 * in the ellipse's own axes. Near the curve that is about the distance to it. The derivatives
 * are taken by small steps on the seven variables involved.
 */
inline void eq_point_on_ellipse(Assembler &as, int ell, int point)
{
  const SketchEntity &e = as.sk->entities[ell];
  double v[7] = {as.work->x[size_t(e.p0)],
                 as.work->y[size_t(e.p0)],
                 as.work->rad[size_t(ell)],
                 as.work->ry[size_t(ell)],
                 as.work->rot[size_t(ell)],
                 as.work->x[size_t(point)],
                 as.work->y[size_t(point)]};
  auto residual = [](const double *w) {
    const double dx = w[5] - w[0];
    const double dy = w[6] - w[1];
    const double co = std::cos(w[4]);
    const double si = std::sin(w[4]);
    const double u = dx * co + dy * si;
    const double t = -dx * si + dy * co;
    const double rx = std::max(w[2], 1.0e-9);
    const double ry = std::max(w[3], 1.0e-9);
    return (std::sqrt(u * u / (rx * rx) + t * t / (ry * ry)) - 1.0) * std::sqrt(rx * ry);
  };
  const double r0 = residual(v);
  double d[7];
  for (int k = 0; k < 7; k++) {
    const double keep = v[k];
    const double h = 1.0e-7 * std::max(std::fabs(keep), 1.0);
    v[k] = keep + h;
    const double up = residual(v);
    v[k] = keep - h;
    const double down = residual(v);
    v[k] = keep;
    d[k] = (up - down) / (2.0 * h);
  }
  as.px(e.p0, d[0]);
  as.py(e.p0, d[1]);
  as.rr(ell, d[2]);
  as.rry(ell, d[3]);
  as.rrot(ell, d[4]);
  as.px(point, d[5]);
  as.py(point, d[6]);
  as.commit(r0);
}

/**
 * The points of spline \a ent a symmetry pairs, in order along it: its control points, or for a
 * through-point curve its through points, then (open) its two end handles, counted in
 * \a r_handles.
 */
inline void symmetric_spline_points(const Sketch *sk, int ent, std::vector<int> &r_pts, int &r_handles)
{
  r_pts.clear();
  r_handles = 0;
  const SketchEntity &e = sk->entities[ent];
  const int n = e.p1;
  if (e.type != SKETCH_ENT_SPLINE || n < 2 || sk->extra_pts == nullptr || e.p0 < 0 || e.p0 + n > sk->extra_pts_num) {
    return;
  }
  if (!(e.flag & SKETCH_ENT_FIT)) {
    for (int k = 0; k < n; k++) {
      r_pts.push_back(sk->extra_pts[e.p0 + k]);
    }
    return;
  }
  std::vector<std::pair<float, int>> inner;
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    int p = -1;
    if (c.type == SKETCH_CONS_SPLINE_POINT && c.entity_a == ent && resolve_point(sk, c.entity_b, c.sub_b, &p)) {
      inner.push_back({c.value, p});
    }
  }
  std::sort(inner.begin(), inner.end());
  const bool closed = (e.flag & SKETCH_ENT_CYCLIC) != 0;
  if (!closed) {
    r_pts.push_back(sk->extra_pts[e.p0]);
  }
  for (const std::pair<float, int> &item : inner) {
    r_pts.push_back(item.second);
  }
  if (!closed && n >= 4) {
    r_pts.push_back(sk->extra_pts[e.p0 + n - 1]);
    r_pts.push_back(sk->extra_pts[e.p0 + 1]);
    r_pts.push_back(sk->extra_pts[e.p0 + n - 2]);
    r_handles = 2;
  }
}

/**
 * The point pairs of a symmetry between two splines (#SKETCH_CONS_SYMMETRIC with both subs
 * #SKETCH_SUB_BODY). #SketchConstraint.value is how the points of the second follow the first:
 * k >= 0 the same way round, point i with point i + k; -(k + 1) the other way, point i with point
 * k - i (indices round a closed curve). Empty when the two no longer match.
 */
inline void symmetric_spline_pairs(const Sketch *sk, const SketchConstraint &c, std::vector<std::pair<int, int>> &r_pairs)
{
  r_pairs.clear();
  std::vector<int> a, b;
  int ha = 0, hb = 0;
  symmetric_spline_points(sk, c.entity_a, a, ha);
  symmetric_spline_points(sk, c.entity_b, b, hb);
  const int fa = sk->entities[c.entity_a].flag & (SKETCH_ENT_FIT | SKETCH_ENT_CYCLIC);
  const int fb = sk->entities[c.entity_b].flag & (SKETCH_ENT_FIT | SKETCH_ENT_CYCLIC);
  if (a.empty() || a.size() != b.size() || ha != hb || fa != fb) {
    return;
  }
  const int m = int(a.size()) - ha;
  const bool reversed = c.value < 0.0f;
  const int shift = reversed ? int(-c.value) - 1 : int(c.value);
  for (int i = 0; i < m; i++) {
    const int j = (((reversed ? shift - i : shift + i) % m) + m) % m;
    r_pairs.push_back({a[size_t(i)], b[size_t(j)]});
  }
  if (ha == 2) {
    r_pairs.push_back({a[size_t(m)], b[size_t(reversed ? m + 1 : m)]});
    r_pairs.push_back({a[size_t(m + 1)], b[size_t(reversed ? m : m + 1)]});
  }
}

inline int center_point(const Sketch *sk, int ent)
{
  if (ent < 0 || ent >= sk->entities_num) {
    return -1;
  }
  const SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_POINT || e.type == SKETCH_ENT_ARC || e.type == SKETCH_ENT_ELLIPSE) {
    return e.p0;
  }
  return -1;
}

inline bool assemble(const Sketch *sk, const Vars &vars, const Working &work, System &sys)
{
  if (!work.patterns_valid) {
    return false;
  }
  sys.n = vars.n;
  sys.residual.clear();
  sys.jacobian.clear();
  sys.row_constraint.clear();
  Assembler as;
  as.sk = sk;
  as.vars = &vars;
  as.work = &work;
  as.sys = &sys;
  as.row.assign(size_t(std::max(vars.n, 0)), 0.0);
  const double scale = sys.scale;

  as.constraint = -1;
  for (int i = 0; i < sk->entities_num; i++) {
    /* Rigid replay preserves the seed's internal equations exactly. Adding them for every copy
     * scales the dense system with instance count and only duplicates the seed equations. */
    if (sk->entities[i].pattern_source_uid > 0) {
      continue;
    }
    if (is_proper_arc(sk->entities[i])) {
      eq_arc_internal(as, i, scale);
    }
    /* The ends of an elliptical arc stay on its ellipse. */
    const SketchEntity &ell = sk->entities[i];
    if (ell.type == SKETCH_ENT_ELLIPSE && ell.p1 >= 0 && ell.p2 >= 0) {
      eq_point_on_ellipse(as, i, ell.p1);
      eq_point_on_ellipse(as, i, ell.p2);
    }
  }

  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    const SketchEntity &ea = sk->entities[c.entity_a];
    as.constraint = i;
    if (c.type == SKETCH_CONS_MIRROR || c.type == SKETCH_CONS_ARRAY_LINEAR ||
        c.type == SKETCH_CONS_ARRAY_POLAR || (c.flag & SKETCH_CONS_REFERENCE))
    {
      continue;
    }
    if (c.type == SKETCH_CONS_HORIZONTAL || c.type == SKETCH_CONS_VERTICAL) {
      if (ea.type == SKETCH_ENT_POINT && c.entity_b >= 0 && c.entity_b < sk->entities_num &&
          sk->entities[c.entity_b].type == SKETCH_ENT_POINT)
      {
        /* Two points level (horizontal) or one above the other (vertical). */
        eq_axis_offset(as, ea.p0, sk->entities[c.entity_b].p0, c.type == SKETCH_CONS_VERTICAL ? 0 : 1, 0.0);
        continue;
      }
      if (ea.type != SKETCH_ENT_LINE) {
        return false;
      }
      eq_axis_lock(as, c.entity_a, c.type == SKETCH_CONS_VERTICAL);
      continue;
    }
    if (c.type == SKETCH_CONS_RADIUS) {
      /* The radius itself is the variable: the center does not take part, so a new value grows
       * the circle about its center. */
      as.rr(c.entity_a, 1.0);
      as.commit(as.work->rad[size_t(c.entity_a)] - double(c.value));
      continue;
    }
    if (ELEM(c.type,
             SKETCH_CONS_COINCIDENT,
             SKETCH_CONS_TANGENT,
             SKETCH_CONS_PERPENDICULAR,
             SKETCH_CONS_DISTANCE,
             SKETCH_CONS_SMOOTH))
    {
      const Contact k = contact_of(sk, c);
      if (k.kind != CONTACT_NONE) {
        const int pv[2] = {vars.par0[size_t(i)], vars.par1[size_t(i)]};
        const double pt[2] = {work.par0[size_t(i)], work.par1[size_t(i)]};
        if (!eq_contact(as, k, pv, pt, scale)) {
          return false;
        }
        continue;
      }
    }
    if (c.type == SKETCH_CONS_PARALLEL || c.type == SKETCH_CONS_PERPENDICULAR) {
      if (ea.type != SKETCH_ENT_LINE || sk->entities[c.entity_b].type != SKETCH_ENT_LINE) {
        return false;
      }
      if (c.type == SKETCH_CONS_PARALLEL) {
        eq_parallel(as, c.entity_a, c.entity_b, scale);
      }
      else {
        eq_perpendicular(as, c.entity_a, c.entity_b, scale);
      }
      continue;
    }
    if (c.type == SKETCH_CONS_MIDPOINT) {
      int pt = -1;
      if (!resolve_point(sk, c.entity_a, c.sub_a, &pt)) {
        return false;
      }
      const SketchEntity &eb = sk->entities[c.entity_b];
      if (eb.type == SKETCH_ENT_LINE) {
        eq_midpoint(as, pt, c.entity_b);
        continue;
      }
      /* The middle of an arc or an elliptical arc: on it, as far from one end as from the other. */
      if (!ELEM(eb.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE) || eb.p1 < 0 || eb.p2 < 0) {
        return false;
      }
      if (eb.type == SKETCH_ENT_ARC) {
        eq_radial(as, eb.p0, pt, c.entity_b, 0.0, true);
      }
      else {
        eq_point_on_ellipse(as, c.entity_b, pt);
      }
      const double px = as.work->x[size_t(pt)], py = as.work->y[size_t(pt)];
      const double ax = as.work->x[size_t(eb.p1)], ay = as.work->y[size_t(eb.p1)];
      const double bx = as.work->x[size_t(eb.p2)], by = as.work->y[size_t(eb.p2)];
      const double inv = 1.0 / std::max(scale, 1.0e-12);
      as.px(pt, 2.0 * (bx - ax) * inv);
      as.py(pt, 2.0 * (by - ay) * inv);
      as.px(eb.p1, -2.0 * (px - ax) * inv);
      as.py(eb.p1, -2.0 * (py - ay) * inv);
      as.px(eb.p2, 2.0 * (px - bx) * inv);
      as.py(eb.p2, 2.0 * (py - by) * inv);
      const double da = (px - ax) * (px - ax) + (py - ay) * (py - ay);
      const double db = (px - bx) * (px - bx) + (py - by) * (py - by);
      as.commit((da - db) * inv);
      continue;
    }
    if (c.type == SKETCH_CONS_SYMMETRIC && c.sub_a == SKETCH_SUB_BODY && c.sub_b == SKETCH_SUB_BODY) {
      /* Two splines, point by point. */
      if (sk->entities[c._pad].type != SKETCH_ENT_LINE) {
        return false;
      }
      std::vector<std::pair<int, int>> pairs;
      symmetric_spline_pairs(sk, c, pairs);
      for (const std::pair<int, int> &pr : pairs) {
        eq_symmetric(as, pr.first, pr.second, c._pad);
      }
      continue;
    }
    if (c.type == SKETCH_CONS_SYMMETRIC) {
      int pa = -1;
      int pb = -1;
      if (!resolve_point(sk, c.entity_a, c.sub_a, &pa) ||
          !resolve_point(sk, c.entity_b, c.sub_b, &pb) ||
          sk->entities[c._pad].type != SKETCH_ENT_LINE)
      {
        return false;
      }
      eq_symmetric(as, pa, pb, c._pad);
      continue;
    }
    if (c.type == SKETCH_CONS_POINT_ROTATE || c.type == SKETCH_CONS_POINT_TRANSLATE) {
      int pa = -1;
      int pb = -1;
      if (!resolve_point(sk, c.entity_a, c.sub_a, &pa) || !resolve_point(sk, c.entity_b, c.sub_b, &pb)) {
        return false;
      }
      if (c.type == SKETCH_CONS_POINT_ROTATE) {
        eq_point_rotate(as, pa, pb, sk->entities[c._pad].p0, double(c.value));
      }
      else {
        eq_point_translate(as, pa, pb, c._pad);
      }
      continue;
    }
    if (c.type == SKETCH_CONS_CURVATURE) {
      if (ea.type != SKETCH_ENT_SPLINE) {
        return false;
      }
      eq_curvature(as, c.entity_a, c.sub_a == SKETCH_SUB_P1, c.value, scale);
      continue;
    }
    if (c.type == SKETCH_CONS_DISTANCE) {
      const bool a_body = c.sub_a == SKETCH_SUB_BODY;
      const bool b_body = c.sub_b == SKETCH_SUB_BODY;
      if (!a_body && !b_body) {
        int pa = -1;
        int pb = -1;
        if (!resolve_point(sk, c.entity_a, c.sub_a, &pa) ||
            !resolve_point(sk, c.entity_b, c.sub_b, &pb))
        {
          return false;
        }
        if (c.flag & (SKETCH_CONS_ALONG_X | SKETCH_CONS_ALONG_Y)) {
          eq_axis_offset(as, pa, pb, (c.flag & SKETCH_CONS_ALONG_X) ? 0 : 1, c.value);
        }
        else {
          eq_point_distance(as, pa, pb, c.value);
        }
      }
      else if (a_body != b_body) {
        const int body = a_body ? c.entity_a : c.entity_b;
        const int other = a_body ? c.entity_b : c.entity_a;
        const int other_sub = a_body ? c.sub_b : c.sub_a;
        int pt = -1;
        if (!resolve_point(sk, other, other_sub, &pt)) {
          return false;
        }
        const SketchEntity &body_e = sk->entities[body];
        if (body_e.type == SKETCH_ENT_LINE) {
          eq_point_line_distance(as, body, pt, c.value, 1.0);
        }
        else if (body_e.type == SKETCH_ENT_ARC) {
          eq_radial(as, body_e.p0, pt, body, c.value, true);
        }
        else {
          return false;
        }
      }
      else {
        const SketchEntity &eb = sk->entities[c.entity_b];
        if (c.entity_a == c.entity_b && ea.type == SKETCH_ENT_ARC && ea.p1 >= 0 && ea.p2 >= 0) {
          /* The body to itself: the length along an arc. */
          eq_arc_sweep(as, c.entity_a, c.value, 1.0, true);
        }
        else if (ea.type == SKETCH_ENT_LINE && eb.type == SKETCH_ENT_LINE) {
          eq_point_line_distance(as, c.entity_b, ea.p0, c.value, 1.0);
        }
        else if (ea.type == SKETCH_ENT_ARC && eb.type == SKETCH_ENT_ARC) {
          eq_point_distance(as, ea.p0, eb.p0, c.value);
        }
        else {
          return false;
        }
      }
    }
    else if (c.type == SKETCH_CONS_ANGLE) {
      if (ea.type == SKETCH_ENT_ARC && c.entity_b < 0 && ea.p1 >= 0 && ea.p2 >= 0) {
        /* The sweep of an arc. */
        eq_arc_sweep(as, c.entity_a, c.value, scale, false);
        continue;
      }
      if (ea.type == SKETCH_ENT_SPLINE && c.entity_b < 0 && c.sub_a != SKETCH_SUB_BODY) {
        /* The direction the spline runs at one end, from the X axis. */
        if (!eq_spline_end_angle(as, c.entity_a, c.sub_a == SKETCH_SUB_P1, c.value, scale)) {
          return false;
        }
        continue;
      }
      if (ea.type != SKETCH_ENT_LINE) {
        return false;
      }
      if (c.entity_b < 0) {
        eq_angle_x(as, c.entity_a, c.value, scale);
      }
      else if (sk->entities[c.entity_b].type != SKETCH_ENT_LINE) {
        return false;
      }
      else {
        eq_angle_lines(as, c.entity_a, c.entity_b, c.value, scale);
      }
    }
    else if (c.type == SKETCH_CONS_TANGENT) {
      const SketchEntity &eb = sk->entities[c.entity_b];
      const bool a_arc = ea.type == SKETCH_ENT_ARC;
      const bool b_arc = eb.type == SKETCH_ENT_ARC;
      const bool a_line = ea.type == SKETCH_ENT_LINE;
      const bool b_line = eb.type == SKETCH_ENT_LINE;
      if (a_line && b_arc) {
        eq_tangent_line_circle(as, c.entity_a, c.entity_b, scale);
      }
      else if (b_line && a_arc) {
        eq_tangent_line_circle(as, c.entity_b, c.entity_a, scale);
      }
      else if (a_arc && b_arc) {
        eq_tangent_circles(
            as, c.entity_a, c.entity_b, (c.flag & SKETCH_CONS_TANGENT_INTERNAL) != 0, scale);
      }
      else if (ea.type == SKETCH_ENT_SPLINE && (b_line || b_arc)) {
        if (!eq_spline_end_tangent(as, c.entity_a, c.sub_a == SKETCH_SUB_P1, c.entity_b, scale)) {
          return false;
        }
      }
      else {
        return false;
      }
    }
    else if (c.type == SKETCH_CONS_COINCIDENT) {
      const bool a_body = c.sub_a == SKETCH_SUB_BODY;
      const bool b_body = c.sub_b == SKETCH_SUB_BODY;
      if (!a_body && !b_body) {
        int pa = -1;
        int pb = -1;
        if (!resolve_point(sk, c.entity_a, c.sub_a, &pa) ||
            !resolve_point(sk, c.entity_b, c.sub_b, &pb))
        {
          return false;
        }
        eq_coincident(as, pa, pb);
      }
      else if (a_body != b_body) {
        const int body = a_body ? c.entity_a : c.entity_b;
        const int other = a_body ? c.entity_b : c.entity_a;
        const int other_sub = a_body ? c.sub_b : c.sub_a;
        int pt = -1;
        if (!resolve_point(sk, other, other_sub, &pt)) {
          return false;
        }
        const SketchEntity &body_e = sk->entities[body];
        if (body_e.type == SKETCH_ENT_LINE) {
          eq_point_line_distance(as, body, pt, 0.0, 1.0);
        }
        else if (body_e.type == SKETCH_ENT_ARC) {
          eq_radial(as, body_e.p0, pt, body, 0.0, true);
        }
        else if (body_e.type == SKETCH_ENT_ELLIPSE) {
          eq_point_on_ellipse(as, body, pt);
        }
        else {
          return false;
        }
      }
      else {
        return false;
      }
    }
    else if (c.type == SKETCH_CONS_CONCENTRIC) {
      const int pa = center_point(sk, c.entity_a);
      const int pb = center_point(sk, c.entity_b);
      if (pa < 0 || pb < 0) {
        return false;
      }
      eq_coincident(as, pa, pb);
    }
    else if (c.type == SKETCH_CONS_EQUAL) {
      const SketchEntity &eb = sk->entities[c.entity_b];
      if ((ea.type == SKETCH_ENT_ARC || ea.type == SKETCH_ENT_ELLIPSE) && ea.type == eb.type) {
        as.rr(c.entity_a, 1.0);
        as.rr(c.entity_b, -1.0);
        as.commit(as.work->rad[size_t(c.entity_a)] - as.work->rad[size_t(c.entity_b)]);
        if (ea.type == SKETCH_ENT_ELLIPSE) {
          as.rry(c.entity_a, 1.0);
          as.rry(c.entity_b, -1.0);
          as.commit(as.work->ry[size_t(c.entity_a)] - as.work->ry[size_t(c.entity_b)]);
          if (ea.p0 == eb.p0 && (vars.rot[size_t(c.entity_a)] >= 0 || vars.rot[size_t(c.entity_b)] >= 0)) {
            /* Arcs of one ellipse: one center, so they also turn together. */
            as.rrot(c.entity_a, 1.0);
            as.rrot(c.entity_b, -1.0);
            as.commit(as.work->rot[size_t(c.entity_a)] - as.work->rot[size_t(c.entity_b)]);
          }
        }
      }
      else if (ea.type == SKETCH_ENT_LINE && eb.type == SKETCH_ENT_LINE) {
        const double ax = as.work->x[size_t(ea.p1)] - as.work->x[size_t(ea.p0)];
        const double ay = as.work->y[size_t(ea.p1)] - as.work->y[size_t(ea.p0)];
        const double bx = as.work->x[size_t(eb.p1)] - as.work->x[size_t(eb.p0)];
        const double by = as.work->y[size_t(eb.p1)] - as.work->y[size_t(eb.p0)];
        const double la = std::hypot(ax, ay);
        const double lb = std::hypot(bx, by);
        if (la > 1.0e-12) {
          as.px(ea.p0, -ax / la);
          as.py(ea.p0, -ay / la);
          as.px(ea.p1, ax / la);
          as.py(ea.p1, ay / la);
        }
        if (lb > 1.0e-12) {
          as.px(eb.p0, bx / lb);
          as.py(eb.p0, by / lb);
          as.px(eb.p1, -bx / lb);
          as.py(eb.p1, -by / lb);
        }
        as.commit(la - lb);
      }
      else {
        return false;
      }
    }
    else if (c.type == SKETCH_CONS_RATIO && ea.type == SKETCH_ENT_CONIC && c.entity_b == c.entity_a) {
      /* The rho of a conic, w / (1 + w) of its middle weight. */
      const double w = work.rad[size_t(c.entity_a)];
      if (!(w > -1.0 + 1.0e-9) || !(c.value > 0.0f && c.value < 1.0f)) {
        return false;
      }
      as.rr(c.entity_a, scale / ((1.0 + w) * (1.0 + w)));
      as.commit((w / (1.0 + w) - double(c.value)) * scale);
    }
    else if (c.type == SKETCH_CONS_RATIO) {
      const SketchEntity &eb = sk->entities[c.entity_b];
      if (ea.type != SKETCH_ENT_LINE || eb.type != SKETCH_ENT_LINE || !(c.value > 1.0e-8f)) {
        return false;
      }
      const double ax = as.work->x[size_t(ea.p1)] - as.work->x[size_t(ea.p0)];
      const double ay = as.work->y[size_t(ea.p1)] - as.work->y[size_t(ea.p0)];
      const double bx = as.work->x[size_t(eb.p1)] - as.work->x[size_t(eb.p0)];
      const double by = as.work->y[size_t(eb.p1)] - as.work->y[size_t(eb.p0)];
      const double la = std::hypot(ax, ay);
      const double lb = std::hypot(bx, by);
      if (la > 1.0e-12) {
        as.px(ea.p0, -ax / la);
        as.py(ea.p0, -ay / la);
        as.px(ea.p1, ax / la);
        as.py(ea.p1, ay / la);
      }
      if (lb > 1.0e-12) {
        as.px(eb.p0, c.value * bx / lb);
        as.py(eb.p0, c.value * by / lb);
        as.px(eb.p1, -c.value * bx / lb);
        as.py(eb.p1, -c.value * by / lb);
      }
      as.commit(la - c.value * lb);
    }
    else if (c.type == SKETCH_CONS_SPLINE_POINT) {
      int pt = -1;
      if (ea.type != SKETCH_ENT_SPLINE || !resolve_point(sk, c.entity_b, c.sub_b, &pt) ||
          sk->extra_pts == nullptr || ea.p0 < 0 || ea.p0 + ea.p1 > sk->extra_pts_num)
      {
        return false;
      }
      const int n = ea.p1;
      double basis[64];
      if (n > 64 || !BKE_sketch_spline_basis_at(sk, ea, double(c.value), basis, nullptr)) {
        return false;
      }
      /* P - sum B_k C_k, one row for x and one for y. */
      for (int axis = 0; axis < 2; axis++) {
        const auto &W = axis == 0 ? as.work->x : as.work->y;
        double r = W[size_t(pt)];
        if (axis == 0) {
          as.px(pt, 1.0);
        }
        else {
          as.py(pt, 1.0);
        }
        for (int k = 0; k < n; k++) {
          if (basis[k] == 0.0) {
            continue;
          }
          const int cp = sk->extra_pts[ea.p0 + k];
          r -= basis[k] * W[size_t(cp)];
          if (axis == 0) {
            as.px(cp, -basis[k]);
          }
          else {
            as.py(cp, -basis[k]);
          }
        }
        as.commit(r);
      }
    }
    else if (c.type == SKETCH_CONS_SMOOTH) {
      if (!eq_spline_smooth(as, c.entity_a, c.sub_a == SKETCH_SUB_P1, c.entity_b, c.value < 0.0f ? -1.0 : 1.0, scale)) {
        return false;
      }
    }
    else if (c.type == SKETCH_CONS_COLLINEAR) {
      const SketchEntity &eb = sk->entities[c.entity_b];
      if (ea.type != SKETCH_ENT_LINE || eb.type != SKETCH_ENT_LINE) {
        return false;
      }
      eq_point_line_distance(as, c.entity_a, eb.p0, 0.0, 1.0);
      eq_point_line_distance(as, c.entity_a, eb.p1, 0.0, 1.0);
    }
    else if (c.type == SKETCH_CONS_ELLIPSE_AXIS) {
      int pt = -1;
      if (ea.type != SKETCH_ENT_ELLIPSE || !resolve_point(sk, c.entity_b, c.sub_b, &pt)) {
        return false;
      }
      const int ce = ea.p0;
      const double rot = as.work->rot[size_t(c.entity_a)];
      const double co = std::cos(rot);
      const double si = std::sin(rot);
      const double dx = as.work->x[size_t(pt)] - as.work->x[size_t(ce)];
      const double dy = as.work->y[size_t(pt)] - as.work->y[size_t(ce)];
      if (c.sub_a == 0) {
        /* p = c + rx (cos, sin). */
        const double rx = as.work->rad[size_t(c.entity_a)];
        as.px(pt, 1.0);
        as.px(ce, -1.0);
        as.rr(c.entity_a, -co);
        as.rrot(c.entity_a, rx * si);
        as.commit(dx - rx * co);
        as.py(pt, 1.0);
        as.py(ce, -1.0);
        as.rr(c.entity_a, -si);
        as.rrot(c.entity_a, -rx * co);
        as.commit(dy - rx * si);
      }
      else {
        /* p = c + ry (-sin, cos); with sub 2 the other end, as a mirrored copy has it. */
        const double s = (c.sub_a == 2) ? -1.0 : 1.0;
        const double ry = as.work->ry[size_t(c.entity_a)];
        as.px(pt, 1.0);
        as.px(ce, -1.0);
        as.rry(c.entity_a, s * si);
        as.rrot(c.entity_a, s * ry * co);
        as.commit(dx + s * ry * si);
        as.py(pt, 1.0);
        as.py(ce, -1.0);
        as.rry(c.entity_a, -s * co);
        as.rrot(c.entity_a, s * ry * si);
        as.commit(dy - s * ry * co);
      }
    }
    else if (c.type == SKETCH_CONS_OFFSET) {
      const SketchEntity &eb = sk->entities[c.entity_b];
      if (ea.type == SKETCH_ENT_LINE && eb.type == SKETCH_ENT_LINE) {
        /* Both ends at the signed distance: parallel and offset in one. */
        eq_point_line_distance(as, c.entity_a, eb.p0, c.value, 1.0);
        eq_point_line_distance(as, c.entity_a, eb.p1, c.value, 1.0);
      }
      else if (ea.type == SKETCH_ENT_ARC && eb.type == SKETCH_ENT_ARC) {
        if (ea.p0 != eb.p0) {
          eq_coincident(as, ea.p0, eb.p0);
        }
        as.rr(c.entity_b, 1.0);
        as.rr(c.entity_a, -1.0);
        as.commit(as.work->rad[size_t(c.entity_b)] - as.work->rad[size_t(c.entity_a)] - c.value);
      }
      else if (ELEM(ea.type, SKETCH_ENT_SPLINE, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC) &&
               eb.type == SKETCH_ENT_SPLINE)
      {
        /* The copy is refit from the source at this distance before the solve. It is not an
         * equation: a free curve's offset is not a curve the solver can hold exactly. */
      }
      else {
        return false;
      }
    }
  }
  return true;
}

/**
 * Signed distance from point \a pt to curve \a ent at the foot of the perpendicular, positive on
 * the right of the way the curve runs (#CONTACT_DIST).
 */
inline bool sketch_point_curve_distance(const Sketch *sk, int pt, int ent, double *r_value)
{
  SketchCurve s;
  if (!BKE_sketch_curve_build(sk, ent, s)) {
    return false;
  }
  const double2 p(sk->points[pt].co[0], sk->points[pt].co[1]);
  double t = 0.0;
  const double dist = BKE_sketch_curve_closest(s, p, false, &t);
  const double2 q = s.eval(t);
  const double2 d = s.tangent(t);
  const double side = (p.x - q.x) * d.y - (p.y - q.y) * d.x;
  *r_value = (side < 0.0) ? -dist : dist;
  return true;
}

/**
 * What a distance, angle or ratio constraint measures on the current geometry, signed the way its
 * equation reads it. Used to keep reference dimensions up to date.
 */
inline bool sketch_constraint_measure(const Sketch *sk, const SketchConstraint &c, double *r_value)
{
  if (c.entity_a < 0 || c.entity_a >= sk->entities_num) {
    return false;
  }
  const SketchEntity &ea = sk->entities[c.entity_a];
  auto co = [&](int p, int k) { return double(sk->points[p].co[k]); };
  auto line_dist = [&](int line, int pt) {
    const SketchEntity &l = sk->entities[line];
    const double dx = co(l.p1, 0) - co(l.p0, 0);
    const double dy = co(l.p1, 1) - co(l.p0, 1);
    const double len = std::hypot(dx, dy);
    if (len < 1.0e-12) {
      return 0.0;
    }
    return (dx * (co(pt, 1) - co(l.p0, 1)) - dy * (co(pt, 0) - co(l.p0, 0))) / len;
  };
  if (c.type == SKETCH_CONS_DISTANCE) {
    if (c.entity_b < 0 || c.entity_b >= sk->entities_num) {
      return false;
    }
    const bool a_body = c.sub_a == SKETCH_SUB_BODY;
    const bool b_body = c.sub_b == SKETCH_SUB_BODY;
    if (!a_body && !b_body) {
      int pa = -1, pb = -1;
      if (!resolve_point(sk, c.entity_a, c.sub_a, &pa) || !resolve_point(sk, c.entity_b, c.sub_b, &pb)) {
        return false;
      }
      if (c.flag & SKETCH_CONS_ALONG_X) {
        *r_value = co(pb, 0) - co(pa, 0);
      }
      else if (c.flag & SKETCH_CONS_ALONG_Y) {
        *r_value = co(pb, 1) - co(pa, 1);
      }
      else {
        *r_value = std::hypot(co(pb, 0) - co(pa, 0), co(pb, 1) - co(pa, 1));
      }
      return true;
    }
    if (a_body != b_body) {
      const int body = a_body ? c.entity_a : c.entity_b;
      int pt = -1;
      if (!resolve_point(sk, a_body ? c.entity_b : c.entity_a, a_body ? c.sub_b : c.sub_a, &pt)) {
        return false;
      }
      const SketchEntity &be = sk->entities[body];
      if (be.type == SKETCH_ENT_LINE) {
        *r_value = line_dist(body, pt);
        return true;
      }
      if (be.type == SKETCH_ENT_ARC) {
        *r_value = std::hypot(co(pt, 0) - co(be.p0, 0), co(pt, 1) - co(be.p0, 1)) - be.radius;
        return true;
      }
      if (ELEM(be.type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC, SKETCH_ENT_SPLINE)) {
        return sketch_point_curve_distance(sk, pt, body, r_value);
      }
      return false;
    }
    const SketchEntity &eb = sk->entities[c.entity_b];
    if (c.entity_a == c.entity_b && ea.type == SKETCH_ENT_ARC && ea.p1 >= 0 && ea.p2 >= 0) {
      const double r = std::hypot(co(ea.p1, 0) - co(ea.p0, 0), co(ea.p1, 1) - co(ea.p0, 1));
      *r_value = r * sketch_arc_sweep_now(co(ea.p1, 0) - co(ea.p0, 0),
                                          co(ea.p1, 1) - co(ea.p0, 1),
                                          co(ea.p2, 0) - co(ea.p0, 0),
                                          co(ea.p2, 1) - co(ea.p0, 1));
      return true;
    }
    if (ea.type == SKETCH_ENT_LINE && eb.type == SKETCH_ENT_LINE) {
      *r_value = line_dist(c.entity_b, ea.p0);
      return true;
    }
    if (ea.type == SKETCH_ENT_ARC && eb.type == SKETCH_ENT_ARC) {
      *r_value = std::hypot(co(eb.p0, 0) - co(ea.p0, 0), co(eb.p0, 1) - co(ea.p0, 1));
      return true;
    }
    return false;
  }
  if (c.type == SKETCH_CONS_ANGLE && ea.type == SKETCH_ENT_ARC && c.entity_b < 0 && ea.p1 >= 0 && ea.p2 >= 0) {
    *r_value = sketch_arc_sweep_now(co(ea.p1, 0) - co(ea.p0, 0),
                                    co(ea.p1, 1) - co(ea.p0, 1),
                                    co(ea.p2, 0) - co(ea.p0, 0),
                                    co(ea.p2, 1) - co(ea.p0, 1));
    return true;
  }
  if (c.type == SKETCH_CONS_ANGLE && ea.type == SKETCH_ENT_LINE) {
    const double ax = co(ea.p1, 0) - co(ea.p0, 0);
    const double ay = co(ea.p1, 1) - co(ea.p0, 1);
    if (c.entity_b < 0) {
      *r_value = std::atan2(ay, ax);
      return true;
    }
    const SketchEntity &eb = sk->entities[c.entity_b];
    if (eb.type != SKETCH_ENT_LINE) {
      return false;
    }
    const double bx = co(eb.p1, 0) - co(eb.p0, 0);
    const double by = co(eb.p1, 1) - co(eb.p0, 1);
    *r_value = std::atan2(ax * by - ay * bx, ax * bx + ay * by);
    return true;
  }
  if (c.type == SKETCH_CONS_ANGLE && ea.type == SKETCH_ENT_SPLINE && c.entity_b < 0) {
    SketchCurve s;
    if (!BKE_sketch_curve_build(sk, c.entity_a, s)) {
      return false;
    }
    const double2 d = s.tangent(c.sub_a == SKETCH_SUB_P1 ? s.t1 : s.t0);
    *r_value = std::atan2(d.y, d.x);
    return true;
  }
  if (c.type == SKETCH_CONS_RATIO && ea.type == SKETCH_ENT_CONIC && c.entity_b == c.entity_a) {
    *r_value = double(ea.radius) / (1.0 + double(ea.radius));
    return true;
  }
  if (c.type == SKETCH_CONS_RATIO && c.entity_b >= 0 && ea.type == SKETCH_ENT_LINE) {
    const SketchEntity &eb = sk->entities[c.entity_b];
    const double la = std::hypot(co(ea.p1, 0) - co(ea.p0, 0), co(ea.p1, 1) - co(ea.p0, 1));
    const double lb = std::hypot(co(eb.p1, 0) - co(eb.p0, 0), co(eb.p1, 1) - co(eb.p0, 1));
    if (lb < 1.0e-12) {
      return false;
    }
    *r_value = la / lb;
    return true;
  }
  if (c.type == SKETCH_CONS_OFFSET && c.entity_b >= 0) {
    const SketchEntity &eb = sk->entities[c.entity_b];
    if (ea.type == SKETCH_ENT_LINE && eb.type == SKETCH_ENT_LINE) {
      *r_value = line_dist(c.entity_a, eb.p0);
      return true;
    }
    if (ea.type == SKETCH_ENT_ARC && eb.type == SKETCH_ENT_ARC) {
      *r_value = double(eb.radius) - double(ea.radius);
      return true;
    }
  }
  return false;
}

/** Reference dimensions take the value the geometry has now. */
inline void sketch_update_references(Sketch *sk)
{
  for (int i = 0; i < sk->constraints_num; i++) {
    SketchConstraint &c = sk->constraints[i];
    double v = 0.0;
    if ((c.flag & SKETCH_CONS_REFERENCE) && sketch_constraint_measure(sk, c, &v)) {
      c.value = float(v);
    }
  }
}

/** Evaluate named dimension expressions before solving their geometry. */
inline bool sketch_evaluate_expressions(Sketch *sk, const char **r_err)
{
  thread_local std::string dynamic_error;
  auto fail = [&](const char *message) {
    if (r_err != nullptr) {
      *r_err = message;
    }
    return false;
  };
  auto fail_dynamic = [&](std::string message) {
    dynamic_error = std::move(message);
    if (r_err != nullptr) {
      *r_err = dynamic_error.c_str();
    }
    return false;
  };
  bool any_expression = false;
  for (int i = 0; i < sk->constraints_num; i++) {
    any_expression |= sk->constraints[i].expression[0] != '\0';
  }
  if (!any_expression) {
    return true;
  }

  std::vector<int> dimensions;
  std::vector<std::string> names;
  std::vector<int> name_to_constraint;
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (!ELEM(c.type,
              SKETCH_CONS_DISTANCE,
              SKETCH_CONS_ANGLE,
              SKETCH_CONS_RATIO,
              SKETCH_CONS_CURVATURE,
              SKETCH_CONS_OFFSET,
              SKETCH_CONS_RADIUS))
    {
      if (c.expression[0] != '\0') {
        return fail("Only dimensions can be driven by an expression");
      }
      continue;
    }
    dimensions.push_back(i);
    if (sk->names == nullptr) {
      continue;
    }
    const char *name = sk->names + size_t(i) * 64;
    if (name[0] == '\0') {
      continue;
    }
    const std::string key(name);
    if (std::find(names.begin(), names.end(), key) != names.end()) {
      return fail("Dimension names must be unique before expressions can be evaluated");
    }
    names.push_back(key);
    name_to_constraint.push_back(i);
  }
  if (names.empty()) {
    return fail("Name at least one dimension before using it in an expression");
  }

  std::vector<const char *> param_names;
  param_names.reserve(names.size());
  for (const std::string &name : names) {
    param_names.push_back(name.c_str());
  }
  std::vector<int> constraint_to_param(size_t(sk->constraints_num), -1);
  for (int i = 0; i < int(name_to_constraint.size()); i++) {
    constraint_to_param[size_t(name_to_constraint[size_t(i)])] = i;
  }

  std::vector<ExprPyLike_Parsed *> parsed(size_t(sk->constraints_num), nullptr);
  auto free_parsed = [&]() {
    for (ExprPyLike_Parsed *expr : parsed) {
      BLI_expr_pylike_free(expr);
    }
  };
  for (const int i : dimensions) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.expression[0] == '\0') {
      continue;
    }
    if (c.flag & SKETCH_CONS_REFERENCE) {
      free_parsed();
      return fail("A reference dimension cannot be driven by an expression");
    }
    if (constraint_to_param[size_t(i)] < 0) {
      free_parsed();
      return fail("Name an expression-driven dimension");
    }
    parsed[size_t(i)] = BLI_expr_pylike_parse(c.expression, param_names.data(), int(param_names.size()));
    if (parsed[size_t(i)] == nullptr || !BLI_expr_pylike_is_valid(parsed[size_t(i)])) {
      free_parsed();
      return fail("Invalid dimension expression");
    }
  }

  std::vector<double> values(names.size(), 0.0);
  for (int i = 0; i < int(name_to_constraint.size()); i++) {
    values[size_t(i)] = sk->constraints[name_to_constraint[size_t(i)]].value;
  }
  std::vector<uint8_t> state(size_t(sk->constraints_num), 0);
  std::vector<int> stack;
  bool cycle_found = false;
  std::string cycle_path;
  std::function<bool(int)> evaluate = [&](const int ci) {
    if (state[size_t(ci)] == 2) {
      return true;
    }
    if (state[size_t(ci)] == 1) {
      cycle_found = true;
      const auto cycle_begin = std::find(stack.begin(), stack.end(), ci);
      cycle_path = "Dimension expression dependency cycle: ";
      for (auto it = cycle_begin; it != stack.end(); ++it) {
        const int param = constraint_to_param[size_t(*it)];
        if (param >= 0) {
          if (it != cycle_begin) {
            cycle_path += " -> ";
          }
          cycle_path += names[size_t(param)];
        }
      }
      const int param = constraint_to_param[size_t(ci)];
      if (param >= 0) {
        cycle_path += " -> ";
        cycle_path += names[size_t(param)];
      }
      return false;
    }
    state[size_t(ci)] = 1;
    stack.push_back(ci);
    ExprPyLike_Parsed *expr = parsed[size_t(ci)];
    if (expr != nullptr) {
      for (int p = 0; p < int(name_to_constraint.size()); p++) {
        if (!BLI_expr_pylike_is_using_param(expr, p)) {
          continue;
        }
        const int dependency = name_to_constraint[size_t(p)];
        if (parsed[size_t(dependency)] != nullptr && !evaluate(dependency)) {
          stack.pop_back();
          state[size_t(ci)] = 0;
          return false;
        }
      }
      double result = 0.0;
      if (BLI_expr_pylike_eval(expr, values.data(), int(values.size()), &result) != EXPR_PYLIKE_SUCCESS ||
          !std::isfinite(result) || std::fabs(result) > double(FLT_MAX))
      {
        stack.pop_back();
        state[size_t(ci)] = 0;
        return false;
      }
      sk->constraints[ci].value = float(result);
      values[size_t(constraint_to_param[size_t(ci)])] = result;
    }
    state[size_t(ci)] = 2;
    stack.pop_back();
    return true;
  };
  for (const int i : dimensions) {
    if (parsed[size_t(i)] != nullptr && !evaluate(i)) {
      free_parsed();
      return cycle_found ? fail_dynamic(std::move(cycle_path)) :
                           fail("Could not evaluate a dimension expression");
    }
  }
  free_parsed();
  return true;
}

inline double residual_cost(const std::vector<double> &r, double *r_max)
{
  double cost = 0.0;
  double m = 0.0;
  for (double v : r) {
    if (!std::isfinite(v)) {
      if (r_max != nullptr) {
        *r_max = 1.0e300;
      }
      return 1.0e300;
    }
    cost += v * v;
    m = std::max(m, std::fabs(v));
  }
  if (r_max != nullptr) {
    *r_max = m;
  }
  return cost;
}

inline bool solve_spd(std::vector<double> &A, std::vector<double> &b, int n)
{
  for (int k = 0; k < n; k++) {
    int piv = k;
    double best = std::fabs(A[size_t(k) * n + k]);
    for (int i = k + 1; i < n; i++) {
      const double v = std::fabs(A[size_t(i) * n + k]);
      if (v > best) {
        best = v;
        piv = i;
      }
    }
    if (!(best > 1.0e-14)) {
      for (int j = 0; j < n; j++) {
        A[size_t(k) * n + j] = 0.0;
      }
      A[size_t(k) * n + k] = 1.0;
      b[size_t(k)] = 0.0;
      continue;
    }
    if (piv != k) {
      for (int j = k; j < n; j++) {
        std::swap(A[size_t(k) * n + j], A[size_t(piv) * n + j]);
      }
      std::swap(b[size_t(k)], b[size_t(piv)]);
    }
    const double diag = A[size_t(k) * n + k];
    for (int i = k + 1; i < n; i++) {
      const double f = A[size_t(i) * n + k] / diag;
      A[size_t(i) * n + k] = 0.0;
      for (int j = k + 1; j < n; j++) {
        A[size_t(i) * n + j] -= f * A[size_t(k) * n + j];
      }
      b[size_t(i)] -= f * b[size_t(k)];
    }
  }
  for (int i = n - 1; i >= 0; i--) {
    double s = b[size_t(i)];
    for (int j = i + 1; j < n; j++) {
      s -= A[size_t(i) * n + j] * b[size_t(j)];
    }
    const double diag = A[size_t(i) * n + i];
    b[size_t(i)] = (std::fabs(diag) < 1.0e-14) ? 0.0 : s / diag;
    if (!std::isfinite(b[size_t(i)])) {
      return false;
    }
  }
  return true;
}

inline const char *fail_residual(double max_r)
{
  static char buf[160];
  std::snprintf(buf, sizeof(buf), "Sketch solver did not converge (max residual %.3g)", max_r);
  return buf;
}

inline void write_back(Sketch *sk, const Working &w)
{
  for (int i = 0; i < sk->points_num; i++) {
    sk->points[i].co[0] = float(w.x[size_t(i)]);
    sk->points[i].co[1] = float(w.y[size_t(i)]);
  }
  /* Z is not a solver variable, but rigid copies still inherit the seed's current lift. */
  for (int i = 0; i < sk->points_num; i++) {
    const int source = sk->points[i].pattern_source - 1;
    if (source < 0 || source >= sk->points_num || sk->points[i].pattern_copy <= 0) {
      continue;
    }
    const SketchPoint seed = sk->points[source];
    sk->points[i].flag = (sk->points[i].flag & ~SKETCH_POINT_3D) | (seed.flag & SKETCH_POINT_3D);
    sk->points[i]._pad = seed._pad;
    sk->points[i].weight = seed.weight;
  }
  for (int i = 0; i < sk->entities_num; i++) {
    SketchEntity &e = sk->entities[i];
    if (e.type == SKETCH_ENT_ARC || e.type == SKETCH_ENT_ELLIPSE || e.type == SKETCH_ENT_CONIC) {
      e.radius = float(w.rad[size_t(i)]);
    }
    if (e.type == SKETCH_ENT_ARC && e.p1 >= 0) {
      /* Changed only where a dimension holds the sweep or the length. */
      e.sweep = float(w.ry[size_t(i)]);
    }
    if (e.type == SKETCH_ENT_ELLIPSE) {
      e.sweep = float(w.ry[size_t(i)]);
      const float rot = float(w.rot[size_t(i)]);
      std::memcpy(&e._pad, &rot, sizeof(rot));
    }
  }
  for (const PatternRecord &pattern : w.patterns) {
    auto put_float = [&](const int index, const double value) {
      if (index >= 0 && index < sk->pattern_data_num) {
        const float stored = float(value);
        std::memcpy(sk->pattern_data + index, &stored, sizeof(stored));
      }
    };
    put_float(pattern.value_data_index, pattern.value);
    put_float(pattern.value_b_data_index, pattern.value_b);
    put_float(pattern.angle_data_index, pattern.angle);
    put_float(pattern.angle_b_data_index, pattern.angle_b);
  }
  for (int i = 0; i < sk->constraints_num && i < int(w.par0.size()); i++) {
    SketchConstraint &c = sk->constraints[i];
    if (contact_of(sk, c).kind == CONTACT_NONE) {
      continue;
    }
    contact_param_set(c, 0, w.par0[size_t(i)]);
    contact_param_set(c, 1, w.par1[size_t(i)]);
    c.flag |= SKETCH_CONS_PARAM_SET;
  }
}

inline bool sketch_var_free(int var, int n, const std::vector<char> &col_used)
{
  return var >= 0 && (var >= n || var >= int(col_used.size()) || col_used[size_t(var)] == 0);
}

inline void note_freedom(Sketch *sk, const Vars &vars, const std::vector<char> &col_used, SketchSolveInfo *info)
{
  const int n = vars.n;
  info->point_free.assign(size_t(std::max(sk->points_num, 0)), 0);
  info->entity_free.assign(size_t(std::max(sk->entities_num, 0)), 0);
  for (int i = 0; i < sk->points_num; i++) {
    if (sketch_var_free(vars.px[size_t(i)], n, col_used) ||
        sketch_var_free(vars.py[size_t(i)], n, col_used))
    {
      info->point_free[size_t(i)] = 1;
    }
  }
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    bool free = false;
    for (const int p : {e.p0, e.p1, e.p2}) {
      if (p >= 0 && p < sk->points_num && info->point_free[size_t(p)]) {
        free = true;
      }
    }
    if (sketch_var_free(vars.rad[size_t(i)], n, col_used) ||
        sketch_var_free(vars.ry[size_t(i)], n, col_used) ||
        sketch_var_free(vars.rot[size_t(i)], n, col_used))
    {
      free = true;
    }
    info->entity_free[size_t(i)] = free ? 1 : 0;
  }
}

inline void diagnose_sketch(Sketch *sk,
                           const Vars &vars,
                           const Working &work,
                           double scale,
                           double tol,
                           SketchSolveInfo *info)
{
  System sys;
  sys.scale = scale;
  if (!assemble(sk, vars, work, sys)) {
    info->dof = std::max(vars.n, 0);
    note_freedom(sk, vars, {}, info);
    return;
  }
  const int n = vars.n;
  const int m = int(sys.residual.size());
  info->equations = m;
  for (int i = 0; i < sk->constraints_num; i++) {
    sk->constraints[i].flag &= ~(SKETCH_CONS_REDUNDANT | SKETCH_CONS_CONFLICT);
  }
  std::vector<int> order(size_t(std::max(m, 0)));
  for (int i = 0; i < m; i++) {
    order[size_t(i)] = i;
  }
  std::vector<double> A = sys.jacobian;
  int rank = 0;
  const double pivot_tol = 1.0e-8 * std::max(scale, 1.0);
  std::vector<char> col_used(size_t(std::max(n, 0)), 0);
  if (n > 0 && m > 0) {
    for (int col = 0; col < n && rank < m; col++) {
      int best = rank;
      double bestv = std::fabs(A[size_t(order[size_t(best)]) * size_t(n) + size_t(col)]);
      for (int row = rank + 1; row < m; row++) {
        const double v = std::fabs(A[size_t(order[size_t(row)]) * size_t(n) + size_t(col)]);
        if (v > bestv) {
          bestv = v;
          best = row;
        }
      }
      if (!(bestv > pivot_tol)) {
        continue;
      }
      col_used[size_t(col)] = 1;
      std::swap(order[size_t(rank)], order[size_t(best)]);
      const int piv = order[size_t(rank)];
      const double diag = A[size_t(piv) * size_t(n) + size_t(col)];
      for (int row = rank + 1; row < m; row++) {
        const int r = order[size_t(row)];
        const double factor = A[size_t(r) * size_t(n) + size_t(col)] / diag;
        if (factor == 0.0) {
          continue;
        }
        for (int c = col; c < n; c++) {
          A[size_t(r) * size_t(n) + size_t(c)] -= factor * A[size_t(piv) * size_t(n) + size_t(c)];
        }
      }
      rank++;
    }
  }
  info->rank = rank;
  info->dof = std::max(n - rank, 0);
  std::vector<char> is_pivot(size_t(std::max(m, 0)), 0);
  for (int i = 0; i < rank; i++) {
    is_pivot[size_t(order[size_t(i)])] = 1;
  }
  std::vector<int> owned(size_t(std::max(sk->constraints_num, 0)), 0);
  std::vector<int> pivoted(size_t(std::max(sk->constraints_num, 0)), 0);
  std::vector<double> max_res(size_t(std::max(sk->constraints_num, 0)), 0.0);
  for (int row = 0; row < m; row++) {
    const int c = (row < int(sys.row_constraint.size())) ? sys.row_constraint[size_t(row)] : -1;
    if (c < 0 || c >= sk->constraints_num) {
      continue;
    }
    owned[size_t(c)]++;
    if (is_pivot[size_t(row)]) {
      pivoted[size_t(c)]++;
    }
    max_res[size_t(c)] = std::max(max_res[size_t(c)], std::fabs(sys.residual[size_t(row)]));
  }
  info->redundant_num = 0;
  info->conflict_num = 0;
  for (int c = 0; c < sk->constraints_num; c++) {
    if (owned[size_t(c)] == 0) {
      continue;
    }
    if (max_res[size_t(c)] > tol) {
      sk->constraints[c].flag |= SKETCH_CONS_CONFLICT;
      if (info->conflict_num < 16) {
        info->conflict[info->conflict_num++] = c;
      }
    }
    else if (pivoted[size_t(c)] == 0) {
      sk->constraints[c].flag |= SKETCH_CONS_REDUNDANT;
      if (info->redundant_num < 16) {
        info->redundant[info->redundant_num++] = c;
      }
    }
  }
  note_freedom(sk, vars, col_used, info);
}

}  // namespace sketch_detail

/** Column-pivot freedom and redundant or conflicting flags. Does not move geometry. */
inline void sketch_measure_freedom(Sketch *sk, SketchSolveInfo *info)
{
  SketchSolveInfo local;
  if (info == nullptr) {
    info = &local;
  }
  *info = SketchSolveInfo();
  if (sk == nullptr) {
    return;
  }
  sketch_detail::Vars vars;
  sketch_detail::build_vars(sk, vars);
  if (vars.n > 8192) {
    info->dof = vars.n;
    return;
  }
  sketch_detail::Working work;
  sketch_detail::capture(sk, work);
  std::vector<double> dof;
  sketch_detail::gather_dof(vars, work, dof);
  sketch_detail::apply_dof(sk, vars, dof, work);
  const double scale = sketch_detail::sketch_characteristic_scale(sk, work);
  /* The stored sketch is in floats, each value rounded on its own (an arc's sweep apart from its
   * end point): a solved constraint reads back a few float steps off, not to the solve's 1e-10. */
  const double tol = 1.0e-5 * std::max(scale, 1.0);
  sketch_detail::diagnose_sketch(sk, vars, work, scale, tol, info);
}

/**
 * The knots of chord-length through-point splines follow their points: each point sits at its
 * share of the length of the polygon through the points (of the closed polygon for a closed
 * spline). Updated before each solve from where the points are, together with the parameters of
 * the point-on-spline constraints that hold the points.
 * \return The largest change of a knot.
 */
inline float sketch_refresh_chord_knots(Sketch *sk)
{
  float moved = 0.0f;
  if (sk->knots == nullptr) {
    return moved;
  }
  auto put = [&](float &knot, float value) {
    moved = std::max(moved, std::fabs(knot - value));
    knot = value;
  };
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.type != SKETCH_ENT_SPLINE || (e.flag & (SKETCH_ENT_FIT | SKETCH_ENT_CHORD)) !=
                                           (SKETCH_ENT_FIT | SKETCH_ENT_CHORD) || e.p2 < 0)
    {
      continue;
    }
    const bool cyclic = (e.flag & SKETCH_ENT_CYCLIC) != 0;
    const int n_ctrl = e.p1;
    if (BKE_sketch_spline_order(e) != 4 || e.p0 < 0 || e.p0 + n_ctrl > sk->extra_pts_num ||
        e.p2 + (cyclic ? n_ctrl + 1 : n_ctrl + 4) > sk->knots_num)
    {
      continue;
    }
    /* The points in order along the curve: constraint index (-1 for an end) and point. */
    struct Through {
      float t;
      int cons;
      int point;
    };
    std::vector<Through> pts;
    if (!cyclic) {
      pts.push_back({0.0f, -1, sk->extra_pts[e.p0]});
      pts.push_back({1.0f, -1, sk->extra_pts[e.p0 + n_ctrl - 1]});
    }
    for (int c = 0; c < sk->constraints_num; c++) {
      const SketchConstraint &con = sk->constraints[c];
      int p = -1;
      if (con.type == SKETCH_CONS_SPLINE_POINT && con.entity_a == i &&
          sketch_detail::resolve_point(sk, con.entity_b, con.sub_b, &p))
      {
        pts.push_back({con.value, c, p});
      }
    }
    std::sort(pts.begin(), pts.end(), [](const Through &a, const Through &b) { return a.t < b.t; });
    const int m = int(pts.size());
    if (m != (cyclic ? n_ctrl : n_ctrl - 2) || m < 2) {
      continue;
    }
    std::vector<double> cum(size_t(m + 1), 0.0);
    for (int j = 1; j <= m; j++) {
      if (j == m && !cyclic) {
        break;
      }
      const SketchPoint &a = sk->points[pts[size_t(j - 1)].point];
      const SketchPoint &b = sk->points[pts[size_t(j % m)].point];
      cum[size_t(j)] = cum[size_t(j - 1)] + std::hypot(double(b.co[0] - a.co[0]), double(b.co[1] - a.co[1]));
    }
    const double total = cyclic ? cum[size_t(m)] : cum[size_t(m - 1)];
    if (!(total > 1.0e-12)) {
      continue;
    }
    float *knots = sk->knots + e.p2;
    if (cyclic) {
      for (int j = 0; j <= m; j++) {
        put(knots[j], float(cum[size_t(j)] / total));
      }
    }
    else {
      for (int k = 0; k < 4; k++) {
        knots[k] = 0.0f;
        knots[n_ctrl + k] = 1.0f;
      }
      for (int j = 1; j < m - 1; j++) {
        put(knots[3 + j], float(cum[size_t(j)] / total));
      }
    }
    for (int j = 0; j < m; j++) {
      if (pts[size_t(j)].cons >= 0) {
        sk->constraints[pts[size_t(j)].cons].value = float(cum[size_t(j)] / total);
      }
    }
  }
  return moved;
}

/**
 * How much each variable may move in a minimum-change step, squared: the step minimizes
 * sum (dx_i / w_i)^2. Lengths count as they are; angles (an ellipse's turn, an arc's sweep, a conic's
 * weight) as the arc they sweep at the size of the sketch; contact parameters are cheap, they only
 * say where on a curve something touches. \a point_weight scales a point's coordinates (1 when
 * empty): a small weight keeps a dragged point near where it is.
 */
inline void sketch_step_weights(const Sketch *sk,
                                const sketch_detail::Vars &vars,
                                double scale,
                                Span<double> point_weight,
                                std::vector<double> &r_w2)
{
  r_w2.assign(size_t(vars.n), 1.0);
  auto set = [&](int v, double w) {
    if (v >= 0) {
      r_w2[size_t(v)] = w * w;
    }
  };
  const double angle = 1.0 / std::max(scale, 1.0e-4);
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    set(vars.rot[size_t(i)], angle);
    if (e.type != SKETCH_ENT_ELLIPSE) {
      set(vars.ry[size_t(i)], angle);
    }
    if (e.type == SKETCH_ENT_CONIC) {
      set(vars.rad[size_t(i)], angle);
    }
  }
  for (size_t i = 0; i < vars.par0.size(); i++) {
    set(vars.par0[i], 10.0);
    set(vars.par1[i], 10.0);
  }
  for (size_t i = 0; i < vars.pattern_value.size(); i++) {
    set(vars.pattern_value[i], 10.0);
    set(vars.pattern_value_b[i], 10.0);
    set(vars.pattern_angle[i], angle);
    set(vars.pattern_angle_b[i], angle);
  }
  for (int i = 0; i < int(point_weight.size()) && i < sk->points_num; i++) {
    set(vars.px[size_t(i)], point_weight[i]);
    set(vars.py[size_t(i)], point_weight[i]);
  }
}

/**
 * Gauss-Newton with a minimum-change step: each step solves J dx = -r for the dx of
 * least weighted length, dx = W^2 J^T y with (J W^2 J^T) y = -r, damped on the diagonal so that
 * redundant rows do not make it singular. What no residual reaches gets no step, so a new value
 * moves only what it has to: a width change splits between the free sides, a radius grows about its
 * center. \return True when the residual is gone; \a work then holds the solution.
 */
inline bool sketch_min_norm_solve(const Sketch *sk,
                                  const sketch_detail::Vars &vars,
                                  sketch_detail::Working &work,
                                  sketch_detail::System &sys,
                                  std::vector<double> &dof,
                                  const std::vector<double> &w2,
                                  double tol,
                                  int *r_iter,
                                  double *r_max)
{
  using namespace sketch_detail;
  const int n = vars.n;
  double max_r = 0.0;
  double lambda = 1.0e-9;
  for (int iter = 0; iter < 100; iter++) {
    *r_iter = iter;
    if (!assemble(sk, vars, work, sys)) {
      return false;
    }
    const double cost = residual_cost(sys.residual, &max_r);
    *r_max = max_r;
    if (max_r <= tol) {
      return true;
    }
    const int m = int(sys.residual.size());
    /* Rows meet only where they share a column: build J W^2 J^T from the columns. */
    std::vector<std::vector<int>> col_rows(static_cast<size_t>(n));
    for (int k = 0; k < m; k++) {
      const double *row = sys.jacobian.data() + size_t(k) * size_t(n);
      for (int i = 0; i < n; i++) {
        if (row[i] != 0.0) {
          col_rows[size_t(i)].push_back(k);
        }
      }
    }
    std::vector<double> A(size_t(m) * size_t(m), 0.0);
    for (int i = 0; i < n; i++) {
      const std::vector<int> &rows = col_rows[size_t(i)];
      for (const int k : rows) {
        const double jk = sys.jacobian[size_t(k) * size_t(n) + size_t(i)] * w2[size_t(i)];
        for (const int l : rows) {
          A[size_t(k) * size_t(m) + size_t(l)] += jk * sys.jacobian[size_t(l) * size_t(n) + size_t(i)];
        }
      }
    }
    double diag_max = 0.0;
    for (int k = 0; k < m; k++) {
      diag_max = std::max(diag_max, A[size_t(k) * size_t(m) + size_t(k)]);
    }
    const double floor = std::max(diag_max, 1.0e-30) * 1.0e-12;
    bool accepted = false;
    while (!accepted && lambda < 1.0e6) {
      std::vector<double> Ad = A;
      std::vector<double> y(static_cast<size_t>(m));
      for (int k = 0; k < m; k++) {
        double &d = Ad[size_t(k) * size_t(m) + size_t(k)];
        d += lambda * std::max(d, floor) + floor;
        y[size_t(k)] = -sys.residual[size_t(k)];
      }
      if (!solve_spd(Ad, y, m)) {
        lambda *= 10.0;
        continue;
      }
      std::vector<double> step(size_t(n), 0.0);
      for (int i = 0; i < n; i++) {
        double s = 0.0;
        for (const int k : col_rows[size_t(i)]) {
          s += sys.jacobian[size_t(k) * size_t(n) + size_t(i)] * y[size_t(k)];
        }
        step[size_t(i)] = w2[size_t(i)] * s;
      }
      const std::vector<double> saved = dof;
      double alpha = 1.0;
      for (int ls = 0; ls < 12 && !accepted; ls++, alpha *= 0.5) {
        std::vector<double> trial(static_cast<size_t>(n));
        for (int i = 0; i < n; i++) {
          trial[size_t(i)] = saved[size_t(i)] + alpha * step[size_t(i)];
        }
        apply_dof(sk, vars, trial, work);
        clamp_radii(sk, vars, work, trial);
        System trial_sys;
        trial_sys.scale = sys.scale;
        if (!assemble(sk, vars, work, trial_sys)) {
          continue;
        }
        if (residual_cost(trial_sys.residual, nullptr) < cost) {
          gather_dof(vars, work, dof);
          accepted = true;
        }
      }
      if (!accepted) {
        apply_dof(sk, vars, saved, work);
        dof = saved;
        lambda *= 10.0;
      }
    }
    if (!accepted) {
      return false;
    }
    lambda = std::max(lambda * 0.3, 1.0e-12);
  }
  return false;
}

/** One solve with the knots of chord-length curves as they are when it starts. */
inline bool sketch_solve_pass(Sketch *sk, SketchSolveInfo *info, const char **r_err, Span<double> point_weight = {})
{
  sketch_refresh_chord_knots(sk);
  SketchSolveInfo local;
  if (info == nullptr) {
    info = &local;
  }
  *info = SketchSolveInfo();
  const char *invalid = sketch_detail::sketch_validate(sk);
  if (invalid != nullptr) {
    if (r_err != nullptr) {
      *r_err = invalid;
    }
    return false;
  }

  sketch_detail::Vars vars;
  sketch_detail::build_vars(sk, vars);
  if (vars.n > 8192) {
    if (r_err != nullptr) {
      *r_err = "Sketch has too many independent solver variables";
    }
    return false;
  }
  sketch_detail::Working work;
  sketch_detail::capture(sk, work);
  std::vector<double> dof;
  sketch_detail::gather_dof(vars, work, dof);
  sketch_detail::apply_dof(sk, vars, dof, work);
  sketch_detail::clamp_radii(sk, vars, work, dof);
  sketch_detail::gather_dof(vars, work, dof);
  sketch_detail::apply_dof(sk, vars, dof, work);

  sketch_detail::System sys;
  sys.scale = sketch_detail::sketch_characteristic_scale(sk, work);
  const double tol = 1.0e-10 * std::max(sys.scale, 1.0);
  if (!sketch_detail::assemble(sk, vars, work, sys)) {
    if (r_err != nullptr) {
      *r_err = work.patterns_valid ? "Sketch constraint does not match its entities" :
                                    "Array layout does not fit its path or has invalid inputs";
    }
    return false;
  }
  info->equations = int(sys.residual.size());
  double max_r = 0.0;
  double cost = sketch_detail::residual_cost(sys.residual, &max_r);
  info->max_residual = max_r;
  if (max_r <= tol) {
    info->converged = true;
    sketch_detail::diagnose_sketch(sk, vars, work, sys.scale, tol, info);
    sketch_detail::write_back(sk, work);
    return true;
  }
  if (vars.n == 0) {
    if (r_err != nullptr) {
      *r_err = sketch_detail::fail_residual(max_r);
    }
    return false;
  }

  /* The minimum-change steps first; from the start again with Levenberg-Marquardt when they do not
   * get there (a solve that has to swing far, where the linear step keeps overshooting). */
  bool converged = false;
  int iter = 0;
  {
    std::vector<double> w2;
    sketch_step_weights(sk, vars, sys.scale, point_weight, w2);
    const std::vector<double> start = dof;
    converged = sketch_min_norm_solve(sk, vars, work, sys, dof, w2, tol, &iter, &max_r);
    if (!converged) {
      dof = start;
      sketch_detail::apply_dof(sk, vars, dof, work);
      iter = 0;
    }
  }
  double lambda = 1.0e-3;
  for (; !converged && iter < 80; iter++) {
    if (!sketch_detail::assemble(sk, vars, work, sys)) {
      if (r_err != nullptr) {
        *r_err = work.patterns_valid ? "Sketch constraint does not match its entities" :
                                      "Array layout does not fit its path or has invalid inputs";
      }
      return false;
    }
    cost = sketch_detail::residual_cost(sys.residual, &max_r);
    info->max_residual = max_r;
    info->equations = int(sys.residual.size());
    if (max_r <= tol) {
      converged = true;
      break;
    }
    const int n = vars.n;
    const int m = int(sys.residual.size());
    std::vector<double> H(size_t(n) * size_t(n), 0.0);
    std::vector<double> g(size_t(n), 0.0);
    for (int k = 0; k < m; k++) {
      const double *row = sys.jacobian.data() + size_t(k) * size_t(n);
      const double rk = sys.residual[size_t(k)];
      for (int i = 0; i < n; i++) {
        if (row[i] == 0.0) {
          continue;
        }
        g[size_t(i)] += row[i] * rk;
        for (int j = 0; j < n; j++) {
          H[size_t(i) * size_t(n) + size_t(j)] += row[i] * row[j];
        }
      }
    }
    for (int i = 0; i < n; i++) {
      const double diag = H[size_t(i) * size_t(n) + size_t(i)];
      H[size_t(i) * size_t(n) + size_t(i)] = diag + lambda * std::max(diag, 1.0e-8);
      g[size_t(i)] = -g[size_t(i)];
    }
    if (!sketch_detail::solve_spd(H, g, n)) {
      lambda = std::min(lambda * 8.0, 1.0e12);
      if (lambda >= 1.0e12) {
        break;
      }
      continue;
    }
    double dx_max = 0.0;
    for (double d : g) {
      dx_max = std::max(dx_max, std::fabs(d));
    }
    if (dx_max < 1.0e-14 * std::max(sys.scale, 1.0)) {
      break;
    }

    const std::vector<double> saved = dof;
    bool accepted = false;
    double alpha = 1.0;
    for (int ls = 0; ls < 12; ls++) {
      std::vector<double> trial(size_t(n), 0.0);
      for (int i = 0; i < n; i++) {
        trial[size_t(i)] = saved[size_t(i)] + alpha * g[size_t(i)];
      }
      sketch_detail::apply_dof(sk, vars, trial, work);
      sketch_detail::clamp_radii(sk, vars, work, trial);
      sketch_detail::System trial_sys;
      trial_sys.scale = sys.scale;
      if (!sketch_detail::assemble(sk, vars, work, trial_sys)) {
        alpha *= 0.5;
        continue;
      }
      double trial_max = 0.0;
      const double trial_cost = sketch_detail::residual_cost(trial_sys.residual, &trial_max);
      if (trial_cost < cost) {
        dof = trial;
        sketch_detail::gather_dof(vars, work, dof);
        cost = trial_cost;
        max_r = trial_max;
        accepted = true;
        if (max_r <= tol) {
          converged = true;
        }
        break;
      }
      alpha *= 0.5;
    }
    if (!accepted) {
      sketch_detail::apply_dof(sk, vars, saved, work);
      dof = saved;
      lambda = std::min(lambda * 8.0, 1.0e12);
      if (lambda >= 1.0e12) {
        break;
      }
    }
    else {
      lambda = std::max(lambda * 0.3, 1.0e-10);
      if (converged) {
        iter++;
        break;
      }
    }
  }

  info->iterations = iter;
  info->max_residual = max_r;
  info->converged = converged || max_r <= tol;
  sketch_detail::diagnose_sketch(sk, vars, work, sys.scale, tol, info);
  /* A failed step must not relocate geometry. Accepted iterations live only in
   * the working copy; write them back after the residual is actually gone. */
  if (!info->converged) {
    if (r_err != nullptr) {
      *r_err = sketch_detail::fail_residual(max_r);
    }
    return false;
  }
  sketch_detail::write_back(sk, work);
  return true;
}

/**
 * Solve \a sk. The knots of a chord-length through-point curve follow its points but are fixed
 * during a solve: a solve that moved the points apart solves again with the knots they give, until
 * the knots hold (usually one or two passes, a G2 end that pulls on the points takes more), so the
 * curve that is stored is the curve that was solved.
 */
inline bool sketch_solve(Sketch *sk, SketchSolveInfo *info, const char **r_err, Span<double> point_weight = {})
{
  bool ok = sketch_solve_pass(sk, info, r_err, point_weight);
  for (int pass = 0; ok && pass < 30; pass++) {
    if (sketch_refresh_chord_knots(sk) < 1.0e-6f) {
      break;
    }
    ok = sketch_solve_pass(sk, info, r_err, point_weight);
  }
  return ok;
}

inline bool sketch_check_jacobian(Sketch *sk, std::string *err)
{
  const char *invalid = sketch_detail::sketch_validate(sk);
  if (invalid != nullptr) {
    if (err != nullptr) {
      *err = invalid;
    }
    return false;
  }
  sketch_detail::Vars vars;
  sketch_detail::build_vars(sk, vars);
  if (vars.n == 0) {
    return true;
  }
  sketch_detail::Working work;
  sketch_detail::capture(sk, work);
  std::vector<double> dof;
  sketch_detail::gather_dof(vars, work, dof);
  sketch_detail::apply_dof(sk, vars, dof, work);
  sketch_detail::System sys;
  sys.scale = sketch_detail::sketch_characteristic_scale(sk, work);
  if (!sketch_detail::assemble(sk, vars, work, sys)) {
    if (err != nullptr) {
      *err = "Sketch constraint does not match its entities";
    }
    return false;
  }
  const int n = vars.n;
  const int m = int(sys.residual.size());
  const double eps = 1.0e-6;
  for (int i = 0; i < n; i++) {
    const double old = dof[size_t(i)];
    dof[size_t(i)] = old + eps;
    sketch_detail::apply_dof(sk, vars, dof, work);
    sketch_detail::System plus;
    plus.scale = sys.scale;
    if (!sketch_detail::assemble(sk, vars, work, plus)) {
      if (err != nullptr) {
        *err = "Jacobian probe failed";
      }
      return false;
    }
    dof[size_t(i)] = old - eps;
    sketch_detail::apply_dof(sk, vars, dof, work);
    sketch_detail::System minus;
    minus.scale = sys.scale;
    if (!sketch_detail::assemble(sk, vars, work, minus)) {
      if (err != nullptr) {
        *err = "Jacobian probe failed";
      }
      return false;
    }
    dof[size_t(i)] = old;
    sketch_detail::apply_dof(sk, vars, dof, work);
    if (int(plus.residual.size()) != m || int(minus.residual.size()) != m) {
      if (err != nullptr) {
        *err = "Jacobian probe changed the equation count";
      }
      return false;
    }
    for (int k = 0; k < m; k++) {
      const double fd = (plus.residual[size_t(k)] - minus.residual[size_t(k)]) / (2.0 * eps);
      const double an = sys.jacobian[size_t(k) * size_t(n) + size_t(i)];
      const double diff = std::fabs(fd - an);
      const double denom = std::max(1.0, std::max(std::fabs(fd), std::fabs(an)));
      if (diff > 1.0e-4 && diff > 1.0e-3 * denom) {
        if (err != nullptr) {
          *err = "Jacobian mismatch at equation " + std::to_string(k) + " variable " +
                 std::to_string(i) + " analytic " + std::to_string(an) + " finite difference " +
                 std::to_string(fd);
        }
        return false;
      }
    }
  }
  return true;
}

inline bool sketch_parse(SketchBuf &buf, const char *text, int arc_resolution, std::string *err)
{
  const float basis_keep[4][4] = {{buf.sk.basis[0][0],
                                    buf.sk.basis[0][1],
                                    buf.sk.basis[0][2],
                                    buf.sk.basis[0][3]},
                                   {buf.sk.basis[1][0],
                                    buf.sk.basis[1][1],
                                    buf.sk.basis[1][2],
                                    buf.sk.basis[1][3]},
                                   {buf.sk.basis[2][0],
                                    buf.sk.basis[2][1],
                                    buf.sk.basis[2][2],
                                    buf.sk.basis[2][3]},
                                   {buf.sk.basis[3][0],
                                    buf.sk.basis[3][1],
                                    buf.sk.basis[3][2],
                                    buf.sk.basis[3][3]}};
  buf.clear_geometry();
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      buf.sk.basis[i][j] = basis_keep[i][j];
    }
  }
  buf.sk.preset = SKETCH_PRESET_CUSTOM;
  buf.sk.param_width = 0.0f;
  buf.sk.param_height = 0.0f;
  buf.sk.param_radius = 0.0f;
  buf.sk.arc_resolution = arc_resolution > 0 ? arc_resolution : 16;

  auto fail = [&](int line, const char *msg) -> bool {
    if (err != nullptr) {
      *err = "Sketch line " + std::to_string(line) + ": " + msg;
    }
    return false;
  };
  auto parse_int = [](const std::string &s, int *out) -> bool {
    char *end = nullptr;
    const long v = std::strtol(s.c_str(), &end, 10);
    if (end == s.c_str() || *end != '\0') {
      return false;
    }
    *out = int(v);
    return true;
  };
  auto parse_float = [](const std::string &s, double *out) -> bool {
    char *end = nullptr;
    const double v = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0' || !std::isfinite(v)) {
      return false;
    }
    *out = v;
    return true;
  };
  auto parse_sub = [](const std::string &s, int *out) -> bool {
    if (s == "p0") {
      *out = SKETCH_SUB_P0;
    }
    else if (s == "p1") {
      *out = SKETCH_SUB_P1;
    }
    else if (s == "p2") {
      *out = SKETCH_SUB_P2;
    }
    else if (s == "radius") {
      *out = SKETCH_SUB_RADIUS;
    }
    else if (s == "body") {
      *out = SKETCH_SUB_BODY;
    }
    else {
      return false;
    }
    return true;
  };

  const std::string all = text != nullptr ? text : "";
  int line_no = 0;
  size_t pos = 0;
  while (pos <= all.size()) {
    size_t end = all.find('\n', pos);
    if (end == std::string::npos) {
      end = all.size();
    }
    std::string line = all.substr(pos, end - pos);
    const bool last = end == all.size();
    pos = end + 1;
    line_no++;
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    const size_t hash = line.find('#');
    if (hash != std::string::npos) {
      line.resize(hash);
    }
    std::istringstream ss(line);
    std::vector<std::string> tok;
    std::string word;
    while (ss >> word) {
      tok.push_back(word);
    }
    if (tok.empty()) {
      if (last) {
        break;
      }
      continue;
    }
    const std::string cmd = tok[0];
    if (cmd == "resolution") {
      if (tok.size() != 2) {
        return fail(line_no, "expected a sample count");
      }
      int n = 0;
      if (!parse_int(tok[1], &n) || n < 4 || n > 256) {
        return fail(line_no, "resolution must be from 4 to 256");
      }
      buf.sk.arc_resolution = n;
    }
    else if (cmd == "point") {
      if (tok.size() < 3) {
        return fail(line_no, "expected x y");
      }
      double x = 0.0;
      double y = 0.0;
      double z = 0.0;
      if (!parse_float(tok[1], &x) || !parse_float(tok[2], &y)) {
        return fail(line_no, "expected numeric coordinates");
      }
      /* `point x y z` lifts the point off the sketch plane. Flags still follow the numbers. */
      size_t flag_at = 3;
      if (tok.size() >= 4 && parse_float(tok[3], &z)) {
        flag_at = 4;
      }
      int flag = 0;
      for (size_t t = flag_at; t < tok.size(); t++) {
        if (tok[t] == "fixed") {
          flag |= SKETCH_POINT_FIXED;
        }
        else if (tok[t] == "lockx") {
          flag |= SKETCH_POINT_LOCK_X;
        }
        else if (tok[t] == "locky") {
          flag |= SKETCH_POINT_LOCK_Y;
        }
        else {
          return fail(line_no, "unknown point flag");
        }
      }
      const int added = buf.add_point(float(x), float(y), flag);
      if (std::fabs(z) > 1.0e-8) {
        SketchPoint &p = buf.points[size_t(added)];
        p.flag |= SKETCH_POINT_3D;
        const float lift = float(z);
        std::memcpy(&p._pad, &lift, sizeof(lift));
      }
    }
    else if (cmd == "line" || cmd == "arc" || cmd == "circle" || cmd == "vertex") {
      int flag = 0;
      bool radius_fixed = false;
      while (tok.size() > 1) {
        const std::string &tail = tok.back();
        if (tail == "construct") {
          flag |= SKETCH_ENT_CONSTRUCTION;
          tok.pop_back();
        }
        else if (tail == "fixed" && cmd == "circle") {
          radius_fixed = true;
          tok.pop_back();
        }
        else {
          break;
        }
      }
      if (radius_fixed) {
        flag |= SKETCH_ENT_RADIUS_FIXED;
      }
      if (cmd == "line") {
        if (tok.size() != 3) {
          return fail(line_no, "expected two point indexes");
        }
        int p0 = 0;
        int p1 = 0;
        if (!parse_int(tok[1], &p0) || !parse_int(tok[2], &p1)) {
          return fail(line_no, "expected point indexes");
        }
        if (p0 < 0 || p1 < 0 || p0 >= int(buf.points.size()) || p1 >= int(buf.points.size())) {
          return fail(line_no, "point index is out of range");
        }
        buf.add_line(p0, p1, flag);
      }
      else if (cmd == "arc") {
        if (tok.size() != 5) {
          return fail(line_no, "expected center start end sweep_degrees");
        }
        int c = 0, s = 0, e = 0;
        double deg = 0.0;
        if (!parse_int(tok[1], &c) || !parse_int(tok[2], &s) || !parse_int(tok[3], &e) ||
            !parse_float(tok[4], &deg))
        {
          return fail(line_no, "expected center start end sweep_degrees");
        }
        if (c < 0 || s < 0 || e < 0 || c >= int(buf.points.size()) || s >= int(buf.points.size()) ||
            e >= int(buf.points.size()))
        {
          return fail(line_no, "point index is out of range");
        }
        buf.add_arc(c, s, e, float(deg * sketch_pi / 180.0), 0.0f, flag);
      }
      else if (cmd == "circle") {
        if (tok.size() != 3) {
          return fail(line_no, "expected center radius");
        }
        int c = 0;
        double radius = 0.0;
        if (!parse_int(tok[1], &c) || !parse_float(tok[2], &radius)) {
          return fail(line_no, "expected center radius");
        }
        if (c < 0 || c >= int(buf.points.size())) {
          return fail(line_no, "point index is out of range");
        }
        if (!(radius > 0.0)) {
          return fail(line_no, "radius must be positive");
        }
        buf.add_circle(c, float(radius), flag);
      }
      else {
        if (tok.size() != 2) {
          return fail(line_no, "expected a point index");
        }
        int p = 0;
        if (!parse_int(tok[1], &p) || p < 0 || p >= int(buf.points.size())) {
          return fail(line_no, "point index is out of range");
        }
        buf.add_point_entity(p, flag);
      }
    }
    else if (cmd == "distance" || cmd == "coincident") {
      if (tok.size() != 6 && !(cmd == "coincident" && tok.size() == 5)) {
        return fail(line_no, "expected entity sub entity sub value");
      }
      int a = 0, b = 0, sa = 0, sb = 0;
      if (!parse_int(tok[1], &a) || !parse_sub(tok[2], &sa) || !parse_int(tok[3], &b) ||
          !parse_sub(tok[4], &sb))
      {
        return fail(line_no, "expected entity sub entity sub");
      }
      double value = 0.0;
      if (cmd == "distance") {
        if (tok.size() != 6 || !parse_float(tok[5], &value)) {
          return fail(line_no, "expected a distance value");
        }
      }
      if (a < 0 || b < 0 || a >= int(buf.entities.size()) || b >= int(buf.entities.size())) {
        return fail(line_no, "entity index is out of range");
      }
      buf.add_constraint(cmd == "distance" ? SKETCH_CONS_DISTANCE : SKETCH_CONS_COINCIDENT,
                         a,
                         b,
                         sa,
                         sb,
                         float(value),
                         0);
    }
    else if (cmd == "angle") {
      if (tok.size() != 4) {
        return fail(line_no, "expected entity entity_or_x degrees");
      }
      int a = 0;
      double deg = 0.0;
      if (!parse_int(tok[1], &a) || !parse_float(tok[3], &deg)) {
        return fail(line_no, "expected entity entity_or_x degrees");
      }
      int b = -1;
      if (tok[2] != "x" && !parse_int(tok[2], &b)) {
        return fail(line_no, "expected an entity index or x");
      }
      if (a < 0 || a >= int(buf.entities.size()) ||
          (b >= 0 && b >= int(buf.entities.size())))
      {
        return fail(line_no, "entity index is out of range");
      }
      buf.add_constraint(
          SKETCH_CONS_ANGLE, a, b, 0, 0, float(deg * sketch_pi / 180.0), 0);
    }
    else if (cmd == "tangent") {
      if (tok.size() < 3 || tok.size() > 4) {
        return fail(line_no, "expected two entities");
      }
      int a = 0, b = 0;
      if (!parse_int(tok[1], &a) || !parse_int(tok[2], &b)) {
        return fail(line_no, "expected two entities");
      }
      int flag = 0;
      if (tok.size() == 4) {
        if (tok[3] != "internal") {
          return fail(line_no, "expected internal");
        }
        flag = SKETCH_CONS_TANGENT_INTERNAL;
      }
      if (a < 0 || b < 0 || a >= int(buf.entities.size()) || b >= int(buf.entities.size())) {
        return fail(line_no, "entity index is out of range");
      }
      buf.add_constraint(SKETCH_CONS_TANGENT, a, b, 0, 0, 0.0f, flag);
    }
    else if (cmd == "concentric" || cmd == "equal") {
      if (tok.size() != 3) {
        return fail(line_no, "expected two entities");
      }
      int a = 0, b = 0;
      if (!parse_int(tok[1], &a) || !parse_int(tok[2], &b)) {
        return fail(line_no, "expected two entities");
      }
      if (a < 0 || b < 0 || a >= int(buf.entities.size()) || b >= int(buf.entities.size())) {
        return fail(line_no, "entity index is out of range");
      }
      buf.add_constraint(cmd == "concentric" ? SKETCH_CONS_CONCENTRIC : SKETCH_CONS_EQUAL,
                         a,
                         b,
                         0,
                         0,
                         0.0f,
                         0);
    }
    else if (cmd == "horizontal" || cmd == "vertical") {
      if (tok.size() != 2) {
        return fail(line_no, "expected a line entity");
      }
      int a = 0;
      if (!parse_int(tok[1], &a) || a < 0 || a >= int(buf.entities.size())) {
        return fail(line_no, "entity index is out of range");
      }
      buf.add_constraint(cmd == "horizontal" ? SKETCH_CONS_HORIZONTAL : SKETCH_CONS_VERTICAL,
                         a,
                         -1,
                         0,
                         0,
                         0.0f,
                         0);
    }
    else if (cmd == "parallel" || cmd == "perpendicular" || cmd == "midpoint") {
      if (tok.size() != 3) {
        return fail(line_no, "expected two entities");
      }
      int a = 0, b = 0;
      if (!parse_int(tok[1], &a) || !parse_int(tok[2], &b) || a < 0 || b < 0 ||
          a >= int(buf.entities.size()) || b >= int(buf.entities.size()))
      {
        return fail(line_no, "entity index is out of range");
      }
      const int type = (cmd == "parallel") ? SKETCH_CONS_PARALLEL :
                       (cmd == "perpendicular") ? SKETCH_CONS_PERPENDICULAR :
                                                  SKETCH_CONS_MIDPOINT;
      buf.add_constraint(type, a, b, SKETCH_SUB_P0, SKETCH_SUB_P0, 0.0f, 0);
    }
    else if (cmd == "symmetric") {
      if (tok.size() != 4) {
        return fail(line_no, "expected point point line");
      }
      int a = 0, b = 0, line = 0;
      if (!parse_int(tok[1], &a) || !parse_int(tok[2], &b) || !parse_int(tok[3], &line)) {
        return fail(line_no, "expected point point line");
      }
      const int id = buf.add_constraint(
          SKETCH_CONS_SYMMETRIC, a, b, SKETCH_SUB_P0, SKETCH_SUB_P0, 0.0f, 0);
      buf.constraints[size_t(id)]._pad = line;
      buf.sync();
    }
    else if (cmd == "rotate" || cmd == "translate") {
      /* rotate point point center degrees; translate point point line. */
      const bool rotate = cmd == "rotate";
      if (tok.size() != (rotate ? 5u : 4u)) {
        return fail(line_no, rotate ? "expected point point center degrees" : "expected point point line");
      }
      int a = 0, b = 0, by = 0;
      double degrees = 0.0;
      if (!parse_int(tok[1], &a) || !parse_int(tok[2], &b) || !parse_int(tok[3], &by) ||
          (rotate && !parse_float(tok[4], &degrees)))
      {
        return fail(line_no, rotate ? "expected point point center degrees" : "expected point point line");
      }
      if (a < 0 || b < 0 || by < 0 || a >= int(buf.entities.size()) || b >= int(buf.entities.size()) ||
          by >= int(buf.entities.size()))
      {
        return fail(line_no, "entity index is out of range");
      }
      const int id = buf.add_constraint(rotate ? SKETCH_CONS_POINT_ROTATE : SKETCH_CONS_POINT_TRANSLATE,
                                        a,
                                        b,
                                        SKETCH_SUB_P0,
                                        SKETCH_SUB_P0,
                                        float(degrees * sketch_pi / 180.0),
                                        0);
      buf.constraints[size_t(id)]._pad = by;
      buf.sync();
    }
    else if (cmd == "mirror" || cmd == "array" || cmd == "polar") {
      if (tok.size() < 3) {
        return fail(line_no, "expected a seed and a reference");
      }
      int a = 0, b = 0;
      if (!parse_int(tok[1], &a) || !parse_int(tok[2], &b)) {
        return fail(line_no, "expected entity indexes");
      }
      double value = 0.0;
      int count = 2;
      if (cmd != "mirror") {
        if (tok.size() < 5 || !parse_float(tok[3], &value) || !parse_int(tok[4], &count)) {
          return fail(line_no, "expected seed reference value count");
        }
      }
      const int type = (cmd == "mirror") ? SKETCH_CONS_MIRROR :
                       (cmd == "array")  ? SKETCH_CONS_ARRAY_LINEAR :
                                           SKETCH_CONS_ARRAY_POLAR;
      const int id = buf.add_constraint(type, a, b, 0, 0, float(value), 0);
      buf.constraints[size_t(id)]._pad = count;
      buf.sync();
    }
    else if (cmd == "ellipse" && (tok.size() == 5 || tok.size() == 7)) {
      /* ellipse center rx ry rotation_degrees [start end] */
      int c = 0, s = -1, e = -1;
      double rx = 0.0, ry = 0.0, deg = 0.0;
      if (!parse_int(tok[1], &c) || !parse_float(tok[2], &rx) || !parse_float(tok[3], &ry) ||
          !parse_float(tok[4], &deg) || (tok.size() == 7 && (!parse_int(tok[5], &s) || !parse_int(tok[6], &e))))
      {
        return fail(line_no, "expected center rx ry rotation [start end]");
      }
      const int np = int(buf.points.size());
      if (c < 0 || c >= np || s >= np || e >= np || !(rx > 0.0) || !(ry > 0.0)) {
        return fail(line_no, "ellipse needs a center point and two positive radii");
      }
      SketchEntity ent{};
      ent.type = SKETCH_ENT_ELLIPSE;
      ent.flag = SKETCH_ENT_RY_FIXED | SKETCH_ENT_ROT_FIXED | SKETCH_ENT_RADIUS_FIXED;
      ent.p0 = c;
      ent.p1 = s;
      ent.p2 = e;
      ent.radius = float(rx);
      ent.sweep = float(ry);
      const float rot = float(deg * sketch_pi / 180.0);
      std::memcpy(&ent._pad, &rot, sizeof(rot));
      buf.entities.push_back(ent);
      buf.sync();
    }
    else if ((cmd == "spline" || cmd == "cspline") && tok.size() >= 4) {
      /* spline order p0 p1 ...: control points; cspline is closed. */
      int order = 0;
      if (!parse_int(tok[1], &order) || order < 2 || order > 8) {
        return fail(line_no, "expected an order from 2 to 8, then point indexes");
      }
      std::vector<int> ids;
      for (size_t t = 2; t < tok.size(); t++) {
        int p = 0;
        if (!parse_int(tok[t], &p) || p < 0 || p >= int(buf.points.size())) {
          return fail(line_no, "point index is out of range");
        }
        ids.push_back(p);
      }
      if (int(ids.size()) < order) {
        return fail(line_no, "a spline needs at least as many points as its order");
      }
      SketchEntity ent{};
      ent.type = SKETCH_ENT_SPLINE;
      ent.flag = (cmd == "cspline") ? SKETCH_ENT_CYCLIC : 0;
      ent.p0 = int(buf.extra_pts.size());
      ent.p1 = int(ids.size());
      ent.p2 = -1;
      ent._pad = order;
      buf.extra_pts.insert(buf.extra_pts.end(), ids.begin(), ids.end());
      buf.entities.push_back(ent);
      buf.sync();
    }
    else if (cmd == "ellipse" || cmd == "conic" || cmd == "spline") {
      return fail(line_no, "use the ellipse, conic, or spline entity builders");
    }
    else {
      return fail(line_no, "unknown command");
    }
    if (last) {
      break;
    }
  }
  buf.sync();
  return true;
}

inline bool sketch_near(double a, double b, double tol, const char *what, std::string *err)
{
  if (std::fabs(a - b) <= tol) {
    return true;
  }
  if (err != nullptr) {
    *err = std::string(what) + " expected " + std::to_string(b) + " got " + std::to_string(a);
  }
  return false;
}

inline bool sketch_solve_matches(SketchBuf buf,
                                 const std::vector<SketchPoint> &expect_pts,
                                 const std::vector<float> &expect_rad,
                                 const char *name,
                                 std::string *err)
{
  buf.sync();
  if (!sketch_check_jacobian(&buf.sk, err)) {
    if (err != nullptr) {
      *err = std::string(name) + " " + *err;
    }
    return false;
  }
  for (SketchPoint &p : buf.points) {
    if ((p.flag & SKETCH_POINT_LOCK_X) == 0) {
      p.co[0] += 0.02f;
    }
    if ((p.flag & SKETCH_POINT_LOCK_Y) == 0) {
      p.co[1] -= 0.015f;
    }
  }
  for (SketchEntity &e : buf.entities) {
    if (e.type == SKETCH_ENT_ARC && (e.flag & SKETCH_ENT_RADIUS_FIXED) == 0) {
      e.radius *= 1.1f;
    }
  }
  buf.sync();
  if (!sketch_check_jacobian(&buf.sk, err)) {
    if (err != nullptr) {
      *err = std::string(name) + " perturbed " + *err;
    }
    return false;
  }
  SketchSolveInfo info;
  const char *serr = nullptr;
  if (!sketch_solve(&buf.sk, &info, &serr)) {
    if (err != nullptr) {
      *err = std::string(name) + ": " + (serr != nullptr ? serr : "solve failed");
    }
    return false;
  }
  for (int i = 0; i < int(expect_pts.size()); i++) {
    if (!sketch_near(buf.points[size_t(i)].co[0], expect_pts[size_t(i)].co[0], 1.0e-4, name, err)) {
      return false;
    }
    if (!sketch_near(buf.points[size_t(i)].co[1], expect_pts[size_t(i)].co[1], 1.0e-4, name, err)) {
      return false;
    }
  }
  for (int i = 0; i < int(expect_rad.size()); i++) {
    if (buf.entities[size_t(i)].type != SKETCH_ENT_ARC) {
      continue;
    }
    if (!sketch_near(buf.entities[size_t(i)].radius, expect_rad[size_t(i)], 1.0e-4, name, err)) {
      return false;
    }
  }
  return true;
}

#include "sketch_pattern.hh"

/** Contact constraints: a point on a spline, a line tangent to an ellipse, an ellipse and a circle
 * tangent, a line perpendicular to a spline. */
inline bool sketch_contact_selftest(std::string *err)
{
  auto fail = [&](const std::string &what) {
    if (err != nullptr) {
      *err = "contact: " + what;
    }
    return false;
  };
  auto solve = [&](SketchBuf &buf, const char *what) {
    buf.sync();
    std::string jerr;
    if (!sketch_check_jacobian(&buf.sk, &jerr)) {
      return fail(std::string(what) + " jacobian: " + jerr);
    }
    const char *serr = nullptr;
    if (!sketch_solve(&buf.sk, nullptr, &serr)) {
      return fail(std::string(what) + ": " + (serr ? serr : "no solve"));
    }
    return true;
  };
  auto curve_of = [&](SketchBuf &buf, int ent) {
    SketchCurve c;
    BKE_sketch_curve_build(&buf.sk, ent, c);
    return c;
  };
  for (const bool line_reversed : {false, true}) {
    for (const bool at_arc_end : {false, true}) {
      SketchBuf buf;
      std::string perr;
      const std::string text =
          "point 0 0 fixed\npoint 0 1\npoint 1 0\npoint 2 1.2\n" +
          std::string(at_arc_end ? "arc 0 2 1 90\n" : "arc 0 1 2 -90\n") +
          (line_reversed ? "line 3 1" : "line 1 3");
      if (!sketch_parse(buf, text.c_str(), 16, &perr)) {
        return fail("parse shared endpoint tangent: " + perr);
      }
      buf.add_constraint(SKETCH_CONS_TANGENT, 1, 0, 0, 0, 0.0f, 0);
      if (!solve(buf, "shared endpoint tangent")) {
        return false;
      }
      SketchSolveInfo info;
      sketch_measure_freedom(&buf.sk, &info);
      if (info.redundant_num || info.conflict_num) {
        return fail("shared endpoint tangent lost rank");
      }
      const double2 radius = double2(buf.points[1].co) - double2(buf.points[0].co);
      const double2 line = double2(buf.points[3].co) - double2(buf.points[1].co);
      if (std::abs(math::dot(math::normalize(radius), math::normalize(line))) > 1.0e-5) {
        return fail("shared endpoint tangent changed direction");
      }
    }
  }
  {
    /* A free point pulled onto a fixed spline. */
    SketchBuf buf;
    std::string perr;
    if (!sketch_parse(buf,
                      "point 0 0 fixed\npoint 1 2 fixed\npoint 2 -1 fixed\npoint 3 1 fixed\n"
                      "point 1.5 1.5\nvertex 4\nspline 4 0 1 2 3",
                      16,
                      &perr))
    {
      return fail("parse spline: " + perr);
    }
    const int spline = int(buf.entities.size()) - 1;
    const int pent = spline - 1;
    buf.add_constraint(SKETCH_CONS_COINCIDENT, pent, spline, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, 0);
    if (!solve(buf, "point on spline")) {
      return false;
    }
    const SketchCurve c = curve_of(buf, spline);
    const double2 p(buf.points[4].co[0], buf.points[4].co[1]);
    if (BKE_sketch_curve_closest(c, p, false, nullptr) > 1.0e-5) {
      return fail("point is not on the spline");
    }
    if (!(buf.constraints.back().flag & SKETCH_CONS_PARAM_SET)) {
      return fail("contact parameter not kept");
    }
  }
  {
    /* A line from a fixed point, tangent to a fixed ellipse. */
    SketchBuf buf;
    std::string perr;
    if (!sketch_parse(buf, "point 0 0 fixed\npoint -4 2.5 fixed\npoint 1 1.2\nellipse 0 2 1 20\nline 1 2", 16, &perr))
    {
      return fail("parse ellipse: " + perr);
    }
    buf.add_constraint(SKETCH_CONS_TANGENT, 1, 0, 0, 0, 0.0f, 0);
    if (!solve(buf, "line tangent to ellipse")) {
      return false;
    }
    const SketchCurve e = curve_of(buf, 0);
    const double t = double(buf.constraints.back().value);
    const double2 q = e.eval(t);
    const double2 a(buf.points[1].co[0], buf.points[1].co[1]), b(buf.points[2].co[0], buf.points[2].co[1]);
    const double2 d = math::normalize(b - a);
    if (std::fabs(d.x * (q.y - a.y) - d.y * (q.x - a.x)) > 1.0e-5 ||
        std::fabs(d.x * e.tangent(t).y - d.y * e.tangent(t).x) > 1.0e-5)
    {
      return fail("line does not touch the ellipse");
    }
  }
  {
    /* A circle of free radius around a fixed center, tangent to a fixed ellipse. */
    SketchBuf buf;
    std::string perr;
    if (!sketch_parse(buf, "point 0 0 fixed\npoint 3.5 0.5 fixed\nellipse 0 2 1 0\ncircle 1 0.6", 16, &perr)) {
      return fail("parse circle: " + perr);
    }
    buf.add_constraint(SKETCH_CONS_TANGENT, 0, 1, 0, 0, 0.0f, 0);
    if (!solve(buf, "circle tangent to ellipse")) {
      return false;
    }
    const SketchCurve e = curve_of(buf, 0);
    const SketchCurve c = curve_of(buf, 1);
    double t = 0.0;
    const double gap = BKE_sketch_curve_closest(e, c.c, false, &t);
    if (std::fabs(gap - c.rx) > 1.0e-5) {
      return fail("circle does not touch the ellipse");
    }
  }
  {
    /* A line from a fixed point, perpendicular to a fixed spline where it meets it. */
    SketchBuf buf;
    std::string perr;
    if (!sketch_parse(buf,
                      "point 0 0 fixed\npoint 1 2 fixed\npoint 2 -1 fixed\npoint 3 1 fixed\n"
                      "point 1.5 3 fixed\npoint 1.4 0.5\nspline 4 0 1 2 3\nline 4 5",
                      16,
                      &perr))
    {
      return fail("parse perpendicular: " + perr);
    }
    buf.add_constraint(SKETCH_CONS_PERPENDICULAR, 1, 0, 0, 0, 0.0f, 0);
    if (!solve(buf, "line perpendicular to spline")) {
      return false;
    }
    const SketchCurve s = curve_of(buf, 0);
    const double t = double(buf.constraints.back().value);
    const double2 q = s.eval(t);
    const double2 a(buf.points[4].co[0], buf.points[4].co[1]), b(buf.points[5].co[0], buf.points[5].co[1]);
    const double2 d = math::normalize(b - a);
    if (std::fabs(d.x * (q.y - a.y) - d.y * (q.x - a.x)) > 1.0e-5 || std::fabs(math::dot(d, s.tangent(t))) > 1.0e-5) {
      return fail("line is not perpendicular to the spline");
    }
  }
  {
    /* A degree-7 spline whose end meets a cubic's start, held tangent there: a full rank row. */
    SketchBuf buf;
    std::string perr;
    if (!sketch_parse(buf,
                      "point 0 0 fixed\npoint 0.3 0 \npoint 0.6 0\npoint 0.9 0\npoint 1.1 1.2\npoint 1.3 0.8\n"
                      "point 1.45 0.6\npoint 1.6 0.4\npoint 2.0 -0.1\npoint 2.3 0.5\npoint 2.6 0.1\n"
                      "spline 8 0 1 2 3 4 5 6 7\nspline 4 7 8 9 10",
                      16,
                      &perr))
    {
      return fail("parse G3: " + perr);
    }
    buf.add_constraint(SKETCH_CONS_TANGENT, 0, 1, SKETCH_SUB_P1, SKETCH_SUB_P0, 0.0f, 0);
    if (!solve(buf, "degree 7 end tangent")) {
      return false;
    }
    SketchSolveInfo info;
    sketch_measure_freedom(&buf.sk, &info);
    if (info.redundant_num != 0) {
      char msg[128];
      std::snprintf(msg, sizeof(msg), "degree 7 end tangent flagged redundant (rank %d of %d rows)", info.rank, info.equations);
      return fail(msg);
    }
  }
  /* A free point at a distance from a fixed ellipse, then from a fixed spline: the point slides to
   * that distance along the normal. */
  for (const bool on_spline : {false, true}) {
    SketchBuf buf;
    std::string perr;
    const char *text = on_spline ? "point 0 0 fixed\npoint 1 2 fixed\npoint 2 -1 fixed\npoint 3 1 fixed\n"
                                   "point 1.5 1.6\nvertex 4\nspline 4 0 1 2 3" :
                                   "point 0 0 fixed\npoint 2.6 0.3\nvertex 1\nellipse 0 2 1 20";
    if (!sketch_parse(buf, text, 16, &perr)) {
      return fail("parse distance: " + perr);
    }
    const int curve = int(buf.entities.size()) - 1;
    const int pent = curve - 1;
    const int pt = buf.entities[size_t(pent)].p0;
    const double want = on_spline ? -0.4 : 0.35;
    buf.add_constraint(SKETCH_CONS_DISTANCE, pent, curve, SKETCH_SUB_P0, SKETCH_SUB_BODY, float(want), 0);
    if (!solve(buf, on_spline ? "point to spline distance" : "point to ellipse distance")) {
      return false;
    }
    double got = 0.0;
    if (!sketch_detail::sketch_point_curve_distance(&buf.sk, pt, curve, &got) || std::fabs(got - want) > 1.0e-4) {
      return fail(std::string(on_spline ? "spline" : "ellipse") + " distance is " + std::to_string(got));
    }
    if (std::fabs(double(buf.constraints.back().value) - want) > 1.0e-6) {
      return fail("the distance lost its value to the foot parameter");
    }
  }
  /* The start of a spline whose second control point is free, turned to 30 degrees. */
  {
    SketchBuf buf;
    std::string perr;
    if (!sketch_parse(buf, "point 0 0 fixed\npoint 1 0.2\npoint 2 1 fixed\npoint 3 0 fixed\nspline 4 0 1 2 3", 16, &perr)) {
      return fail("parse end angle: " + perr);
    }
    const double want = sketch_pi / 6.0;
    buf.add_constraint(SKETCH_CONS_ANGLE, 0, -1, SKETCH_SUB_P0, 0, float(want), 0);
    if (!solve(buf, "spline end angle")) {
      return false;
    }
    const SketchCurve s = curve_of(buf, 0);
    const double2 d = s.tangent(s.t0);
    if (std::fabs(std::atan2(d.y, d.x) - want) > 1.0e-4) {
      return fail("spline end angle is " + std::to_string(std::atan2(d.y, d.x)));
    }
  }
  /* The rho of a conic with fixed ends and shoulder: only its weight moves. */
  {
    SketchBuf buf;
    buf.add_point(0.0f, 0.0f, SKETCH_POINT_FIXED);
    buf.add_point(2.0f, 0.0f, SKETCH_POINT_FIXED);
    buf.add_point(1.0f, 1.0f, SKETCH_POINT_FIXED);
    SketchEntity ent{};
    ent.type = SKETCH_ENT_CONIC;
    ent.p0 = 0;
    ent.p1 = 1;
    ent.p2 = 2;
    ent.radius = 1.0f;
    buf.entities.push_back(ent);
    buf.sync();
    buf.add_constraint(SKETCH_CONS_RATIO, 0, 0, 0, 0, 0.7f, 0);
    if (!solve(buf, "conic rho")) {
      return false;
    }
    const double w = buf.entities[0].radius;
    if (std::fabs(w / (1.0 + w) - 0.7) > 1.0e-5) {
      return fail("conic rho is " + std::to_string(w / (1.0 + w)));
    }
  }
  /* G2 anywhere: the curvature of one curve's end equals the other's where they meet. */
  auto g2_gap = [&](SketchBuf &buf, int a, bool a_end, int b, double *r_gap, double *r_turn, double *r_k) {
    const SketchCurve ca = curve_of(buf, a), cb = curve_of(buf, b);
    double2 p, d1, d2, q, e1, e2;
    ca.derivs(a_end ? ca.t1 : ca.t0, p, d1, d2);
    double tb = 0.0;
    *r_gap = BKE_sketch_curve_closest(cb, p, false, &tb);
    cb.derivs(tb, q, e1, e2);
    double ka = 0.0, kb = 0.0;
    sketch_detail::contact_curvature(d1, d2, &ka);
    sketch_detail::contact_curvature(e1, e2, &kb);
    const double sense = math::dot(d1, e1) < 0.0 ? -1.0 : 1.0;
    *r_turn = std::fabs(d1.x * e1.y - d1.y * e1.x) / (math::length(d1) * math::length(e1));
    *r_k = std::fabs(ka - sense * kb) / std::max(std::fabs(kb), 1.0e-9);
  };
  {
    /* The start of a spline on the top of a fixed ellipse, curving with it. */
    SketchBuf buf;
    std::string perr;
    if (!sketch_parse(buf,
                      "point 0 0 fixed\npoint 0 1.05\npoint 0.6 1.0\npoint 1.2 1.1\npoint 2 1.6 fixed\n"
                      "point 2.8 2 fixed\nellipse 0 2 1 0\nvertex 1\nspline 4 1 2 3 4 5",
                      16,
                      &perr))
    {
      return fail("parse G2 ellipse: " + perr);
    }
    buf.add_constraint(SKETCH_CONS_COINCIDENT, 1, 0, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, 0);
    buf.add_constraint(SKETCH_CONS_TANGENT, 2, 0, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, 0);
    buf.add_constraint(SKETCH_CONS_SMOOTH, 2, 0, SKETCH_SUB_P0, SKETCH_SUB_BODY, 1.0f, 0);
    if (!solve(buf, "spline G2 to ellipse")) {
      return false;
    }
    double gap, turn, k;
    g2_gap(buf, 2, false, 0, &gap, &turn, &k);
    if (gap > 1.0e-5 || turn > 1.0e-5 || k > 1.0e-4) {
      return fail("spline G2 to ellipse: gap " + std::to_string(gap) + " turn " + std::to_string(turn) +
                  " curvature " + std::to_string(k));
    }
  }
  {
    /* A spline going on from the end of a fixed one, its curvature taking over there. */
    SketchBuf buf;
    std::string perr;
    if (!sketch_parse(buf,
                      "point 0 0 fixed\npoint 1 2 fixed\npoint 2 -1 fixed\npoint 3 1 fixed\npoint 3.5 1.8\n"
                      "point 4.2 1.0\npoint 5 1.5 fixed\nspline 4 0 1 2 3\nspline 4 3 4 5 6",
                      16,
                      &perr))
    {
      return fail("parse G2 splines: " + perr);
    }
    buf.add_constraint(SKETCH_CONS_TANGENT, 1, 0, SKETCH_SUB_P0, SKETCH_SUB_P1, 0.0f, 0);
    buf.add_constraint(SKETCH_CONS_SMOOTH, 1, 0, SKETCH_SUB_P0, SKETCH_SUB_P1, 1.0f, 0);
    if (!solve(buf, "spline G2 to spline")) {
      return false;
    }
    double gap, turn, k;
    g2_gap(buf, 1, false, 0, &gap, &turn, &k);
    if (gap > 1.0e-5 || turn > 1.0e-5 || k > 1.0e-4) {
      return fail("spline G2 to spline: gap " + std::to_string(gap) + " turn " + std::to_string(turn) +
                  " curvature " + std::to_string(k));
    }
  }
  {
    /* The end of a free arc on a fixed spline, tangent and curving with it. */
    SketchBuf buf;
    std::string perr;
    if (!sketch_parse(buf,
                      "point 0 0 fixed\npoint 1 2 fixed\npoint 2 -1 fixed\npoint 3 1 fixed\npoint 0.9 0.05\n"
                      "point 1.511 0.272\npoint 0.821 0.695\nspline 4 0 1 2 3\narc 4 5 6 77\nvertex 6",
                      16,
                      &perr))
    {
      return fail("parse G2 arc: " + perr);
    }
    buf.add_constraint(SKETCH_CONS_COINCIDENT, 2, 0, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, 0);
    buf.add_constraint(SKETCH_CONS_TANGENT, 1, 0, SKETCH_SUB_P2, SKETCH_SUB_BODY, 0.0f, 0);
    buf.add_constraint(SKETCH_CONS_SMOOTH, 1, 0, SKETCH_SUB_P2, SKETCH_SUB_BODY, 1.0f, 0);
    if (!solve(buf, "arc end G2 to spline")) {
      return false;
    }
    double gap, turn, k;
    g2_gap(buf, 1, true, 0, &gap, &turn, &k);
    if (gap > 1.0e-5 || turn > 1.0e-5 || k > 1.0e-4) {
      return fail("arc end G2 to spline: gap " + std::to_string(gap) + " turn " + std::to_string(turn) +
                  " curvature " + std::to_string(k));
    }
  }
  /* A free point held at a fixed one turned a quarter about a free center on a fixed circle (phase 33). */
  {
    SketchBuf buf;
    std::string perr;
    if (!sketch_parse(buf,
                      "point 0.2 0.1\npoint 1.2 0.1 fixed\npoint 0.3 0.9\npoint 0 0 fixed\n"
                      "vertex 0\nvertex 1\nvertex 2\ncircle 3 0.5\n"
                      "distance 0 p0 3 p0 0.5\nrotate 1 2 0 90",
                      16,
                      &perr))
    {
      return fail("parse point rotation: " + perr);
    }
    if (!solve(buf, "point rotation")) {
      return false;
    }
    const float *c = buf.sk.points[0].co, *a = buf.sk.points[1].co, *b = buf.sk.points[2].co;
    const double ex = c[0] - (a[1] - c[1]), ey = c[1] + (a[0] - c[0]);
    if (std::hypot(b[0] - ex, b[1] - ey) > 1.0e-5 || std::fabs(std::hypot(c[0], c[1]) - 0.5) > 1.0e-5) {
      return fail("point rotation: b is not a turned a quarter about the center");
    }
  }
  /* A free point held at a fixed one plus a step line whose end is free (phase 33). */
  {
    SketchBuf buf;
    std::string perr;
    if (!sketch_parse(buf,
                      "point 0 0 fixed\npoint 0.8 0.3\npoint 2 1 fixed\npoint 0 0\n"
                      "line 0 1\nvertex 2\nvertex 3\ntranslate 1 2 0\ndistance 0 p0 0 p1 1",
                      16,
                      &perr))
    {
      return fail("parse point translation: " + perr);
    }
    if (!solve(buf, "point translation")) {
      return false;
    }
    const float *l0 = buf.sk.points[0].co, *l1 = buf.sk.points[1].co;
    const float *a = buf.sk.points[2].co, *b = buf.sk.points[3].co;
    if (std::hypot(b[0] - a[0] - (l1[0] - l0[0]), b[1] - a[1] - (l1[1] - l0[1])) > 1.0e-5 ||
        std::fabs(std::hypot(l1[0] - l0[0], l1[1] - l0[1]) - 1.0) > 1.0e-5)
    {
      return fail("point translation: b - a is not the step line");
    }
  }
  return true;
}

inline bool sketch_solver_selftest(std::string *err)
{
  using namespace sketch_detail;
  if (!sketch_contact_selftest(err)) {
    return false;
  }
  auto append_array_record = [](SketchBuf &buf,
                                const int type,
                                const int count,
                                const float value,
                                const int axis,
                                const int axis_b,
                                const int count_b,
                                const float value_b,
                                const int options,
                                const float angle,
                                const float angle_b,
                                const std::vector<int> &seeds,
                                const std::vector<std::pair<int, int>> &made) {
    SketchPatternHeader header{};
    header.type = type | SKETCH_PATTERN_HEADER_VERSION_2 | SKETCH_PATTERN_HEADER_VERSION_3 |
                  SKETCH_PATTERN_HEADER_VERSION_4 | SKETCH_PATTERN_HEADER_VERSION_6;
    header.count = count;
    std::memcpy(&header.value, &value, sizeof(value));
    header.axis = axis;
    header.seeds_num = int(seeds.size());
    header.made_num = int(made.size());
    buf.pattern_data = {header.type,
                        header.count,
                        header.value,
                        header.axis,
                        header.skip,
                        header.seeds_num,
                        header.made_num,
                        axis_b,
                        count_b};
    auto append_float = [&](const float f) {
      int bits = 0;
      std::memcpy(&bits, &f, sizeof(bits));
      buf.pattern_data.push_back(bits);
    };
    append_float(value_b);
    buf.pattern_data.push_back(options);
    append_float(angle);
    append_float(angle_b);
    buf.pattern_data.insert(buf.pattern_data.end(), seeds.begin(), seeds.end());
    for (const std::pair<int, int> &pair : made) {
      buf.pattern_data.push_back(pair.first);
      buf.pattern_data.push_back(pair.second);
    }
    buf.sync();
  };
  {
    /* Array spacing is a fixed feature input. A constraint on the copy moves the free seed, while
     * the stored spacing remains unchanged. */
    SketchBuf buf;
    const int a = buf.add_point(0.0f, 0.0f, 0);
    const int b = buf.add_point(1.0f, 0.0f, 0);
    const int seed = buf.add_line(a, b, 0);
    buf.entities[size_t(seed)].uid = 1;
    const int x0 = buf.add_point(0.0f, 0.0f, SKETCH_POINT_FIXED);
    const int x1 = buf.add_point(1.0f, 0.0f, SKETCH_POINT_FIXED);
    const int axis = buf.add_line(x0, x1, 0);
    buf.entities[size_t(axis)].uid = 2;
    const int c0 = buf.add_point(1.0f, 0.0f, 0);
    const int c1 = buf.add_point(2.0f, 0.0f, 0);
    for (const int pair : {c0, c1}) {
      buf.points[size_t(pair)].pattern_source = pair == c0 ? a + 1 : b + 1;
      buf.points[size_t(pair)].pattern_copy = 1;
    }
    const int copy = buf.add_line(c0, c1, 0);
    buf.entities[size_t(copy)].uid = 3;
    buf.entities[size_t(copy)].pattern_source_uid = 1;
    buf.entities[size_t(copy)].pattern_copy = 1;
    const int c2 = buf.add_point(2.0f, 0.0f, 0);
    const int c3 = buf.add_point(3.0f, 0.0f, 0);
    buf.points[size_t(c2)].pattern_source = a + 1;
    buf.points[size_t(c3)].pattern_source = b + 1;
    buf.points[size_t(c2)].pattern_copy = buf.points[size_t(c3)].pattern_copy = 2;
    const int copy_b = buf.add_line(c2, c3, 0);
    buf.entities[size_t(copy_b)].uid = 4;
    buf.entities[size_t(copy_b)].pattern_source_uid = 1;
    buf.entities[size_t(copy_b)].pattern_copy = 2;
    const int target_point = buf.add_point(2.0f, 0.0f, SKETCH_POINT_FIXED);
    const int target = buf.add_point_entity(target_point, 0);
    buf.add_constraint(SKETCH_CONS_COINCIDENT,
                       copy,
                       target,
                       SKETCH_SUB_P0,
                       SKETCH_SUB_P0,
                       0.0f,
                       0);
    append_array_record(buf,
                        SKETCH_PATTERN_LINEAR,
                        3,
                        1.0f,
                        2,
                        0,
                        0,
                        0.0f,
                        0,
                        0.0f,
                        0.0f,
                        {1},
                        {{3, 1}, {4, 2}});
    Vars vars;
    build_vars(&buf.sk, vars);
    if (vars.n != 4 || vars.pattern_value[0] >= 0 || !sketch_check_jacobian(&buf.sk, err)) {
      if (err != nullptr && err->empty()) {
        *err = "linear array: parameters are free solver DOFs";
      }
      return false;
    }
    SketchSolveInfo info;
    const char *solve_error = nullptr;
    if (!sketch_solve(&buf.sk, &info, &solve_error) ||
        !sketch_near(buf.pattern_data[2] == 0 ? 0.0 : [&]() {
                       float spacing = 0.0f;
                       std::memcpy(&spacing, &buf.pattern_data[2], sizeof(spacing));
                       return spacing;
                     }(),
                     1.0,
                     1.0e-4,
                     "linear array fixed spacing",
                     err) ||
        !sketch_near(buf.points[size_t(a)].co[0], 1.0, 1.0e-4, "linear array moved seed", err) ||
        !sketch_near(buf.points[size_t(c0)].co[0], 2.0, 1.0e-4, "linear array driven copy", err))
    {
      if (err != nullptr && err->empty()) {
        *err = std::string("linear array solve: ") + (solve_error != nullptr ? solve_error : "wrong result");
      }
      return false;
    }
  }
  {
    /* A coincidence on a polar copy moves the free seed without changing its total angle. */
    SketchBuf buf;
    const int seed_point = buf.add_point(1.0f, 0.0f, 0);
    const int seed = buf.add_point_entity(seed_point, 0);
    buf.entities[size_t(seed)].uid = 1;
    std::vector<std::pair<int, int>> made;
    for (int k = 1; k <= 3; k++) {
      const int p = buf.add_point(float(std::cos(double(k) * sketch_pi / 6.0)),
                                  float(std::sin(double(k) * sketch_pi / 6.0)),
                                  0);
      buf.points[size_t(p)].pattern_source = seed_point + 1;
      buf.points[size_t(p)].pattern_copy = k;
      const int ent = buf.add_point_entity(p, 0);
      buf.entities[size_t(ent)].uid = k + 1;
      buf.entities[size_t(ent)].pattern_source_uid = 1;
      buf.entities[size_t(ent)].pattern_copy = k;
      made.emplace_back(k + 1, k);
    }
    const int target_point = buf.add_point(0.0f, 1.0f, SKETCH_POINT_FIXED);
    const int target = buf.add_point_entity(target_point, 0);
    buf.add_constraint(SKETCH_CONS_COINCIDENT,
                       1,
                       target,
                       SKETCH_SUB_P0,
                       SKETCH_SUB_P0,
                       0.0f,
                       0);
    append_array_record(buf,
                        SKETCH_PATTERN_POLAR,
                        4,
                        float(sketch_pi),
                        0,
                        0,
                        0,
                        0.0f,
                        0,
                        0.0f,
                        0.0f,
                        {1},
                        made);
    if (!sketch_check_jacobian(&buf.sk, err)) {
      return false;
    }
    const char *solve_error = nullptr;
    if (!sketch_solve(&buf.sk, nullptr, &solve_error) ||
        !sketch_near(buf.points[size_t(buf.entities[1].p0)].co[0], 0.0, 1.0e-4,
                     "polar array driven copy x", err) ||
        !sketch_near(buf.points[size_t(buf.entities[1].p0)].co[1], 1.0, 1.0e-4,
                     "polar array driven copy y", err) ||
        !sketch_near(buf.points[size_t(seed_point)].co[0], std::cos(sketch_pi / 6.0), 1.0e-4,
                     "polar array moved seed x", err) ||
        !sketch_near(buf.points[size_t(seed_point)].co[1], 0.5, 1.0e-4,
                     "polar array moved seed y", err) ||
        !sketch_near(sketch_pattern_records(&buf.sk)[0].value, sketch_pi, 1.0e-5,
                     "polar array fixed total angle", err))
    {
      if (err != nullptr && err->empty()) {
        *err = std::string("polar array solve: ") + (solve_error != nullptr ? solve_error : "wrong result");
      }
      return false;
    }
  }
  {
    /* Rectangular spacing stays fixed while a constraint moves its free seed. */
    SketchBuf buf;
    const int seed_point = buf.add_point(0.0f, 0.0f, 0);
    const int seed = buf.add_point_entity(seed_point, 0);
    buf.entities[size_t(seed)].uid = 1;
    const int xa = buf.add_point(0.0f, 0.0f, SKETCH_POINT_FIXED);
    const int xb = buf.add_point(1.0f, 0.0f, SKETCH_POINT_FIXED);
    const int axis_x = buf.add_line(xa, xb, 0);
    buf.entities[size_t(axis_x)].uid = 2;
    const int ya = buf.add_point(0.0f, 0.0f, SKETCH_POINT_FIXED);
    const int yb = buf.add_point(0.0f, 1.0f, SKETCH_POINT_FIXED);
    const int axis_y = buf.add_line(ya, yb, 0);
    buf.entities[size_t(axis_y)].uid = 3;
    std::vector<std::pair<int, int>> made;
    for (int k = 1; k <= 3; k++) {
      const int p = buf.add_point(k == 1 || k == 3 ? 1.0f : 0.0f,
                                  k >= 2 ? 1.0f : 0.0f,
                                  0);
      buf.points[size_t(p)].pattern_source = seed_point + 1;
      buf.points[size_t(p)].pattern_copy = k;
      const int ent = buf.add_point_entity(p, 0);
      buf.entities[size_t(ent)].uid = k + 3;
      buf.entities[size_t(ent)].pattern_source_uid = 1;
      buf.entities[size_t(ent)].pattern_copy = k;
      made.emplace_back(k + 3, k);
    }
    const int target_point = buf.add_point(2.0f, 3.0f, SKETCH_POINT_FIXED);
    const int target = buf.add_point_entity(target_point, 0);
    buf.add_constraint(SKETCH_CONS_COINCIDENT,
                       5,
                       target,
                       SKETCH_SUB_P0,
                       SKETCH_SUB_P0,
                       0.0f,
                       0);
    append_array_record(buf,
                        SKETCH_PATTERN_RECT,
                        2,
                        1.0f,
                        2,
                        3,
                        2,
                        1.0f,
                        0,
                        0.0f,
                        float(sketch_pi / 2.0),
                        {1},
                        made);
    if (!sketch_check_jacobian(&buf.sk, err)) {
      return false;
    }
    const char *solve_error = nullptr;
    if (!sketch_solve(&buf.sk, nullptr, &solve_error) ||
        !sketch_near(buf.points[size_t(buf.entities[5].p0)].co[0], 2.0, 1.0e-4,
                     "rectangular array driven x", err) ||
        !sketch_near(buf.points[size_t(buf.entities[5].p0)].co[1], 3.0, 1.0e-4,
                     "rectangular array driven y", err) ||
        !sketch_near(buf.points[size_t(seed_point)].co[0], 1.0, 1.0e-4,
                     "rectangular array moved seed x", err) ||
        !sketch_near(buf.points[size_t(seed_point)].co[1], 2.0, 1.0e-4,
                     "rectangular array moved seed y", err) ||
        !sketch_near(sketch_pattern_records(&buf.sk)[0].value, 1.0, 1.0e-5,
                     "rectangular array fixed column spacing", err) ||
        !sketch_near(sketch_pattern_records(&buf.sk)[0].value_b, 1.0, 1.0e-5,
                     "rectangular array fixed row spacing", err))
    {
      if (err != nullptr && err->empty()) {
        *err = std::string("rectangular array solve: ") + (solve_error != nullptr ? solve_error : "wrong result");
      }
      return false;
    }
  }
  {
    /* A curve copy follows its seed along the path without changing the stored spacing. */
    SketchBuf buf;
    const int seed_point = buf.add_point(0.2f, 0.3f, 0);
    const int seed = buf.add_point_entity(seed_point, 0);
    buf.entities[size_t(seed)].uid = 1;
    const int p0 = buf.add_point(0.0f, 0.0f, SKETCH_POINT_FIXED);
    const int p1 = buf.add_point(2.0f, 0.0f, SKETCH_POINT_FIXED);
    const int path = buf.add_line(p0, p1, 0);
    buf.entities[size_t(path)].uid = 2;
    std::vector<std::pair<int, int>> made;
    for (int k = 1; k <= 2; k++) {
      const int p = buf.add_point(0.2f + 0.5f * float(k), 0.3f, 0);
      buf.points[size_t(p)].pattern_source = seed_point + 1;
      buf.points[size_t(p)].pattern_copy = k;
      const int ent = buf.add_point_entity(p, 0);
      buf.entities[size_t(ent)].uid = k + 2;
      buf.entities[size_t(ent)].pattern_source_uid = 1;
      buf.entities[size_t(ent)].pattern_copy = k;
      made.emplace_back(k + 2, k);
    }
    const int target_point = buf.add_point(1.2f, 0.3f, SKETCH_POINT_FIXED);
    const int target = buf.add_point_entity(target_point, 0);
    buf.add_constraint(SKETCH_CONS_COINCIDENT,
                        2,
                       target,
                       SKETCH_SUB_P0,
                       SKETCH_SUB_P0,
                       0.0f,
                       0);
    append_array_record(buf,
                        SKETCH_PATTERN_CURVE,
                        3,
                        0.5f,
                        2,
                        0,
                        0,
                        0.0f,
                        SKETCH_PATTERN_CURVE_FIXED_TURN,
                        0.0f,
                        0.0f,
                        {1},
                        made);
    if (!sketch_check_jacobian(&buf.sk, err)) {
      return false;
    }
    const char *solve_error = nullptr;
    if (!sketch_solve(&buf.sk, nullptr, &solve_error) ||
        !sketch_near(buf.points[size_t(seed_point)].co[0], 0.7, 2.0e-3,
                     "curve array moved seed", err) ||
        !sketch_near(buf.points[size_t(buf.entities[2].p0)].co[0], 1.2, 2.0e-3,
                     "curve array driven copy", err) ||
        !sketch_near(sketch_pattern_records(&buf.sk)[0].value, 0.5, 1.0e-5,
                     "curve array fixed spacing", err))
    {
      if (err != nullptr && err->empty()) {
        *err = std::string("curve array solve: ") + (solve_error != nullptr ? solve_error : "wrong result");
      }
      return false;
    }
    const std::vector<PatternRecord> records = sketch_pattern_records(&buf.sk);
    if (records.size() != 1) {
      if (err != nullptr) {
        *err = "curve array: missing placement record";
      }
      return false;
    }
    const SketchGeomSrc source{&buf.sk};
    const std::vector<int> seeds{seed};
    PatternRecord spaced = records[0];
    spaced.count = sketch_pattern::pattern_max_instances;
    std::vector<PatternPlacement> fitted, replayed;
    if (!sketch_pattern::pattern_placements(&buf.sk, spaced, source, seeds, fitted, true) ||
        fitted.size() != 3)
    {
      if (err != nullptr) {
        *err = "curve array: spacing fit did not stop at the last valid station";
      }
      return false;
    }
    spaced.count = int(fitted.size());
    if (!sketch_pattern::pattern_placements(&buf.sk, spaced, source, seeds, replayed, false) ||
        replayed.size() != fitted.size())
    {
      if (err != nullptr) {
        *err = "curve array: fitted placement could not be replayed by the solver";
      }
      return false;
    }
    for (int i = 0; i < int(fitted.size()); i++) {
      if (!sketch_near(replayed[size_t(i)].tx, fitted[size_t(i)].tx, 1.0e-8,
                       "curve array fit/replay x", err) ||
          !sketch_near(replayed[size_t(i)].ty, fitted[size_t(i)].ty, 1.0e-8,
                       "curve array fit/replay y", err))
      {
        return false;
      }
    }
    spaced.value_b = 1.01;
    if (sketch_pattern::pattern_placements(&buf.sk, spaced, source, seeds, replayed, false)) {
      if (err != nullptr) {
        *err = "curve array: end margins longer than half the path were accepted";
      }
      return false;
    }
    PatternRecord large_linear = records[0];
    large_linear.type = SKETCH_PATTERN_LINEAR;
    large_linear.count = 300;
    large_linear.value = 0.01;
    large_linear.value_b = 0.0;
    large_linear.angle = 0.0;
    large_linear.options = 0;
    large_linear.axis_uid = 0;
    std::vector<PatternPlacement> large_placements;
    if (!sketch_pattern::pattern_placements(
            &buf.sk, large_linear, source, seeds, large_placements) ||
        large_placements.size() != 300 ||
        !sketch_near(large_placements.back().tx, 2.99, 1.0e-8,
                     "linear array over 256 instances", err))
    {
      if (err != nullptr && err->empty()) {
        *err = "linear array: placement count was still limited to 256";
      }
      return false;
    }
  }
  {
    SketchBuf buf;
    const int width = buf.add_constraint(SKETCH_CONS_DISTANCE, 0, 0, 0, 0, 4.0f, 0);
    const int height = buf.add_constraint(SKETCH_CONS_DISTANCE, 0, 0, 0, 0, 0.0f, 0);
    const int t = buf.add_constraint(SKETCH_CONS_DISTANCE, 0, 0, 0, 0, 3.0f, 0);
    const int half = buf.add_constraint(SKETCH_CONS_DISTANCE, 0, 0, 0, 0, 0.0f, 0);
    buf.set_constraint_name(width, "width");
    buf.set_constraint_name(height, "height");
    buf.set_constraint_name(t, "t");
    buf.set_constraint_name(half, "half");
    std::strncpy(buf.constraints[size_t(height)].expression, "2*t+1", 63);
    std::strncpy(buf.constraints[size_t(half)].expression, "width/2", 63);
    buf.sync();
    const char *expression_error = nullptr;
    if (!sketch_detail::sketch_evaluate_expressions(&buf.sk, &expression_error) ||
        !sketch_near(buf.constraints[size_t(height)].value, 7.0, 1.0e-6, "expression dependency", err) ||
        !sketch_near(buf.constraints[size_t(half)].value, 2.0, 1.0e-6, "expression division", err))
    {
      if (err != nullptr && err->empty()) {
        *err = std::string("expression evaluation: ") +
               (expression_error != nullptr ? expression_error : "wrong value");
      }
      return false;
    }
    buf.constraints[size_t(t)].value = 4.0f;
    if (!sketch_detail::sketch_evaluate_expressions(&buf.sk, &expression_error) ||
        !sketch_near(buf.constraints[size_t(height)].value, 9.0, 1.0e-6, "expression reevaluation", err))
    {
      if (err != nullptr && err->empty()) {
        *err = std::string("expression reevaluation: ") +
               (expression_error != nullptr ? expression_error : "wrong value");
      }
      return false;
    }
  }
  {
    SketchBuf buf;
    const int width = buf.add_constraint(SKETCH_CONS_DISTANCE, 0, 0, 0, 0, 2.0f, 0);
    const int height = buf.add_constraint(SKETCH_CONS_DISTANCE, 0, 0, 0, 0, 3.0f, 0);
    buf.set_constraint_name(width, "width");
    buf.set_constraint_name(height, "height");
    std::strncpy(buf.constraints[size_t(width)].expression, "height/2", 63);
    std::strncpy(buf.constraints[size_t(height)].expression, "width/2", 63);
    buf.sync();
    const char *expression_error = nullptr;
    if (sketch_detail::sketch_evaluate_expressions(&buf.sk, &expression_error) ||
        expression_error == nullptr || std::strstr(expression_error, "width") == nullptr ||
        std::strstr(expression_error, "height") == nullptr)
    {
      if (err != nullptr) {
        *err = "Expression cycle did not report the involved dimensions";
      }
      return false;
    }
    buf.constraints[size_t(height)].expression[0] = '\0';
    buf.set_constraint_name(height, "width");
    buf.sync();
    if (sketch_detail::sketch_evaluate_expressions(&buf.sk, &expression_error) || expression_error == nullptr ||
        std::strstr(expression_error, "unique") == nullptr)
    {
      if (err != nullptr) {
        *err = "Duplicate dimension names were accepted";
      }
      return false;
    }
  }
  {
    /* Minimum change: a free box made wider grows on both sides, the
     * height and the place of its middle stay. */
    SketchBuf buf;
    const int a = buf.add_point(-1.0f, -0.5f, 0);
    const int b = buf.add_point(1.0f, -0.5f, 0);
    const int c = buf.add_point(1.0f, 0.5f, 0);
    const int d = buf.add_point(-1.0f, 0.5f, 0);
    const int bottom = buf.add_line(a, b, 0);
    const int right = buf.add_line(b, c, 0);
    const int top = buf.add_line(c, d, 0);
    const int left = buf.add_line(d, a, 0);
    buf.add_constraint(SKETCH_CONS_HORIZONTAL, bottom, -1, 0, 0, 0.0f, 0);
    buf.add_constraint(SKETCH_CONS_HORIZONTAL, top, -1, 0, 0, 0.0f, 0);
    buf.add_constraint(SKETCH_CONS_VERTICAL, right, -1, 0, 0, 0.0f, 0);
    buf.add_constraint(SKETCH_CONS_VERTICAL, left, -1, 0, 0, 0.0f, 0);
    const int width = buf.add_constraint(
        SKETCH_CONS_DISTANCE, bottom, bottom, SKETCH_SUB_P0, SKETCH_SUB_P1, 2.0f, 0);
    buf.add_constraint(SKETCH_CONS_DISTANCE, right, right, SKETCH_SUB_P0, SKETCH_SUB_P1, 1.0f, 0);
    buf.constraints[size_t(width)].value = 3.0f;
    buf.sync();
    const char *serr = nullptr;
    if (!sketch_solve(&buf.sk, nullptr, &serr)) {
      if (err != nullptr) {
        *err = std::string("min change box: ") + (serr != nullptr ? serr : "solve failed");
      }
      return false;
    }
    if (!sketch_near(buf.points[a].co[0], -1.5, 1.0e-4, "min change box left side", err) ||
        !sketch_near(buf.points[b].co[0], 1.5, 1.0e-4, "min change box right side", err) ||
        !sketch_near(buf.points[a].co[1], -0.5, 1.0e-4, "min change box bottom", err) ||
        !sketch_near(buf.points[d].co[1], 0.5, 1.0e-4, "min change box top", err))
    {
      return false;
    }
  }
  {
    /* A radius dimension grows the circle about its center; a line hanging on the rim follows. */
    SketchBuf buf;
    const int o = buf.add_point(0.3f, 0.2f, 0);
    const int circle = buf.add_circle(o, 1.0f, 0);
    const int r = buf.add_constraint(SKETCH_CONS_RADIUS, circle, -1, 0, 0, 1.0f, 0);
    buf.constraints[size_t(r)].value = 1.6f;
    buf.sync();
    const char *serr = nullptr;
    if (!sketch_solve(&buf.sk, nullptr, &serr)) {
      if (err != nullptr) {
        *err = std::string("radius dimension: ") + (serr != nullptr ? serr : "solve failed");
      }
      return false;
    }
    if (!sketch_near(buf.entities[size_t(circle)].radius, 1.6, 1.0e-5, "radius dimension value", err) ||
        !sketch_near(buf.points[o].co[0], 0.3, 1.0e-6, "radius dimension center x", err) ||
        !sketch_near(buf.points[o].co[1], 0.2, 1.0e-6, "radius dimension center y", err))
    {
      return false;
    }
  }
  {
    SketchBuf buf;
    if (!sketch_build_rectangle(buf, 2.0f, 1.0f, 16)) {
      if (err != nullptr) {
        *err = "Rectangle preset was rejected";
      }
      return false;
    }
    const std::vector<SketchPoint> pts = buf.points;
    const std::vector<float> rads;
    if (!sketch_solve_matches(buf, pts, rads, "rectangle", err)) {
      return false;
    }
  }
  {
    SketchBuf buf;
    if (!sketch_build_circle(buf, 1.5f, 16)) {
      if (err != nullptr) {
        *err = "Circle preset was rejected";
      }
      return false;
    }
    buf.entities[0].radius = 0.4f;
    buf.points[1].co[0] = 0.3f;
    buf.points[1].co[1] = 0.9f;
    buf.sync();
    if (!sketch_check_jacobian(&buf.sk, err)) {
      if (err != nullptr) {
        *err = std::string("circle ") + *err;
      }
      return false;
    }
    const char *serr = nullptr;
    if (!sketch_solve(&buf.sk, nullptr, &serr)) {
      if (err != nullptr) {
        *err = std::string("circle: ") + (serr != nullptr ? serr : "solve failed");
      }
      return false;
    }
    const double rim = std::hypot(buf.points[1].co[0], buf.points[1].co[1]);
    if (!sketch_near(buf.entities[0].radius, 1.5, 1.0e-4, "circle radius", err) ||
        !sketch_near(rim, 1.5, 1.0e-4, "circle rim", err))
    {
      return false;
    }
  }
  {
    SketchBuf buf;
    const char *serr = nullptr;
    if (!sketch_build_slot(buf, 2.0f, 0.4f, 16, &serr)) {
      if (err != nullptr) {
        *err = serr != nullptr ? serr : "Slot preset was rejected";
      }
      return false;
    }
    const std::vector<SketchPoint> pts = buf.points;
    std::vector<float> rads;
    for (const SketchEntity &e : buf.entities) {
      rads.push_back(e.radius);
    }
    if (!sketch_solve_matches(buf, pts, rads, "slot", err)) {
      return false;
    }
  }
  {
    SketchBuf buf;
    const int a = buf.add_point(0.0f, 0.0f, SKETCH_POINT_FIXED);
    const int b = buf.add_point(2.0f, 0.0f, SKETCH_POINT_FIXED);
    const int p = buf.add_point(1.0f, 1.0f, 0);
    const int line = buf.add_line(a, b, 0);
    const int vtx = buf.add_point_entity(p, SKETCH_ENT_CONSTRUCTION);
    buf.add_constraint(
        SKETCH_CONS_DISTANCE, vtx, line, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.5f, 0);
    if (!sketch_check_jacobian(&buf.sk, err)) {
      if (err != nullptr) {
        *err = std::string("point-line ") + *err;
      }
      return false;
    }
    const char *serr = nullptr;
    if (!sketch_solve(&buf.sk, nullptr, &serr)) {
      if (err != nullptr) {
        *err = std::string("point-line: ") + (serr != nullptr ? serr : "solve failed");
      }
      return false;
    }
    if (!sketch_near(buf.points[2].co[1], 0.5, 1.0e-4, "point-line y", err)) {
      return false;
    }
  }
  {
    SketchBuf buf;
    buf.add_point(0.0f, 0.0f, SKETCH_POINT_FIXED);
    buf.add_point(1.0f, 0.2f, 0);
    const int line = buf.add_line(0, 1, 0);
    buf.add_constraint(SKETCH_CONS_DISTANCE, line, line, SKETCH_SUB_P0, SKETCH_SUB_P1, 1.0f, 0);
    buf.add_constraint(SKETCH_CONS_ANGLE, line, -1, 0, 0, float(sketch_pi * 0.25), 0);
    const char *serr = nullptr;
    if (!sketch_solve(&buf.sk, nullptr, &serr)) {
      if (err != nullptr) {
        *err = std::string("angle: ") + (serr != nullptr ? serr : "solve failed");
      }
      return false;
    }
    const double c = std::cos(sketch_pi * 0.25);
    const double s = std::sin(sketch_pi * 0.25);
    if (!sketch_near(buf.points[1].co[0], c, 1.0e-4, "angle x", err) ||
        !sketch_near(buf.points[1].co[1], s, 1.0e-4, "angle y", err))
    {
      return false;
    }
  }
  /* The sweep of an arc, then its length: the end moves around the fixed center and start. */
  for (const bool length : {false, true}) {
    SketchBuf buf;
    buf.add_point(0.0f, 0.0f, SKETCH_POINT_FIXED);
    buf.add_point(1.0f, 0.0f, SKETCH_POINT_FIXED);
    buf.add_point(0.0f, 1.0f, 0);
    const int arc = buf.add_arc(0, 1, 2, float(sketch_pi * 0.5), 1.0f, 0);
    const double want = length ? 2.0 : sketch_pi * 2.0 / 3.0;
    if (length) {
      buf.add_constraint(SKETCH_CONS_DISTANCE, arc, arc, SKETCH_SUB_BODY, SKETCH_SUB_BODY, float(want), 0);
    }
    else {
      buf.add_constraint(SKETCH_CONS_ANGLE, arc, -1, 0, 0, float(want), 0);
    }
    const char *name = length ? "arc length" : "arc sweep";
    buf.sync();
    if (!sketch_check_jacobian(&buf.sk, err)) {
      if (err != nullptr) {
        *err = std::string(name) + " " + *err;
      }
      return false;
    }
    const char *serr = nullptr;
    if (!sketch_solve(&buf.sk, nullptr, &serr)) {
      if (err != nullptr) {
        *err = std::string(name) + ": " + (serr != nullptr ? serr : "solve failed");
      }
      return false;
    }
    /* Radius 1: the sweep in radians is the length. */
    if (!sketch_near(buf.points[2].co[0], std::cos(want), 1.0e-4, name, err) ||
        !sketch_near(buf.points[2].co[1], std::sin(want), 1.0e-4, name, err) ||
        !sketch_near(buf.entities[size_t(arc)].sweep, want, 1.0e-4, name, err))
    {
      return false;
    }
  }
  /* As drawn in a sketch: a free start, the radius held by a center-to-start dimension, then the
   * length. Neither dimension is redundant. */
  {
    SketchBuf buf;
    buf.add_point(0.0f, 0.0f, SKETCH_POINT_FIXED);
    buf.add_point(0.8f, 0.0f, 0);
    buf.add_point(0.0f, 0.8f, 0);
    const int arc = buf.add_arc(0, 1, 2, float(sketch_pi * 0.5), 0.8f, 0);
    buf.add_constraint(SKETCH_CONS_DISTANCE, arc, arc, SKETCH_SUB_P0, SKETCH_SUB_P1, 0.8f, 0);
    buf.add_constraint(SKETCH_CONS_DISTANCE, arc, arc, SKETCH_SUB_BODY, SKETCH_SUB_BODY, 1.6f, 0);
    buf.sync();
    if (!sketch_check_jacobian(&buf.sk, err)) {
      if (err != nullptr) {
        *err = std::string("arc radius and length ") + *err;
      }
      return false;
    }
    SketchSolveInfo info{};
    const char *serr = nullptr;
    if (!sketch_solve(&buf.sk, &info, &serr)) {
      if (err != nullptr) {
        *err = std::string("arc radius and length: ") + (serr != nullptr ? serr : "solve failed");
      }
      return false;
    }
    if ((buf.constraints[0].flag | buf.constraints[1].flag) & (SKETCH_CONS_REDUNDANT | SKETCH_CONS_CONFLICT)) {
      if (err != nullptr) {
        *err = "arc radius and length: flagged " + std::to_string(buf.constraints[0].flag) + " " +
               std::to_string(buf.constraints[1].flag);
      }
      return false;
    }
    if (!sketch_near(buf.entities[size_t(arc)].sweep, 2.0, 1.0e-4, "arc radius and length sweep", err)) {
      return false;
    }
  }
  {
    SketchBuf buf;
    buf.add_point(0.0f, 0.0f, SKETCH_POINT_FIXED);
    buf.add_point(2.0f, 0.0f, SKETCH_POINT_FIXED);
    buf.add_point(0.0f, 1.0f, SKETCH_POINT_FIXED);
    buf.add_point(0.5f, 1.0f, 0);
    buf.add_line(0, 1, 0);
    const int short_line = buf.add_line(2, 3, 0);
    buf.add_constraint(SKETCH_CONS_EQUAL, 0, short_line, 0, 0, 0.0f, 0);
    const char *serr = nullptr;
    if (!sketch_solve(&buf.sk, nullptr, &serr)) {
      if (err != nullptr) {
        *err = std::string("equal: ") + (serr != nullptr ? serr : "solve failed");
      }
      return false;
    }
    if (!sketch_near(buf.points[3].co[0], 2.0, 1.0e-4, "equal x", err) ||
        !sketch_near(buf.points[3].co[1], 1.0, 1.0e-4, "equal y", err))
    {
      return false;
    }
  }
  {
    SketchBuf buf;
    buf.add_point(0.0f, 0.0f, SKETCH_POINT_FIXED);
    buf.add_point(3.0f, 0.4f, 0);
    const int fixed_circle = buf.add_circle(0, 2.0f, SKETCH_ENT_RADIUS_FIXED);
    const int moving = buf.add_circle(1, 0.2f, 0);
    buf.add_constraint(
        SKETCH_CONS_DISTANCE, fixed_circle, moving, SKETCH_SUB_P0, SKETCH_SUB_P0, 1.5f, 0);
    buf.add_constraint(
        SKETCH_CONS_TANGENT, fixed_circle, moving, 0, 0, 0.0f, SKETCH_CONS_TANGENT_INTERNAL);
    if (!sketch_check_jacobian(&buf.sk, err)) {
      if (err != nullptr) {
        *err = std::string("internal tangent ") + *err;
      }
      return false;
    }
    const char *serr = nullptr;
    if (!sketch_solve(&buf.sk, nullptr, &serr)) {
      if (err != nullptr) {
        *err = std::string("internal tangent: ") + (serr != nullptr ? serr : "solve failed");
      }
      return false;
    }
    const double dist = std::hypot(buf.points[1].co[0], buf.points[1].co[1]);
    if (!sketch_near(dist, 1.5, 1.0e-4, "internal center distance", err) ||
        !sketch_near(buf.entities[1].radius, 0.5, 1.0e-4, "internal radius", err))
    {
      return false;
    }
  }
  {
    SketchBuf buf;
    std::string parse_err;
    const char *script =
        "point 0 0 fixed\n"
        "point 1.2 0.4\n"
        "line 0 1\n"
        "distance 0 p0 0 p1 2\n"
        "angle 0 x 0\n";
    if (!sketch_parse(buf, script, 16, &parse_err)) {
      if (err != nullptr) {
        *err = parse_err;
      }
      return false;
    }
    const char *serr = nullptr;
    if (!sketch_solve(&buf.sk, nullptr, &serr)) {
      if (err != nullptr) {
        *err = std::string("script: ") + (serr != nullptr ? serr : "solve failed");
      }
      return false;
    }
    if (!sketch_near(buf.points[1].co[0], 2.0, 1.0e-4, "script x", err) ||
        !sketch_near(buf.points[1].co[1], 0.0, 1.0e-4, "script y", err))
    {
      return false;
    }
    if (sketch_parse(buf, "nope\n", 16, &parse_err)) {
      if (err != nullptr) {
        *err = "Unknown sketch command was accepted";
      }
      return false;
    }
  }
  {
    SketchBuf buf;
    const int a = buf.add_point(0.0f, 0.0f, SKETCH_POINT_FIXED);
    const int b = buf.add_point(1.0f, 0.2f, 0);
    const int line = buf.add_line(a, b, 0);
    buf.add_constraint(SKETCH_CONS_HORIZONTAL, line, -1, 0, 0, 0.0f, 0);
    buf.add_constraint(SKETCH_CONS_HORIZONTAL, line, -1, 0, 0, 0.0f, 0);
    buf.sync();
    SketchSolveInfo info;
    const char *serr = nullptr;
    if (!sketch_solve(&buf.sk, &info, &serr) || info.redundant_num < 1 || info.dof != 1) {
      if (err != nullptr) {
        *err = "Duplicate horizontal constraint was not reported";
      }
      return false;
    }
    if (std::fabs(buf.points[1].co[1]) > 1.0e-3) {
      if (err != nullptr) {
        *err = "Horizontal constraint did not flatten the line";
      }
      return false;
    }
  }
  return true;
}

}  // namespace blender::bke
