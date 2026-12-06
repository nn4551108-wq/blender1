
/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BLI_bounds.hh"
#include "BLI_delaunay_2d.hh"
#include "BLI_index_mask.hh"
#include "BLI_math_geom.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_ordered_edge.hh"

#include "BKE_attribute_math.hh"
#include "BKE_curves.hh"
#include "BKE_grease_pencil.hh"
#include "BKE_grease_pencil_fills.hh"
#include "BKE_instances.hh"

#include "FN_field.hh"

#include "GEO_foreach_geometry.hh"
#include "GEO_join_geometries.hh"
#include "GEO_mesh_selection.hh"

#include "NOD_socket_usage_inference.hh"

#include "node_geometry_util.hh"

#include <queue>

namespace blender::nodes::node_geo_curve_smooth_boolean_cc {

enum class OperationMode : int8_t {
  Intersect = 0,
  Union = 1,
  Difference = 2,
};

namespace algo {

enum class SiteType : int8_t {
  Point = 0,
  Line = 1,
};

using HomogeneousPoint = float3;

static bool is_point_at_infinity(const HomogeneousPoint &h)
{
  return h.z == 0.0f;
};

static float2 homogeneous_to_float2(const HomogeneousPoint &h)
{
  if (is_point_at_infinity(h)) {
    BLI_assert_unreachable();
    return float2(0.0f);
  }
  return float2(h) / h.z;
}

using ProjectionFunc = FunctionRef<float2(const float3)>;
using ReprojectionFunc = FunctionRef<float3(const float2)>;

constexpr int NULL_INDEX = -1;

constexpr int Border_Top = -1;
constexpr int Border_Bottom = -2;
constexpr int Border_Left = -3;
constexpr int Border_Right = -4;

constexpr float Border_Size = 20.0f;

static bool is_inside_border(const float2 p)
{
  if (abs(p.x) > Border_Size + 0.001f) {
    return false;
  }
  if (abs(p.y) > Border_Size + 0.001f) {
    return false;
  }
  return true;
}

static bool is_close(const float a, const float tol)
{
  return math::abs(a) < tol;
}

static bool is_point_close(const float2 a, const float2 b, const float tol = 0.0001f)
{
  if (!is_close(a.x - b.x, tol)) {
    return false;
  }
  if (!is_close(a.y - b.y, tol)) {
    return false;
  }
  return true;
}

static float2 evaluate_point_on_parabola(const float t,
                                         const float2 L0,
                                         const float2 L1,
                                         const float2 F)
{
  const float2 L_d = L1 - L0;
  const float2 T_d = math::normalize(math::orthogonal(L_d));
  const float t0 = math::dot((F - L0), math::normalize(L_d));
  const float t1 = math::dot((F - L1), math::normalize(L_d));
  const float d = math::dot((F - L0), T_d);
  const float t_2 = math::interpolate(t0, t1, t);

  if (d == 0.0f) {
    return float2(-100.0f, -100.0f);
  }

  return math::interpolate(L0, L1, t) + T_d * (t_2 * t_2 + d * d) / (2.0f * d);
}

static bool side_of_prabla(const float2 p, const float2 L0, const float2 L1, const float2 F)
{
  const float2 L_d = L1 - L0;
  const float2 T_d = math::normalize(math::orthogonal(L_d));
  const float d = math::dot(F - L0, T_d);

  return d < math::dot(p - L0, T_d) * 2.0f;
}

class Vert {
 public:
  float2 co;
};

class SiteInfo {
 public:
  int orig_index = NULL_INDEX;
  SiteType site_type;
  Vert vert;
  Vert other_vert;
};

class OutData {
 public:
  float2 co;
  Set<int> share;
};

class Edge {
 public:
  int next_edge = NULL_INDEX;
  int other = NULL_INDEX;
  int start_point = NULL_INDEX;

  int src_id = NULL_INDEX;

  int L0 = NULL_INDEX;
  int L1 = NULL_INDEX;
  int focus = NULL_INDEX;

  int elem_index_i = NULL_INDEX;
  int elem_index_j = NULL_INDEX;
};

class Cell {
 public:
  int edge = NULL_INDEX;

  int src_i = NULL_INDEX;
  int src_j = NULL_INDEX;
};

static float2 center_3_points(const float2 p0, const float2 p1, const float2 p2)
{
  const float A0 = (p0[0] - p1[0]) * 2.0f;
  const float A1 = (p0[0] - p2[0]) * 2.0f;
  const float B0 = (p0[1] - p1[1]) * 2.0f;
  const float B1 = (p0[1] - p2[1]) * 2.0f;
  const float C0 = math::dot(p0 + p1, p1 - p0);
  const float C1 = math::dot(p0 + p2, p2 - p0);

  const float dem = (A0 * B1 - A1 * B0);

  if (dem == 0.0f) {
    return float2(-100.0f, -100.0f);
  }

  return float2(B0 * C1 - B1 * C0, -A0 * C1 + A1 * C0) / dem;
}

static Vector<float2> center_2_points_1_line(const float2 p0,
                                             const float2 p1,
                                             const float2 e00,
                                             const float2 e01)
{
  if (is_point_close(e00, e01)) {
    return {};
  }

  if (is_point_close(p0, e00) && is_point_close(p1, e01)) {
    return {};
  }
  if (is_point_close(p0, e01) && is_point_close(p1, e00)) {
    return {};
  }
  if (is_point_close(p0, e00)) {
    const float2 p = evaluate_point_on_parabola(0.0f, e00, e01, p1);
    return {p};
  }
  if (is_point_close(p0, e01)) {
    const float2 p = evaluate_point_on_parabola(1.0f, e00, e01, p1);
    return {p};
  }
  if (is_point_close(p1, e00)) {
    const float2 p = evaluate_point_on_parabola(0.0f, e00, e01, p0);
    return {p};
  }
  if (is_point_close(p1, e01)) {
    const float2 p = evaluate_point_on_parabola(1.0f, e00, e01, p0);
    return {p};
  }

  const float2 D0 = (e01 - e00) / math::length(e01 - e00);
  const float2 T0 = math::orthogonal(D0);

  const float x00 = math::dot(p0 - e00, D0);
  const float y00 = math::dot(p0 - e00, T0);
  const float x01 = math::dot(p1 - e00, D0);
  const float y01 = math::dot(p1 - e00, T0);

  const float E0x = x00 - x01;
  const float E0y = y00 - y01;
  const float E0z = -math::dot(float2(x00 + x01, y00 + y01), float2(x00 - x01, y00 - y01)) / 2.0f;

  const float a = E0y;
  const float b = 2.0f * (E0x * y00 - x00 * E0y);
  const float c = x00 * x00 * E0y + y00 * y00 * E0y + 2.0f * E0z * y00;

  if (a == 0.0f) {
    return {};
  }

  if (b * b - 4.0f * a * c < 0.0f) {
    return {};
  }

  if (b == 0.0f) {
    const float X0 = 0.0f;
    const float Y0 = -(E0z + X0 * E0x) / E0y;
    return {e00 + D0 * X0 + Y0 * T0};
  }

  if (a == 0.0f) {
    const float X0 = -c / b;
    /* TODO */
    const float Y0 = -(E0z + X0 * E0x) / E0y;
    return {e00 + D0 * X0 + Y0 * T0};
  }

  const float2 X0 = float2((-b + sqrt(b * b - 4.0f * a * c)) / (2.0f * a),
                           (-b - sqrt(b * b - 4.0f * a * c)) / (2.0f * a));

  const float2 Y0 = -(E0z + X0 * E0x) / E0y;

  return {e00 + D0 * X0[0] + Y0[0] * T0, e00 + D0 * X0[1] + Y0[1] * T0};
}

static Vector<float2> center_1_point_2_lines(
    const float2 p0, const float2 e00, const float2 e01, const float2 e10, const float2 e11)
{
  if (is_point_close(e00, e11) && is_point_close(e01, e10)) {
    if (is_point_close(p0, e00)) {
      return {p0};
    }
    if (is_point_close(p0, e01)) {
      return {p0};
    }
    return {};
  }

  const float l0 = math::length(e01 - e00);

  if (l0 == 0.0f) {
    return {};
  }

  const float2 D0 = (e01 - e00) / l0;
  const float2 T0 = math::orthogonal(D0);

  const float X0 = math::dot(e10 - e00, D0);
  const float Y0 = math::dot(e10 - e00, T0);
  const float X1 = math::dot(e11 - e00, D0);
  const float Y1 = math::dot(e11 - e00, T0);
  const float x00 = math::dot(p0 - e00, D0);
  const float y00 = math::dot(p0 - e00, T0);

  const float E2x = -(Y1 - Y0);
  const float E2y = X1 - X0;
  const float E2z = math::dot(float2(-X0, -Y0), float2(E2x, E2y));

  const float E0x = E2x;
  const float E0y = E2y - math::length(float2(E2x, E2y));
  const float E0z = E2z;

  const float a = E0y;
  const float b = 2.0f * (E0x * y00 - x00 * E0y);
  const float c = x00 * x00 * E0y + y00 * y00 * E0y + 2.0f * E0z * y00;

  if (a == 0.0f) {
    return {};
  }

  if (b * b - 4.0f * a * c < 0.0f) {
    return {};
  }

  if (b == 0.0f) {
    const float X0_ = 0.0f;
    const float Y0_ = -(E0z + X0_ * E0x) / E0y;
    return {e00 + D0 * X0_ + Y0_ * T0};
  }

  if (a == 0.0f) {
    const float X0_ = -c / b;
    /* TODO */
    const float Y0_ = -(E0z + X0_ * E0x) / E0y;
    return {e00 + D0 * X0_ + Y0_ * T0};
  }

  const float2 X0_ = float2((-b + sqrt(b * b - 4.0f * a * c)) / (2.0f * a),
                            (-b - sqrt(b * b - 4.0f * a * c)) / (2.0f * a));

  const float2 Y0_ = -(E0z + X0_ * E0x) / E0y;

  return {e00 + D0 * X0_[0] + Y0_[0] * T0, e00 + D0 * X0_[1] + Y0_[1] * T0};
}

static HomogeneousPoint center_3_lines(const float2 e00,
                                       const float2 e01,
                                       const float2 e10,
                                       const float2 e11,
                                       const float2 e20,
                                       const float2 e21)
{
  const float l0 = math::length(e01 - e00);
  const float l1 = math::length(e11 - e10);
  const float l2 = math::length(e21 - e20);

  if (l0 == 0.0f || l1 == 0.0f || l2 == 0.0f) {
    return HomogeneousPoint(0.0f);
  }

  const float2 D0 = (e01 - e00) / l0;
  const float2 D1 = (e11 - e10) / l1;
  const float2 D2 = (e21 - e20) / l2;
  const float2 T0 = math::orthogonal(D0);
  const float2 T1 = math::orthogonal(D1);
  const float2 T2 = math::orthogonal(D2);
  const float E0a = T0[0];
  const float E0b = T0[1];
  const float E0c = math::dot(-e00, T0);
  const float E1a = T1[0];
  const float E1b = T1[1];
  const float E1c = math::dot(-e10, T1);
  const float E2a = T2[0];
  const float E2b = T2[1];
  const float E2c = math::dot(-e20, T2);

  const float A0 = E0a - E1a;
  const float B0 = E0b - E1b;
  const float C0 = E0c - E1c;
  const float A1 = E1a - E2a;
  const float B1 = E1b - E2b;
  const float C1 = E1c - E2c;

  return HomogeneousPoint(B0 * C1 - B1 * C0, -A0 * C1 + A1 * C0, A0 * B1 - A1 * B0);
}

static Vector<float2> border_2_point(const float2 p0, const float2 p1)
{
  const float Ex = (p0[0] - p1[0]) * 2.0f;
  const float Ey = (p0[1] - p1[1]) * 2.0f;
  const float Ez = math::dot(p0 + p1, p1 - p0);

  Vector<float2> P0;

  if (Ex != 0.0) {
    P0.append(float2((-Border_Size * Ey - Ez) / Ex, Border_Size));
    P0.append(float2((Border_Size * Ey - Ez) / Ex, -Border_Size));
  }
  if (Ey != 0.0) {
    P0.append(float2(Border_Size, (-Border_Size * Ex - Ez) / Ey));
    P0.append(float2(-Border_Size, (Border_Size * Ex - Ez) / Ey));
  }

  Vector<float2> P;

  for (const float2 p : P0) {
    if (is_inside_border(p)) {
      P.append(p);
    }
  }

  return P;
}

static Vector<float2> border_1_point_1_line(const float2 p0, const float2 e00, const float2 e01)
{
  Vector<float2> P0;

  if (is_point_close(p0, e00)) {
    const float Ex = p0.x - e01.x;
    const float Ey = p0.y - e01.y;
    const float Ez = -math::dot(p0, p0 - e01);

    if (Ex != 0.0) {
      P0.append(float2((-Border_Size * Ey - Ez) / Ex, Border_Size));
      P0.append(float2((Border_Size * Ey - Ez) / Ex, -Border_Size));
    }
    if (Ey != 0.0) {
      P0.append(float2(Border_Size, (-Border_Size * Ex - Ez) / Ey));
      P0.append(float2(-Border_Size, (Border_Size * Ex - Ez) / Ey));
    }

    Vector<float2> P;
    for (const float2 p : P0) {
      if (is_inside_border(p)) {
        P.append(p);
      }
    }
    return P;
  }
  if (is_point_close(p0, e01)) {
    const float Ex = p0.x - e00.x;
    const float Ey = p0.y - e00.y;
    const float Ez = -math::dot(p0, p0 - e00);

    if (Ex != 0.0) {
      P0.append(float2((-Border_Size * Ey - Ez) / Ex, Border_Size));
      P0.append(float2((Border_Size * Ey - Ez) / Ex, -Border_Size));
    }
    if (Ey != 0.0) {
      P0.append(float2(Border_Size, (-Border_Size * Ex - Ez) / Ey));
      P0.append(float2(-Border_Size, (Border_Size * Ex - Ez) / Ey));
    }

    Vector<float2> P;
    for (const float2 p : P0) {
      if (is_inside_border(p)) {
        P.append(p);
      }
    }
    return P;
  }

  const float l0 = math::length(e01 - e00);

  if (l0 == 0.0f) {
    return {};
  }

  const float2 D0 = (e01 - e00) / l0;
  const float2 T0 = math::orthogonal(D0);

  const std::array<float2, 4> border_points = {float2(-Border_Size, -Border_Size),
                                               float2(-Border_Size, +Border_Size),
                                               float2(+Border_Size, +Border_Size),
                                               float2(+Border_Size, -Border_Size)};

  const float x00 = math::dot(p0 - e00, D0);
  const float y00 = math::dot(p0 - e00, T0);

  for (const int i : IndexRange(4)) {
    const float2 b0 = border_points[i];
    const float2 b1 = border_points[(i + 1) % 4];

    const float X00 = math::dot(b0 - e00, D0);
    const float Y00 = math::dot(b0 - e00, T0);
    const float X01 = math::dot(b1 - e00, D0);
    const float Y01 = math::dot(b1 - e00, T0);

    const float E0x = X01 - X00;
    const float E0y = Y01 - Y00;
    const float E0z = -math::dot(float2(X00, Y00), float2(E0x, E0y));

    const float a = E0y;
    const float b = 2.0f * (E0x * y00 - x00 * E0y);
    const float c = x00 * x00 * E0y + y00 * y00 * E0y + 2.0f * E0z * y00;

    if (a == 0.0f) {
      continue;
    }

    if (b * b - 4.0f * a * c < 0.0f) {
      continue;
    }

    if (b == 0.0f) {
      const float X0_ = 0.0f;
      const float Y0_ = -(E0z + X0_ * E0x) / E0y;
      P0.append(e00 + D0 * X0_ + Y0_ * T0);
    }

    if (a == 0.0f) {
      const float X0_ = -c / b;
      /* TODO */
      const float Y0_ = -(E0z + X0_ * E0x) / E0y;
      P0.append(e00 + D0 * X0_ + Y0_ * T0);
    }

    const float2 X0_ = float2((-b + sqrt(b * b - 4.0f * a * c)) / (2.0f * a),
                              (-b - sqrt(b * b - 4.0f * a * c)) / (2.0f * a));

    const float2 Y0_ = -(E0z + X0_ * E0x) / E0y;

    P0.append(e00 + D0 * X0_[0] + Y0_[0] * T0);
    P0.append(e00 + D0 * X0_[1] + Y0_[1] * T0);
  }

  Vector<float2> P;
  for (const float2 p : P0) {
    if (is_inside_border(p)) {
      P.append(p);
    }
  }

  return P;
}

static Vector<float2> border_2_lines(const float2 e00,
                                     const float2 e01,
                                     const float2 e10,
                                     const float2 e11)
{
  const float l0 = math::length(e01 - e00);
  const float l1 = math::length(e11 - e10);

  if (l0 == 0.0f || l1 == 0.0f) {
    return {};
  }

  const float2 D0 = (e01 - e00) / l0;
  const float2 D1 = (e11 - e10) / l1;
  const float2 T0 = math::orthogonal(D0);
  const float2 T1 = math::orthogonal(D1);

  const float E0x = T0[0];
  const float E0y = T0[1];
  const float E0z = -math::dot(e00, T0);
  const float E1x = T1[0];
  const float E1y = T1[1];
  const float E1z = -math::dot(e10, T1);

  const float Ex = E0x - E1x;
  const float Ey = E0y - E1y;
  const float Ez = E0z - E1z;

  Vector<float2> P0;

  if (Ex != 0.0) {
    P0.append(float2((-Border_Size * Ey - Ez) / Ex, Border_Size));
    P0.append(float2((Border_Size * Ey - Ez) / Ex, -Border_Size));
  }
  if (Ey != 0.0) {
    P0.append(float2(Border_Size, (-Border_Size * Ex - Ez) / Ey));
    P0.append(float2(-Border_Size, (Border_Size * Ex - Ez) / Ey));
  }

  Vector<float2> P;

  for (const float2 p : P0) {
    if (is_inside_border(p)) {
      P.append(p);
    }
  }

  return P;
}

static std::optional<float> site_distance(const SiteInfo &site, const float2 &C)
{
  if (site.site_type == SiteType::Point) {
    return math::length(site.vert.co - C);
  }
  BLI_assert(site.site_type == SiteType::Line);

  const float2 e00 = site.vert.co;
  const float2 e01 = site.other_vert.co;

  const float l = math::distance(e01, e00);

  if (l == 0.0f) {
    return std::nullopt;
  }

  const float2 D0 = (e01 - e00) / l;
  const float2 T0 = math::orthogonal(D0);
  const float t = math::dot(C - e00, D0);
  const float d = math::dot(C - e00, T0);

  if (is_close(d, 0.0001f)) {
    if (is_close(t, 0.001f)) {
      return d;
    }
    if (is_close(t - l, 0.001f)) {
      return d;
    }
    if (t < 0.0f || t > l) {
      return std::nullopt;
    }
    return 0.0f;
  }
  if (d < 0.0f) {
    return std::nullopt;
  }

  if (is_close(t, 0.001f)) {
    return d;
  }
  if (is_close(t - l, 0.001f)) {
    return d;
  }

  if (t < 0.0f || t > l) {
    return std::nullopt;
  }
  return d;
}

static HomogeneousPoint ab_to_xy_2_line(
    const float2 ab, const float2 e00, const float2 e01, const float2 e10, const float2 e11)
{
  const float l0 = math::length(e01 - e00);
  const float l1 = math::length(e11 - e10);

  if (l0 == 0.0f || l1 == 0.0f) {
    return HomogeneousPoint(0.0f);
  }

  const float2 D0 = (e01 - e00) / l0;
  const float2 D1 = (e11 - e10) / l1;
  const float2 T0 = math::orthogonal(D0);
  const float2 T1 = math::orthogonal(D1);

  const HomogeneousPoint h = HomogeneousPoint(
      float2(math::dot(ab, float2(T1.y, -T0.y)), math::dot(ab, float2(-T1.x, T0.x))) +
          math::dot(e00, T0) * D1 - math::dot(e10, T1) * D0,
      math::dot(D1, T0));

  return h;
}

static Array<float2> ab_to_xy_line_point(const float2 ab,
                                         const float2 e00,
                                         const float2 e01,
                                         const float2 p0)
{
  const float l = math::length(e01 - e00);

  if (l == 0.0f) {
    return {};
  }

  const float2 D0 = (e01 - e00) / l;
  const float2 T0 = math::orthogonal(D0);

  const float quad_a = (T0.y * T0.y) / (T0.x * T0.x) + 1.0f;
  const float quad_b = (p0.x - (ab.x + math::dot(e00, T0)) / T0.x) * 2.0f * T0.y / T0.x -
                       2.0f * p0.y;
  const float quad_c = ((ab.x + math::dot(e00, T0)) / T0.x) *
                           ((ab.x + math::dot(e00, T0)) / T0.x) -
                       ((ab.x + math::dot(e00, T0)) / T0.x) * 2.0f * p0.x + p0.x * p0.x +
                       p0.y * p0.y - ab.y * ab.y;

  if (quad_a == 0.0f) {
    return {};
  }

  if (quad_b * quad_b - 4.0f * quad_a * quad_c < 0.0f) {
    return {};
  }

  // if (b == 0.0f) {
  // }

  // if (a == 0.0f) {
  //   const float X0_ = -c / b;
  //   /* TODO */
  //   const float Y0_ = -(E0z + X0_ * E0x) / E0y;
  //   P0.append(e00 + D0 * X0_ + Y0_ * T0);
  // }

  const float y0 = (-quad_b + sqrt(quad_b * quad_b - 4.0f * quad_a * quad_c)) / (2.0f * quad_a);
  const float y1 = (-quad_b - sqrt(quad_b * quad_b - 4.0f * quad_a * quad_c)) / (2.0f * quad_a);
  const float x0 = (ab.x + math::dot(e00, T0) - y0 * T0.y) / T0.x;
  const float x1 = (ab.x + math::dot(e00, T0) - y1 * T0.y) / T0.x;

  return {float2(x0, y0), float2(x1, y1)};
}

static Array<float2> ab_to_xy_point_point(const float2 ab, const float2 p0, const float2 p1)
{
  const float a = ab.x;
  const float b = ab.y;

  const float l = math::length(p1 - p0);

  if (l == 0.0f) {
    return {};
  }

  const float2 D0 = (p1 - p0) / l;
  const float2 T0 = math::orthogonal(D0);

  const float T = (a * a - b * b + l * l) / (2.0f * l);

  const float2 O = p0 + T * D0;
  const float2 N = sqrt(a * a - T * T) * T0;

  return {O + N, O - N};
}

static Array<float2> ab_to_xy_site(const float2 ab, const SiteInfo &site_i, const SiteInfo &site_j)
{
  if (site_i.site_type == SiteType::Line && site_j.site_type == SiteType::Line) {
    const float2 &e00 = site_i.vert.co;
    const float2 &e01 = site_i.other_vert.co;
    const float2 &e10 = site_j.vert.co;
    const float2 &e11 = site_j.other_vert.co;
    const HomogeneousPoint h = ab_to_xy_2_line(ab, e00, e01, e10, e11);
    if (is_point_at_infinity(h)) {
      return {};
    }
    return {homogeneous_to_float2(h)};
  }
  else if (site_i.site_type == SiteType::Point && site_j.site_type == SiteType::Line) {
    const float2 &p0 = site_i.vert.co;
    const float2 &e10 = site_j.vert.co;
    const float2 &e11 = site_j.other_vert.co;
    return ab_to_xy_line_point(ab, e10, e11, p0);
  }
  else if (site_i.site_type == SiteType::Line && site_j.site_type == SiteType::Point) {
    const float2 &p0 = site_j.vert.co;
    const float2 &e10 = site_i.vert.co;
    const float2 &e11 = site_i.other_vert.co;
    return ab_to_xy_line_point(float2(ab.y, ab.x), e10, e11, p0);
  }
  else if (site_i.site_type == SiteType::Point && site_j.site_type == SiteType::Point) {
    const float2 &p0 = site_i.vert.co;
    const float2 &p1 = site_j.vert.co;
    return ab_to_xy_point_point(ab, p0, p1);
  }

  BLI_assert_unreachable();
  return {};
};

static Vector<SiteInfo> create_sites(const bke::CurvesGeometry &curves,
                                     const IndexMask &strokes,
                                     const ProjectionFunc project_func)
{
  const OffsetIndices<int> points_by_curve = curves.points_by_curve();
  const Span<float3> input_positions = curves.positions();
  const VArray<bool> input_cyclic = curves.cyclic();

  Vector<SiteInfo> sites;

  int orig_index = 0;
  strokes.foreach_index([&](const int curve_i) {
    for (const int point_i : points_by_curve[curve_i]) {
      SiteInfo site = SiteInfo();
      site.site_type = SiteType::Point;
      site.vert.co = float2(project_func(input_positions[point_i]));
      site.orig_index = orig_index;
      orig_index++;

      sites.append(site);
    }
  });

  strokes.foreach_index([&](const int curve_i) {
    const IndexRange points = points_by_curve[curve_i];
    const bool cyclic_i = input_cyclic[curve_i];

    for (const int point_i : points.drop_back(cyclic_i ? 0 : 1)) {
      const float3 pos0 = input_positions[point_i];
      const float3 pos1 =
          input_positions[(point_i + 1 - points.first() + points.size()) % points.size() +
                          points.first()];

      SiteInfo site0 = SiteInfo();
      SiteInfo site1 = SiteInfo();
      site0.site_type = SiteType::Line;
      site1.site_type = SiteType::Line;
      site0.vert.co = project_func(pos0);
      site1.vert.co = project_func(pos1);

      site0.other_vert = site1.vert;
      site1.other_vert = site0.vert;

      site0.orig_index = orig_index;
      orig_index++;
      site1.orig_index = orig_index;
      orig_index++;

      sites.append(site0);
      sites.append(site1);
    }
  });

  return sites;
}

static bke::CurvesGeometry create_curves_from_cells(const Span<Cell> cells,
                                                    const Span<Edge> all_edge,
                                                    const Span<OutData> out_points,
                                                    const ReprojectionFunc reproject_func)
{
  Vector<float2> points;
  Vector<int> points_offsets;
  int point_offset = 0;

  auto create_cell = [&](const int cell_i) {
    const Cell &cell = cells[cell_i];

    const int first_edge = cell.edge;
    int edge_i = first_edge;

    /* Should never happen. */
    if (edge_i == NULL_INDEX) {
      return;
    }

    points_offsets.append(point_offset);

    edge_i = all_edge[edge_i].next_edge;

    /* Should never happen. */
    if (edge_i == NULL_INDEX) {
      const Edge &edge = all_edge[first_edge];

      points.append(out_points[edge.start_point].co);
      points.append(out_points[all_edge[edge.other].start_point].co);
      point_offset++;
      point_offset++;
      return;
    }

    const Edge &edge = all_edge[edge_i];

    points.append(out_points[edge.start_point].co);
    point_offset++;

    int num = 0;

    printf("while start\n");
    while (edge_i != first_edge) {
      printf("edge_i %i\n", edge_i);
      edge_i = all_edge[edge_i].next_edge;

      /* Should never happen. */
      if (edge_i == NULL_INDEX) {
        return;
      }

      const Edge &edge = all_edge[edge_i];

      points.append(out_points[edge.start_point].co);
      point_offset++;
      num++;

      if (num > 100) {
        printf("num max\n");
        return;
      }
    }
  };

  for (const int cell_i : cells.index_range()) {
    create_cell(cell_i);
  }

  points_offsets.append(point_offset);

  if (points.is_empty()) {
    return {};
  }

  bke::CurvesGeometry dst_curves(points.size(), points_offsets.size() - 1);
  dst_curves.offsets_for_write().copy_from(points_offsets);

  for (const int i : points.index_range()) {
    dst_curves.positions_for_write()[i] = reproject_func(points[i]);
  }

  dst_curves.fill_curve_types(CURVE_TYPE_POLY);

  bke::MutableAttributeAccessor attributes = dst_curves.attributes_for_write();

  bke::SpanAttributeWriter<int> fill_ids = attributes.ensure_for_write_span<int>(
      "fill_id", bke::AttrDomain::Curve);
  for (const int i : dst_curves.curves_range()) {
    fill_ids.span[i] = i + 1;
  }
  fill_ids.finish();

  bke::SpanAttributeWriter<float> fill_opacity = attributes.ensure_for_write_span<float>(
      "fill_opacity", bke::AttrDomain::Curve);
  fill_opacity.span.fill(1.0f);
  fill_opacity.finish();

  return dst_curves;
}

static bke::CurvesGeometry create_curves_from_edges(const Span<Edge> all_edge,
                                                    const IndexMask edge_mask,
                                                    const Span<OutData> out_points,
                                                    const ReprojectionFunc reproject_func)
{
  bke::CurvesGeometry dst_curves(edge_mask.size() * 2, edge_mask.size());

  Array<int> out_offsets(edge_mask.size() + 1);

  for (const int i : edge_mask.index_range()) {
    out_offsets[i] = i * 2;
  }

  out_offsets.last() = edge_mask.size() * 2;

  Array<float3> out_positions(edge_mask.size() * 2);

  edge_mask.foreach_index([&](const int edge_index, const int pos) {
    const Edge &edge = all_edge[edge_index];
    const Edge &edge_other = all_edge[edge.other];
    out_positions[pos * 2 + 0] = reproject_func(out_points[edge.start_point].co);
    out_positions[pos * 2 + 1] = reproject_func(out_points[edge_other.start_point].co);
  });

  dst_curves.offsets_for_write().copy_from(out_offsets);
  dst_curves.positions_for_write().copy_from(out_positions);
  dst_curves.fill_curve_types(CURVE_TYPE_POLY);

  return dst_curves;
}

static bke::CurvesGeometry create_curves_from_points(const Span<OutData> out_points,
                                                     const IndexMask point_mask,
                                                     const ReprojectionFunc reproject_func)
{
  bke::CurvesGeometry dst_curves(point_mask.size(), point_mask.size());
  MutableSpan<float3> positions = dst_curves.positions_for_write();

  point_mask.foreach_index([&](const int point_index, const int pos) {
    positions[pos] = reproject_func(out_points[point_index].co);
  });

  array_utils::fill_index_range<int>(dst_curves.offsets_for_write());
  dst_curves.fill_curve_types(CURVE_TYPE_POLY);

  return dst_curves;
}

class VoronoiDiagram {
 public:
  Vector<SiteInfo> sites;
  Vector<OutData> out_points;
  Vector<Edge> all_edge;
  Array<Cell> cells;
};

static bke::CurvesGeometry create_smooth_curves(const VoronoiDiagram &vori_a,
                                                const VoronoiDiagram &vori_b,
                                                const int resolution,
                                                const float smooth_k,
                                                const OperationMode operation_mode,
                                                const ReprojectionFunc reproject_func)
{
  Array<float2> ab_points(resolution + 2);

  for (const int i : ab_points.index_range()) {
    const float t = float(i) / float(ab_points.size() - 1);
    ab_points[i] = float2((1.0f - t) * (1.0f - t), t * t) * 4.0f * smooth_k;
  }

  Vector<float2> points;
  Vector<int> points_offsets;

  auto check_point = [&](const float2 xy, const VoronoiDiagram &vori, const SiteInfo &site) {
    const std::optional<float> d = site_distance(site, xy);

    if (!d) {
      return false;
    }

    for (const int l : vori.sites.index_range()) {
      const std::optional<float> l_d = site_distance(vori.sites[l], xy);
      if (!l_d) {
        continue;
      }
      if (is_close(*l_d - *d, 0.01f)) {
        continue;
      }
      if (*l_d < *d) {
        return false;
      }
    }

    return true;
  };

  auto add_offset = [&]() {
    if (points_offsets.is_empty() || points_offsets.last() != points.size()) {
      points_offsets.append(points.size());
    }
  };

  auto point_inside = [&](const float2 xy, const VoronoiDiagram &vori) {
    Vector<float2> curve;

    for (const int k : vori.sites.index_range()) {
      const SiteInfo &site = vori.sites[k];
      if (site.site_type == SiteType::Point) {
        curve.append(site.vert.co);
      }
    }

    if (curve.size() <= 2) {
      return false;
    }

    if (!isect_point_poly_v2(xy, reinterpret_cast<const float (*)[2]>(curve.data()), curve.size()))
    {
      return false;
    }

    return true;
  };

  auto check_operation_rule = [&](const bool inside_a, const bool inside_b) {
    if (operation_mode == OperationMode::Union) {
      return !(inside_a || inside_b);
    }
    if (operation_mode == OperationMode::Intersect) {
      return inside_a && inside_b;
    }
    if (operation_mode == OperationMode::Difference) {
      return inside_a && !inside_b;
    }
    BLI_assert_unreachable();
    return false;
  };

  auto try_add_point = [&](const float2 xy, const bool valid) {
    if (valid) {
      points.append(xy);
    }
    else {
      add_offset();
    }
  };

  auto create_cell = [&](const int cell_i, const int cell_j) {
    const SiteInfo &site_i = vori_a.sites[cell_i];
    const SiteInfo &site_j = vori_b.sites[cell_j];

    for (const int n : ab_points.index_range().drop_back(1)) {
      const Array<float2> xy_points_n0 = ab_to_xy_site(ab_points[n + 0], site_i, site_j);
      const Array<float2> xy_points_n1 = ab_to_xy_site(ab_points[n + 1], site_i, site_j);
      BLI_assert(xy_points_n0.size() <= 2);
      BLI_assert(xy_points_n1.size() <= 2);

      Array<bool> is_valid_n0(xy_points_n0.size(), false);
      Array<bool> is_valid_n1(xy_points_n1.size(), false);

      for (const int k : xy_points_n0.index_range()) {
        const float2 xy = xy_points_n0[k];
        if (!check_point(xy, vori_a, site_i)) {
          continue;
        }
        if (!check_point(xy, vori_b, site_j)) {
          continue;
        }
        const bool inside_a = point_inside(xy, vori_a);
        const bool inside_b = point_inside(xy, vori_b);
        /* Skip any points inside. */
        if (!check_operation_rule(inside_a, inside_b)) {
          continue;
        }
        is_valid_n0[k] = true;
      }
      for (const int k : xy_points_n1.index_range()) {
        const float2 xy = xy_points_n1[k];
        if (!check_point(xy, vori_a, site_i)) {
          continue;
        }
        if (!check_point(xy, vori_b, site_j)) {
          continue;
        }
        const bool inside_a = point_inside(xy, vori_a);
        const bool inside_b = point_inside(xy, vori_b);
        /* Skip any points inside. */
        if (!check_operation_rule(inside_a, inside_b)) {
          continue;
        }
        is_valid_n1[k] = true;
      }

      if (xy_points_n0.size() == 2 && xy_points_n1.size() == 0) {
        add_offset();
        try_add_point(xy_points_n0[0], is_valid_n0[0]);
        try_add_point(xy_points_n0[1], is_valid_n0[1]);
      }
      else if (xy_points_n0.size() == 1 && xy_points_n1.size() == 1) {
        add_offset();
        try_add_point(xy_points_n0[0], is_valid_n0[0]);
        try_add_point(xy_points_n1[0], is_valid_n1[0]);
      }
      else if (xy_points_n0.size() == 2 && xy_points_n1.size() == 1) {
        add_offset();
        try_add_point(xy_points_n0[0], is_valid_n0[0]);
        try_add_point(xy_points_n1[0], is_valid_n1[0]);
        try_add_point(xy_points_n0[1], is_valid_n0[1]);
      }
      else if (xy_points_n0.size() == 0 && xy_points_n1.size() == 2) {
        add_offset();
        try_add_point(xy_points_n1[0], is_valid_n1[0]);
        try_add_point(xy_points_n1[1], is_valid_n1[1]);
      }
      else if (xy_points_n0.size() == 1 && xy_points_n1.size() == 2) {
        add_offset();
        try_add_point(xy_points_n1[0], is_valid_n1[0]);
        try_add_point(xy_points_n0[0], is_valid_n0[0]);
        try_add_point(xy_points_n1[1], is_valid_n1[1]);
      }
      else if (xy_points_n0.size() == 2 && xy_points_n1.size() == 2) {
        add_offset();
        try_add_point(xy_points_n0[0], is_valid_n0[0]);
        try_add_point(xy_points_n1[0], is_valid_n1[0]);

        add_offset();
        try_add_point(xy_points_n0[1], is_valid_n0[1]);
        try_add_point(xy_points_n1[1], is_valid_n1[1]);
      }
    }
  };

  for (const int cell_i : vori_a.cells.index_range()) {
    for (const int cell_j : vori_b.cells.index_range()) {
      create_cell(cell_i, cell_j);
    }
  }

  if (points.is_empty()) {
    return {};
  }

  add_offset();

  bke::CurvesGeometry dst_curves(points.size(), points_offsets.size() - 1);
  dst_curves.offsets_for_write().copy_from(points_offsets);

  for (const int i : points.index_range()) {
    dst_curves.positions_for_write()[i] = reproject_func(points[i]);
  }

  dst_curves.fill_curve_types(CURVE_TYPE_POLY);

  bke::MutableAttributeAccessor attributes = dst_curves.attributes_for_write();

  bke::SpanAttributeWriter<int> fill_ids = attributes.ensure_for_write_span<int>(
      "fill_id", bke::AttrDomain::Curve);
  for (const int i : dst_curves.curves_range()) {
    // fill_ids.span[i] = i + 1;
    fill_ids.span[i] = 0;
  }
  fill_ids.finish();

  bke::SpanAttributeWriter<float> fill_opacity = attributes.ensure_for_write_span<float>(
      "fill_opacity", bke::AttrDomain::Curve);
  fill_opacity.span.fill(1.0f);
  fill_opacity.finish();

  return dst_curves;
}

static bool get_flip(const std::optional<SiteInfo> &site0,
                     const std::optional<SiteInfo> &site1,
                     const float2 L0,
                     const float2 L1)
{
  if (site1 && site0) {
    if (site1->site_type == SiteType::Point) {
      if (site0->site_type == SiteType::Point) {
        if (math::dot(site1->vert.co - L0, math::orthogonal(L1 - L0)) > 0.0f) {
          return true;
        }
      }
      else if (site0->site_type == SiteType::Line) {
        if (is_point_close(site1->vert.co, L1)) {
          int S = 1;
          if (is_point_close(site0->vert.co, L1)) {
            S = -1;
          }
          if (math::dot(L0 - site0->vert.co,
                        math::orthogonal(site0->other_vert.co - site0->vert.co)) *
                  S >
              0.0f)
          {
            return true;
          }
        }
        else if (is_point_close(site1->vert.co, L0)) {
          int S = 1;
          if (is_point_close(site0->vert.co, L0)) {
            S = -1;
          }
          if (math::dot(L1 - site0->vert.co,
                        math::orthogonal(site0->other_vert.co - site0->vert.co)) *
                  S <
              0.0f)
          {
            return true;
          }
        }
        else if (side_of_prabla(site1->vert.co, L0, L1, site0->vert.co)) {
          return true;
        }
      }
    }
    else if (site1->site_type == SiteType::Line) {
      if (site0->site_type == SiteType::Point) {
        if (is_point_close(site0->vert.co, L1)) {
          int S = 1;
          if (is_point_close(site1->vert.co, L1)) {
            S = -1;
          }
          if (math::dot(L0 - site1->vert.co,
                        math::orthogonal(site1->other_vert.co - site1->vert.co)) *
                  S <
              0.0f)
          {
            return true;
          }
        }
        else if (is_point_close(site0->vert.co, L0)) {
          int S = 1;
          if (is_point_close(site1->vert.co, L0)) {
            S = -1;
          }
          if (math::dot(L1 - site1->vert.co,
                        math::orthogonal(site1->other_vert.co - site1->vert.co)) *
                  S >
              0.0f)
          {
            return true;
          }
        }
        else if (!side_of_prabla(site0->vert.co, L0, L1, site1->vert.co)) {
          return true;
        }
      }
      else if (site0->site_type == SiteType::Line) {
        if (is_point_close(site0->vert.co, L1)) {
          return true;
        }
        else if (is_point_close(site0->vert.co, L0)) {
          if (is_point_close(site1->vert.co, L1)) {
            return false;
          }
          return true;
        }
        if (math::dot(math::orthogonal(site0->other_vert.co - site0->vert.co),
                      math::orthogonal(L1 - L0)) > 0.0f)
        {
          return true;
        }
      }
    }
  }
  else if (site1) {
    if (site1->site_type == SiteType::Point) {
      if (math::dot(site1->vert.co - L0, math::orthogonal(L1 - L0)) < 0.0f) {
        return true;
      }
    }
    else if (site1->site_type == SiteType::Line) {
      if (math::dot(math::orthogonal(site1->other_vert.co - site1->vert.co),
                    math::orthogonal(L1 - L0)) < 0.0f)
      {
        return true;
      }
    }
  }
  else {
    BLI_assert(site0);
    if (site0->site_type == SiteType::Point) {
      if (math::dot(site0->vert.co - L0, math::orthogonal(L1 - L0)) < 0.0f) {
        return true;
      }
    }
    else if (site0->site_type == SiteType::Line) {
      if (math::dot(math::orthogonal(site0->other_vert.co - site0->vert.co),
                    math::orthogonal(L1 - L0)) > 0.0f)
      {
        return true;
      }
    }
  }

  return false;
}

static VoronoiDiagram create_voronoi_diagram(const bke::CurvesGeometry &curves,
                                             const IndexMask &strokes,
                                             const ProjectionFunc project_func)
{
  Vector<SiteInfo> sites = create_sites(curves, strokes, project_func);

  Vector<OutData> out_points;

  auto add_out_point = [&](const OutData &out) {
    for (const int i : out_points.index_range()) {
      const OutData &out_i = out_points[i];
      if (is_point_close(out_i.co, out.co)) {
        for (const int share_i : out.share) {
          out_points[i].share.add(share_i);
        }
        return;
      }
    }
    out_points.append(out);
  };

  for (const int i : sites.index_range()) {
    for (const int j : sites.index_range()) {
      for (const int k : sites.index_range()) {
        if (i >= j) {
          continue;
        }
        if (j >= k) {
          continue;
        }

        const SiteInfo &site_i = sites[i];
        const SiteInfo &site_j = sites[j];
        const SiteInfo &site_k = sites[k];

        Vector<float2> C;

        if (site_i.site_type == SiteType::Point && site_j.site_type == SiteType::Point &&
            site_k.site_type == SiteType::Point)
        {
          C.append(center_3_points(site_i.vert.co, site_j.vert.co, site_k.vert.co));
        }

        else if (site_i.site_type == SiteType::Point && site_j.site_type == SiteType::Point &&
                 site_k.site_type == SiteType::Line)
        {
          C.extend(center_2_points_1_line(
              site_i.vert.co, site_j.vert.co, site_k.vert.co, site_k.other_vert.co));
        }
        else if (site_i.site_type == SiteType::Point && site_j.site_type == SiteType::Line &&
                 site_k.site_type == SiteType::Point)
        {
          C.extend(center_2_points_1_line(
              site_i.vert.co, site_k.vert.co, site_j.vert.co, site_j.other_vert.co));
        }
        else if (site_i.site_type == SiteType::Line && site_j.site_type == SiteType::Point &&
                 site_k.site_type == SiteType::Point)
        {
          C.extend(center_2_points_1_line(
              site_j.vert.co, site_k.vert.co, site_i.vert.co, site_i.other_vert.co));
        }

        else if (site_i.site_type == SiteType::Point && site_j.site_type == SiteType::Line &&
                 site_k.site_type == SiteType::Line)
        {
          C.extend(center_1_point_2_lines(site_i.vert.co,
                                          site_j.vert.co,
                                          site_j.other_vert.co,
                                          site_k.vert.co,
                                          site_k.other_vert.co));
        }
        else if (site_i.site_type == SiteType::Line && site_j.site_type == SiteType::Point &&
                 site_k.site_type == SiteType::Line)
        {
          C.extend(center_1_point_2_lines(site_j.vert.co,
                                          site_i.vert.co,
                                          site_i.other_vert.co,
                                          site_k.vert.co,
                                          site_k.other_vert.co));
        }
        else if (site_i.site_type == SiteType::Line && site_j.site_type == SiteType::Line &&
                 site_k.site_type == SiteType::Point)
        {
          C.extend(center_1_point_2_lines(site_k.vert.co,
                                          site_i.vert.co,
                                          site_i.other_vert.co,
                                          site_j.vert.co,
                                          site_j.other_vert.co));
        }

        else if (site_i.site_type == SiteType::Line && site_j.site_type == SiteType::Line &&
                 site_k.site_type == SiteType::Line)
        {
          const HomogeneousPoint h = center_3_lines(site_i.vert.co,
                                                    site_i.other_vert.co,
                                                    site_j.vert.co,
                                                    site_j.other_vert.co,
                                                    site_k.vert.co,
                                                    site_k.other_vert.co);

          if (!is_point_at_infinity(h)) {
            C.append(homogeneous_to_float2(h));
          }
        }

        for (const int c_i : C.index_range()) {
          const float2 c = C[c_i];

          if (!is_inside_border(c)) {
            continue;
          }

          const std::optional<float> d = site_distance(site_i, c);

          if (!d) {
            continue;
          }

          if (!site_distance(site_j, c) || !site_distance(site_k, c)) {
            continue;
          }

          bool bad = false;

          for (const int l : sites.index_range()) {
            const std::optional<float> l_d = site_distance(sites[l], c);
            if (!l_d) {
              continue;
            }
            if (is_close(*l_d - *d, 0.01f)) {
              continue;
            }
            if (*l_d < *d) {
              bad = true;
            }
          }

          if (bad) {
            continue;
          }

          OutData out = OutData();
          out.co = c;
          out.share.add_multiple_new({i, j, k});

          add_out_point(out);
        }
      }
    }
  }

  for (const int i : sites.index_range()) {
    for (const int j : sites.index_range()) {
      if (i >= j) {
        continue;
      }

      const SiteInfo &site_i = sites[i];
      const SiteInfo &site_j = sites[j];

      Vector<float2> C;

      if (site_i.site_type == SiteType::Point && site_j.site_type == SiteType::Point) {
        C.extend(border_2_point(site_i.vert.co, site_j.vert.co));
      }

      else if (site_i.site_type == SiteType::Point && site_j.site_type == SiteType::Line) {
        C.extend(border_1_point_1_line(site_i.vert.co, site_j.vert.co, site_j.other_vert.co));
      }
      else if (site_i.site_type == SiteType::Line && site_j.site_type == SiteType::Point) {
        C.extend(border_1_point_1_line(site_j.vert.co, site_i.vert.co, site_i.other_vert.co));
      }

      else if (site_i.site_type == SiteType::Line && site_j.site_type == SiteType::Line) {
        C.extend(border_2_lines(
            site_i.vert.co, site_i.other_vert.co, site_j.vert.co, site_j.other_vert.co));
      }

      for (const int c_i : C.index_range()) {
        const float2 c = C[c_i];

        const std::optional<float> d = site_distance(site_i, c);

        if (!d) {
          continue;
        }

        if (!site_distance(site_j, c)) {
          continue;
        }

        bool bad = false;

        for (const int l : sites.index_range()) {
          const std::optional<float> l_d = site_distance(sites[l], c);
          if (!l_d) {
            continue;
          }
          if (is_close(*l_d - *d, 0.01f)) {
            continue;
          }
          if (*l_d < *d) {
            bad = true;
          }
        }

        if (bad) {
          continue;
        }

        OutData out = OutData();
        out.co = c;
        out.share.add_multiple_new({i, j});

        if (is_close(c.x + Border_Size, 0.001f)) {
          out.share.add_new(Border_Left);
        }
        else if (is_close(c.x - Border_Size, 0.001f)) {
          out.share.add_new(Border_Right);
        }
        else if (is_close(c.y + Border_Size, 0.001f)) {
          out.share.add_new(Border_Bottom);
        }
        else if (is_close(c.y - Border_Size, 0.001f)) {
          out.share.add_new(Border_Top);
        }

        add_out_point(out);
      }
    }
  }

  const std::array<float2, 4> border_points = {float2(-Border_Size, -Border_Size),
                                               float2(+Border_Size, -Border_Size),
                                               float2(-Border_Size, +Border_Size),
                                               float2(+Border_Size, +Border_Size)};
  const std::array<int, 4> side_1 = {Border_Left, Border_Right, Border_Left, Border_Right};
  const std::array<int, 4> side_2 = {Border_Bottom, Border_Bottom, Border_Top, Border_Top};

  for (const int i : IndexRange(4)) {
    int closest = NULL_INDEX;
    std::optional<float> closest_d;

    const float2 c = border_points[i];

    for (const int l : sites.index_range()) {
      const std::optional<float> l_d = site_distance(sites[l], c);
      if (!l_d) {
        continue;
      }
      if (!closest_d || *l_d < *closest_d) {
        closest = l;
        closest_d = l_d;
      }
    }

    OutData out = OutData();
    out.co = c;
    out.share.add_new(closest);
    out.share.add_new(side_1[i]);
    out.share.add_new(side_2[i]);

    add_out_point(out);
  }

  Vector<Edge> all_edge;

  for (const int i : out_points.index_range()) {
    for (const int j : out_points.index_range()) {
      if (i >= j) {
        continue;
      }

      const OutData &point_i = out_points[i];
      const OutData &point_j = out_points[j];

      Set<int> intersection;
      for (const int value_i : point_i.share) {
        if (point_j.share.contains(value_i)) {
          intersection.add_new(value_i);
        }
      }

      if (intersection.size() != 2) {
        continue;
      }

      Array<int> vintersection(2);

      int index = 0;
      for (const int value : intersection) {
        vintersection[index] = value;
        index++;
      }

      const std::optional<SiteInfo> site0 = vintersection[0] >= 0 ?
                                                std::make_optional(sites[vintersection[0]]) :
                                                std::nullopt;
      const std::optional<SiteInfo> site1 = vintersection[1] >= 0 ?
                                                std::make_optional(sites[vintersection[1]]) :
                                                std::nullopt;

      const bool flip = get_flip(site0, site1, point_i.co, point_j.co);

      Edge edge0 = Edge();
      Edge edge1 = Edge();
      edge0.other = all_edge.size() + 1;
      edge1.other = all_edge.size() + 0;

      if (flip) {
        edge0.src_id = vintersection[1];
        edge1.src_id = vintersection[0];
      }
      else {
        edge0.src_id = vintersection[0];
        edge1.src_id = vintersection[1];
      }

      edge0.start_point = i;
      edge1.start_point = j;

      all_edge.append(edge0);
      all_edge.append(edge1);
    }
  }

  for (const int edge_i : all_edge.index_range()) {
    Edge &edge0 = all_edge[edge_i];
    for (const int edge_j : all_edge.index_range()) {
      if (edge_i == edge_j) {
        continue;
      }

      const Edge &edge1 = all_edge[edge_j];

      if (edge0.src_id != edge1.src_id) {
        continue;
      }

      if (out_points[all_edge[edge0.other].start_point].share ==
          out_points[edge1.start_point].share)
      {
        edge0.next_edge = edge_j;
      }
    }
  }

  printf("\n\nedge next\n");
  for (const int i : all_edge.index_range()) {
    const int ne = all_edge[i].next_edge;
    if (ne == NULL_INDEX) {
      printf("%i -> NULL_INDEX %i\n", i, all_edge[i].src_id);
    }
    else {
      printf("%i -> %i\n", i, ne);
    }
  }

  Array<Cell> cells(sites.size());

  for (const int i : sites.index_range()) {
    Cell &cell = cells[i];
    /* Find the first edge. */
    for (const int edge_j : all_edge.index_range()) {
      const Edge &edge = all_edge[edge_j];
      if (edge.src_id != i) {
        continue;
      }
      cell.edge = edge_j;
      break;
    }
  }

  auto check_cell = [&](const int cell_i) {
    const Cell &cell = cells[cell_i];

    const int first_edge = cell.edge;
    int edge_i = first_edge;

    /* Should never happen. */
    if (edge_i == NULL_INDEX) {
      return false;
    }

    edge_i = all_edge[edge_i].next_edge;

    /* Should never happen. */
    if (edge_i == NULL_INDEX) {
      return false;
    }

    printf("while start\n");
    int num = 0;
    while (edge_i != first_edge) {
      printf("edge_i %i\n", edge_i);
      edge_i = all_edge[edge_i].next_edge;

      /* Should never happen. */
      if (edge_i == NULL_INDEX) {
        return false;
      }

      num++;
      if (num > 100) {
        printf("num max\n");
        return false;
      }
    }
    return true;
  };

  for (const int cell_i : cells.index_range()) {
    if (!check_cell(cell_i)) {
      cells[cell_i].edge = NULL_INDEX;
    }
  }

  VoronoiDiagram vori;
  vori.sites = sites;
  vori.out_points = out_points;
  vori.all_edge = all_edge;
  vori.cells = cells;

  return vori;
}

static VoronoiDiagram create_map_overlay(const VoronoiDiagram &vori_a,
                                         const VoronoiDiagram &vori_b)
{
  Vector<Cell> cells;

  for (const int cell_index_i : vori_a.cells.index_range()) {
    for (const int cell_index_j : vori_b.cells.index_range()) {
      const Cell &cell_i = vori_a.cells[cell_index_i];
      const Cell &cell_j = vori_b.cells[cell_index_j];

      if (cell_i.edge == NULL_INDEX || cell_j.edge == NULL_INDEX) {
        continue;
      }

      Cell new_cell;
      new_cell.src_i = cell_index_i;
      new_cell.src_j = cell_index_j;

      cells.append(new_cell);
    }
  }

  VoronoiDiagram vori;

  return vori;
}

}  // namespace algo

enum class ProjectionMode : int8_t {
  Front = 0,
  Side = 1,
  Top = 2,
  Camera = 3,
  Direction = 4,
};

static const EnumPropertyItem projection_items[] = {
    {int(ProjectionMode::Front), "FRONT", 0, N_("Front"), N_("Project points on to the XZ plane")},
    {int(ProjectionMode::Side), "SIDE", 0, N_("Side"), N_("Project points on to the YZ plane")},
    {int(ProjectionMode::Top), "TOP", 0, N_("Top"), N_("Project points on to the XY plane")},
    {int(ProjectionMode::Camera),
     "CAMERA",
     0,
     N_("Camera"),
     N_("Project points on to the camera's view plane")},
    {int(ProjectionMode::Direction),
     "DIRECTION",
     0,
     N_("Direction"),
     N_("Project points on to the plane formed by the direction")},
    {0, nullptr, 0, nullptr, nullptr},
};

static const EnumPropertyItem operation_items[] = {
    {int(OperationMode::Intersect), "INTERSECT", 0, N_("Intersect"), N_("TODO")},
    {int(OperationMode::Union), "UNION", 0, N_("Union"), N_("TODO")},
    {int(OperationMode::Difference), "DIFFERENCE", 0, N_("Difference"), N_("TODO")},
    {0, nullptr, 0, nullptr, nullptr},
};

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Geometry"_ustr)
      .supported_type({GeometryComponent::Type::Curve, GeometryComponent::Type::GreasePencil})
      .description("TODO");
  b.add_input<decl::Float>("Distance"_ustr)
      .default_value(0.5f)
      .min(0.0f)
      .subtype(PROP_DISTANCE)
      .structure_type(StructureType::Dynamic)
      .evaluated_geometry_field()
      .description("Smoothing distance");
  b.add_input<decl::Menu>("Operation"_ustr)
      .static_items(operation_items)
      .default_value(MenuValue(OperationMode::Difference))
      .structure_type(StructureType::Dynamic)
      .evaluated_geometry_field()
      .optional_label();
  b.add_input<decl::Int>("Resolution"_ustr)
      .default_value(12)
      .min(1)
      .structure_type(StructureType::Dynamic)
      .evaluated_geometry_field()
      .description("Smoothing distance");
  b.add_input<decl::Menu>("Projection"_ustr)
      .static_items(projection_items)
      .default_value(MenuValue(ProjectionMode::Front))
      .optional_label();
  b.add_input<decl::Vector>("Direction"_ustr)
      .default_value({0.0f, 0.0f, -1.0f})
      .structure_type(StructureType::Single)
      .usage_inference(
          [](const socket_usage_inference::SocketUsageParams &params) -> std::optional<bool> {
            return params.menu_input_may_be("Projection"_ustr, int(ProjectionMode::Direction));
          });
  b.add_input<decl::Object>("Camera"_ustr)
      .optional_label()
      .usage_inference(
          [](const socket_usage_inference::SocketUsageParams &params) -> std::optional<bool> {
            return params.menu_input_may_be("Projection"_ustr, int(ProjectionMode::Camera));
          });

  b.add_output<decl::Geometry>("Geometry"_ustr).propagate_all_geometry();
}

static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Geometry"_ustr);
  Field<float> smooth_field = params.extract_input<Field<float>>("Distance"_ustr);
  Field<int> resolution_field = params.extract_input<Field<int>>("Resolution"_ustr);
  Field<MenuValue> operation_mode_field =
      params.extract_input<GField>("Operation"_ustr).typed<MenuValue>();

  const ProjectionMode projection_mode = params.extract_input<ProjectionMode>("Projection"_ustr);
  const Object *camera_obj = params.extract_input<Object *>("Camera"_ustr);
  float3 direction_vector = params.extract_input<float3>("Direction"_ustr);

  float4x4 viewinv = float4x4::identity();
  switch (projection_mode) {
    case ProjectionMode::Front:
      viewinv = float4x4({1.0f, 0.0f, 0.0f, 0.0f},
                         {0.0f, 0.0f, 1.0f, 0.0f},
                         {0.0f, 1.0f, 0.0f, 0.0f},
                         {0.0f, 0.0f, 0.0f, 1.0f});
      break;
    case ProjectionMode::Side:
      viewinv = float4x4({0.0f, 0.0f, 1.0f, 0.0f},
                         {0.0f, 1.0f, 0.0f, 0.0f},
                         {1.0f, 0.0f, 0.0f, 0.0f},
                         {0.0f, 0.0f, 0.0f, 1.0f});
      break;
    case ProjectionMode::Top:
      viewinv = float4x4::identity();
      break;
    case ProjectionMode::Direction: {
      if (math::length(direction_vector) < 1e-6f) {
        direction_vector = float3(0.0f, 0.0f, -1.0f);
      }
      direction_vector = math::normalize(direction_vector);

      viewinv = float4x4(math::axis_dominant_to_m3(direction_vector));
      break;
    }
    case ProjectionMode::Camera:
      if (!camera_obj) {
        params.set_default_remaining_outputs();
        return;
      }

      if (camera_obj->type != OB_CAMERA) {
        params.error_message_add(NodeWarningType::Error, TIP_("Object is not a camera"));
        params.set_default_remaining_outputs();
        return;
      }

      /* TODO. */
      viewinv = camera_obj->world_to_object();
      viewinv.location() = float3(0.0f);
      break;
    default:
      BLI_assert_unreachable();
      break;
  }

  const float4x4 view = math::invert(viewinv);

  auto projection_func = [&](const float3 position) {
    return float2(math::transform_point(viewinv, position));
  };

  auto reprojection_func = [&](const float2 position) {
    return math::transform_point(view, float3(position, 0.0f));
  };

  geometry::foreach_real_geometry(geometry, [&](GeometrySet &geometry) {
    if (GreasePencil *grease_pencil = geometry.get_grease_pencil_for_write()) {
      using namespace bke::greasepencil;

      for (const int layer_index : grease_pencil->layers().index_range()) {
        Drawing *drawing = grease_pencil->get_eval_drawing(grease_pencil->layer(layer_index));
        if (drawing == nullptr) {
          continue;
        }
        bke::CurvesGeometry &curves = drawing->strokes_for_write();

        if (curves.curves_num() == 0) {
          return;
        }

        std::optional<FieldEvaluator> curve_evaluator;
        std::optional<bke::CurvesFieldContext> curves_field_context;

        curves_field_context.emplace(bke::CurvesFieldContext(curves, bke::AttrDomain::Curve));
        curve_evaluator.emplace(*curves_field_context, curves.curves_num());
        curve_evaluator->add(smooth_field);
        curve_evaluator->add(resolution_field);
        curve_evaluator->add(operation_mode_field);
        curve_evaluator->evaluate();

        const VArray<float> smooth = curve_evaluator->get_evaluated<float>(0);
        const VArray<int> resolutions = curve_evaluator->get_evaluated<int>(1);
        const VArray<MenuValue> operation_modes = curve_evaluator->get_evaluated<MenuValue>(2);

        if (curves.curves_num() == 1) {
          const algo::VoronoiDiagram vori = algo::create_voronoi_diagram(
              curves, curves.curves_range(), projection_func);

          /* Debug. */
          if (smooth.first() == 0.0f) {
            curves = algo::create_curves_from_edges(
                vori.all_edge, vori.all_edge.index_range(), vori.out_points, reprojection_func);
          }
          else if (smooth.first() == 1.0f) {
            curves = algo::create_curves_from_points(
                vori.out_points, vori.out_points.index_range(), reprojection_func);
          }
          else {
            curves = algo::create_curves_from_cells(
                vori.cells, vori.all_edge, vori.out_points, reprojection_func);
          }
          drawing->tag_topology_changed();
          continue;
        }

        const algo::VoronoiDiagram vori_a = algo::create_voronoi_diagram(
            curves, curves.curves_range().take_front(1), projection_func);
        const algo::VoronoiDiagram vori_b = algo::create_voronoi_diagram(
            curves, curves.curves_range().drop_front(1), projection_func);

        const algo::VoronoiDiagram vori_c = algo::create_map_overlay(vori_a, vori_b);

        const OperationMode oper_mode = OperationMode(operation_modes[1].value);

        if (smooth.first() == 0.0f) {
          curves = algo::create_curves_from_edges(vori_a.all_edge,
                                                  vori_a.all_edge.index_range(),
                                                  vori_a.out_points,
                                                  reprojection_func);
        }
        else if (smooth.first() == 1.0f) {
          curves = algo::create_curves_from_edges(vori_b.all_edge,
                                                  vori_b.all_edge.index_range(),
                                                  vori_b.out_points,
                                                  reprojection_func);
        }
        else if (smooth.first() == 2.0f) {
          curves = algo::create_curves_from_edges(vori_c.all_edge,
                                                  vori_c.all_edge.index_range(),
                                                  vori_c.out_points,
                                                  reprojection_func);
        }
        else {
          const int resolution = resolutions[1];
          /* Divide by 4 */
          const float smooth_k = smooth[1] / 4.0f;
          curves = algo::create_smooth_curves(
              vori_a, vori_b, resolution, smooth_k, oper_mode, reprojection_func);
        }
        drawing->tag_topology_changed();
      }
    }
  });

  params.set_output("Geometry"_ustr, std::move(geometry));
}

static void node_register()
{
  static blender::bke::bNodeType ntype;
  geo_node_type_base(&ntype, "GeometryNodeCurveSmoothBoolean"_ustr);
  ntype.ui_name = "Curve Smooth Boolean";
  ntype.ui_description = "Apply a boolean operation to curves with a smoothing distance";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  ntype.geometry_node_execute = node_geo_exec;
  ntype.default_width = bke::NodeWidth::_160;
  blender::bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_curve_smooth_boolean_cc
