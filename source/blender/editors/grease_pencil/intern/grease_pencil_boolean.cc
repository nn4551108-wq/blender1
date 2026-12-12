/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edgreasepencil
 */

#include <algorithm>
#include <functional>

#include "BLI_array.hh"
#include "BLI_array_utils.hh"
#include "BLI_bounds.hh"
#include "BLI_kdtree_new.hh"
#include "BLI_lasso_2d.hh"
#include "BLI_math_base.hh"
#include "BLI_math_geom.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_offset_indices.hh"
#include "BLI_sort.hh"
#include "BLI_task.hh"
#include "BLI_vector.hh"

#include "BKE_curves.hh"
#include "BKE_grease_pencil_fills.hh"

#include "ED_grease_pencil.hh"
#include "ED_view3d.hh"

#include "grease_pencil_segments_intern.hh"

namespace blender::ed::greasepencil::boolean {

using namespace segment;

/* Treat multiple segments as one when overlapping. */
struct MultiSegment {
  Vector<int> segments;
};

/* Calculate the winding order of a point when compared against a triangle. */
static float point_in_tri_winding(const float2 pt,
                                  const float2 v1,
                                  const float2 v2,
                                  const float2 v3)
{
  const float side12 = line_point_side_v2(v1, v2, pt);
  const float side23 = line_point_side_v2(v2, v3, pt);
  const float side31 = line_point_side_v2(v3, v1, pt);

  /* The point is on an edge. */
  if ((side12 == 0.0f && side23 >= 0.0f && side31 >= 0.0f) ||
      (side12 >= 0.0f && side23 == 0.0f && side31 >= 0.0f) ||
      (side12 >= 0.0f && side23 >= 0.0f && side31 == 0.0f))
  {
    return 0.5f;
  }
  if ((side12 == 0.0f && side23 <= 0.0f && side31 <= 0.0f) ||
      (side12 <= 0.0f && side23 == 0.0f && side31 <= 0.0f) ||
      (side12 <= 0.0f && side23 <= 0.0f && side31 == 0.0f))
  {
    return -0.5f;
  }

  /* The point is inside. */
  if (side12 >= 0.0f && side23 >= 0.0f && side31 >= 0.0f) {
    return 1.0f;
  }
  if (side12 <= 0.0f && side23 <= 0.0f && side31 <= 0.0f) {
    return -1.0f;
  }

  /* The point is outside. */
  return 0.0f;
}

/* Point must not be on a corner, but can be on an edge. */
static int point_in_polygon_winding_twice(const float2 &point, const Span<float2> poly)
{
  /* Double and store as a int to avoid float rounding. */
  int twice_winding = 0;
  const float2 &tri_p1 = poly[0];
  for (const int i : poly.index_range().drop_front(1).drop_back(1)) {
    const float2 &tri_p2 = poly[i];
    const float2 &tri_p3 = poly[i + 1];
    twice_winding += int(point_in_tri_winding(point, tri_p1, tri_p2, tri_p3) * 2);
  }
  return twice_winding;
}

/* Point must not be on a corner or edge. */
static int point_in_polygon_winding_int(const float2 &point, const Span<float2> poly)
{
  const int twice_winding = point_in_polygon_winding_twice(point, poly);
  return int(twice_winding / 2);
}

/* Returns true if the point exists for this boolean operation. */
static bool op_is_contributing(const CurveBooleanOpParameters op_params,
                               const bool subj,
                               const bool clip)
{
  switch (op_params.boolean_mode) {
    case Operation::Intersect: {
      return subj && clip;
    }
    case Operation::Difference: {
      return subj && !clip;
    }
    case Operation::Union: {
      return subj || clip;
    }
    default:
      BLI_assert_unreachable();
      break;
  }

  return false;
}

static bool evaluate_fill_rule(const int winding, const FillRule fill_rule)
{
  switch (fill_rule) {
    case FillRule::OddEven: {
      return winding % 2 != 0;
    }
    case FillRule::NonZero: {
      return winding != 0;
    }
    case FillRule::Positive: {
      return winding > 0;
    }
    case FillRule::Negative: {
      return winding < 0;
    }
  };

  BLI_assert_unreachable();
  return false;
}

/**
 * The Winding State is a sparse way to store what curves a point is inside.
 */
class WindingState {
 private:
  /* Winding order of each curve. */
  Map<int, int> orders_per_curve_;

 public:
  void add_to_curve(const int curve_i, const int winding_i)
  {
    if (winding_i == 0) {
      return;
    }

    if (orders_per_curve_.contains(curve_i)) {
      orders_per_curve_.lookup(curve_i) += winding_i;
    }
    else {
      orders_per_curve_.add(curve_i, winding_i);
    }
  }

  void remove_unneeded_ids()
  {
    auto it_begin = orders_per_curve_.items().begin();
    auto it_end = orders_per_curve_.items().end();
    for (auto it = it_begin; it != it_end; it++) {
      if ((*it).value == 0) {
        orders_per_curve_.remove(it);
      }
    }
  }

  bool is_in_shape(const int shape_id,
                   const GroupedSpan<int> &shapes,
                   const FillRule fill_rule) const
  {
    int winding = 0;

    const Span<int> shape = shapes[shape_id];
    for (const int curve_i : shape) {
      if (orders_per_curve_.contains(curve_i)) {
        winding += orders_per_curve_.lookup(curve_i);
      }
    }

    return evaluate_fill_rule(winding, fill_rule);
  }

  bool is_in_shapes(const IndexMask &shape_mask,
                    const GroupedSpan<int> &shapes,
                    const FillRule fill_rule) const
  {
    if (orders_per_curve_.is_empty() || shape_mask.is_empty()) {
      return false;
    }

    return threading::parallel_reduce(
        shape_mask.index_range(),
        4096,
        false,
        [&](const IndexRange range, bool value) {
          if (value) {
            return value;
          }
          shape_mask.slice(range).foreach_index([&](const int shape_i) {
            if (this->is_in_shape(shape_i, shapes, fill_rule)) {
              value = true;
              return;
            }
          });
          return value;
        },
        std::logical_or());
  }

  /* Returns true if the point exists for this boolean operation. */
  bool is_contributing(const CurveBooleanOpParameters op_params,
                       const GroupedSpan<int> &shapes,
                       const int subject_shape,
                       const IndexMask &clipping_shapes) const
  {
    const bool subj = this->is_in_shape(subject_shape, shapes, op_params.fill_rule);
    const bool clip = this->is_in_shapes(clipping_shapes, shapes, op_params.fill_rule);

    return op_is_contributing(op_params, subj, clip);
  }
};

/* The distance the left and right points will be placed from the segment.
 * A to much smaller will cause floating point problems, but anything much larger can cause
 * inaccuracies. */
constexpr float epsilon_distance = 0.0005f;
/* When the segment is vary small the #epsilon_distance can be to large, instead use a factor of
 * the segment's length. */
constexpr float epsilon_factor = 0.05f;
/* Factor along the segment where the left and right points are placed.
 * A value of 0.5 can cause failure, so instead use a random number between 0.0 and 1.0 */
constexpr float mid_point_factor = 0.35421f;

constexpr float epsilon_point_distance = 0.001f;
constexpr float epsilon_cross = 0.0001f;
constexpr float epsilon_edge_factor = 0.0001f;

static bool is_close(const float a, const float b, const float eps)
{
  return math::abs(a - b) < eps;
}

static bool is_close(const float2 &v1, const float2 &v2, const float eps)
{
  return math::distance(v1, v2) < eps;
};

/* Calculate the winding states for left and right of the segment. */
static std::pair<WindingState, WindingState> LR_states_from_segment(
    const Segment &segment,
    const Span<float2> all_positions,
    const OffsetIndices<int> points_by_curve,
    const GroupedSpan<int> shapes,
    const IndexMask &mask_shapes,
    const VArray<bool> &is_fill)
{
  WindingState state_L;
  WindingState state_R;

  const int curve_i = segment.curve;

  float2 point1;
  float2 point2;

  if (segment.has_intersection(Side::Start)) {
    point1 = math::interpolate(all_positions[segment.edge(Side::Start)[0]],
                               all_positions[segment.edge(Side::Start)[1]],
                               segment.intersection_factor[Side::Start]);
  }
  else {
    point1 = all_positions[segment.src_points.first()];
  }

  if (segment.edge(Side::Start)[0] == segment.edge(Side::End)[0] &&
      (segment.points_num() == 0 ||
       (segment.points_num() == 1 &&
        (!segment.has_intersection(Side::Start) && segment.has_intersection(Side::End)))))
  {
    point2 = math::interpolate(all_positions[segment.edge(Side::End)[0]],
                               all_positions[segment.edge(Side::End)[1]],
                               segment.intersection_factor[Side::End]);
  }
  else {
    const int first_end_index = segment.edge(Side::Start)[1];
    int end_index = first_end_index;

    point2 = all_positions[end_index];

    /* If the points are on top of each other, go to the next point. */
    while (is_close(point1, point2, epsilon_point_distance)) {
      end_index = segment.wrap_index(end_index + 1);
      point2 = all_positions[end_index];

      /* Prevent looping forever. */
      if (end_index == first_end_index) {
        break;
      }
    }
  }

  const float2 line_dir = math::normalize(point2 - point1);
  /* Direction to the left. */
  const float2 tan_dir = float2(-line_dir.y, line_dir.x);

  const float2 mid_point = math::interpolate(point1, point2, mid_point_factor);

  const float eps_dis = math::min(epsilon_factor * math::distance(point1, point2),
                                  epsilon_distance);

  const float2 l_point = mid_point + tan_dir * eps_dis;
  const float2 r_point = mid_point - tan_dir * eps_dis;

  mask_shapes.foreach_index([&](const int shape_j_index) {
    const Span<int> shape_j = shapes[shape_j_index];
    for (const int curve_j : shape_j) {
      if (curve_j == curve_i) {
        return;
      }

      if (!is_fill[curve_j]) {
        return;
      }

      const IndexRange points_j = points_by_curve[curve_j];

      const Span<float2> poly_j = all_positions.slice(points_j);

      const int l_winding_i = point_in_polygon_winding_int(l_point, poly_j);
      const int r_winding_i = point_in_polygon_winding_int(r_point, poly_j);

      state_L.add_to_curve(curve_j, l_winding_i);
      state_R.add_to_curve(curve_j, r_winding_i);
    }
  });

  /* Self check. */
  if (is_fill[curve_i]) {
    const IndexRange points_i = points_by_curve[curve_i];

    const Span<float2> poly_i = all_positions.slice(points_i);

    const int l_winding_i = point_in_polygon_winding_int(l_point, poly_i);
    const int r_winding_i = point_in_polygon_winding_int(r_point, poly_i);

    state_L.add_to_curve(curve_i, l_winding_i);
    state_R.add_to_curve(curve_i, r_winding_i);
  }

  state_L.remove_unneeded_ids();
  state_R.remove_unneeded_ids();

  return {state_L, state_R};
}

/* Detriment if a point is within the final result. */
using BooleanInsideFunc = FunctionRef<bool(const int, const WindingState)>;

/* Check the left and right of a segment */
static void get_inside_states_for_segment(const int mut_i,
                                          const Span<float2> points,
                                          const GroupedSpan<int> shapes,
                                          const OffsetIndices<int> points_by_curve,
                                          const IndexMask &mask_shapes,
                                          const BooleanInsideFunc result_func,
                                          const Span<Segment> all_segments,
                                          const Span<MultiSegment> mut_segments,
                                          const OffsetIndices<int> /*segments_by_curve*/,
                                          const VArray<bool> &is_fill,
                                          MutableSpan<bool> all_inside_left,
                                          MutableSpan<bool> all_inside_right)
{
  const MultiSegment &mu_seg = mut_segments[mut_i];
  const int seg_i = mu_seg.segments.first();
  const Segment &this_segment = all_segments[seg_i];

  const int curve_k = this_segment.curve;

  auto [state_L, state_R] = LR_states_from_segment(
      this_segment, points, points_by_curve, shapes, mask_shapes, is_fill);

  all_inside_left[seg_i] = result_func(curve_k, state_L);
  all_inside_right[seg_i] = result_func(curve_k, state_R);
}

/**
 * Separate disjoint fill islands.
 *
 * Note: Nested islands of 3 or more curves will not be split, (i.e. an island inside a lake inside
 * a island, will stay the same fill id as the upper most parent island.)
 *
 * If a curve as been changed and it is not a child then update it's and it's children's fill ids.
 *
 * Note: Previously unchanged curves may have their fill id changed, if their parent curve id is
 * changed.
 */
static void separate_fill_islands(bke::CurvesGeometry &dst,
                                  const Span<bool> unchanged_curves,
                                  const ProjectionFunc project_fn)
{
  const OffsetIndices<int> points_by_curve = dst.points_by_curve();
  bke::MutableAttributeAccessor attributes = dst.attributes_for_write();
  bke::SpanAttributeWriter<int> fill_ids = attributes.lookup_for_write_span<int>("fill_id");

  Array<float2> dst_positions_2d(dst.points_num());
  const Span<float3> positions = dst.positions();
  for (const int i : dst.points_range()) {
    dst_positions_2d[i] = project_fn(positions[i]);
  }

  /* Returns if #curve_i in inside of #curve_j, only valid if the curves do not intersect. */
  auto is_curve_i_in_j = [&](const int curve_i, const int curve_j) {
    const IndexRange points_i = points_by_curve[curve_i];
    const IndexRange points_j = points_by_curve[curve_j];

    const Span<float2> poly_i = dst_positions_2d.as_span().slice(points_i);
    const Span<float2> poly_j = dst_positions_2d.as_span().slice(points_j);

    const int winding = point_in_polygon_winding_int(poly_i.first(), poly_j);

    return winding % 2 != 0;
  };

  Array<bool> is_curve_child(points_by_curve.size(), false);
  Array<Vector<int>> curve_children(points_by_curve.size());

  for (const int curve_i : points_by_curve.index_range()) {
    /* Skip curves without fill. */
    if (fill_ids.span[curve_i] == 0) {
      continue;
    }

    for (const int curve_j : points_by_curve.index_range()) {
      if (curve_j == curve_i) {
        continue;
      }

      if (fill_ids.span[curve_j] != fill_ids.span[curve_i]) {
        continue;
      }

      if (is_curve_i_in_j(curve_i, curve_j)) {
        is_curve_child[curve_i] = true;
        curve_children[curve_j].append(curve_i);
      }
    }
  }

  int new_fill_id = bke::greasepencil::get_next_available_fill_id(fill_ids.span.varray());

  for (const int curve_i : points_by_curve.index_range()) {
    if (is_curve_child[curve_i]) {
      continue;
    }

    if (fill_ids.span[curve_i] == 0 || unchanged_curves[curve_i]) {
      continue;
    }

    fill_ids.span[curve_i] = new_fill_id;

    const Span<int> curve_i_children = curve_children[curve_i];
    for (const int curve_j : curve_i_children) {
      fill_ids.span[curve_j] = new_fill_id;
    }

    new_fill_id++;
  }

  fill_ids.finish();
}

/**
 * This is a heavily modified implementation of the Greiner-Hormann clipping algorithm.
 *
 * Greiner, Günther; Kai Hormann (1998). "Efficient clipping of arbitrary polygons". ACM
 * Transactions on Graphics. 17 (2): 71-83.
 *
 * The original Greiner-Hormann algorithm works in three phases:
 *  1: Find all intersections and sort them.
 *  2: Set the direction of all intersection point (the paper call it `entry_exit`)
 *  3: Create all polygons by following the direction of each intersection point until it
 * loops.
 *
 * This implementation adds the following:
 *  1: Groups of curves, called `fills`. This allows for input geometry with holes.
 *  2: Curves can have no fill, so they will get cut.
 *
 * This implementation works by:
 *  1: Break one subject fill and all clipping fills into segments and store their intersections.
 *  2: Remove all segments that are not contributing.
 *  3: Follow each segment until it loops or terminates.
 *  4: Repeat for every `subject` fill.
 */

/**
 * Theses intersection cases of half-open edges are from:
 * Erich L. Foster; Kai Hormann; Romeo Traian Popa (2019). "Clipping simple polygons with
 * degenerate intersections"
 * Journal Computers & Graphics: X, Volume 2, December 2019 Pages Article 100007, 10 pages
 *
 * Theses are the intersecting cases:
 *
 * P   Q
 *  \ /
 *   X
 *  / \
 * Q   P
 *
 * Q--T--Q
 *    |
 *    |
 *    P
 *
 * P--T--P
 *    |
 *    |
 *    Q
 *
 * Q     P
 *  \   /
 *   \ /
 *    V
 *
 * Theses are the overlapping cases:
 *
 * Q---Q
 *   P---P
 *
 * P-----P
 *   Q-Q
 *
 * Q-----Q
 *   P-P
 *
 * P----P
 * Q--Q
 *
 */
enum class IntersectionType : int8_t {
  None,
  X,
  T_Q,
  T_P,
  V,
  X_Overlap,
  T_Q_Overlap,
  T_P_Overlap,
  V_Overlap,
};

/**
 * Get the intersection type of 2 half-open edges. Any intersection that is exactly on the second
 * point (P2 or Q2) will be ignored. This is done to prevent double points from being created.
 */
static IntersectionType intersect(const float2 &P1,
                                  const float2 &P2,
                                  const float2 &Q1,
                                  const float2 &Q2,
                                  float *r_alpha_P,
                                  float *r_alpha_Q)
{
  const float A_P1_Q1_Q2 = cross_tri_v2(P1, Q1, Q2);
  const float A_P2_Q1_Q2 = cross_tri_v2(P2, Q1, Q2);
  const float A_Q1_P1_P2 = cross_tri_v2(Q1, P1, P2);
  const float A_Q2_P1_P2 = cross_tri_v2(Q2, P1, P2);

  if (is_close(A_P1_Q1_Q2, 0.0f, epsilon_cross) && is_close(A_P2_Q1_Q2, 0.0f, epsilon_cross) &&
      is_close(A_Q1_P1_P2, 0.0f, epsilon_cross) && is_close(A_Q2_P1_P2, 0.0f, epsilon_cross))
  {
    /* Collinear. */

    const float factor_a = math::dot(Q1 - P1, P2 - P1) / math::dot(P2 - P1, P2 - P1);
    const float factor_b = math::dot(P1 - Q1, Q2 - Q1) / math::dot(Q2 - Q1, Q2 - Q1);

    const bool is_a_0 = is_close(factor_a, 0.0f, epsilon_edge_factor);
    const bool is_b_0 = is_close(factor_b, 0.0f, epsilon_edge_factor);
    const bool is_a_1 = is_close(factor_a, 1.0f, epsilon_edge_factor);
    const bool is_b_1 = is_close(factor_b, 1.0f, epsilon_edge_factor);
    const bool is_a_in_0_1 = factor_a > 0.0f && factor_a < 1.0f && !is_a_0 && !is_a_1;
    const bool is_b_in_0_1 = factor_b > 0.0f && factor_b < 1.0f && !is_b_0 && !is_b_1;
    const bool is_a_out_0_1 = (factor_a < 0.0f || factor_a > 1.0f) && !is_a_0 && !is_a_1;
    const bool is_b_out_0_1 = (factor_b < 0.0f || factor_b > 1.0f) && !is_b_0 && !is_b_1;

    if (is_a_in_0_1 && is_b_in_0_1) {
      *r_alpha_P = factor_a;
      *r_alpha_Q = factor_b;
      return IntersectionType::X_Overlap;
    }

    if (is_a_out_0_1 && is_b_in_0_1) {
      *r_alpha_P = 0.0f;
      *r_alpha_Q = factor_b;
      return IntersectionType::T_Q_Overlap;
    }

    if (is_a_in_0_1 && is_b_out_0_1) {
      *r_alpha_P = factor_a;
      *r_alpha_Q = 0.0f;
      return IntersectionType::T_P_Overlap;
    }

    if (is_a_0 && is_b_0) {
      *r_alpha_P = 0.0f;
      *r_alpha_Q = 0.0f;
      return IntersectionType::V_Overlap;
    }

    return IntersectionType::None;
  }

  if (is_close(A_P1_Q1_Q2, A_P2_Q1_Q2, epsilon_cross)) {
    /* Parallel. */

    return IntersectionType::None;
  }

  /* Intersecting. */

  const float factor_a = A_P1_Q1_Q2 / (A_P1_Q1_Q2 - A_P2_Q1_Q2);
  const float factor_b = A_Q1_P1_P2 / (A_Q1_P1_P2 - A_Q2_P1_P2);

  const bool is_a_0 = is_close(factor_a, 0.0f, epsilon_edge_factor);
  const bool is_b_0 = is_close(factor_b, 0.0f, epsilon_edge_factor);
  const bool is_a_1 = is_close(factor_a, 1.0f, epsilon_edge_factor);
  const bool is_b_1 = is_close(factor_b, 1.0f, epsilon_edge_factor);
  const bool is_a_in_0_1 = factor_a < 1.0f && factor_a > 0.0f && !is_a_0 && !is_a_1;
  const bool is_b_in_0_1 = factor_b < 1.0f && factor_b > 0.0f && !is_b_0 && !is_b_1;

  if (is_a_0 && is_b_0) {
    *r_alpha_P = 0.0f;
    *r_alpha_Q = 0.0f;
    return IntersectionType::V;
  }

  if (is_a_0 && is_b_in_0_1) {
    *r_alpha_P = 0.0f;
    *r_alpha_Q = factor_b;
    return IntersectionType::T_Q;
  }

  if (is_a_in_0_1 && is_b_0) {
    *r_alpha_P = factor_a;
    *r_alpha_Q = 0.0f;
    return IntersectionType::T_P;
  }

  if (is_a_in_0_1 && is_b_in_0_1) {
    *r_alpha_P = factor_a;
    *r_alpha_Q = factor_b;
    return IntersectionType::X;
  }

  return IntersectionType::None;
}

struct BooleanData {
  Vector<Segment> segments;
  Vector<bool> segment_reversed;
  Vector<int> segment_offsets;
  Vector<bool> cyclic;
  Vector<int> subj_first_curves;
  Array<bool> unchanged_curves;
  Array<bool> is_segments_clipping;
  Array<int> dst_to_src_curves;

  void append_data(const BooleanData &other_data, const int subj_first_curve)
  {
    if (other_data.segments.is_empty()) {
      return;
    }

    for (const int i : other_data.segment_offsets.index_range().drop_front(1)) {
      segment_offsets.append(other_data.segment_offsets[i] + segments.size());
    }
    cyclic.extend(other_data.cyclic);
    segment_reversed.extend(other_data.segment_reversed);
    subj_first_curves.append_n_times(subj_first_curve, other_data.cyclic.size());

    for (const int i : other_data.segments.index_range()) {
      segments.append(std::move(other_data.segments[i]));
    }
  }
};

static void find_intersections_between_curves(
    const Span<float2> positions,
    const OffsetIndices<int> points_by_curve,
    const int curve_i,
    const int curve_j,
    const bool cyclic_i,
    const bool cyclic_j,
    Array<Vector<std::pair<int, bool>>> &r_inters_per_curves,
    Vector<IntersectionPoint> &r_intersections)
{
  const IndexRange points_i = points_by_curve[curve_i];
  const IndexRange points_j = points_by_curve[curve_j];

  for (const int i : points_i.index_range().drop_back(cyclic_i ? 0 : 1)) {
    for (const int j : points_j.index_range().drop_back(cyclic_j ? 0 : 1)) {
      const int point_i1 = points_i[i];
      const int point_i2 = points_i[(i + 1) % points_i.size()];
      const int point_j1 = points_j[j];
      const int point_j2 = points_j[(j + 1) % points_j.size()];

      /* Skip double creation when self intersecting. */
      if (curve_i == curve_j && point_i1 > point_j1) {
        continue;
      }

      /* Avoid checking a segment with it's self for direct neighbor. */
      if (point_i1 == point_j1 || point_i2 == point_j2 || point_i1 == point_j2 ||
          point_i2 == point_j1)
      {
        continue;
      }

      float alpha_a, alpha_b;
      const IntersectionType val = intersect(positions[point_i1],
                                             positions[point_i2],
                                             positions[point_j1],
                                             positions[point_j2],
                                             &alpha_a,
                                             &alpha_b);
      if (ELEM(val,
               IntersectionType::X,
               IntersectionType::T_Q,
               IntersectionType::T_P,
               IntersectionType::V,
               IntersectionType::T_Q_Overlap,
               IntersectionType::T_P_Overlap,
               IntersectionType::V_Overlap))
      {
        r_inters_per_curves[curve_i].append(std::pair<int, bool>(r_intersections.size(), false));
        r_inters_per_curves[curve_j].append(std::pair<int, bool>(r_intersections.size(), true));
        r_intersections.append(
            create_intersection(point_i1, point_j1, alpha_a, alpha_b, curve_i, curve_j));
      }

      if (val == IntersectionType::X_Overlap) {
        r_inters_per_curves[curve_i].append(std::pair<int, bool>(r_intersections.size(), false));
        r_inters_per_curves[curve_j].append(std::pair<int, bool>(r_intersections.size(), true));
        r_intersections.append(
            create_intersection(point_i1, point_j1, 0.0f, alpha_b, curve_i, curve_j));

        r_inters_per_curves[curve_i].append(std::pair<int, bool>(r_intersections.size(), false));
        r_inters_per_curves[curve_j].append(std::pair<int, bool>(r_intersections.size(), true));
        r_intersections.append(
            create_intersection(point_i1, point_j1, alpha_a, 0.0f, curve_i, curve_j));
      }
    }
  }
}

/* TODO: This method of finding intersections is O(N^2) and should replaced with something faster.
 * This should be optimized with a BVH. */
static void find_intersections_between_shapes(
    const Span<float2> points,
    const GroupedSpan<int> shapes,
    const IndexMask &shape_mask,
    const OffsetIndices<int> points_by_curve,
    const VArray<bool> &cyclic,
    const bool self_intersection,
    Array<Vector<std::pair<int, bool>>> &r_inters_per_curves,
    Vector<IntersectionPoint> &r_intersections)
{
  shape_mask.foreach_index([&](const int shape_i) {
    const Span<int> curves_i = shapes[shape_i];
    for (const int curve_i : curves_i) {
      const bool cyclic_i = cyclic[curve_i];

      shape_mask.foreach_index([&](const int shape_j) {
        const Span<int> curves_j = shapes[shape_j];
        for (const int curve_j : curves_j) {
          if (curve_i > curve_j) {
            return;
          }
          if (!self_intersection && curve_i == curve_j) {
            return;
          }

          const bool cyclic_j = cyclic[curve_j];

          find_intersections_between_curves(points,
                                            points_by_curve,
                                            curve_i,
                                            curve_j,
                                            cyclic_i,
                                            cyclic_j,
                                            r_inters_per_curves,
                                            r_intersections);
        }
      });
    }
  });
}

static void create_connections_from_intersection_points(
    const Span<IntersectionPoint> &intersections,
    const Span<bool> &segments_to_keep,
    MutableSpan<SegmentConnections> segment_connections)
{
  auto connect = [&](const EncodedConnection point_1, const EncodedConnection point_2) {
    segment_connections[decode_index(point_1)][decode_side(point_1)] = encode_index_and_side(
        decode_index(point_2), decode_side(point_2));
    segment_connections[decode_index(point_2)][decode_side(point_2)] = encode_index_and_side(
        decode_index(point_1), decode_side(point_1));
  };

  for (const int inter_id : intersections.index_range()) {
    const IntersectionPoint &inter = intersections[inter_id];

    const EncodedConnection start_a = encode_index_and_side(inter.segment_index_i[Side::Start],
                                                            Side::End);
    const EncodedConnection end_a = encode_index_and_side(inter.segment_index_i[Side::End],
                                                          Side::Start);
    const EncodedConnection start_b = encode_index_and_side(inter.segment_index_j[Side::Start],
                                                            Side::End);
    const EncodedConnection end_b = encode_index_and_side(inter.segment_index_j[Side::End],
                                                          Side::Start);
    const bool is_start_a = start_a == SEGMENT_CONNECTION_NULL ?
                                false :
                                segments_to_keep[decode_index(start_a)];
    const bool is_end_a = end_a == SEGMENT_CONNECTION_NULL ? false :
                                                             segments_to_keep[decode_index(end_a)];
    const bool is_start_b = start_b == SEGMENT_CONNECTION_NULL ?
                                false :
                                segments_to_keep[decode_index(start_b)];
    const bool is_end_b = end_b == SEGMENT_CONNECTION_NULL ? false :
                                                             segments_to_keep[decode_index(end_b)];

    if (is_start_a && is_end_a && is_start_b && is_end_b) {
      connect(start_a, end_a);
      connect(start_b, end_b);
    }
    else if (is_start_a && is_end_a && is_start_b && !is_end_b) {
      connect(start_a, end_a);
    }
    else if (is_start_a && is_end_a && !is_start_b && is_end_b) {
      connect(start_a, end_a);
    }
    else if (is_start_a && is_end_a && !is_start_b && !is_end_b) {
      connect(start_a, end_a);
    }
    else if (is_start_a && !is_end_a && is_start_b && is_end_b) {
      connect(start_b, end_b);
    }
    else if (is_start_a && !is_end_a && is_start_b && !is_end_b) {
      connect(start_a, start_b);
    }
    else if (is_start_a && !is_end_a && !is_start_b && is_end_b) {
      connect(start_a, end_b);
    }
    else if (is_start_a && !is_end_a && !is_start_b && !is_end_b) {
      /* Pass. */
    }
    else if (!is_start_a && is_end_a && is_start_b && is_end_b) {
      connect(start_b, end_b);
    }
    else if (!is_start_a && is_end_a && is_start_b && !is_end_b) {
      connect(end_a, start_b);
    }
    else if (!is_start_a && is_end_a && !is_start_b && is_end_b) {
      connect(end_a, end_b);
    }
    else if (!is_start_a && is_end_a && !is_start_b && !is_end_b) {
      /* Pass. */
    }
    else if (!is_start_a && !is_end_a && is_start_b && is_end_b) {
      connect(start_b, end_b);
    }
    else if (!is_start_a && !is_end_a && is_start_b && !is_end_b) {
      /* Pass. */
    }
    else if (!is_start_a && !is_end_a && !is_start_b && is_end_b) {
      /* Pass. */
    }
    else if (!is_start_a && !is_end_a && !is_start_b && !is_end_b) {
      /* Pass. */
    }
  }
}

static Side other_side(const Side side)
{
  return side == Side::Start ? Side::End : Side::Start;
}

static BooleanData execute_single_boolean(const CurveBooleanOpParameters op_params,
                                          const Span<float2> points,
                                          const GroupedSpan<int> shapes,
                                          const OffsetIndices<int> points_by_curve,
                                          const IndexMask &shape_mask,
                                          const BooleanInsideFunc result_func,
                                          const VArray<bool> &is_fill,
                                          const VArray<bool> &cyclic)
{
  Vector<IntersectionPoint> intersections;

  Array<Vector<std::pair<int, bool>>> inters_per_curves(points_by_curve.size());

  const bool self_intersection = op_params.self_intersect;

  find_intersections_between_shapes(points,
                                    shapes,
                                    shape_mask,
                                    points_by_curve,
                                    cyclic,
                                    self_intersection,
                                    inters_per_curves,
                                    intersections);

  Vector<Segment> all_segments;
  Array<int> all_segment_offset_data(points_by_curve.size() + 1, 0);

  shape_mask.foreach_index([&](const int clip_shape_i) {
    const Span<int> curves_j = shapes[clip_shape_i];
    for (const int curve_j : curves_j) {
      all_segment_offset_data[curve_j] = create_segments_from_intersections_single_curve(
          curve_j, inters_per_curves, points_by_curve, intersections, cyclic, all_segments);
    }
  });

  auto start_or_end_point = [&](const int seg_i, const Side side) {
    const Segment &seg = all_segments[seg_i];

    if (seg.has_intersection(side)) {
      return math::interpolate(
          points[seg.edge(side)[0]], points[seg.edge(side)[1]], seg.intersection_factor[side]);
    }

    if (side == Side::Start) {
      return points[seg.src_points.first()];
    }
    return points[seg.src_points.last()];
  };

  auto segment_to_end_index = [](const int i, const Side side) { return 2 * i + int(side); };
  auto end_to_segment_index = [](const int i) {
    if (i % 2 == int(Side::Start)) {
      return std::pair<int, Side>(int((i - int(Side::Start)) / 2), Side::Start);
    }
    return std::pair<int, Side>(int((i - int(Side::End)) / 2), Side::End);
  };

  Array<float2> all_end_points(all_segments.size() * 2);
  for (const int i : all_segments.index_range()) {
    all_end_points[segment_to_end_index(i, Side::Start)] = start_or_end_point(i, Side::Start);
    all_end_points[segment_to_end_index(i, Side::End)] = start_or_end_point(i, Side::End);
  }

  auto is_one_dir_segments_the_same =
      [&](const int seg1_i, const int seg2_i, const Side seg2_side) {
        if (!is_close(all_end_points[segment_to_end_index(seg1_i, Side::Start)],
                      all_end_points[segment_to_end_index(seg2_i, seg2_side)],
                      epsilon_point_distance))
        {
          return false;
        }

        if (!is_close(all_end_points[segment_to_end_index(seg1_i, Side::End)],
                      all_end_points[segment_to_end_index(seg2_i, other_side(seg2_side))],
                      epsilon_point_distance))
        {
          return false;
        }

        const Segment &seg1 = all_segments[seg1_i];
        const Segment &seg2 = all_segments[seg2_i];

        if (seg1.points_num() != seg2.points_num()) {
          return false;
        }

        const IndexRange seg1_range = seg1.point_range();
        const IndexRange seg2_range = seg2.point_range();

        for (const int i : seg1_range.index_range()) {
          int p1 = seg1_range[i];

          int p2;
          if (seg2_side == Side::End) {
            p2 = seg2_range[i];
          }
          else {
            p2 = seg2_range[seg1_range.size() - 1 - i];
          }

          p1 = seg1.wrap_index(p1);
          p2 = seg2.wrap_index(p2);

          if (!is_close(points[p1], points[p2], epsilon_point_distance)) {
            return false;
          }
        }

        return true;
      };

  auto is_segment_the_same = [&](const int seg1, const int seg2) {
    if (is_one_dir_segments_the_same(seg1, seg2, Side::Start)) {
      return true;
    }
    if (is_one_dir_segments_the_same(seg1, seg2, Side::End)) {
      return true;
    }
    return false;
  };

  const KDTree<float2> end_point_tree(all_end_points);
  Array<int> segment_i_to_multi_index(all_segments.size(), -1);

  Vector<MultiSegment> mut_segments;
  auto add_seg = [&](const int i) {
    const int start_point_i = segment_to_end_index(i, Side::Start);
    const int end_point_i = segment_to_end_index(i, Side::End);

    const float2 &segment_start_point = all_end_points[end_point_i];
    const float2 &segment_end_point = all_end_points[start_point_i];

    Vector<int> found_end_indices;

    end_point_tree.foreach_in_radius(segment_start_point,
                                     epsilon_point_distance,
                                     [&](const int other, const float /*distance_sq*/) {
                                       /* Skip self joining. */
                                       if (other == start_point_i || other == end_point_i) {
                                         return;
                                       }

                                       found_end_indices.append(other);
                                     });
    end_point_tree.foreach_in_radius(segment_end_point,
                                     epsilon_point_distance,
                                     [&](const int other, const float /*distance_sq*/) {
                                       /* Skip self joining. */
                                       if (other == start_point_i || other == end_point_i) {
                                         return;
                                       }

                                       found_end_indices.append(other);
                                     });

    for (const int found_index : found_end_indices) {
      auto [seg_j, side_j] = end_to_segment_index(found_index);

      const int multi_j_index = segment_i_to_multi_index[seg_j];

      if (multi_j_index == -1) {
        continue;
      }

      MultiSegment &multi_j = mut_segments[multi_j_index];
      if (is_segment_the_same(i, multi_j.segments.first())) {
        multi_j.segments.append(i);
        segment_i_to_multi_index[i] = multi_j_index;
        return;
      }
    }

    MultiSegment mu_seg;
    mu_seg.segments.append(i);
    segment_i_to_multi_index[i] = mut_segments.size();
    mut_segments.append(mu_seg);
  };

  for (const int i : all_segments.index_range()) {
    add_seg(i);
  }

  store_segment_map_on_intersections(all_segments, intersections);
  const OffsetIndices<int> segments_by_curve = offset_indices::accumulate_counts_to_offsets(
      all_segment_offset_data);

  Array<bool> all_inside_left(all_segments.size(), false);
  Array<bool> all_inside_right(all_segments.size(), false);

  for (const int mut_i : mut_segments.index_range()) {
    get_inside_states_for_segment(mut_i,
                                  points,
                                  shapes,
                                  points_by_curve,
                                  shape_mask,
                                  result_func,
                                  all_segments,
                                  mut_segments,
                                  segments_by_curve,
                                  is_fill,
                                  all_inside_left,
                                  all_inside_right);
  }

  Array<bool> segments_to_keep(all_segments.size(), true);
  for (const int segment_i : all_segments.index_range()) {
    const Segment &segment = all_segments[segment_i];

    if (is_fill[segment.curve]) {
      if (!all_inside_left[segment_i] ^ all_inside_right[segment_i]) {
        segments_to_keep[segment_i] = false;
      }
    }
    else {
      BLI_assert(all_inside_left[segment_i] == all_inside_right[segment_i]);
      if (all_inside_left[segment_i]) {
        segments_to_keep[segment_i] = false;
      }
    }
  }

  Array<SegmentConnections> segment_connections(all_segments.size(),
                                                SegmentConnections(SEGMENT_CONNECTION_NULL));
  create_connections_from_intersection_points(
      intersections, segments_to_keep, segment_connections);

  BooleanData data;
  follow_segment_connections(all_segments,
                             segments_to_keep,
                             segment_connections,
                             data.segments,
                             data.segment_offsets,
                             data.segment_reversed,
                             data.cyclic);

  return data;
}

static Array<bool> calculate_unchanged_curves(const Span<Segment> segments,
                                              const Span<bool> is_segments_clipping,
                                              const OffsetIndices<int> segment_offsets)
{
  Array<bool> unchanged_curves(segment_offsets.size(), false);

  for (const int dst_curve_i : segment_offsets.index_range()) {
    const IndexRange segment_range = segment_offsets[dst_curve_i];
    if (segment_range.size() != 1) {
      continue;
    }

    const int segment_i = segment_range.first();
    const Segment &segment = segments[segment_i];
    if (segment.has_intersection(Side::Start) || segment.has_intersection(Side::End)) {
      continue;
    }

    if (is_segments_clipping[segment_i]) {
      continue;
    }

    unchanged_curves[dst_curve_i] = true;
  }

  return unchanged_curves;
}

static BooleanData execute_boolean_union(const CurveBooleanOpParameters op_params,
                                         const Span<float2> positions_2d,
                                         const OffsetIndices<int> points_by_curve,
                                         const IndexMask &editable_shapes,
                                         const GroupedSpan<int> shapes,
                                         const VArray<bool> &is_fill,
                                         const VArray<bool> &is_cyclic)
{
  BooleanData data_all;
  data_all.segment_offsets.append(0);

  IndexMaskMemory memory;

  if (editable_shapes.is_empty()) {
    /* Copy over all of the shapes. */
    for (const int shape_i : shapes.index_range()) {
      BooleanData data;
      data.segment_offsets.append(0);

      const Span<int> shape = shapes[shape_i];
      for (const int pos_j : shape.index_range()) {
        const int curve_j = shape[pos_j];

        data.segments.append(
            Segment::from_curve(curve_j, points_by_curve[curve_j], is_cyclic[curve_j]));
        data.cyclic.append(is_cyclic[curve_j]);
        data.segment_offsets.append(pos_j + 1);
        data.segment_reversed.append(false);
      }

      const int subj_first_curve = shape.first();
      data_all.append_data(data, subj_first_curve);
    }

    const OffsetIndices<int> dst_segments_by_curve = OffsetIndices<int>(data_all.segment_offsets);

    data_all.is_segments_clipping = Array<bool>(data_all.segments.size(), false);
    data_all.dst_to_src_curves = Array<int>(dst_segments_by_curve.size());
    array_utils::fill_index_range(data_all.dst_to_src_curves.as_mutable_span());
    data_all.unchanged_curves = Array<bool>(data_all.segments.size(), true);

    return data_all;
  }

  /* Split the shapes into the ones before the first editable and all the ones after. */
  const int first_union_shape_i = editable_shapes.first();
  const IndexMask non_editable_first_shapes = IndexRange(first_union_shape_i);
  const IndexMask non_editable_last_shapes = editable_shapes.complement(
      shapes.index_range().drop_front(first_union_shape_i), memory);

  if (points_by_curve.is_empty()) {
    return data_all;
  }

  /* Treat filled curves as cyclical. */
  const VArray<bool> cyclic = VArray<bool>::from_func(
      points_by_curve.size(), [&](int64_t index) { return is_cyclic[index] || is_fill[index]; });

  /* Copy over the first shapes that are not editable. */
  non_editable_first_shapes.foreach_index([&](const int64_t shape_i) {
    BooleanData data;
    data.segment_offsets.append(0);

    const Span<int> shape = shapes[shape_i];
    for (const int pos_j : shape.index_range()) {
      const int curve_j = shape[pos_j];

      data.segments.append(
          Segment::from_curve(curve_j, points_by_curve[curve_j], is_cyclic[curve_j]));
      data.cyclic.append(is_cyclic[curve_j]);
      data.segment_offsets.append(pos_j + 1);
      data.segment_reversed.append(false);
    }

    const int subj_first_curve = shape.first();
    data_all.append_data(data, subj_first_curve);
  });

  {
    const int shape_i = editable_shapes.first();

    auto result_func = [&](const int /*curve_k*/, const WindingState &state) {
      return state.is_in_shapes(editable_shapes, shapes, op_params.fill_rule);
    };

    const BooleanData data = execute_single_boolean(op_params,
                                                    positions_2d,
                                                    shapes,
                                                    points_by_curve,
                                                    editable_shapes,
                                                    result_func,
                                                    is_fill,
                                                    cyclic);

    const int subj_first_curve = shapes[shape_i].first();
    data_all.append_data(data, subj_first_curve);
  }

  /* Copy over all the last shapes that are not editable. */
  non_editable_last_shapes.foreach_index([&](const int64_t shape_i) {
    BooleanData data;
    data.segment_offsets.append(0);

    const Span<int> shape = shapes[shape_i];
    for (const int pos_j : shape.index_range()) {
      const int curve_j = shape[pos_j];

      data.segments.append(
          Segment::from_curve(curve_j, points_by_curve[curve_j], is_cyclic[curve_j]));
      data.cyclic.append(is_cyclic[curve_j]);
      data.segment_offsets.append(pos_j + 1);
      data.segment_reversed.append(false);
    }

    const int subj_first_curve = shape.first();
    data_all.append_data(data, subj_first_curve);
  });

  if (data_all.segments.is_empty()) {
    return data_all;
  }

  const OffsetIndices<int> dst_segments_by_curve = OffsetIndices<int>(data_all.segment_offsets);

  data_all.is_segments_clipping = Array<bool>(data_all.segments.size(), false);

  data_all.dst_to_src_curves = Array<int>(dst_segments_by_curve.size());
  for (const int i : dst_segments_by_curve.index_range()) {
    const IndexRange segment_range = dst_segments_by_curve[i];
    const int curve_i = data_all.segments[segment_range.first()].curve;
    data_all.dst_to_src_curves[i] = curve_i;
  }

  data_all.unchanged_curves = calculate_unchanged_curves(
      data_all.segments, data_all.is_segments_clipping, dst_segments_by_curve);

  return data_all;
}

static BooleanData execute_boolean(const CurveBooleanOpParameters op_params,
                                   const Span<float2> positions_2d,
                                   const OffsetIndices<int> points_by_curve,
                                   const IndexMask &editable_shapes,
                                   const IndexMask &clipping_shapes,
                                   const GroupedSpan<int> shapes,
                                   const VArray<int> &fill_ids,
                                   const VArray<bool> &is_cyclic)
{

  const VArray<bool> is_fill = VArray<bool>::from_func(points_by_curve.size(), [&](int64_t index) {
    const IndexRange points = points_by_curve[index];

    if (points.size() <= 2) {
      return false;
    }

    return fill_ids[index] != 0;
  });

  if (op_params.boolean_mode == Operation::Union) {
    return execute_boolean_union(
        op_params, positions_2d, points_by_curve, editable_shapes, shapes, is_fill, is_cyclic);
  }

  BooleanData data_all;
  data_all.segment_offsets.append(0);

  if (points_by_curve.is_empty()) {
    return data_all;
  }

  /* Treat filled curves as cyclical. */
  const VArray<bool> cyclic = VArray<bool>::from_func(points_by_curve.size(), [&](int64_t index) {
    return is_cyclic[index] || (fill_ids[index] != 0);
  });

  IndexMaskMemory memory;
  const IndexMask subject_shapes = clipping_shapes.complement(shapes.index_range(), memory);

  Array<Bounds<float2>> screen_space_bbox(shapes.size());
  compute_bounding_boxes(points_by_curve, shapes, positions_2d, screen_space_bbox);

  Array<bool> shapes_bbox_intersecting(shapes.size(), false);
  index_mask::masked_fill(shapes_bbox_intersecting.as_mutable_span(), true, clipping_shapes);

  /* Calculate which bounding boxes intersect the clipping shapes. */
  subject_shapes.foreach_index([&](const int64_t shape_i) {
    const Bounds<float2> bbox_i = screen_space_bbox[shape_i];

    bool box_intersects = false;

    clipping_shapes.foreach_index([&](const int64_t shape_j) {
      const Bounds<float2> bbox_j = screen_space_bbox[shape_j];

      if (bounds::intersect(bbox_i, bbox_j).has_value()) {
        box_intersects = true;
      }
    });

    if (box_intersects) {
      shapes_bbox_intersecting[shape_i] = true;
    }
  });

  Array<bool> editable_shapes_bool(shapes.size());
  editable_shapes.to_bools(editable_shapes_bool);

  subject_shapes.foreach_index([&](const int64_t shape_i) {
    /* Only do full calculation with the bounding boxes are intersecting. */
    if (shapes_bbox_intersecting[shape_i] && editable_shapes_bool[shape_i]) {
      auto result_func = [&](const int curve_k, const WindingState &state) {
        if (is_fill[curve_k]) {
          return state.is_contributing(op_params, shapes, shape_i, clipping_shapes);
        }
        return op_is_contributing(
            op_params, true, !state.is_in_shapes(clipping_shapes, shapes, op_params.fill_rule));
      };

      const IndexMask shape_mask = IndexMask::from_union(
          clipping_shapes, IndexRange::from_single(shape_i), memory);

      const BooleanData data = execute_single_boolean(op_params,
                                                      positions_2d,
                                                      shapes,
                                                      points_by_curve,
                                                      shape_mask,
                                                      result_func,
                                                      is_fill,
                                                      cyclic);

      const int subj_first_curve = shapes[shape_i].first();
      data_all.append_data(data, subj_first_curve);
    }
    else {
      /* Don't add the shape when in intersect mode. */
      if (op_params.boolean_mode == Operation::Intersect && editable_shapes_bool[shape_i]) {
        return;
      }

      BooleanData data;
      data.segment_offsets.append(0);

      const Span<int> shape = shapes[shape_i];
      for (const int pos_j : shape.index_range()) {
        const int curve_j = shape[pos_j];

        data.segments.append(
            Segment::from_curve(curve_j, points_by_curve[curve_j], is_cyclic[curve_j]));
        data.cyclic.append(is_cyclic[curve_j]);
        data.segment_offsets.append(pos_j + 1);
        data.segment_reversed.append(false);
      }

      const int subj_first_curve = shape.first();
      data_all.append_data(data, subj_first_curve);
    }
  });

  if (data_all.segments.is_empty()) {
    return data_all;
  }

  const OffsetIndices<int> dst_segments_by_curve = OffsetIndices<int>(data_all.segment_offsets);

  const IndexMask clipping_curves = bke::greasepencil::shapes_mask_to_curves(
      clipping_shapes, shapes, memory);
  Array<bool> is_src_curve_clipping(points_by_curve.size());
  clipping_curves.to_bools(is_src_curve_clipping);

  data_all.is_segments_clipping = Array<bool>(data_all.segments.size());
  for (const int seg_i : data_all.segments.index_range()) {
    const Segment &segment = data_all.segments[seg_i];
    data_all.is_segments_clipping[seg_i] = is_src_curve_clipping[segment.curve];
  }

  data_all.dst_to_src_curves = Array<int>(dst_segments_by_curve.size());
  for (const int i : dst_segments_by_curve.index_range()) {
    const IndexRange segment_range = dst_segments_by_curve[i];
    const int subj_first_curve = data_all.subj_first_curves[i];
    data_all.dst_to_src_curves[i] = subj_first_curve;

    /* Prioritize non-clipping curves. */
    for (const int seg_i : segment_range) {
      const int curve_i = data_all.segments[seg_i].curve;
      if (!is_src_curve_clipping[curve_i]) {
        data_all.dst_to_src_curves[i] = curve_i;
        break;
      }
    }
  }

  data_all.unchanged_curves = calculate_unchanged_curves(
      data_all.segments, data_all.is_segments_clipping, dst_segments_by_curve);

  return data_all;
}

static bke::CurvesGeometry create_curves_from_segments(const bke::CurvesGeometry &src,
                                                       const Span<Segment> segments,
                                                       const Span<bool> segment_reversed,
                                                       const Span<bool> cyclic,
                                                       const Span<bool> is_segments_clipping,
                                                       const Span<int> dst_to_src_curves,
                                                       const OffsetIndices<int> segment_offsets,
                                                       const Span<bool> unchanged_curves,
                                                       const bool skip_clipping_attributes,
                                                       Vector<bool> &r_is_point_clipping)
{
  IndexMaskMemory memory;
  const IndexMask unchanged_curves_mask = IndexMask::from_bools(unchanged_curves, memory);

  struct InterpolatePoint {
    int dst_point;
    int src_point_1;
    int src_point_2;
    float factor;
  };

  Array<int> point_offsets(segment_offsets.size() + 1);
  Vector<int2> points_to_copy;
  Vector<int2> clipping_points_to_copy;
  Vector<IndexRange> ranges_to_reverse;
  Vector<InterpolatePoint> point_to_interpolate;

  int i = 0;
  for (const int curve_i : segment_offsets.index_range()) {
    point_offsets[curve_i] = i;

    const bool unchanged = unchanged_curves[curve_i];

    const IndexRange segment_range = segment_offsets[curve_i];
    for (const int seg_i : segment_range) {
      const Segment &segment = segments[seg_i];
      const bool reversed = segment_reversed[seg_i];
      const bool is_clipping = is_segments_clipping[seg_i];
      const int point_num = segment.points_num();

      if (segment.has_intersection(reversed ? Side::End : Side::Start) && !segment.is_loop()) {
        const float start_alpha = segment.intersection_factor[reversed ? Side::End : Side::Start];
        const int2 start_edge = segment.edge(reversed ? Side::End : Side::Start);
        point_to_interpolate.append({i, start_edge.x, start_edge.y, start_alpha});
        r_is_point_clipping.append(is_clipping);
        i++;
      }

      r_is_point_clipping.append_n_times(is_clipping, point_num);

      if (!unchanged && !is_clipping) {
        segment.foreach_point(
            [&](const int index, const int pos) { points_to_copy.append(int2(pos + i, index)); });

        if (reversed) {
          ranges_to_reverse.append(IndexRange::from_begin_size(i, point_num));
        }
      }
      if (is_clipping) {
        if (reversed) {
          segment.foreach_point([&](const int index, const int pos) {
            clipping_points_to_copy.append(int2(point_num - 1 - pos + i, index));
          });
        }
        else {
          segment.foreach_point([&](const int index, const int pos) {
            clipping_points_to_copy.append(int2(pos + i, index));
          });
        }
      }

      i += point_num;

      if (seg_i == segment_range.last() &&
          segment.has_intersection(reversed ? Side::Start : Side::End) && !cyclic[curve_i])
      {
        const float end_alpha = segment.intersection_factor[reversed ? Side::Start : Side::End];
        const int2 end_edge = segment.edge(reversed ? Side::Start : Side::End);
        point_to_interpolate.append({i, end_edge.x, end_edge.y, end_alpha});
        r_is_point_clipping.append(is_clipping);
        i++;
      }
    }
  }
  point_offsets.last() = i;

  const OffsetIndices<int> dst_points_by_curve = OffsetIndices<int>(point_offsets);

  const bke::AttributeAccessor src_attributes = src.attributes();
  const VArray<bool> src_cyclic = src.cyclic();
  const OffsetIndices<int> src_points_by_curve = src.points_by_curve();
  bke::CurvesGeometry dst_curves(dst_points_by_curve.total_size(), dst_points_by_curve.size());
  bke::MutableAttributeAccessor dst_attributes = dst_curves.attributes_for_write();

  dst_curves.offsets_for_write().copy_from(dst_points_by_curve.data());

  Vector<InterpolatePoint> clipping_point_to_interpolate;
  for (const int curve_i : dst_points_by_curve.index_range()) {
    const IndexRange points = dst_points_by_curve[curve_i];
    const Span<bool> range_is_clipping = r_is_point_clipping.as_span().slice(points);

    const IndexMask clipping_ranges = IndexMask::from_bools(range_is_clipping, memory);

    /* If the curve is entirely clipping, then take the point data from some point of the source
     * curve. */
    if (clipping_ranges == points.index_range()) {
      const int src_curve_i = dst_to_src_curves[curve_i];
      const IndexRange src_points = src_points_by_curve[src_curve_i];

      /* Take the attribute data from the middle point of the source curve. */
      const int mid_point_index = int((src_points.first() + src_points.last()) / 2);

      for (const int point_i : points) {
        clipping_point_to_interpolate.append(
            {int(point_i), mid_point_index, mid_point_index, 0.0f});
      }
      continue;
    }

    clipping_ranges.foreach_range([&](const IndexRange &range) {
      const IndexRange full_range = range.shift(points.first());
      int range_first = int(full_range.first() - 1);
      int range_last = int(full_range.last() + 1);
      if (range_first == points.first() - 1) {
        range_first = points.last();
      }
      if (range_last == points.last() + 1) {
        range_last = points.first();
      }
      for (const int i : range.index_range()) {
        const float t = (i + 1.0f) / (range.size() + 1.0f);
        clipping_point_to_interpolate.append({int(full_range[i]), range_first, range_last, t});
      }
    });
  }

  bke::gather_attributes(src_attributes,
                         bke::AttrDomain::Curve,
                         bke::AttrDomain::Curve,
                         bke::attribute_filter_from_skip_ref({"cyclic"}),
                         dst_to_src_curves,
                         dst_attributes);

  MutableSpan<bool> dst_cyclic = dst_curves.cyclic_for_write();
  dst_cyclic.copy_from(cyclic);
  unchanged_curves_mask.foreach_index(
      [&](const int i) { dst_cyclic[i] = src_cyclic[dst_to_src_curves[i]]; });

  /* Copy/Interpolate point attributes. */
  for (auto &attribute : bke::retrieve_attributes_for_transfer(
           src_attributes, dst_attributes, {bke::AttrDomain::Point}, {}))
  {
    bke::attribute_math::to_static_type(attribute.dst.span.type(), [&]<typename T>() {
      auto src_attr = attribute.src.typed<T>();
      auto dst_attr = attribute.dst.span.typed<T>();

      for (const InterpolatePoint &interpolate_point : point_to_interpolate) {
        dst_attr[interpolate_point.dst_point] = bke::attribute_math::mix2<T>(
            interpolate_point.factor,
            src_attr[interpolate_point.src_point_1],
            src_attr[interpolate_point.src_point_2]);
      }
      for (const int2 index : points_to_copy) {
        dst_attr[index.x] = src_attr[index.y];
      }
      for (const int2 index : clipping_points_to_copy) {
        dst_attr[index.x] = src_attr[index.y];
      }
      for (const IndexRange range : ranges_to_reverse) {
        dst_attr.slice(range).reverse();
      }
    });

    attribute.dst.finish();
  }

  src_attributes.foreach_attribute([&](const bke::AttributeIter &iter) {
    if (iter.domain != bke::AttrDomain::Point) {
      return;
    }
    if (iter.data_type == bke::AttrType::String) {
      return;
    }
    const GVArraySpan src = *iter.get(bke::AttrDomain::Point);
    bke::GSpanAttributeWriter dst = dst_attributes.lookup_or_add_for_write_only_span(
        iter.name, bke::AttrDomain::Point, iter.data_type);
    if (!dst) {
      return;
    }
    unchanged_curves_mask.foreach_index([&](const int i) {
      dst.span.slice(dst_points_by_curve[i])
          .copy_from(src.slice(src_points_by_curve[dst_to_src_curves[i]]));
    });

    if (skip_clipping_attributes && iter.name != "position") {
      GMutableSpan attribute_data = dst.span;
      bke::attribute_math::to_static_type(attribute_data.type(), [&]<typename T>() {
        MutableSpan<T> span_data = attribute_data.typed<T>();

        for (const InterpolatePoint &interpolate_point : clipping_point_to_interpolate) {
          span_data[interpolate_point.dst_point] = bke::attribute_math::mix2<T>(
              interpolate_point.factor,
              span_data[interpolate_point.src_point_1],
              span_data[interpolate_point.src_point_2]);
        }
      });
    }

    dst.finish();
  });

  return dst_curves;
}

static float4 transform_plane(const float4x4 &mat, const float4 &plane)
{
  float3 normal = float3(plane);
  float3 point = -normal * plane.w;

  normal = math::transform_direction(mat, normal);
  point = math::transform_point(mat, point);

  return float4(normal, -math::dot(normal, point));
}

CurveBooleanResult curve_boolean(const CurveBooleanOpParameters op_params,
                                 const bke::CurvesGeometry &curves,
                                 const ProjectionFunc project_fn,
                                 const GroupedSpan<int> shapes,
                                 const IndexMask &editable_shapes,
                                 const IndexMask &clipping_shapes)
{
  Array<float2> src_positions_2d(curves.points_num());
  const Span<float3> positions = curves.positions();
  for (const int i : curves.points_range()) {
    src_positions_2d[i] = project_fn(positions[i]);
  }

  const VArray<int> fill_ids = *curves.attributes().lookup<int>("fill_id", bke::AttrDomain::Curve);

  const BooleanData data = execute_boolean(op_params,
                                           src_positions_2d,
                                           curves.points_by_curve(),
                                           editable_shapes,
                                           clipping_shapes,
                                           shapes,
                                           fill_ids,
                                           curves.cyclic());

  if (data.segments.is_empty()) {
    CurveBooleanResult result;
    result.curves = bke::CurvesGeometry();
    return result;
  }

  const OffsetIndices<int> dst_segments_by_curve = OffsetIndices<int>(data.segment_offsets);

  Vector<bool> is_point_clipping;
  bke::CurvesGeometry dst_curves = create_curves_from_segments(curves,
                                                               data.segments,
                                                               data.segment_reversed,
                                                               data.cyclic,
                                                               data.is_segments_clipping,
                                                               data.dst_to_src_curves,
                                                               dst_segments_by_curve,
                                                               data.unchanged_curves,
                                                               op_params.skip_clipping_attributes,
                                                               is_point_clipping);

  cut_caps(curves,
           dst_curves,
           data.segments,
           data.segment_reversed,
           data.cyclic,
           dst_segments_by_curve,
           op_params.keep_caps);

  if (op_params.separate_islands) {
    separate_fill_islands(dst_curves, data.unchanged_curves, project_fn);
  }

  CurveBooleanResult result;
  result.curves = std::move(dst_curves);
  result.unchanged_curves = std::move(data.unchanged_curves);
  result.dst_to_src_curves = std::move(data.dst_to_src_curves);
  result.is_clipping_point = Array<bool>(is_point_clipping.as_span());

  return result;
}

void project_clipping_points_to_curve_planes(boolean::CurveBooleanResult &result,
                                             const Span<float4> curve_planes,
                                             const float4x4 &layer_to_world,
                                             const ARegion &region,
                                             const boolean::ProjectionFunc project_fn)
{
  bke::CurvesGeometry &curves = result.curves;
  const OffsetIndices<int> points_by_curve = curves.points_by_curve();
  MutableSpan<float3> positions = curves.positions_for_write();
  const float4x4 world_to_layer = math::invert(layer_to_world);

  for (const int curve_i : curves.curves_range()) {
    const int src_curve = result.dst_to_src_curves[curve_i];
    if (src_curve >= curve_planes.size()) {
      continue;
    }

    const float4 plane = transform_plane(layer_to_world, curve_planes[src_curve]);

    for (const int point_i : points_by_curve[curve_i]) {
      if (!result.is_clipping_point[point_i]) {
        continue;
      }
      const float2 position_2d = project_fn(positions[point_i]);
      ED_view3d_win_to_3d_on_plane(&region, plane, position_2d, false, positions[point_i]);
      positions[point_i] = math::transform_point(world_to_layer, positions[point_i]);
    }
  }
}

}  // namespace blender::ed::greasepencil::boolean
