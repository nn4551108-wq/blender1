/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <vector>

#include "BKE_curve.hh"
#include "BKE_global.hh"
#include "BKE_nurbs_fit.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "DNA_curve_types.h"
#include "GEO_sheet_query.hh"
#include "GEO_sheet_solve.hh"

namespace blender::sheet_query {
namespace {

using Segment = bke::nurbs_bezier::CurveSegment;
constexpr double eps = std::numeric_limits<double>::epsilon();

bool finite(const double3 &p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

double3 cartesian(const double4 &p)
{
  return p.xyz() / p.w;
}

double4 homogeneous_value(Span<double4> cp, const double t)
{
  Vector<double4> work(cp);
  for (int n = int(work.size()) - 1; n > 0; n--) {
    for (int i = 0; i < n; i++) {
      work[i] = work[i] * (1.0 - t) + work[i + 1] * t;
    }
  }
  return work[0];
}

double3 value(const Segment &s, const double t)
{
  return cartesian(homogeneous_value(s.cp, t));
}

void split(const Segment &s, const double t, Segment &left, Segment &right)
{
  Vector<double4> work = s.cp;
  const int n = int(work.size());
  left.cp.resize(n);
  right.cp.resize(n);
  left.t0 = s.t0;
  right.t1 = s.t1;
  left.t1 = right.t0 = s.t0 + (s.t1 - s.t0) * t;
  left.cp[0] = work[0];
  right.cp[n - 1] = work[n - 1];
  for (int level = 1; level < n; level++) {
    for (int i = 0; i < n - level; i++) {
      work[i] = work[i] * (1.0 - t) + work[i + 1] * t;
    }
    left.cp[level] = work[0];
    right.cp[n - level - 1] = work[n - level - 1];
  }
}

Segment prefix(const Segment &s, const double end)
{
  if (end >= s.t1) {
    return s;
  }
  Segment left, right;
  split(s, (end - s.t0) / (s.t1 - s.t0), left, right);
  return left;
}

double3 at_factor(const RationalCurve &curve, const double factor)
{
  for (const Segment &s : curve.spans) {
    if (factor <= s.t1) {
      return value(s, std::clamp((factor - s.t0) / (s.t1 - s.t0), 0.0, 1.0));
    }
  }
  return cartesian(curve.spans.last().cp.last());
}

double segment_distance(const double3 &p, const double3 &a, const double3 &b)
{
  const double3 d = b - a;
  const double den = math::length_squared(d);
  return math::distance(p,
                        a + d * (den > 0 ? std::clamp(math::dot(p - a, d) / den, 0.0, 1.0) : 0));
}

double distance_lower(const Segment &s, const double3 &p, const double guard)
{
  const double3 a = cartesian(s.cp.first()), b = cartesian(s.cp.last());
  double3 lo = a, hi = a;
  double flatness = 0;
  for (const double4 &h : s.cp) {
    const double3 c = cartesian(h);
    lo = math::min(lo, c);
    hi = math::max(hi, c);
    flatness = std::max(flatness, segment_distance(c, a, b));
  }
  /* A box is weak for a query at a circle's centre. The control hull also lies in the
   * convex capsule around its endpoint chord; its flatness shrinks quadratically. */
  const double box = math::distance(p, math::clamp(p, lo, hi));
  return std::max(0.0, std::max(box, segment_distance(p, a, b) - flatness) - guard);
}

struct DistanceItem {
  Segment segment;
  double lower;
  bool operator<(const DistanceItem &other) const
  {
    return lower > other.lower;
  }
};

struct LengthItem {
  Segment segment;
  double lower = 0, upper = 0;
  bool operator<(const LengthItem &other) const
  {
    return upper - lower < other.upper - other.lower;
  }
};

LengthItem length_item(Segment s)
{
  LengthItem item;
  item.lower = math::distance(cartesian(s.cp.first()), cartesian(s.cp.last()));
  for (int i = 1; i < s.cp.size(); i++) {
    item.upper += math::distance(cartesian(s.cp[i - 1]), cartesian(s.cp[i]));
  }
  /* For positive rational Bernstein basis functions the cumulative tail basis is
   * monotone from 0 to 1. Writing C' as the sum of control-polygon edges times these
   * nonnegative derivatives bounds integral |C'| by the polygon length. */
  item.lower = std::max(0.0, item.lower * (1.0 - 32 * eps));
  item.upper = std::max(item.lower, item.upper * (1.0 + 32 * eps));
  item.segment = std::move(s);
  return item;
}

struct LengthBounds {
  double lower = 0, upper = 0;
  bool cancelled = false;
};

LengthBounds length_bounds(const RationalCurve &curve,
                           const double end,
                           const double tolerance,
                           int &budget,
                           Vector<Segment> *r_partition = nullptr)
{
  LengthBounds bounds;
  if (end <= 0) {
    return bounds;
  }
  std::priority_queue<LengthItem> heap;
  for (const Segment &s : curve.spans) {
    if (s.t0 >= end) {
      break;
    }
    LengthItem item = length_item(prefix(s, end));
    bounds.lower += item.lower;
    bounds.upper += item.upper;
    heap.push(std::move(item));
  }
  while (!heap.empty() && bounds.upper - bounds.lower > tolerance && budget > 0) {
    if (sheet_solve_cancelled()) {
      bounds.cancelled = true;
      return bounds;
    }
    LengthItem item = heap.top();
    if (!(item.segment.t0 < (item.segment.t0 + item.segment.t1) * .5 &&
          (item.segment.t0 + item.segment.t1) * .5 < item.segment.t1) ||
        item.upper - item.lower <= 64 * eps * bounds.upper)
    {
      break;
    }
    heap.pop();
    Segment a, b;
    split(item.segment, .5, a, b);
    LengthItem left = length_item(std::move(a)), right = length_item(std::move(b));
    bounds.lower += left.lower + right.lower - item.lower;
    bounds.upper += left.upper + right.upper - item.upper;
    heap.push(std::move(left));
    heap.push(std::move(right));
    budget--;
  }
  bounds.lower = std::max(0.0, bounds.lower - curve.roundoff);
  bounds.upper = std::max(bounds.lower, bounds.upper + curve.roundoff);
  if (r_partition) {
    r_partition->clear();
    while (!heap.empty()) {
      r_partition->append(heap.top().segment);
      heap.pop();
    }
    std::sort(r_partition->begin(), r_partition->end(), [](const Segment &a, const Segment &b) {
      return a.t0 < b.t0;
    });
  }
  return bounds;
}

void status(CurveMetric &result, const double tolerance, const int budget)
{
  result.converged = result.valid && result.error_bound <= tolerance;
  result.status = result.converged ? 0 : (budget <= 0 ? 1 : 5);
}

double binomial(const int n, int k)
{
  k = std::min(k, n - k);
  double value = 1;
  for (int i = 1; i <= k; i++) {
    value *= double(n - k + i) / i;
  }
  return value;
}

Segment interval(const Segment &s, const double lo, const double hi)
{
  Segment part = prefix(s, hi);
  if (lo > part.t0) {
    Segment left, right;
    split(part, (lo - part.t0) / (part.t1 - part.t0), left, right);
    return right;
  }
  return part;
}

/* Positive rational Bernstein products express A/Wa - B/Wb as a rational curve.
 * Its Cartesian control hull bounds every pointwise difference, including between
 * the fit samples. Different degrees and knot partitions are supported. */
double difference_upper(const Segment &a, const Segment &b)
{
  const int m = a.cp.size() - 1, n = b.cp.size() - 1;
  double upper = 0;
  for (int k = 0; k <= m + n; k++) {
    double3 numerator(0);
    double denominator = 0;
    for (int i = std::max(0, k - n); i <= std::min(m, k); i++) {
      const int j = k - i;
      const double weight = binomial(m, i) * binomial(n, j) / binomial(m + n, k);
      numerator += weight * (a.cp[i].xyz() * b.cp[j].w - b.cp[j].xyz() * a.cp[i].w);
      denominator += weight * a.cp[i].w * b.cp[j].w;
    }
    upper = std::max(upper, math::length(numerator) / denominator);
  }
  return upper * (1 + 256 * eps);
}

Vector<double3> tangent_numerator(const Segment &s)
{
  const int degree = s.cp.size() - 1;
  Vector<double3> result(2 * degree, double3(0));
  for (int k = 0; k < 2 * degree; k++) {
    for (int i = std::max(0, k - degree); i <= std::min(degree - 1, k); i++) {
      const int j = k - i;
      const double4 d = double(degree) * (s.cp[i + 1] - s.cp[i]);
      const double weight = binomial(degree - 1, i) * binomial(degree, j) /
                            binomial(2 * degree - 1, k);
      result[k] += weight * (d.xyz() * s.cp[j].w - s.cp[j].xyz() * d.w);
    }
  }
  return result;
}

double3 vector_value(Span<double3> cp, const double t)
{
  Vector<double3> work(cp);
  for (int n = work.size() - 1; n > 0; n--) {
    for (int i = 0; i < n; i++) {
      work[i] = work[i] * (1 - t) + work[i + 1] * t;
    }
  }
  return work[0];
}

bool offset_direction(const Segment &s, const double t, const double3 &normal, double3 &r_dir)
{
  const double3 side = math::cross(normal, vector_value(tangent_numerator(s), t));
  const double length = math::length(side);
  if (!(length > 0 && std::isfinite(length))) {
    return false;
  }
  r_dir = side / length;
  return true;
}

struct DeviationItem {
  Segment source, candidate;
  double lower = 0, upper = 0;
  bool valid = true;
  bool operator<(const DeviationItem &other) const
  {
    return upper < other.upper;
  }
};

DeviationItem deviation_item(Segment a, Segment b, const double3 &normal, const double offset)
{
  DeviationItem item;
  Segment shifted = b;
  double variation = 0;
  if (offset != 0) {
    double3 reference;
    if (!offset_direction(a, .5, normal, reference)) {
      item.valid = false;
      return item;
    }
    double cosine = 1;
    for (const double3 &v : tangent_numerator(a)) {
      const double3 side = math::cross(normal, v);
      const double len = math::length(side);
      cosine = std::min(cosine, len > 0 ? math::dot(side, reference) / len : -1);
    }
    variation = cosine > 0 ? std::abs(offset) * std::sqrt(2 * (1 - std::min(1.0, cosine))) :
                             std::numeric_limits<double>::infinity();
    for (double4 &p : shifted.cp) {
      p -= double4(reference * (offset * p.w), 0);
    }
  }
  item.upper = difference_upper(a, shifted) + variation;
  for (const double t : {0.0, .5, 1.0}) {
    double3 p = value(a, t);
    if (offset != 0) {
      double3 direction;
      if (!offset_direction(a, t, normal, direction)) {
        item.valid = false;
        return item;
      }
      p += offset * direction;
    }
    item.lower = std::max(item.lower, math::distance(p, value(b, t)));
  }
  item.source = std::move(a);
  item.candidate = std::move(b);
  return item;
}

}  // namespace

double3 evaluate_curve(const RationalCurve &curve, const double factor)
{
  return at_factor(curve, factor);
}

double curve_subarc_length_upper(const RationalCurve &curve, double a, double b)
{
  if (a > b) {
    std::swap(a, b);
  }
  if (a == b) {
    return 0;
  }
  double upper = curve.roundoff;
  for (const Segment &s : curve.spans) {
    if (s.t1 <= a || s.t0 >= b) {
      continue;
    }
    Segment part = prefix(s, std::min(b, s.t1));
    if (a > part.t0) {
      Segment unused, right;
      split(part, (a - part.t0) / (part.t1 - part.t0), unused, right);
      part = std::move(right);
    }
    upper += length_item(std::move(part)).upper;
  }
  return upper;
}

RationalCurve prepare_curve(const Nurb &curve, const float4x4 &matrix)
{
  RationalCurve result;
  for (int c = 0; c < 4; c++) {
    for (int row = 0; row < 4; row++) {
      if (!std::isfinite(matrix[c][row])) {
        return result;
      }
    }
  }
  if (matrix[0][3] != 0 || matrix[1][3] != 0 || matrix[2][3] != 0 || matrix[3][3] != 1 ||
      !bke::nurbs_bezier::build_curve(curve, result.spans))
  {
    return result;
  }
  result.domain_min = curve.knotsu[curve.orderu - 1];
  result.domain_max = curve.knotsu[KNOTSU(&curve) - curve.orderu];
  double scale = 0;
  for (Segment &s : result.spans) {
    s.t0 = (s.t0 - result.domain_min) / (result.domain_max - result.domain_min);
    s.t1 = (s.t1 - result.domain_min) / (result.domain_max - result.domain_min);
    for (double4 &h : s.cp) {
      const double3 p = double3(matrix[0].xyz()) * h.x + double3(matrix[1].xyz()) * h.y +
                        double3(matrix[2].xyz()) * h.z + double3(matrix.location()) * h.w;
      h = double4(p, h.w);
      const double3 co = cartesian(h);
      if (!finite(co)) {
        result.spans.clear();
        return result;
      }
      scale = std::max(scale, std::max({std::abs(co.x), std::abs(co.y), std::abs(co.z)}));
    }
  }
  result.roundoff = 512 * eps * scale;
  result.valid = !result.spans.is_empty();
  return result;
}

CurveMetric curve_closest_point(const RationalCurve &curve,
                                const double3 &position,
                                const double tolerance,
                                int budget)
{
  CurveMetric result;
  if (!curve.valid) {
    return result;
  }
  if (!finite(position) || !(tolerance > 0 && std::isfinite(tolerance)) || budget < 0) {
    result.status = 3;
    return result;
  }
  const double guard = curve.roundoff + 128 * eps * math::length(position);
  double best = std::numeric_limits<double>::infinity(), factor = 0;
  auto consider = [&](const Segment &s, const double t) {
    const double distance = math::distance(value(s, t), position);
    const double parameter = s.t0 + (s.t1 - s.t0) * t;
    if (distance < best || (distance == best && parameter < factor)) {
      best = distance;
      factor = parameter;
    }
  };
  std::priority_queue<DistanceItem> heap;
  for (const Segment &s : curve.spans) {
    consider(s, 0);
    consider(s, .5);
    consider(s, 1);
    /* This local search only improves a feasible upper bound. Every span remains in
     * the global queue, including spans that have several different local minima. */
    double lo = 0, hi = 1;
    constexpr double ratio = .6180339887498948482;
    double a = hi - ratio * (hi - lo), b = lo + ratio * (hi - lo);
    double da = math::distance_squared(value(s, a), position);
    double db = math::distance_squared(value(s, b), position);
    for (int iteration = 0; iteration < 48; iteration++) {
      if (da <= db) {
        hi = b;
        b = a;
        db = da;
        a = hi - ratio * (hi - lo);
        da = math::distance_squared(value(s, a), position);
      }
      else {
        lo = a;
        a = b;
        da = db;
        b = lo + ratio * (hi - lo);
        db = math::distance_squared(value(s, b), position);
      }
    }
    consider(s, (lo + hi) * .5);
    heap.push({s, distance_lower(s, position, guard)});
  }
  while (!heap.empty() && best + guard - heap.top().lower > tolerance && budget > 0) {
    if (sheet_solve_cancelled()) {
      result.status = 4;
      return result;
    }
    DistanceItem item = heap.top();
    if (best - item.lower <= guard ||
        (item.segment.t0 + item.segment.t1) * .5 == item.segment.t0 ||
        (item.segment.t0 + item.segment.t1) * .5 == item.segment.t1)
    {
      break;
    }
    heap.pop();
    Segment a, b;
    split(item.segment, .5, a, b);
    for (Segment *s : {&a, &b}) {
      consider(*s, .5);
      const double lower = distance_lower(*s, position, guard);
      if (lower <= best + guard) {
        heap.push({std::move(*s), lower});
      }
    }
    budget--;
  }
  result.factor = double(float(factor));
  result.position = at_factor(curve, result.factor);
  result.value = math::distance(result.position, position);
  result.lower = heap.empty() ? std::max(0.0, best - guard) : std::min(best, heap.top().lower);
  const double output_error = math::distance(result.position, double3(float3(result.position)));
  result.upper = result.value + guard + output_error;
  result.error_bound = std::max(0.0, result.upper - result.lower);
  result.valid = finite(result.position) && std::isfinite(result.upper);
  status(result, tolerance, budget);
  return result;
}

CurveMetric curve_length_parameter(const RationalCurve &curve,
                                   const double length,
                                   const bool fraction,
                                   const double tolerance,
                                   int budget)
{
  CurveMetric result;
  if (!curve.valid) {
    return result;
  }
  if (!(tolerance > 0 && std::isfinite(tolerance)) || !std::isfinite(length) || length < 0 ||
      (fraction && length > 1) || budget < 0)
  {
    result.status = 3;
    return result;
  }
  /* Reuse the global length partition for all prefix queries. Rebuilding the
   * same spans for every bisection otherwise exhausts the budget on circles. */
  RationalCurve partitioned = curve;
  const LengthBounds total = length_bounds(
      curve, 1, tolerance * .0625, budget, &partitioned.spans);
  if (total.cancelled) {
    result.status = 4;
    return result;
  }
  result.total_lower = total.lower;
  result.total_upper = total.upper;
  result.total_length = (total.lower + total.upper) * .5;
  if (!(total.upper > 2 * curve.roundoff) || (!fraction && length > total.upper)) {
    result.status = 3;
    return result;
  }
  const double target_lo = fraction ? length * total.lower : length;
  const double target_hi = fraction ? length * total.upper : length;
  double lo = 0, hi = 1, factor = .5;
  LengthBounds achieved;
  for (int iteration = 0; iteration < 56; iteration++) {
    if (length == 0) {
      factor = 0;
    }
    else if ((fraction && length == 1) || (!fraction && target_lo >= total.lower)) {
      factor = 1;
    }
    else {
      factor = (lo + hi) * .5;
    }
    achieved = factor == 1 ? total : length_bounds(partitioned, factor, tolerance * .0625, budget);
    if (achieved.cancelled || sheet_solve_cancelled()) {
      result.status = 4;
      return result;
    }
    result.error_bound = fraction && (length == 0 || length == 1) ?
                             0 :
                             std::max(std::abs(achieved.lower - target_hi),
                                      std::abs(achieved.upper - target_lo));
    if (result.error_bound <= tolerance * .5 || factor == 0 || factor == 1 ||
        (budget <= 0 && achieved.upper - achieved.lower > tolerance * .25))
    {
      break;
    }
    if (achieved.upper < target_lo) {
      lo = factor;
    }
    else if (achieved.lower > target_hi) {
      hi = factor;
    }
    else {
      break;
    }
  }
  result.factor = double(float(factor));
  if (result.factor != factor) {
    /* The factor socket is float. Bound the short subarc lost by serializing it, using
     * its control polygon without spending another full inversion budget. */
    const double rounding_length = curve_subarc_length_upper(curve, factor, result.factor);
    result.error_bound += rounding_length + curve.roundoff;
    achieved.lower = std::max(0.0, achieved.lower - rounding_length - curve.roundoff);
    achieved.upper += rounding_length + curve.roundoff;
  }
  result.position = at_factor(curve, result.factor);
  result.lower = achieved.lower;
  result.upper = achieved.upper;
  result.value = (achieved.lower + achieved.upper) * .5;
  result.valid = finite(result.position) && std::isfinite(result.error_bound);
  status(result, tolerance, budget);
  return result;
}

CurveMetric curve_deviation(const RationalCurve &source,
                            const RationalCurve &candidate,
                            const double tolerance,
                            int budget,
                            const double3 normal,
                            const double offset)
{
  CurveMetric result;
  if (!source.valid || !candidate.valid || !(tolerance > 0) || !std::isfinite(tolerance) ||
      !std::isfinite(offset) || budget < 0 || (offset != 0 && !finite(normal)))
  {
    return result;
  }
  const double guard = source.roundoff + candidate.roundoff + 256 * eps * std::abs(offset);
  std::priority_queue<DeviationItem> heap;
  int i = 0, j = 0;
  while (i < source.spans.size() && j < candidate.spans.size()) {
    const Segment &a = source.spans[i], &b = candidate.spans[j];
    const double lo = std::max(a.t0, b.t0), hi = std::min(a.t1, b.t1);
    if (hi > lo) {
      DeviationItem item = deviation_item(
          interval(a, lo, hi), interval(b, lo, hi), normal, offset);
      if (!item.valid) {
        return result;
      }
      result.lower = std::max(result.lower, std::max(0.0, item.lower - guard));
      heap.push(std::move(item));
    }
    if (a.t1 <= b.t1) {
      i++;
    }
    if (b.t1 <= a.t1) {
      j++;
    }
  }
  while (!heap.empty() && heap.top().upper + guard > tolerance && result.lower <= tolerance &&
         budget > 0)
  {
    if (sheet_solve_cancelled()) {
      result.status = 4;
      return result;
    }
    DeviationItem item = heap.top();
    heap.pop();
    const double mid = (item.source.t0 + item.source.t1) * .5;
    if (mid == item.source.t0 || mid == item.source.t1) {
      heap.push(std::move(item));
      break;
    }
    Segment al, ar, bl, br;
    split(item.source, .5, al, ar);
    split(item.candidate, .5, bl, br);
    for (int side = 0; side < 2; side++) {
      DeviationItem part = deviation_item(side == 0 ? std::move(al) : std::move(ar),
                                          side == 0 ? std::move(bl) : std::move(br),
                                          normal,
                                          offset);
      if (!part.valid) {
        return result;
      }
      result.lower = std::max(result.lower, std::max(0.0, part.lower - guard));
      heap.push(std::move(part));
    }
    budget--;
  }
  if (heap.empty()) {
    return result;
  }
  result.upper = std::max(result.lower, heap.top().upper + guard);
  result.error_bound = result.upper;
  result.value = result.lower;
  result.valid = std::isfinite(result.upper);
  status(result, tolerance, budget);
  return result;
}

Nurb *approximate_curve(const Nurb &source,
                        const float4x4 &to_world,
                        const CurveApproximationOptions &options,
                        double &r_bound,
                        std::string &r_error)
{
  r_bound = 0;
  const RationalCurve world = prepare_curve(source, to_world);
  const RationalCurve local = prepare_curve(source, float4x4::identity());
  const int order = options.degree + 1;
  const bool offset = options.mode == CurveApproximationMode::Offset;
  const bool cyclic = source.flagu & CU_NURB_CYCLIC;
  if (!world.valid || !local.valid || order < 2 || order > NURBS_MAX_ORDER ||
      options.points < order || options.points > bke::nurbs_fit::max_fit_rows ||
      !(options.tolerance > 0 && std::isfinite(options.tolerance)) || options.max_splits < 0 ||
      (offset && (!finite(options.normal) || !std::isfinite(options.distance) ||
                  !(math::length(options.normal) > 0))))
  {
    r_error =
        "Curve approximation requires a continuous positive-weight NURBS, valid degree/count and "
        "tolerance";
    return nullptr;
  }
  const double3 normal = offset ? math::normalize(options.normal) : double3(0);
  const float3x3 linear(to_world);
  if (offset && std::abs(math::determinant(linear)) < 1e-20f) {
    r_error = "Curve offset requires a nonsingular world transform";
    return nullptr;
  }
  const float3x3 inverse = offset ? math::invert(linear) : float3x3::identity();
  if (offset) {
    const double3 origin = evaluate_curve(world, 0);
    for (const Segment &s : world.spans) {
      for (const double4 &p : s.cp) {
        if (std::abs(math::dot(cartesian(p) - origin, normal)) >
            std::max(options.tolerance * .001, world.roundoff * 8))
        {
          r_error = "Raw curve offset requires a planar curve perpendicular to Normal";
          return nullptr;
        }
      }
    }
  }
  /* Include all original span boundaries, so a short knot span cannot hide between
   * uniformly spaced samples. The envelope still checks every point between them. */
  Vector<float> params;
  const int count = std::max(257, options.points * 4 + 1);
  for (int i = 0; i < (cyclic ? count - 1 : count); i++) {
    params.append(float(i) / (count - 1));
  }
  for (const Segment &s : local.spans) {
    if (!cyclic || s.t0 < 1) {
      params.append(float(s.t0));
    }
    if (!cyclic || s.t1 < 1) {
      params.append(float(s.t1));
    }
  }
  std::sort(params.begin(), params.end());
  params.resize(std::unique(params.begin(), params.end()) - params.begin());
  Vector<float3> points;
  for (const float t : params) {
    if (sheet_solve_cancelled()) {
      r_error = "Curve approximation cancelled";
      return nullptr;
    }
    double3 p = evaluate_curve(local, t);
    if (offset && options.distance != 0) {
      const auto it = std::lower_bound(world.spans.begin(),
                                       world.spans.end(),
                                       double(t),
                                       [](const Segment &s, double t) { return s.t1 < t; });
      const Segment &s = it == world.spans.end() ? world.spans.last() : *it;
      double3 direction;
      if (!offset_direction(
              s, std::clamp((double(t) - s.t0) / (s.t1 - s.t0), 0.0, 1.0), normal, direction))
      {
        r_error = "Curve offset encountered a stationary tangent";
        return nullptr;
      }
      const double3 d = direction * options.distance;
      p += double3(inverse[0]) * d.x + double3(inverse[1]) * d.y + double3(inverse[2]) * d.z;
    }
    points.append(float3(p));
  }
  int n = options.mode == CurveApproximationMode::Rebuild ? options.points : order;
  for (;;) {
    Nurb *candidate = bke::nurbs_fit::rebuild_curve(points, cyclic, params, order, n);
    if (candidate) {
      const CurveMetric bound = curve_deviation(world,
                                                prepare_curve(*candidate, to_world),
                                                options.tolerance,
                                                options.max_splits,
                                                normal,
                                                offset ? options.distance : 0);
      r_bound = bound.upper;
      if (bound.valid && bound.converged && !sheet_solve_cancelled()) {
        return candidate;
      }
      BKE_nurb_free(candidate);
    }
    if (sheet_solve_cancelled() || n >= options.points ||
        options.mode == CurveApproximationMode::Rebuild)
    {
      break;
    }
    n = std::min(options.points, std::max(n + 1, int(std::ceil(n * 1.5))));
  }
  r_error = sheet_solve_cancelled() ?
                "Curve approximation cancelled" :
                "No full-domain deviation envelope met tolerance within the point/split "
                "budget; original curves retained";
  return nullptr;
}

bool curve_polyline(const RationalCurve &curve,
                    const double tolerance,
                    const int min_segments,
                    const int max_segments,
                    Vector<float3> &r_points,
                    double &r_bound,
                    std::string &r_error)
{
  r_points.clear();
  r_bound = 0;
  if (!curve.valid || !(tolerance > 0 && std::isfinite(tolerance)) || min_segments < 1 ||
      max_segments < min_segments || max_segments > 1048576)
  {
    r_error = "Cutter tessellation needs a valid rational curve, tolerance and segment budget";
    return false;
  }
  struct Item {
    Segment segment;
    double error;
    bool operator<(const Item &other) const
    {
      return error < other.error;
    }
  };
  auto item = [&](Segment s) {
    const double3 a = cartesian(s.cp.first()), b = cartesian(s.cp.last());
    double error = 0;
    for (const double4 &p : s.cp) {
      error = std::max(error, segment_distance(cartesian(p), a, b));
    }
    error += curve.roundoff + std::max(math::distance(a, double3(float3(a))),
                                       math::distance(b, double3(float3(b))));
    return Item{std::move(s), error};
  };
  std::priority_queue<Item> heap;
  for (const Segment &s : curve.spans) {
    double lo = s.t0;
    for (int i = int(std::floor(s.t0 * min_segments)) + 1; i <= min_segments; i++) {
      const double hi = std::min(s.t1, double(i) / min_segments);
      if (hi > lo) {
        heap.push(item(interval(s, lo, hi)));
      }
      lo = hi;
      if (lo >= s.t1) {
        break;
      }
    }
  }
  while (!heap.empty() && heap.top().error > tolerance && heap.size() < size_t(max_segments)) {
    if (sheet_solve_cancelled()) {
      r_error = "Cutter tessellation cancelled";
      return false;
    }
    Item current = heap.top();
    heap.pop();
    const double mid = (current.segment.t0 + current.segment.t1) * .5;
    if (mid == current.segment.t0 || mid == current.segment.t1) {
      heap.push(std::move(current));
      break;
    }
    Segment a, b;
    split(current.segment, .5, a, b);
    heap.push(item(std::move(a)));
    heap.push(item(std::move(b)));
  }
  if (heap.empty() || heap.size() > size_t(max_segments) || heap.top().error > tolerance) {
    r_error = "Cutter tessellation could not meet tolerance within the segment/numeric budget";
    return false;
  }
  r_bound = heap.top().error;
  Vector<Segment> segments;
  while (!heap.empty()) {
    segments.append(heap.top().segment);
    heap.pop();
  }
  std::sort(segments.begin(), segments.end(), [](const Segment &a, const Segment &b) {
    return a.t0 < b.t0;
  });
  r_points.append(float3(cartesian(segments.first().cp.first())));
  for (const Segment &s : segments) {
    r_points.append(float3(cartesian(s.cp.last())));
  }
  return true;
}

}  // namespace blender::sheet_query
