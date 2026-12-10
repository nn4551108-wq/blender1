/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Outline walking and segment picking for the sewing tools. Entity fractions are the
 * sketch curve parameter, as everywhere in the garment document; lengths and the walk
 * are by arc length, from samples of the parameter.
 */

#include <algorithm>
#include <cmath>

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"

#include "BKE_garment.hh"
#include "BKE_garment_sew.hh"

#include "garment_internal.hh"

namespace blender {

/** Samples per whole entity on an outline. */
constexpr int SEW_SAMPLES = 64;

static const GarmentPiece *sew_piece(const GarmentDocument *document, const int piece_id)
{
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.id == piece_id) {
      return &piece;
    }
  }
  return nullptr;
}

static double2 sew_point(const Sketch *sketch, const int uid, const double t)
{
  double x = 0.0;
  double y = 0.0;
  BKE_garment_net_point(sketch, uid, std::clamp(t, 0.0, 1.0), &x, &y);
  return double2(x, y);
}

/** Entity parameter at walk fraction \a f of \a span. */
static double span_param(const GarmentSeamSpan &span, const double f)
{
  const double along = span.direction == GARMENT_CURVE_DIRECTION_REVERSE ? 1.0 - f : f;
  return span.interval_start + along * (span.interval_end - span.interval_start);
}

double2 BKE_garment_span_point(const GarmentDocument *document,
                               const GarmentSeamSpan &span,
                               const double f)
{
  const Sketch *sketch = garment_bound_sketch(document, span.piece_id);
  return sketch != nullptr ? sew_point(sketch, span.entity_uid, span_param(span, f)) :
                             double2(0.0, 0.0);
}

double BKE_garment_span_length(const GarmentDocument *document, const GarmentSeamSpan &span)
{
  const Sketch *sketch = garment_bound_sketch(document, span.piece_id);
  double length = 0.0;
  if (sketch == nullptr ||
      !BKE_garment_entity_length(
          sketch, span.entity_uid, span.interval_start, span.interval_end, &length))
  {
    return 0.0;
  }
  return length;
}

double BKE_garment_spans_length(const GarmentDocument *document, const Span<GarmentSeamSpan> spans)
{
  double length = 0.0;
  for (const GarmentSeamSpan &span : spans) {
    length += BKE_garment_span_length(document, span);
  }
  return length;
}

Vector<double2> BKE_garment_span_polyline(const GarmentDocument *document,
                                          const GarmentSeamSpan &span)
{
  Vector<double2> points;
  const Sketch *sketch = garment_bound_sketch(document, span.piece_id);
  if (sketch == nullptr) {
    return points;
  }
  const double extent = std::abs(span.interval_end - span.interval_start);
  const int count = std::max(2, int(std::ceil(SEW_SAMPLES * extent)) + 1);
  for (int i = 0; i < count; i++) {
    points.append(sew_point(sketch, span.entity_uid, span_param(span, double(i) / (count - 1))));
  }
  return points;
}

double2 BKE_garment_spans_point_at(const GarmentDocument *document,
                                   const Span<GarmentSeamSpan> spans,
                                   double s,
                                   int &r_piece_id)
{
  r_piece_id = 0;
  if (spans.is_empty()) {
    return double2(0.0, 0.0);
  }
  s = std::max(s, 0.0);
  for (const GarmentSeamSpan &span : spans) {
    const Vector<double2> points = BKE_garment_span_polyline(document, span);
    for (int i = 1; i < points.size(); i++) {
      const double step = math::distance(points[i - 1], points[i]);
      if (s <= step) {
        r_piece_id = span.piece_id;
        const double u = step > 1.0e-12 ? s / step : 0.0;
        return points[i - 1] + (points[i] - points[i - 1]) * u;
      }
      s -= step;
    }
  }
  r_piece_id = spans.last().piece_id;
  return BKE_garment_span_point(document, spans.last(), 1.0);
}

void BKE_garment_spans_merge(Vector<GarmentSeamSpan> &spans)
{
  Vector<GarmentSeamSpan> merged;
  for (const GarmentSeamSpan &span : spans) {
    if (!merged.is_empty()) {
      GarmentSeamSpan &last = merged.last();
      if (last.piece_id == span.piece_id && last.entity_uid == span.entity_uid &&
          last.direction == span.direction)
      {
        const bool forward = span.direction == GARMENT_CURVE_DIRECTION_FORWARD;
        if (forward && std::abs(last.interval_end - span.interval_start) < 1.0e-9) {
          last.interval_end = span.interval_end;
          continue;
        }
        if (!forward && std::abs(last.interval_start - span.interval_end) < 1.0e-9) {
          last.interval_start = span.interval_start;
          continue;
        }
      }
    }
    merged.append(span);
  }
  spans = std::move(merged);
}

void BKE_garment_spans_reverse(Vector<GarmentSeamSpan> &spans)
{
  std::reverse(spans.begin(), spans.end());
  for (GarmentSeamSpan &span : spans) {
    span.direction = span.direction == GARMENT_CURVE_DIRECTION_REVERSE ?
                         GARMENT_CURVE_DIRECTION_FORWARD :
                         GARMENT_CURVE_DIRECTION_REVERSE;
  }
}

/* -------------------------------------------------------------------- */
/** \name Outline
 * \{ */

bool BKE_garment_outline(const GarmentDocument *document,
                         const int piece_id,
                         GarmentOutline &r_outline)
{
  r_outline = GarmentOutline();
  r_outline.piece_id = piece_id;
  const GarmentPiece *piece = document != nullptr ? sew_piece(document, piece_id) : nullptr;
  const Sketch *sketch = garment_bound_sketch(document, piece_id);
  if (piece == nullptr || sketch == nullptr) {
    return false;
  }
  Vector<GarmentSeamSpan> pool;
  for (const GarmentGeometryRef &ref : piece->refs) {
    if (ref.role == GARMENT_REF_OUTER && (ref.flags & GARMENT_LINK_INVALID) == 0) {
      GarmentSeamSpan span;
      span.piece_id = piece_id;
      span.entity_uid = ref.entity_uid;
      span.interval_start = std::min(ref.interval_start, ref.interval_end);
      span.interval_end = std::max(ref.interval_start, ref.interval_end);
      span.direction = GARMENT_CURVE_DIRECTION_FORWARD;
      pool.append(span);
    }
  }
  if (pool.is_empty()) {
    return false;
  }
  /* Chain by shared ends, starting from the first reference as drawn. */
  Vector<GarmentSeamSpan> chain;
  chain.append(pool[0]);
  pool.remove(0);
  const double2 first = sew_point(sketch, chain[0].entity_uid, chain[0].interval_start);
  while (!pool.is_empty()) {
    const GarmentSeamSpan &last = chain.last();
    const double2 end = sew_point(sketch, last.entity_uid, span_param(last, 1.0));
    int found = -1;
    int direction = GARMENT_CURVE_DIRECTION_FORWARD;
    for (const int i : pool.index_range()) {
      const double2 a = sew_point(sketch, pool[i].entity_uid, pool[i].interval_start);
      const double2 b = sew_point(sketch, pool[i].entity_uid, pool[i].interval_end);
      if (math::distance(a, end) <= GARMENT_SEW_JOIN_MM) {
        found = i;
        direction = GARMENT_CURVE_DIRECTION_FORWARD;
        break;
      }
      if (math::distance(b, end) <= GARMENT_SEW_JOIN_MM) {
        found = i;
        direction = GARMENT_CURVE_DIRECTION_REVERSE;
        break;
      }
    }
    if (found < 0) {
      return false;
    }
    GarmentSeamSpan next = pool[found];
    next.direction = direction;
    chain.append(next);
    pool.remove(found);
  }
  const GarmentSeamSpan &last = chain.last();
  if (chain.size() > 1 && math::distance(sew_point(sketch, last.entity_uid, span_param(last, 1.0)),
                                         first) > GARMENT_SEW_JOIN_MM)
  {
    return false;
  }

  auto sample = [&](const Span<GarmentSeamSpan> spans, Vector<GarmentOutline::Sample> &r_samples) {
    r_samples.clear();
    double s = 0.0;
    double area = 0.0;
    double2 prev(0.0, 0.0);
    bool have_prev = false;
    for (const int k : spans.index_range()) {
      const GarmentSeamSpan &span = spans[k];
      const double extent = span.interval_end - span.interval_start;
      const int count = std::max(4, int(std::ceil(SEW_SAMPLES * std::abs(extent))));
      for (int i = 0; i <= count; i++) {
        if (i == count && k + 1 < spans.size()) {
          break;
        }
        const double t = span_param(span, double(i) / count);
        const double2 p = sew_point(sketch, span.entity_uid, t);
        if (have_prev) {
          s += math::distance(prev, p);
          area += prev.x * p.y - p.x * prev.y;
        }
        GarmentOutline::Sample entry;
        entry.s = s;
        entry.span = k;
        entry.t = t;
        entry.point = p;
        r_samples.append(entry);
        prev = p;
        have_prev = true;
      }
    }
    return area;
  };
  double area = sample(chain, r_outline.samples);
  if (area < 0.0) {
    BKE_garment_spans_reverse(chain);
    area = sample(chain, r_outline.samples);
  }
  r_outline.spans = std::move(chain);
  r_outline.length = r_outline.samples.is_empty() ? 0.0 : r_outline.samples.last().s;
  return r_outline.length > 1.0e-9;
}

bool BKE_garment_outline_locate(const GarmentOutline &outline,
                                const int entity_uid,
                                const double t,
                                double &r_s)
{
  for (const int i : outline.samples.index_range().drop_back(1)) {
    const GarmentOutline::Sample &a = outline.samples[i];
    const GarmentOutline::Sample &b = outline.samples[i + 1];
    if (outline.spans[a.span].entity_uid != entity_uid) {
      continue;
    }
    /* The step from a span's last sample to the next span's first ends this span. */
    const double tb = b.span == a.span ? b.t : span_param(outline.spans[a.span], 1.0);
    const double lo = std::min(a.t, tb);
    const double hi = std::max(a.t, tb);
    if (t < lo - 1.0e-9 || t > hi + 1.0e-9) {
      continue;
    }
    const double u = hi - lo > 1.0e-15 ? (t - a.t) / (tb - a.t) : 0.0;
    r_s = a.s + (b.s - a.s) * std::clamp(u, 0.0, 1.0);
    return true;
  }
  return false;
}

void BKE_garment_outline_at(
    const GarmentOutline &outline, double s, int &r_entity_uid, double &r_t, double2 &r_point)
{
  r_entity_uid = 0;
  r_t = 0.0;
  r_point = double2(0.0, 0.0);
  if (outline.samples.size() < 2 || !(outline.length > 0.0)) {
    return;
  }
  s = std::fmod(s, outline.length);
  if (s < 0.0) {
    s += outline.length;
  }
  for (const int i : outline.samples.index_range().drop_back(1)) {
    const GarmentOutline::Sample &a = outline.samples[i];
    const GarmentOutline::Sample &b = outline.samples[i + 1];
    if (s > b.s && i + 2 < outline.samples.size()) {
      continue;
    }
    const double u = b.s - a.s > 1.0e-12 ? std::clamp((s - a.s) / (b.s - a.s), 0.0, 1.0) : 0.0;
    /* The last sample closes the loop onto the first span: interpolate on a's span. */
    const int span = a.span;
    const double tb = b.span == span ? b.t : span_param(outline.spans[span], 1.0);
    r_entity_uid = outline.spans[span].entity_uid;
    r_t = a.t + (tb - a.t) * u;
    r_point = a.point + (b.point - a.point) * u;
    return;
  }
}

/** Walk forward from \a s0 for \a length >= 0. */
static Vector<GarmentSeamSpan> outline_walk_forward(const GarmentOutline &outline,
                                                    const double s0,
                                                    const double length)
{
  Vector<GarmentSeamSpan> spans;
  if (!(outline.length > 0.0) || !(length > 1.0e-9)) {
    return spans;
  }
  /* Span ranges in arc length, repeated twice to cross the outline's start. */
  struct Range {
    int span;
    double s0;
    double s1;
  };
  Vector<Range> ranges;
  for (const int lap : {0, 1}) {
    int current = -1;
    for (const GarmentOutline::Sample &sample : outline.samples) {
      if (sample.span != current) {
        ranges.append({sample.span, sample.s + lap * outline.length, 0.0});
        current = sample.span;
      }
      ranges.last().s1 = sample.s + lap * outline.length;
    }
    /* The last span runs on to the loop's close. */
    ranges.last().s1 = (lap + 1) * outline.length;
  }
  for (int i = 0; i + 1 < ranges.size(); i++) {
    ranges[i].s1 = std::max(ranges[i].s1, ranges[i + 1].s0);
  }
  double start = std::fmod(s0, outline.length);
  if (start < 0.0) {
    start += outline.length;
  }
  const double end = start + std::min(length, outline.length);
  for (const Range &range : ranges) {
    const double a = std::max(range.s0, start);
    const double b = std::min(range.s1, end);
    if (b - a <= 1.0e-9) {
      continue;
    }
    int uid_a = 0;
    int uid_b = 0;
    double t_a = 0.0;
    double t_b = 0.0;
    double2 p;
    const GarmentSeamSpan &whole = outline.spans[range.span];
    /* Fractions at the range's ends; the range end itself belongs to this span. */
    BKE_garment_outline_at(outline, a, uid_a, t_a, p);
    if (b >= range.s1 - 1.0e-9) {
      t_b = span_param(whole, 1.0);
    }
    else {
      BKE_garment_outline_at(outline, b, uid_b, t_b, p);
    }
    if (a <= range.s0 + 1.0e-9) {
      t_a = span_param(whole, 0.0);
    }
    GarmentSeamSpan span = whole;
    span.interval_start = std::min(t_a, t_b);
    span.interval_end = std::max(t_a, t_b);
    if (span.interval_end - span.interval_start > 1.0e-9) {
      spans.append(span);
    }
  }
  return spans;
}

Vector<GarmentSeamSpan> BKE_garment_outline_walk(const GarmentOutline &outline,
                                                 const double s0,
                                                 const double length)
{
  if (length >= 0.0) {
    return outline_walk_forward(outline, s0, length);
  }
  Vector<GarmentSeamSpan> spans = outline_walk_forward(outline, s0 + length, -length);
  BKE_garment_spans_reverse(spans);
  return spans;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Segments
 * \{ */

/** Entity fractions of the notches on \a entity_uid of \a piece_id. */
static Vector<double> segment_breaks(const GarmentDocument *document,
                                     const int piece_id,
                                     const int entity_uid)
{
  Vector<double> breaks;
  for (const GarmentNotch &notch : document->notches) {
    if (notch.piece_id != piece_id || notch.entity_uid != entity_uid) {
      continue;
    }
    GarmentNotchPlace place;
    if (!BKE_garment_notch_locate(document, &notch, place) || place.ok == 0) {
      continue;
    }
    const double along = notch.direction == GARMENT_CURVE_DIRECTION_REVERSE ?
                             1.0 - place.arc_ratio :
                             place.arc_ratio;
    breaks.append(notch.interval_start + along * (notch.interval_end - notch.interval_start));
  }
  return breaks;
}

bool BKE_garment_sew_segment(const GarmentDocument *document,
                             const int piece_id,
                             const int entity_uid,
                             const double t,
                             GarmentSeamSpan &r_span)
{
  r_span = GarmentSeamSpan();
  const GarmentPiece *piece = document != nullptr ? sew_piece(document, piece_id) : nullptr;
  const Sketch *sketch = garment_bound_sketch(document, piece_id);
  if (piece == nullptr || sketch == nullptr) {
    return false;
  }
  const GarmentGeometryRef *ref = nullptr;
  for (const GarmentGeometryRef &candidate : piece->refs) {
    if (candidate.entity_uid == entity_uid && (candidate.flags & GARMENT_LINK_INVALID) == 0) {
      ref = &candidate;
      break;
    }
  }
  if (ref == nullptr) {
    return false;
  }
  double lo = std::min(ref->interval_start, ref->interval_end);
  double hi = std::max(ref->interval_start, ref->interval_end);
  if (t < lo - 1.0e-9 || t > hi + 1.0e-9) {
    return false;
  }
  for (const double cut : segment_breaks(document, piece_id, entity_uid)) {
    if (cut <= lo + 1.0e-9 || cut >= hi - 1.0e-9) {
      continue;
    }
    if (cut <= t) {
      lo = cut;
    }
    else {
      hi = cut;
    }
  }
  double before = 0.0;
  double after = 0.0;
  BKE_garment_entity_length(sketch, entity_uid, lo, std::clamp(t, lo, hi), &before);
  BKE_garment_entity_length(sketch, entity_uid, std::clamp(t, lo, hi), hi, &after);
  r_span.piece_id = piece_id;
  r_span.entity_uid = entity_uid;
  r_span.interval_start = lo;
  r_span.interval_end = hi;
  r_span.direction = before <= after ? GARMENT_CURVE_DIRECTION_FORWARD :
                                       GARMENT_CURVE_DIRECTION_REVERSE;
  return hi - lo > 1.0e-9;
}

bool BKE_garment_sew_segment_after(const GarmentDocument *document,
                                   const GarmentSeamSpan &previous,
                                   const int piece_id,
                                   const int entity_uid,
                                   const double t,
                                   GarmentSeamSpan &r_span)
{
  if (!BKE_garment_sew_segment(document, piece_id, entity_uid, t, r_span)) {
    return false;
  }
  /* Pieces share pattern coordinates, such as a front and a back drawn from one block: only
   * a span on the same piece walks on. */
  if (previous.piece_id != piece_id) {
    return true;
  }
  const double2 end = BKE_garment_span_point(document, previous, 1.0);
  GarmentSeamSpan forward = r_span;
  forward.direction = GARMENT_CURVE_DIRECTION_FORWARD;
  if (math::distance(BKE_garment_span_point(document, forward, 0.0), end) <= GARMENT_SEW_JOIN_MM) {
    r_span.direction = GARMENT_CURVE_DIRECTION_FORWARD;
  }
  else if (math::distance(BKE_garment_span_point(document, forward, 1.0), end) <=
           GARMENT_SEW_JOIN_MM)
  {
    r_span.direction = GARMENT_CURVE_DIRECTION_REVERSE;
  }
  return true;
}

/** \} */

}  // namespace blender
