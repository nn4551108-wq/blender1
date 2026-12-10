/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Pattern pieces, seams, notches, allowances, and reference remap.
 * Curve evaluation uses the sketch. Offset math is GEO_garment_offset.
 */

#include <algorithm>
#include <cmath>
#include <cstring>

#include "MEM_guardedalloc.h"

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"

#include "BKE_garment.hh"
#include "BKE_sketch_geom.hh"

#include "GEO_garment_offset.hh"

#include "garment_internal.hh"

namespace blender {

using namespace geometry;

static_assert(int(GEO_GARMENT_CORNER_MITER) == int(GARMENT_CORNER_MITER));
static_assert(int(GEO_GARMENT_CORNER_SQUARE) == int(GARMENT_CORNER_SQUARE));
static_assert(int(GEO_GARMENT_CORNER_CONCAVE) == int(GARMENT_CORNER_CONCAVE));
static_assert(GEO_GARMENT_SPLINE_OFFSET_TOLERANCE_MM == GARMENT_SPLINE_OFFSET_TOLERANCE_MM);

static double glen(const double2 &v)
{
  return std::sqrt(v.x * v.x + v.y * v.y);
}

static GarmentPiece *garment_piece_find(GarmentDocument *document, const int piece_id)
{
  if (document == nullptr) {
    return nullptr;
  }
  for (GarmentPiece &piece : document->pieces) {
    if (piece.id == piece_id) {
      return &piece;
    }
  }
  return nullptr;
}

static const GarmentPiece *garment_piece_find(const GarmentDocument *document, const int piece_id)
{
  if (document == nullptr) {
    return nullptr;
  }
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.id == piece_id) {
      return &piece;
    }
  }
  return nullptr;
}

static bool garment_entity_index(const Sketch *sketch, const int entity_uid, int &r_index)
{
  if (sketch == nullptr || sketch->entities == nullptr || entity_uid <= 0) {
    return false;
  }
  for (int i = 0; i < sketch->entities_num; i++) {
    if (sketch->entities[i].uid == entity_uid) {
      r_index = i;
      return true;
    }
  }
  return false;
}

static bool garment_curve(const Sketch *sketch, const int entity_uid, SketchCurve &r_curve)
{
  int index = -1;
  if (!garment_entity_index(sketch, entity_uid, index)) {
    return false;
  }
  return BKE_sketch_curve_build(sketch, index, r_curve) && r_curve.valid();
}

static double garment_integrate(const SketchCurve &curve, const double ta, const double tb)
{
  constexpr int steps = 48;
  double length = 0.0;
  double2 prev = curve.eval(ta);
  for (int step = 1; step <= steps; step++) {
    const double t = ta + (tb - ta) * (double(step) / double(steps));
    const double2 next = curve.eval(t);
    length += glen(next - prev);
    prev = next;
  }
  return length;
}

bool BKE_garment_entity_fraction_at_length(const Sketch *sketch,
                                           const int entity_uid,
                                           const double from,
                                           const double to,
                                           const double length,
                                           double *r_fraction)
{
  SketchCurve curve;
  if (r_fraction == nullptr || !garment_curve(sketch, entity_uid, curve)) {
    return false;
  }
  double total = 0.0;
  if (!BKE_garment_entity_length(sketch, entity_uid, from, to, &total) || !(total > 1.0e-12)) {
    *r_fraction = from;
    return total >= 0.0;
  }
  const double share = std::clamp(length / total, 0.0, 1.0);
  if (curve.type == SKETCH_CURVE_LINE || curve.type == SKETCH_CURVE_CIRCLE) {
    /* Length runs evenly along the fraction. */
    *r_fraction = from + share * (to - from);
    return true;
  }
  /* The share of the walk from \a from that covers \a length. */
  double lo = 0.0;
  double hi = 1.0;
  for (int step = 0; step < 40; step++) {
    const double mid = 0.5 * (lo + hi);
    double part = 0.0;
    BKE_garment_entity_length(sketch, entity_uid, from, from + mid * (to - from), &part);
    (part < share * total ? lo : hi) = mid;
  }
  *r_fraction = from + 0.5 * (lo + hi) * (to - from);
  return true;
}

bool BKE_garment_entity_length(const Sketch *sketch,
                               const int entity_uid,
                               const double interval_start,
                               const double interval_end,
                               double *r_length)
{
  if (r_length == nullptr) {
    return false;
  }
  SketchCurve curve;
  if (!garment_curve(sketch, entity_uid, curve)) {
    return false;
  }
  const double span = std::abs(interval_end - interval_start);
  if (curve.type == SKETCH_CURVE_LINE || curve.type == SKETCH_CURVE_CIRCLE) {
    *r_length = curve.length * span;
    return std::isfinite(*r_length);
  }
  const double ta = curve.at_frac(interval_start);
  const double tb = curve.at_frac(interval_end);
  *r_length = garment_integrate(curve, ta, tb);
  return std::isfinite(*r_length);
}

bool BKE_garment_net_point(const Sketch *sketch,
                           const int entity_uid,
                           const double fraction,
                           double *r_x,
                           double *r_y)
{
  SketchCurve curve;
  if (!garment_curve(sketch, entity_uid, curve)) {
    return false;
  }
  const double2 point = curve.eval(curve.at_frac(fraction));
  if (r_x != nullptr) {
    *r_x = point.x;
  }
  if (r_y != nullptr) {
    *r_y = point.y;
  }
  return true;
}

GarmentDiagnostic *BKE_garment_diagnostic_add(GarmentDocument *document,
                                              const int code,
                                              const int severity,
                                              const int piece_id,
                                              const int entity_uid,
                                              const double interval_start,
                                              const double interval_end,
                                              const char *message)
{
  if (document == nullptr) {
    return nullptr;
  }
  GarmentDiagnostic *diag = MEM_new<GarmentDiagnostic>(__func__);
  diag->code = code;
  diag->severity = severity;
  diag->piece_id = piece_id;
  diag->entity_uid = entity_uid;
  diag->interval_start = interval_start;
  diag->interval_end = interval_end;
  if (message != nullptr) {
    STRNCPY(diag->message, message);
  }
  BLI_addtail(&document->diagnostics, diag);
  return diag;
}

GarmentSeam *BKE_garment_seam_add(GarmentDocument *document, const double designed_ease_mm)
{
  if (document == nullptr || !std::isfinite(designed_ease_mm)) {
    return nullptr;
  }
  GarmentSeam *seam = MEM_new<GarmentSeam>(__func__);
  seam->id = document->next_seam_id++;
  seam->designed_ease_mm = designed_ease_mm;
  BLI_addtail(&document->seams, seam);
  BKE_garment_cache_clear(document);
  return seam;
}

/* Cache invalidation is file-local in garment.cc. Pattern edits clear it through the public API. */
static void garment_touch(GarmentDocument *document)
{
  BKE_garment_cache_clear(document);
}

GarmentSeamInterval *BKE_garment_seam_interval_add(GarmentDocument *document,
                                                   GarmentSeam *seam,
                                                   const bool side_a,
                                                   const int piece_id,
                                                   const int entity_uid,
                                                   const double interval_start,
                                                   const double interval_end,
                                                   const int direction)
{
  if (document == nullptr || seam == nullptr) {
    return nullptr;
  }
  GarmentSeamInterval *interval = MEM_new<GarmentSeamInterval>(__func__);
  interval->piece_id = piece_id;
  interval->entity_uid = entity_uid;
  interval->interval_start = interval_start;
  interval->interval_end = interval_end;
  interval->direction = direction;
  if (const GarmentPiece *piece = garment_piece_find(document, piece_id)) {
    interval->sketch_object = piece->sketch_object;
  }
  BLI_addtail(side_a ? &seam->side_a : &seam->side_b, interval);
  garment_touch(document);
  return interval;
}

GarmentNotch *BKE_garment_notch_add(GarmentDocument *document,
                                    const int piece_id,
                                    const int entity_uid,
                                    const int type,
                                    const int anchor,
                                    const int direction,
                                    const double distance_mm,
                                    const double ratio,
                                    const int feature_uid,
                                    const int pair_id)
{
  if (document == nullptr) {
    return nullptr;
  }
  GarmentNotch *notch = MEM_new<GarmentNotch>(__func__);
  notch->id = document->next_notch_id++;
  notch->piece_id = piece_id;
  notch->entity_uid = entity_uid;
  notch->type = type;
  notch->anchor = anchor;
  notch->direction = direction;
  notch->distance_mm = distance_mm;
  notch->ratio = ratio;
  notch->feature_uid = feature_uid;
  notch->pair_id = pair_id;
  notch->interval_start = 0.0;
  notch->interval_end = 1.0;
  if (const GarmentPiece *piece = garment_piece_find(document, piece_id)) {
    notch->sketch_object = piece->sketch_object;
  }
  BLI_addtail(&document->notches, notch);
  garment_touch(document);
  return notch;
}

GarmentDrill *BKE_garment_drill_add(GarmentDocument *document,
                                    const int piece_id,
                                    const double x,
                                    const double y)
{
  if (document == nullptr || !std::isfinite(x) || !std::isfinite(y)) {
    return nullptr;
  }
  GarmentDrill *drill = MEM_new<GarmentDrill>(__func__);
  drill->id = document->next_drill_id++;
  drill->piece_id = piece_id;
  drill->x = x;
  drill->y = y;
  BLI_addtail(&document->drills, drill);
  garment_touch(document);
  return drill;
}

GarmentAllowance *BKE_garment_allowance_add(GarmentDocument *document,
                                            const int piece_id,
                                            const int entity_uid,
                                            const int direction,
                                            const double width_start,
                                            const double width_end,
                                            const int corner_start,
                                            const int corner_end)
{
  if (document == nullptr) {
    return nullptr;
  }
  GarmentAllowance *allowance = MEM_new<GarmentAllowance>(__func__);
  allowance->id = document->next_allowance_id++;
  allowance->piece_id = piece_id;
  allowance->entity_uid = entity_uid;
  allowance->direction = direction;
  allowance->width_start = width_start;
  allowance->width_end = width_end;
  allowance->corner_start = corner_start;
  allowance->corner_end = corner_end;
  if (const GarmentPiece *piece = garment_piece_find(document, piece_id)) {
    allowance->sketch_object = piece->sketch_object;
  }
  BLI_addtail(&document->allowances, allowance);
  garment_touch(document);
  return allowance;
}

GarmentHem *BKE_garment_hem_add(GarmentDocument *document,
                                const int piece_id,
                                const int entity_uid,
                                const int direction,
                                const double fold_depth_mm)
{
  if (document == nullptr) {
    return nullptr;
  }
  GarmentHem *hem = MEM_new<GarmentHem>(__func__);
  hem->id = document->next_hem_id++;
  hem->piece_id = piece_id;
  hem->entity_uid = entity_uid;
  hem->direction = direction;
  hem->fold_depth_mm = fold_depth_mm;
  hem->corner_start = GARMENT_CORNER_SQUARE;
  hem->corner_end = GARMENT_CORNER_SQUARE;
  if (const GarmentPiece *piece = garment_piece_find(document, piece_id)) {
    hem->sketch_object = piece->sketch_object;
  }
  BLI_addtail(&document->hems, hem);
  garment_touch(document);
  return hem;
}

static void garment_expire_products(GarmentDocument *document)
{
  document->simulation_state = GARMENT_PRODUCT_EXPIRED;
  document->marker_state = GARMENT_PRODUCT_EXPIRED;
  document->consumption_state = GARMENT_PRODUCT_EXPIRED;
  document->release_state = GARMENT_PRODUCT_EXPIRED;
}

GarmentMeasure *BKE_garment_measure_set(GarmentDocument *document,
                                        const int key,
                                        const double value_mm,
                                        const char *name)
{
  if (document == nullptr || !std::isfinite(value_mm)) {
    return nullptr;
  }
  const bool driving = key != GARMENT_MEASURE_CUSTOM;
  for (GarmentMeasure &measure : document->measures) {
    if (measure.key != key) {
      continue;
    }
    const bool changed = std::abs(measure.value_mm - value_mm) > 1.0e-12;
    measure.value_mm = value_mm;
    if (driving) {
      measure.flags |= GARMENT_MEASURE_DRIVING;
    }
    if (name != nullptr && name[0] != '\0') {
      STRNCPY(measure.name, name);
    }
    if (driving && changed) {
      garment_expire_products(document);
    }
    garment_touch(document);
    return &measure;
  }
  GarmentMeasure *measure = MEM_new<GarmentMeasure>(__func__);
  measure->key = key;
  measure->value_mm = value_mm;
  measure->flags = driving ? GARMENT_MEASURE_DRIVING : 0;
  if (name != nullptr && name[0] != '\0') {
    STRNCPY(measure->name, name);
  }
  BLI_addtail(&document->measures, measure);
  garment_touch(document);
  return measure;
}

static bool garment_interval_outside(const double start, const double end)
{
  return start < -1.0e-8 || start > 1.0 + 1.0e-8 || end < -1.0e-8 || end > 1.0 + 1.0e-8;
}

static void garment_report_interval(GarmentEaseReport &report, const GarmentSeamInterval &interval)
{
  report.ok = 0;
  report.piece_id = interval.piece_id;
  report.entity_uid = interval.entity_uid;
  report.interval_start = interval.interval_start;
  report.interval_end = interval.interval_end;
}

static bool garment_side_length(const GarmentDocument *document,
                                const ListBaseT<GarmentSeamInterval> &side,
                                double &r_length,
                                GarmentEaseReport &report)
{
  r_length = 0.0;
  for (const GarmentSeamInterval &interval : side) {
    if ((interval.flags & GARMENT_LINK_INVALID) != 0 ||
        garment_interval_outside(interval.interval_start, interval.interval_end))
    {
      garment_report_interval(report, interval);
      return false;
    }
    const Sketch *sketch = garment_bound_sketch(document, interval.piece_id);
    if (sketch == nullptr) {
      garment_report_interval(report, interval);
      return false;
    }
    double length = 0.0;
    if (!BKE_garment_entity_length(sketch,
                                   interval.entity_uid,
                                   interval.interval_start,
                                   interval.interval_end,
                                   &length))
    {
      garment_report_interval(report, interval);
      return false;
    }
    r_length += length;
  }
  return true;
}

bool BKE_garment_seam_walk(const GarmentDocument *document,
                           const GarmentSeam *seam,
                           GarmentEaseReport &r_report)
{
  r_report = GarmentEaseReport();
  if (document == nullptr || seam == nullptr) {
    return false;
  }
  r_report.seam_id = seam->id;
  r_report.designed_ease = seam->designed_ease_mm;
  if ((seam->flags & GARMENT_LINK_INVALID) != 0) {
    if (const GarmentSeamInterval *first = seam->side_a.first()) {
      garment_report_interval(r_report, *first);
    }
    else if (const GarmentSeamInterval *first = seam->side_b.first()) {
      garment_report_interval(r_report, *first);
    }
    r_report.designed_ease = seam->designed_ease_mm;
    return false;
  }
  double side_a = 0.0;
  double side_b = 0.0;
  if (!garment_side_length(document, seam->side_a, side_a, r_report) ||
      !garment_side_length(document, seam->side_b, side_b, r_report))
  {
    r_report.designed_ease = seam->designed_ease_mm;
    r_report.ok = 0;
    return false;
  }
  r_report.ok = 1;
  r_report.side_a_length = side_a;
  r_report.side_b_length = side_b;
  r_report.length_delta = side_a - side_b;
  r_report.error = std::abs(r_report.length_delta) - seam->designed_ease_mm;
  r_report.designed_ease = seam->designed_ease_mm;
  return true;
}

static bool garment_point_entity(const Sketch *sketch, const int entity_uid, double2 &r_point)
{
  int index = -1;
  if (!garment_entity_index(sketch, entity_uid, index)) {
    return false;
  }
  const SketchEntity &entity = sketch->entities[index];
  if (entity.type != SKETCH_ENT_POINT || entity.p0 < 0 || entity.p0 >= sketch->points_num) {
    return false;
  }
  r_point = {double(sketch->points[entity.p0].co[0]), double(sketch->points[entity.p0].co[1])};
  return true;
}

bool BKE_garment_notch_locate(const GarmentDocument *document,
                              const GarmentNotch *notch,
                              GarmentNotchPlace &r_place)
{
  r_place = GarmentNotchPlace();
  if (document == nullptr || notch == nullptr || (notch->flags & GARMENT_LINK_INVALID) != 0) {
    return false;
  }
  const Sketch *sketch = garment_bound_sketch(document, notch->piece_id);
  SketchCurve curve;
  if (sketch == nullptr || !garment_curve(sketch, notch->entity_uid, curve)) {
    return false;
  }
  const double a = notch->interval_start;
  const double b = notch->interval_end;
  double length = 0.0;
  if (!BKE_garment_entity_length(sketch, notch->entity_uid, a, b, &length) || !(length > 1.0e-12)) {
    return false;
  }
  /* A distance, or an arc-length ratio, measured from the directed start: the start of the
   * interval going forward, its end going back. */
  const bool reverse = notch->direction == GARMENT_CURVE_DIRECTION_REVERSE;
  const double start = reverse ? b : a;
  const double end = reverse ? a : b;
  auto directed_at = [&](const double along_length) {
    double fraction = start;
    BKE_garment_entity_fraction_at_length(
        sketch, notch->entity_uid, start, end, std::clamp(along_length, 0.0, length), &fraction);
    return std::abs(end - start) > 1.0e-12 ? (fraction - start) / (end - start) : 0.0;
  };
  double directed = 0.0;
  if (notch->anchor == GARMENT_ANCHOR_DISTANCE) {
    directed = directed_at(notch->distance_mm);
    r_place.arc_ratio = directed;
  }
  else if (notch->anchor == GARMENT_ANCHOR_FEATURE) {
    double2 feature;
    if (!garment_point_entity(sketch, notch->feature_uid, feature)) {
      return false;
    }
    double best = 1.0e300;
    double best_f = 0.0;
    constexpr int steps = 64;
    for (int step = 0; step <= steps; step++) {
      const double f = double(step) / double(steps);
      const double param = a + f * (b - a);
      const double2 point = curve.eval(curve.at_frac(param));
      const double dist = glen(point - feature);
      if (dist < best) {
        best = dist;
        best_f = f;
      }
    }
    const double walk = (notch->direction == GARMENT_CURVE_DIRECTION_REVERSE) ? (1.0 - best_f) : best_f;
    r_place.x = feature.x;
    r_place.y = feature.y;
    r_place.arc_ratio = walk;
    r_place.ok = 1;
    return true;
  }
  else {
    directed = directed_at(notch->ratio * length);
    r_place.arc_ratio = directed;
  }
  const double along = reverse ? (1.0 - directed) : directed;
  const double param = a + along * (b - a);
  const double2 point = curve.eval(curve.at_frac(param));
  r_place.x = point.x;
  r_place.y = point.y;
  r_place.ok = 1;
  return true;
}

static bool garment_overlap(const double start,
                            const double end,
                            const double lo,
                            const double hi,
                            double &r_a,
                            double &r_b)
{
  const double s = std::min(start, end);
  const double e = std::max(start, end);
  r_a = std::max(s, lo);
  r_b = std::min(e, hi);
  return r_b - r_a > 1.0e-9;
}

struct GarmentSplitPart {
  int uid = 0;
  double start = 0.0;
  double end = 1.0;
};

static void garment_split_parts(const double interval_start,
                                const double interval_end,
                                const int direction,
                                const GarmentEdgeSplit &split,
                                Vector<GarmentSplitPart> &r_parts)
{
  r_parts.clear();
  auto add = [&](const int uid, const double domain0, const double domain1) {
    double o0 = 0.0;
    double o1 = 0.0;
    if (!garment_overlap(interval_start, interval_end, domain0, domain1, o0, o1)) {
      return;
    }
    const double span = domain1 - domain0;
    if (!(std::abs(span) > 1.0e-12)) {
      return;
    }
    GarmentSplitPart part;
    part.uid = uid;
    part.start = (o0 - domain0) / span;
    part.end = (o1 - domain0) / span;
    if (part.start > part.end) {
      std::swap(part.start, part.end);
    }
    r_parts.append(part);
  };
  add(split.uid_a, 0.0, split.split_param);
  add(split.uid_b, split.split_param, 1.0);
  if (direction == GARMENT_CURVE_DIRECTION_REVERSE) {
    std::reverse(r_parts.begin(), r_parts.end());
  }
}

static double garment_width_at(const GarmentAllowance &allowance, const double fraction)
{
  if (allowance.samples.is_empty()) {
    return allowance.width_start + (allowance.width_end - allowance.width_start) * fraction;
  }
  const GarmentAllowanceSample *prev = nullptr;
  for (const GarmentAllowanceSample &sample : allowance.samples) {
    if (sample.param >= fraction) {
      if (prev == nullptr) {
        return sample.width_mm;
      }
      const double den = sample.param - prev->param;
      const double t = den > 1.0e-12 ? (fraction - prev->param) / den : 0.0;
      return prev->width_mm + (sample.width_mm - prev->width_mm) * t;
    }
    prev = &sample;
  }
  return prev != nullptr ? prev->width_mm : allowance.width_end;
}

bool BKE_garment_remap_split(GarmentDocument *document, const GarmentEdgeSplit &split)
{
  if (document == nullptr || split.piece_id <= 0 || split.old_uid <= 0 || split.uid_a <= 0 ||
      split.uid_b <= 0 || split.uid_a == split.uid_b || !(split.split_param > 0.0) ||
      !(split.split_param < 1.0))
  {
    return false;
  }
  GarmentPiece *piece = garment_piece_find(document, split.piece_id);
  if (piece != nullptr) {
    Vector<GarmentGeometryRef *> refs;
    for (GarmentGeometryRef &ref : piece->refs) {
      refs.append(&ref);
    }
    piece->refs.clear_no_delete();
    for (GarmentGeometryRef *ref : refs) {
      if (ref->entity_uid != split.old_uid || (ref->flags & GARMENT_LINK_INVALID) != 0) {
        BLI_addtail(&piece->refs, ref);
        continue;
      }
      Vector<GarmentSplitPart> parts;
      garment_split_parts(ref->interval_start, ref->interval_end, ref->direction, split, parts);
      if (parts.is_empty()) {
        BLI_addtail(&piece->refs, ref);
        continue;
      }
      for (const GarmentSplitPart &part : parts) {
        GarmentGeometryRef *next = MEM_new<GarmentGeometryRef>(__func__);
        *next = *ref;
        next->next = nullptr;
        next->prev = nullptr;
        next->entity_uid = part.uid;
        next->interval_start = part.start;
        next->interval_end = part.end;
        BLI_addtail(&piece->refs, next);
      }
      MEM_delete(ref);
    }
  }

  for (GarmentSeam &seam : document->seams) {
    if ((seam.flags & GARMENT_LINK_INVALID) != 0) {
      continue;
    }
    const double ease = seam.designed_ease_mm;
    auto rewrite = [&](ListBaseT<GarmentSeamInterval> &side) {
      Vector<GarmentSeamInterval *> intervals;
      for (GarmentSeamInterval &interval : side) {
        intervals.append(&interval);
      }
      side.clear_no_delete();
      for (GarmentSeamInterval *interval : intervals) {
        if (interval->piece_id != split.piece_id || interval->entity_uid != split.old_uid ||
            (interval->flags & GARMENT_LINK_INVALID) != 0)
        {
          BLI_addtail(&side, interval);
          continue;
        }
        Vector<GarmentSplitPart> parts;
        garment_split_parts(
            interval->interval_start, interval->interval_end, interval->direction, split, parts);
        if (parts.is_empty()) {
          BLI_addtail(&side, interval);
          continue;
        }
        for (const GarmentSplitPart &part : parts) {
          GarmentSeamInterval *next = MEM_new<GarmentSeamInterval>(__func__);
          *next = *interval;
          next->next = nullptr;
          next->prev = nullptr;
          next->entity_uid = part.uid;
          next->interval_start = part.start;
          next->interval_end = part.end;
          BLI_addtail(&side, next);
        }
        MEM_delete(interval);
      }
    };
    rewrite(seam.side_a);
    rewrite(seam.side_b);
    seam.designed_ease_mm = ease;
  }

  for (GarmentNotch &notch : document->notches) {
    if (notch.piece_id != split.piece_id || notch.entity_uid != split.old_uid ||
        (notch.flags & GARMENT_LINK_INVALID) != 0)
    {
      continue;
    }
    double fraction = notch.ratio;
    if (notch.anchor == GARMENT_ANCHOR_DISTANCE) {
      double length = 0.0;
      const Sketch *sketch = garment_bound_sketch(document, notch.piece_id);
      if (sketch != nullptr &&
          BKE_garment_entity_length(sketch, split.old_uid, 0.0, 1.0, &length) && length > 1.0e-12)
      {
        fraction = notch.distance_mm / length;
      }
    }
    else if (notch.anchor == GARMENT_ANCHOR_FEATURE) {
      fraction = 0.0;
    }
    if (notch.direction == GARMENT_CURVE_DIRECTION_REVERSE && notch.anchor != GARMENT_ANCHOR_FEATURE) {
      fraction = 1.0 - fraction;
    }
    fraction = std::clamp(fraction, 0.0, 1.0);
    const bool on_a = fraction < split.split_param;
    const double local = on_a ? fraction / split.split_param :
                                (fraction - split.split_param) / (1.0 - split.split_param);
    notch.entity_uid = on_a ? split.uid_a : split.uid_b;
    if (notch.anchor == GARMENT_ANCHOR_RATIO) {
      notch.ratio = (notch.direction == GARMENT_CURVE_DIRECTION_REVERSE) ? (1.0 - local) : local;
    }
    else if (notch.anchor == GARMENT_ANCHOR_DISTANCE) {
      double length = 0.0;
      const Sketch *sketch = garment_bound_sketch(document, notch.piece_id);
      if (sketch != nullptr &&
          BKE_garment_entity_length(sketch, split.old_uid, 0.0, 1.0, &length) && length > 1.0e-12)
      {
        const double part = on_a ? length * split.split_param : length * (1.0 - split.split_param);
        const double along = (notch.direction == GARMENT_CURVE_DIRECTION_REVERSE) ? (1.0 - local) :
                                                                                     local;
        notch.distance_mm = along * part;
      }
    }
  }

  Vector<GarmentAllowance *> allowances;
  for (GarmentAllowance &allowance : document->allowances) {
    allowances.append(&allowance);
  }
  document->allowances.clear_no_delete();
  for (GarmentAllowance *allowance : allowances) {
    if (allowance->piece_id != split.piece_id || allowance->entity_uid != split.old_uid ||
        (allowance->flags & GARMENT_LINK_INVALID) != 0)
    {
      BLI_addtail(&document->allowances, allowance);
      continue;
    }
    const double ease_unused = 0.0;
    (void)ease_unused;
    const double w0 = garment_width_at(*allowance, 0.0);
    const double ws = garment_width_at(*allowance, split.split_param);
    const double w1 = garment_width_at(*allowance, 1.0);
    GarmentAllowance *first = MEM_new<GarmentAllowance>(__func__);
    *first = *allowance;
    first->next = nullptr;
    first->prev = nullptr;
    first->samples.clear_no_delete();
    first->id = document->next_allowance_id++;
    first->entity_uid = split.uid_a;
    first->width_start = w0;
    first->width_end = ws;
    first->corner_end = GARMENT_CORNER_MITER;
    GarmentAllowance *second = MEM_new<GarmentAllowance>(__func__);
    *second = *allowance;
    second->next = nullptr;
    second->prev = nullptr;
    second->samples.clear_no_delete();
    second->id = document->next_allowance_id++;
    second->entity_uid = split.uid_b;
    second->width_start = ws;
    second->width_end = w1;
    second->corner_start = GARMENT_CORNER_MITER;
    BLI_addtail(&document->allowances, first);
    BLI_addtail(&document->allowances, second);
    allowance->samples.free_no_destruct();
    MEM_delete(allowance);
  }

  garment_touch(document);
  return true;
}

static void garment_mark_dangling(GarmentDocument *document,
                                  const int piece_id,
                                  const int entity_uid,
                                  const double interval_start,
                                  const double interval_end)
{
  GarmentDiagnostic *diag = BKE_garment_diagnostic_add(document,
                                                       GARMENT_DIAG_DANGLING_REFERENCE,
                                                       GARMENT_DIAG_ERROR,
                                                       piece_id,
                                                       entity_uid,
                                                       interval_start,
                                                       interval_end,
                                                       "Referenced edge was deleted");
  if (diag != nullptr) {
    diag->loc_x = interval_start;
    diag->loc_y = interval_end;
  }
}

bool BKE_garment_remap_delete(GarmentDocument *document, const int piece_id, const int entity_uid)
{
  if (document == nullptr || piece_id <= 0 || entity_uid <= 0) {
    return false;
  }
  bool found = false;
  if (GarmentPiece *piece = garment_piece_find(document, piece_id)) {
    for (GarmentGeometryRef &ref : piece->refs) {
      if (ref.entity_uid != entity_uid) {
        continue;
      }
      ref.flags |= GARMENT_LINK_INVALID;
      garment_mark_dangling(document, piece_id, ref.entity_uid, ref.interval_start, ref.interval_end);
      found = true;
    }
  }
  for (GarmentSeam &seam : document->seams) {
    const double ease = seam.designed_ease_mm;
    auto mark = [&](ListBaseT<GarmentSeamInterval> &side) {
      for (GarmentSeamInterval &interval : side) {
        if (interval.piece_id == piece_id && interval.entity_uid == entity_uid) {
          interval.flags |= GARMENT_LINK_INVALID;
          seam.flags |= GARMENT_LINK_INVALID;
          garment_mark_dangling(document,
                                piece_id,
                                interval.entity_uid,
                                interval.interval_start,
                                interval.interval_end);
          found = true;
        }
      }
    };
    mark(seam.side_a);
    mark(seam.side_b);
    seam.designed_ease_mm = ease;
  }
  for (GarmentNotch &notch : document->notches) {
    if (notch.piece_id == piece_id && notch.entity_uid == entity_uid) {
      notch.flags |= GARMENT_LINK_INVALID;
      garment_mark_dangling(document, piece_id, notch.entity_uid, notch.interval_start, notch.interval_end);
      found = true;
    }
  }
  for (GarmentDrill &drill : document->drills) {
    if (drill.piece_id == piece_id && drill.entity_uid == entity_uid && entity_uid > 0) {
      drill.flags |= GARMENT_LINK_INVALID;
      garment_mark_dangling(document, piece_id, drill.entity_uid, 0.0, 0.0);
      found = true;
    }
  }
  for (GarmentAllowance &allowance : document->allowances) {
    if (allowance.piece_id == piece_id && allowance.entity_uid == entity_uid) {
      allowance.flags |= GARMENT_LINK_INVALID;
      garment_mark_dangling(
          document, piece_id, allowance.entity_uid, allowance.interval_start, allowance.interval_end);
      found = true;
    }
  }
  for (GarmentHem &hem : document->hems) {
    if (hem.piece_id == piece_id && hem.entity_uid == entity_uid) {
      hem.flags |= GARMENT_LINK_INVALID;
      garment_mark_dangling(document, piece_id, hem.entity_uid, hem.interval_start, hem.interval_end);
      found = true;
    }
  }
  garment_touch(document);
  return found;
}

void garment_cache_derive(GarmentDocument *document)
{
  GarmentRuntime *runtime = garment_runtime_from(document);
  if (runtime == nullptr) {
    return;
  }
  runtime->ease.clear();
  runtime->cuts.clear();
  if (runtime->binds.is_empty() && runtime->owned.is_empty()) {
    return;
  }
  for (const GarmentSeam &seam : document->seams) {
    GarmentEaseReport report;
    BKE_garment_seam_walk(document, &seam, report);
    runtime->ease.append(report);
  }
  for (const GarmentPiece &piece : document->pieces) {
    bool outer = false;
    for (const GarmentGeometryRef &ref : piece.refs) {
      if (ref.role == GARMENT_REF_OUTER) {
        outer = true;
        break;
      }
    }
    if (!outer || garment_bound_sketch(document, piece.id) == nullptr) {
      continue;
    }
    GarmentCutLine cut;
    Vector<double2> points;
    BKE_garment_piece_cut_line(document, piece.id, cut, points, false);
    GarmentCutCache cached;
    cached.piece_id = piece.id;
    cached.ok = cut.ok;
    cached.code = cut.code;
    cached.loc_x = cut.loc_x;
    cached.loc_y = cut.loc_y;
    cached.error = cut.error;
    cached.points = std::move(points);
    runtime->cuts.append(cached);
  }
}

}  // namespace blender
