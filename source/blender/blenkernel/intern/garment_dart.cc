/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Darts on a piece's outline: placing one, cutting it into the piece's sketch, and carrying the
 * piece onto the new edges with the legs sewn.
 */

#include <algorithm>
#include <cmath>
#include <cstring>

#include "MEM_guardedalloc.h"

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"

#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_dart.hh"
#include "BKE_garment_draw.hh"
#include "BKE_garment_sew.hh"
#include "BKE_sketch.hh"
#include "BKE_sketch_geom.hh"

#include "GEO_garment_offset.hh"

#include "garment_internal.hh"

namespace blender {

static void dart_message(char *r_message, const size_t message_len, const char *text)
{
  if (r_message != nullptr && message_len > 0) {
    BLI_strncpy(r_message, text, message_len);
  }
}

static int dart_entity_index(const ::Sketch *sketch, const int uid)
{
  for (int i = 0; sketch != nullptr && i < sketch->entities_num; i++) {
    if (sketch->entities[i].uid == uid) {
      return i;
    }
  }
  return -1;
}

/** A constraint names the entity: splitting it would leave the constraint on half of it. */
static bool dart_constrained(const ::Sketch *sketch, const int index)
{
  for (int i = 0; i < sketch->constraints_num; i++) {
    const SketchConstraint &c = sketch->constraints[i];
    if (c.entity_a == index || c.entity_b == index ||
        (BKE_sketch_constraint_pad_entity(c) && c._pad == index))
    {
      return true;
    }
  }
  return false;
}

static double2 dart_point(const ::Sketch *sketch, const int uid, const double fraction)
{
  double2 p(0.0);
  BKE_garment_net_point(sketch, uid, fraction, &p.x, &p.y);
  return p;
}

bool BKE_garment_dart_plan(const GarmentDocument *document,
                           const GarmentDart &dart,
                           GarmentDartPlan &r_plan,
                           char *r_message,
                           const size_t message_len)
{
  r_plan = GarmentDartPlan();
  r_plan.dart = dart;
  const GarmentPiece *piece = nullptr;
  for (const GarmentPiece &iter : document->pieces) {
    piece = iter.id == dart.piece_id ? &iter : piece;
  }
  const ::Sketch *sketch = garment_bound_sketch(document, dart.piece_id);
  if (piece == nullptr || sketch == nullptr) {
    dart_message(r_message, message_len, "Piece does not exist or has no sketch");
    return false;
  }
  if (piece->symmetry_entity_uid != 0) {
    dart_message(r_message,
                 message_len,
                 "The piece is unfolded: add darts to the half piece before unfolding");
    return false;
  }
  GarmentOutline outline;
  int span = -1;
  if (BKE_garment_outline(document, dart.piece_id, outline)) {
    for (const int i : outline.spans.index_range()) {
      span = outline.spans[i].entity_uid == dart.entity_uid ? i : span;
    }
  }
  if (span < 0) {
    dart_message(r_message, message_len, "The edge is not on its piece's closed outline");
    return false;
  }
  for (const GarmentSeam &seam : document->seams) {
    for (const ListBaseT<GarmentSeamInterval> *side : {&seam.side_a, &seam.side_b}) {
      for (const GarmentSeamInterval &interval : *side) {
        if (interval.piece_id == dart.piece_id && interval.entity_uid == dart.entity_uid) {
          dart_message(r_message,
                       message_len,
                       "The edge is sewn: add the dart before sewing, or remove the seam first");
          return false;
        }
      }
    }
  }
  if (dart_constrained(sketch, dart_entity_index(sketch, dart.entity_uid))) {
    dart_message(
        r_message, message_len, "The edge has sketch constraints: split it in the sketch instead");
    return false;
  }
  double length = 0.0;
  BKE_garment_entity_length(sketch, dart.entity_uid, 0.0, 1.0, &length);
  const double half = 0.5 * dart.width_mm;
  if (!(dart.width_mm >= GARMENT_DART_MIN_MM) || !(dart.depth_mm >= GARMENT_DART_MIN_MM) ||
      dart.centre_mm - half < GARMENT_DART_MIN_MM ||
      dart.centre_mm + half > length - GARMENT_DART_MIN_MM)
  {
    dart_message(r_message, message_len, "The dart does not fit on the edge");
    return false;
  }
  BKE_garment_entity_fraction_at_length(
      sketch, dart.entity_uid, 0.0, 1.0, dart.centre_mm - half, &r_plan.f1);
  BKE_garment_entity_fraction_at_length(
      sketch, dart.entity_uid, 0.0, 1.0, dart.centre_mm, &r_plan.fc);
  BKE_garment_entity_fraction_at_length(
      sketch, dart.entity_uid, 0.0, 1.0, dart.centre_mm + half, &r_plan.f2);
  r_plan.foot1 = dart_point(sketch, dart.entity_uid, r_plan.f1);
  r_plan.centre = dart_point(sketch, dart.entity_uid, r_plan.fc);
  r_plan.foot2 = dart_point(sketch, dart.entity_uid, r_plan.f2);
  /* Into the piece: left of the walk, which runs counter-clockwise. */
  const bool reverse = outline.spans[span].direction == GARMENT_CURVE_DIRECTION_REVERSE;
  double2 along = dart_point(sketch, dart.entity_uid, std::min(1.0, r_plan.fc + 1.0e-4)) -
                  dart_point(sketch, dart.entity_uid, std::max(0.0, r_plan.fc - 1.0e-4));
  if (!(math::length(along) > 1.0e-12)) {
    dart_message(r_message, message_len, "The edge has no direction at the dart's centre");
    return false;
  }
  along = math::normalize(reverse ? -along : along);
  r_plan.apex = r_plan.centre + double2(-along.y, along.x) * dart.depth_mm;

  /* The outline with the dart cut in must not cross itself, and the apex must be inside. */
  const double g1 = reverse ? 1.0 - r_plan.f2 : r_plan.f1;
  const double g2 = reverse ? 1.0 - r_plan.f1 : r_plan.f2;
  const double2 first = reverse ? r_plan.foot2 : r_plan.foot1;
  const double2 second = reverse ? r_plan.foot1 : r_plan.foot2;
  Vector<double2> cut_outline;
  bool inserted = false;
  for (const GarmentOutline::Sample &sample : outline.samples.as_span().drop_back(1)) {
    const double walked = reverse ? 1.0 - sample.t : sample.t;
    const bool in_gap = sample.span == span && walked > g1 && walked < g2;
    const bool past_gap = sample.span == span && walked >= g2;
    if ((in_gap || past_gap) && !inserted) {
      cut_outline.extend({first, r_plan.apex, second});
      inserted = true;
    }
    if (!in_gap) {
      cut_outline.append(sample.point);
    }
  }
  double2 crossing;
  if (!inserted || !BKE_garment_outline_contains(outline, r_plan.apex) ||
      geometry::GEO_garment_self_intersects(cut_outline, true, crossing))
  {
    dart_message(
        r_message, message_len, "The dart's apex is outside the piece or its legs cross an edge");
    return false;
  }
  return true;
}

/* -------------------------------------------------------------------- */
/** \name Sketch
 * \{ */

template<typename T> static int dart_grow(T *&array, int &num, const Span<T> extra)
{
  const int at = num;
  if (extra.is_empty()) {
    return at;
  }
  T *grown = MEM_calloc_arrayN<T>(size_t(num + extra.size()), __func__);
  if (num > 0 && array != nullptr) {
    memcpy(grown, array, sizeof(T) * size_t(num));
  }
  memcpy(grown + num, extra.data(), sizeof(T) * size_t(extra.size()));
  if (array != nullptr) {
    MEM_freeN(array);
  }
  array = grown;
  num += int(extra.size());
  return at;
}

/** A rational Bezier split at \a u: the part before, or after it. */
static SketchBezier dart_bezier_split(const SketchBezier &bezier, const double u, const bool after)
{
  const int n = bezier.degree + 1;
  double3 h[10];
  for (int i = 0; i < n; i++) {
    h[i] = double3(bezier.p[i].x * bezier.w[i], bezier.p[i].y * bezier.w[i], bezier.w[i]);
  }
  double3 left[10];
  double3 right[10];
  for (int level = 0; level < n; level++) {
    left[level] = h[0];
    right[n - 1 - level] = h[n - 1 - level];
    for (int i = 0; i + 1 < n - level; i++) {
      h[i] = h[i] * (1.0 - u) + h[i + 1] * u;
    }
  }
  SketchBezier out = bezier;
  const double3 *part = after ? right : left;
  for (int i = 0; i < n; i++) {
    out.w[i] = part[i].z;
    out.p[i] = double2(part[i].x, part[i].y) / part[i].z;
  }
  const double t = bezier.ta + u * (bezier.tb - bezier.ta);
  out.ta = after ? t : bezier.ta;
  out.tb = after ? bezier.tb : t;
  return out;
}

/** The Bezier pieces of \a curve between parameters \a t_from and \a t_to. */
static Vector<SketchBezier> dart_bezier_range(const SketchCurve &curve,
                                              const double t_from,
                                              const double t_to)
{
  Vector<SketchBezier> out;
  for (const SketchBezier &piece : curve.pieces) {
    if (piece.tb <= t_from + 1.0e-12 || piece.ta >= t_to - 1.0e-12) {
      continue;
    }
    SketchBezier part = piece;
    if (part.ta < t_from) {
      part = dart_bezier_split(part, (t_from - part.ta) / (part.tb - part.ta), true);
    }
    if (part.tb > t_to) {
      part = dart_bezier_split(part, (t_to - part.ta) / (part.tb - part.ta), false);
    }
    out.append(part);
  }
  return out;
}

bool BKE_garment_sketch_dart(::Sketch *sketch,
                             const GarmentDartPlan &plan,
                             GarmentDartCut &r_cut,
                             const char **r_err)
{
  r_cut = GarmentDartCut();
  const int index = dart_entity_index(sketch, plan.dart.entity_uid);
  if (index < 0) {
    *r_err = "The edge is not in the sketch";
    return false;
  }
  if (dart_constrained(sketch, index)) {
    *r_err = "The edge has sketch constraints: split it in the sketch instead";
    return false;
  }
  SketchCurve curve;
  if (!BKE_sketch_curve_build(sketch, index, curve) || !curve.valid()) {
    *r_err = "The edge cannot be evaluated";
    return false;
  }
  const SketchEntity source = sketch->entities[index];
  const bool closed_arc = source.type == SKETCH_ENT_ARC && (source.p1 < 0 || source.p2 < 0);
  if (!ELEM(source.type, SKETCH_ENT_LINE, SKETCH_ENT_ARC, SKETCH_ENT_SPLINE) || closed_arc ||
      (source.type == SKETCH_ENT_SPLINE && (source.flag & SKETCH_ENT_CYCLIC) != 0))
  {
    *r_err = "Darts go on lines, arcs and open splines: convert the edge first";
    return false;
  }

  /* New points: feet and apex, locked as the edge's start is. */
  const int start_point = source.type == SKETCH_ENT_SPLINE ? sketch->extra_pts[source.p0] :
                          source.type == SKETCH_ENT_ARC    ? source.p1 :
                                                             source.p0;
  const int lock = sketch->points[start_point].flag & SKETCH_POINT_FIXED;
  Vector<SketchPoint> points;
  auto add_point = [&](const double2 &co, const double weight = 0.0) {
    SketchPoint p{};
    p.co[0] = float(co.x);
    p.co[1] = float(co.y);
    p.flag = lock;
    p.weight = float(weight);
    points.append(p);
    return sketch->points_num + int(points.size()) - 1;
  };
  const int foot1 = add_point(plan.foot1);
  const int foot2 = add_point(plan.foot2);
  const int apex = add_point(plan.apex);

  SketchEntity before = source;
  SketchEntity after = source;
  after.uid = sketch->next_uid++;
  Vector<int> extra;
  Vector<float> knots;
  switch (source.type) {
    case SKETCH_ENT_LINE:
      before.p1 = foot1;
      after.p0 = foot2;
      break;
    case SKETCH_ENT_ARC:
      /* Centre p0, from p1 to p2; the parameter runs evenly along the sweep. */
      before.p2 = foot1;
      before.sweep = float(source.sweep * plan.f1);
      after.p1 = foot2;
      after.sweep = float(source.sweep * (1.0 - plan.f2));
      break;
    case SKETCH_ENT_SPLINE: {
      const int count = source.p1;
      const int first_cp = sketch->extra_pts[source.p0];
      const int last_cp = sketch->extra_pts[source.p0 + count - 1];
      /* The original's inner control points are reused before new ones are added. */
      Vector<int> spare;
      for (int i = 1; i + 1 < count; i++) {
        spare.append(sketch->extra_pts[source.p0 + i]);
      }
      int spare_next = 0;
      auto part =
          [&](const Span<SketchBezier> pieces, const int head, const int tail, SketchEntity &e) {
            const int degree = pieces.first().degree;
            Vector<int> cps;
            for (const int k : pieces.index_range()) {
              for (int i = (k == 0 ? 0 : 1); i <= degree; i++) {
                const bool is_head = k == 0 && i == 0;
                const bool is_tail = k + 1 == pieces.size() && i == degree;
                const double2 co = pieces[k].p[i];
                const double w = pieces[k].w[i];
                if (is_head || is_tail) {
                  const int at = is_head ? head : tail;
                  cps.append(at);
                  if (at >= sketch->points_num) {
                    points[at - sketch->points_num].weight = float(w);
                  }
                  continue;
                }
                if (spare_next < spare.size()) {
                  SketchPoint &p = sketch->points[spare[spare_next]];
                  p.co[0] = float(co.x);
                  p.co[1] = float(co.y);
                  p.weight = float(w);
                  cps.append(spare[spare_next++]);
                }
                else {
                  cps.append(add_point(co, w));
                }
              }
            }
            /* Clamped, each join knot repeated: the pieces' own parameters, so fractions hold. */
            const int knot_at = sketch->knots_num + int(knots.size());
            for (int i = 0; i <= degree; i++) {
              knots.append(float(pieces.first().ta));
            }
            for (const int k : pieces.index_range().drop_front(1)) {
              for (int i = 0; i < degree; i++) {
                knots.append(float(pieces[k].ta));
              }
            }
            for (int i = 0; i <= degree; i++) {
              knots.append(float(pieces.last().tb));
            }
            e.p0 = sketch->extra_pts_num + int(extra.size());
            e.p1 = int(cps.size());
            e.p2 = knot_at;
            e._pad = degree + 1;
            extra.extend(cps);
          };
      const double t1 = curve.at_frac(plan.f1);
      const double t2 = curve.at_frac(plan.f2);
      const Vector<SketchBezier> head_pieces = dart_bezier_range(curve, curve.t0, t1);
      const Vector<SketchBezier> tail_pieces = dart_bezier_range(curve, t2, curve.t1);
      if (head_pieces.is_empty() || tail_pieces.is_empty()) {
        *r_err = "The spline could not be split";
        return false;
      }
      part(head_pieces, first_cp, foot1, before);
      part(tail_pieces, foot2, last_cp, after);
      break;
    }
  }
  SketchEntity leg1{};
  leg1.type = SKETCH_ENT_LINE;
  leg1.p0 = foot1;
  leg1.p1 = apex;
  leg1.p2 = -1;
  leg1.uid = sketch->next_uid++;
  SketchEntity leg2 = leg1;
  leg2.p0 = apex;
  leg2.p1 = foot2;
  leg2.uid = sketch->next_uid++;

  sketch->entities[index] = before;
  dart_grow(sketch->points, sketch->points_num, points.as_span());
  dart_grow(sketch->extra_pts, sketch->extra_pts_num, extra.as_span());
  dart_grow(sketch->knots, sketch->knots_num, knots.as_span());
  const SketchEntity added[3] = {after, leg1, leg2};
  dart_grow(sketch->entities, sketch->entities_num, Span<SketchEntity>(added, 3));

  r_cut.before_uid = before.uid;
  r_cut.after_uid = after.uid;
  r_cut.leg1_uid = leg1.uid;
  r_cut.leg2_uid = leg2.uid;
  GarmentEdgeMap map;
  map.old_uid = source.uid;
  map.images.append({before.uid, 0.0, plan.f1, 0.0, 1.0});
  map.images.append({after.uid, plan.f2, 1.0, 0.0, 1.0});
  r_cut.maps.append(std::move(map));
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Document
 * \{ */

int BKE_garment_dart_commit(GarmentDocument *document,
                            const GarmentDartPlan &plan,
                            const GarmentDartCut &cut,
                            const ::Sketch *before,
                            const ::Sketch *after,
                            char *r_message,
                            const size_t message_len)
{
  const int piece_id = plan.dart.piece_id;
  GarmentTransaction transaction;
  if (document == nullptr || !BKE_garment_transaction_begin(document, &transaction)) {
    dart_message(r_message, message_len, "Garment document failed precheck");
    return -1;
  }
  GarmentDocument *candidate = transaction.candidate;
  int twin_id = 0;
  for (const GarmentPiece &piece : candidate->pieces) {
    twin_id = piece.id == piece_id ? piece.mirror_piece_id : twin_id;
  }
  auto ours = [&](const int id) { return id == piece_id || (twin_id != 0 && id == twin_id); };

  /* The edge's allowance comes off before the remap, which cannot split it, and goes back on
   * both parts after. */
  Vector<GarmentAllowance> allowances;
  Vector<GarmentAllowance *> taken;
  for (GarmentAllowance &allowance : candidate->allowances) {
    if (ours(allowance.piece_id) && allowance.entity_uid == plan.dart.entity_uid &&
        (allowance.flags & GARMENT_LINK_INVALID) == 0)
    {
      taken.append(&allowance);
    }
  }
  for (GarmentAllowance *allowance : taken) {
    allowances.append(*allowance);
    allowances.last().samples = {nullptr, nullptr};
    BLI_remlink(&candidate->allowances, allowance);
    allowance->samples.free_no_destruct();
    MEM_delete(allowance);
  }
  GarmentRemapReport report;
  BKE_garment_piece_remap_candidate(candidate, piece_id, cut.maps, before, after, report);

  int seam_id = 0;
  for (GarmentPiece &piece : candidate->pieces) {
    if (!ours(piece.id)) {
      continue;
    }
    bool leg1 = false;
    bool leg2 = false;
    for (const GarmentGeometryRef &ref : piece.refs) {
      leg1 |= ref.entity_uid == cut.leg1_uid && ref.role == GARMENT_REF_OUTER;
      leg2 |= ref.entity_uid == cut.leg2_uid && ref.role == GARMENT_REF_OUTER;
    }
    if (!leg1 || !leg2) {
      BKE_garment_transaction_cancel(&transaction);
      dart_message(r_message, message_len, "The dart's legs did not join the outline");
      return -1;
    }
    if (plan.dart.sew) {
      /* Both sides from the feet to the apex. */
      GarmentSeam *seam = BKE_garment_seam_add(candidate, 0.0);
      BKE_garment_seam_interval_add(candidate,
                                    seam,
                                    true,
                                    piece.id,
                                    cut.leg1_uid,
                                    0.0,
                                    1.0,
                                    GARMENT_CURVE_DIRECTION_FORWARD);
      BKE_garment_seam_interval_add(candidate,
                                    seam,
                                    false,
                                    piece.id,
                                    cut.leg2_uid,
                                    0.0,
                                    1.0,
                                    GARMENT_CURVE_DIRECTION_REVERSE);
      seam_id = piece.id == piece_id ? seam->id : seam_id;
    }
  }
  for (const GarmentAllowance &source : allowances) {
    /* Widths and corners along the record's own walk; the feet get miters. */
    const bool forward = source.direction == GARMENT_CURVE_DIRECTION_FORWARD;
    auto width = [&](const double f) {
      const double walked = forward ? f : 1.0 - f;
      return source.width_start + (source.width_end - source.width_start) * walked;
    };
    struct Part {
      int uid;
      double from;
      double to;
    };
    for (const Part &part :
         {Part{cut.before_uid, 0.0, plan.f1}, Part{cut.after_uid, plan.f2, 1.0}})
    {
      const bool head = part.uid == cut.before_uid;
      const bool keeps_start = forward ? head : !head;
      GarmentAllowance *added = BKE_garment_allowance_add(
          candidate,
          source.piece_id,
          part.uid,
          source.direction,
          width(forward ? part.from : part.to),
          width(forward ? part.to : part.from),
          keeps_start ? source.corner_start : GARMENT_CORNER_MITER,
          keeps_start ? GARMENT_CORNER_MITER : source.corner_end);
      if (added == nullptr) {
        BKE_garment_transaction_cancel(&transaction);
        dart_message(r_message, message_len, "Could not carry the edge's allowance");
        return -1;
      }
    }
  }
  BKE_garment_cache_clear(candidate);
  char message[256] = {};
  if (BKE_garment_transaction_commit(&transaction, message, sizeof(message)) != GARMENT_TXN_OK) {
    dart_message(r_message, message_len, message[0] != '\0' ? message : "Dart was not committed");
    return -1;
  }
  dart_message(r_message, message_len, "");
  return seam_id;
}

/** \} */

}  // namespace blender
