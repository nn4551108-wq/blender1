/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Unfolding a half piece about its centre line, and finding mirrored edges.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

#include "MEM_guardedalloc.h"

#include "BLI_function_ref.hh"
#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "BLI_string.hh"

#include "DNA_garment_types.h"
#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_mirror.hh"

#include "garment_internal.hh"

namespace blender {

double2 BKE_garment_mirror_point(const double2 &a, const double2 &b, const double2 &p)
{
  const double2 d = b - a;
  const double len2 = math::dot(d, d);
  if (len2 <= 0.0) {
    return p;
  }
  const double2 foot = a + d * (math::dot(p - a, d) / len2);
  return 2.0 * foot - p;
}

static int mirror_entity_index(const ::Sketch *sketch, const int uid)
{
  for (int i = 0; i < sketch->entities_num; i++) {
    if (sketch->entities[i].uid == uid) {
      return i;
    }
  }
  return -1;
}

static bool mirror_axis(const ::Sketch *sketch, const int axis_uid, double2 &r_a, double2 &r_b)
{
  const int axis = mirror_entity_index(sketch, axis_uid);
  if (axis < 0 || sketch->entities[axis].type != SKETCH_ENT_LINE) {
    return false;
  }
  const SketchEntity &line = sketch->entities[axis];
  r_a = double2(sketch->points[line.p0].co[0], sketch->points[line.p0].co[1]);
  r_b = double2(sketch->points[line.p1].co[0], sketch->points[line.p1].co[1]);
  return math::distance(r_a, r_b) > GARMENT_MIRROR_ON_AXIS_MM;
}

/** Signed distance of \a p from the line through \a a and \a b. */
static double mirror_side(const double2 &a, const double2 &b, const double2 &p)
{
  const double2 d = math::normalize(b - a);
  const double2 q = p - a;
  return d.x * q.y - d.y * q.x;
}

/** The point indices an entity uses. */
static Vector<int> mirror_entity_points(const ::Sketch *sketch, const SketchEntity &e)
{
  Vector<int> points;
  if (e.type == SKETCH_ENT_SPLINE) {
    for (int k = 0; k < e.p1; k++) {
      points.append(sketch->extra_pts[e.p0 + k]);
    }
    return points;
  }
  for (const int p : {e.p0, e.p1, e.p2}) {
    if (p >= 0) {
      points.append(p);
    }
  }
  return points;
}

template<typename T> static void mirror_grow(T *&array, int &num, const Span<T> extra)
{
  if (extra.is_empty()) {
    return;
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
}

static bool mirror_fail(const char **r_err, const char *message)
{
  if (r_err != nullptr) {
    *r_err = message;
  }
  return false;
}

bool BKE_garment_sketch_unfold(::Sketch *sketch,
                               const int axis_uid,
                               const Span<int> uids,
                               Vector<std::pair<int, int>> &r_pairs,
                               const char **r_err)
{
  r_pairs.clear();
  double2 a;
  double2 b;
  if (sketch == nullptr || !mirror_axis(sketch, axis_uid, a, b)) {
    return mirror_fail(r_err, "The centre line must be a straight edge of the piece");
  }
  const int axis = mirror_entity_index(sketch, axis_uid);

  /* Check every entity first, so a failure changes nothing. */
  Vector<int> sources;
  double side = 0.0;
  for (const int uid : uids) {
    const int index = mirror_entity_index(sketch, uid);
    if (index < 0 || index == axis) {
      continue;
    }
    const SketchEntity &e = sketch->entities[index];
    if (!ELEM(e.type, SKETCH_ENT_LINE, SKETCH_ENT_ARC, SKETCH_ENT_SPLINE) ||
        (e.type == SKETCH_ENT_SPLINE &&
         (e.flag & (SKETCH_ENT_FIT | SKETCH_ENT_CYCLIC | SKETCH_ENT_CHORD | SKETCH_ENT_SPIRAL))) ||
        (e.type == SKETCH_ENT_ARC && (e.p1 < 0 || e.p2 < 0)))
    {
      return mirror_fail(
          r_err, "Only lines, arcs and control-point splines can be unfolded; convert the others");
    }
    for (const int p : mirror_entity_points(sketch, e)) {
      if (sketch->points[p].flag & SKETCH_POINT_3D) {
        return mirror_fail(r_err, "A point of the piece is off the sketch plane");
      }
      const double s = mirror_side(
          a, b, double2(sketch->points[p].co[0], sketch->points[p].co[1]));
      if (std::abs(s) <= GARMENT_MIRROR_ON_AXIS_MM) {
        continue;
      }
      if (side != 0.0 && (s > 0.0) != (side > 0.0)) {
        return mirror_fail(r_err, "The piece already reaches across its centre line");
      }
      side = s;
    }
    sources.append(index);
  }
  if (sources.is_empty() || side == 0.0) {
    return mirror_fail(r_err, "Nothing of the piece lies beside the centre line");
  }

  /* Mirrored points: a point on the axis is shared by both halves. */
  Map<int, int> point_map;
  Vector<SketchPoint> new_points;
  for (const int index : sources) {
    for (const int p : mirror_entity_points(sketch, sketch->entities[index])) {
      if (point_map.contains(p)) {
        continue;
      }
      const double2 co(sketch->points[p].co[0], sketch->points[p].co[1]);
      if (p == sketch->entities[axis].p0 || p == sketch->entities[axis].p1 ||
          std::abs(mirror_side(a, b, co)) <= GARMENT_MIRROR_ON_AXIS_MM)
      {
        point_map.add(p, p);
        continue;
      }
      SketchPoint point = sketch->points[p];
      const double2 m = BKE_garment_mirror_point(a, b, co);
      point.co[0] = float(m.x);
      point.co[1] = float(m.y);
      /* Held by the symmetry, not fixed on its own. */
      point.flag &= ~(SKETCH_POINT_FIXED | SKETCH_POINT_LOCK_X | SKETCH_POINT_LOCK_Y);
      point_map.add(p, sketch->points_num + int(new_points.size()));
      new_points.append(point);
    }
  }

  int next_uid = std::max(sketch->next_uid, 1);
  for (int i = 0; i < sketch->entities_num; i++) {
    next_uid = std::max(next_uid, sketch->entities[i].uid + 1);
  }
  const int entity_base = sketch->entities_num;
  Vector<SketchEntity> new_entities;
  Vector<int> new_extra;
  Vector<float> new_knots;
  for (const int index : sources) {
    SketchEntity e = sketch->entities[index];
    if (e.type == SKETCH_ENT_SPLINE) {
      const int extra_at = sketch->extra_pts_num + int(new_extra.size());
      for (int k = 0; k < e.p1; k++) {
        new_extra.append(point_map.lookup(sketch->extra_pts[e.p0 + k]));
      }
      if (e.p2 >= 0) {
        /* An open spline has count + order knots. */
        const int order = e._pad;
        const int knot_at = sketch->knots_num + int(new_knots.size());
        for (int k = 0; k < e.p1 + order; k++) {
          new_knots.append(sketch->knots[e.p2 + k]);
        }
        e.p2 = knot_at;
      }
      e.p0 = extra_at;
    }
    else {
      for (int *p : {&e.p0, &e.p1, &e.p2}) {
        if (*p >= 0) {
          *p = point_map.lookup(*p);
        }
      }
      if (e.type == SKETCH_ENT_ARC) {
        /* A reflection turns the other way round. */
        e.sweep = -e.sweep;
      }
    }
    r_pairs.append({sketch->entities[index].uid, next_uid});
    e.uid = next_uid++;
    new_entities.append(e);
  }

  /* One symmetric constraint per mirrored point; a spline's points go in one constraint. */
  Vector<SketchConstraint> new_constraints;
  Set<int> held;
  auto add_symmetric = [&](const int ea, const int sa, const int eb, const int sb) {
    SketchConstraint c{};
    c.type = SKETCH_CONS_SYMMETRIC;
    c.entity_a = ea;
    c.entity_b = eb;
    c.sub_a = sa;
    c.sub_b = sb;
    c._pad = axis;
    new_constraints.append(c);
  };
  for (const int k : sources.index_range()) {
    const SketchEntity &e = sketch->entities[sources[k]];
    if (e.type == SKETCH_ENT_SPLINE) {
      /* Point i with point i: value 0 is the same way round, no shift. */
      add_symmetric(sources[k], SKETCH_SUB_BODY, entity_base + k, SKETCH_SUB_BODY);
      for (const int p : mirror_entity_points(sketch, e)) {
        held.add(p);
      }
    }
  }
  for (const int k : sources.index_range()) {
    const SketchEntity &e = sketch->entities[sources[k]];
    if (e.type == SKETCH_ENT_SPLINE) {
      continue;
    }
    const int subs[3] = {SKETCH_SUB_P0, SKETCH_SUB_P1, SKETCH_SUB_P2};
    const int points[3] = {e.p0, e.p1, e.p2};
    for (const int s : IndexRange(3)) {
      const int p = points[s];
      if (p < 0 || point_map.lookup(p) == p || !held.add(p)) {
        continue;
      }
      add_symmetric(sources[k], subs[s], entity_base + k, subs[s]);
    }
  }

  mirror_grow(sketch->points, sketch->points_num, new_points.as_span());
  mirror_grow(sketch->entities, sketch->entities_num, new_entities.as_span());
  mirror_grow(sketch->extra_pts, sketch->extra_pts_num, new_extra.as_span());
  mirror_grow(sketch->knots, sketch->knots_num, new_knots.as_span());
  const int constraint_base = sketch->constraints_num;
  mirror_grow(sketch->constraints, sketch->constraints_num, new_constraints.as_span());
  /* Names run with the constraints, 64 bytes each, empty for these. */
  char *names = MEM_calloc_arrayN<char>(size_t(sketch->constraints_num) * 64, __func__);
  if (sketch->names != nullptr && constraint_base > 0) {
    memcpy(names, sketch->names, size_t(constraint_base) * 64);
  }
  if (sketch->names != nullptr) {
    MEM_freeN(sketch->names);
  }
  sketch->names = names;
  sketch->entities[axis].flag |= SKETCH_ENT_CONSTRUCTION;
  sketch->next_uid = next_uid;
  return true;
}

static bool mirror_net(const ::Sketch *sketch, const int uid, const double t, double2 &r_p)
{
  return BKE_garment_net_point(sketch, uid, t, &r_p.x, &r_p.y);
}

int BKE_garment_sketch_mirror_uid(const ::Sketch *sketch, const int axis_uid, const int uid)
{
  double2 a;
  double2 b;
  if (sketch == nullptr || !mirror_axis(sketch, axis_uid, a, b)) {
    return 0;
  }
  constexpr double fractions[3] = {0.0, 0.5, 1.0};
  double2 want[3];
  bool on_axis = true;
  for (const int k : IndexRange(3)) {
    double2 p;
    if (!mirror_net(sketch, uid, fractions[k], p)) {
      return 0;
    }
    want[k] = BKE_garment_mirror_point(a, b, p);
    on_axis &= math::distance(want[k], p) <= GARMENT_MIRROR_MATCH_MM;
  }
  if (on_axis) {
    return uid;
  }
  for (int i = 0; i < sketch->entities_num; i++) {
    const int other = sketch->entities[i].uid;
    if (other <= 0 || other == uid || other == axis_uid) {
      continue;
    }
    bool match = true;
    for (const int k : IndexRange(3)) {
      double2 p;
      match &= mirror_net(sketch, other, fractions[k], p) &&
               math::distance(p, want[k]) <= GARMENT_MIRROR_MATCH_MM;
    }
    if (match) {
      return other;
    }
  }
  return 0;
}

static const GarmentPiece *mirror_piece(const GarmentDocument *document, const int piece_id)
{
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.id == piece_id) {
      return &piece;
    }
  }
  return nullptr;
}

static const GarmentGeometryRef *mirror_ref(const GarmentPiece &piece, const int uid)
{
  for (const GarmentGeometryRef &ref : piece.refs) {
    if (ref.entity_uid == uid) {
      return &ref;
    }
  }
  return nullptr;
}

/** The piece is unfolded: its symmetry line is referenced as #GARMENT_REF_SYMMETRY. */
static bool mirror_unfolded(const GarmentPiece &piece)
{
  const GarmentGeometryRef *ref = piece.symmetry_entity_uid != 0 ?
                                      mirror_ref(piece, piece.symmetry_entity_uid) :
                                      nullptr;
  return ref != nullptr && ref->role == GARMENT_REF_SYMMETRY;
}

int BKE_garment_mirror_uid(const GarmentDocument *document, const int piece_id, const int uid)
{
  const GarmentPiece *piece = document != nullptr ? mirror_piece(document, piece_id) : nullptr;
  if (piece == nullptr || !mirror_unfolded(*piece)) {
    return 0;
  }
  return BKE_garment_sketch_mirror_uid(
      garment_bound_sketch(document, piece_id), piece->symmetry_entity_uid, uid);
}

bool BKE_garment_mirror_edge(const GarmentDocument *document,
                             const int piece_id,
                             const int uid,
                             int &r_piece_id,
                             int &r_uid)
{
  const GarmentPiece *piece = document != nullptr ? mirror_piece(document, piece_id) : nullptr;
  if (piece == nullptr) {
    return false;
  }
  if (mirror_unfolded(*piece)) {
    r_piece_id = piece_id;
    r_uid = BKE_garment_mirror_uid(document, piece_id, uid);
    return r_uid != 0;
  }
  if (piece->mirror_piece_id != 0) {
    r_piece_id = piece->mirror_piece_id;
    r_uid = uid;
    return true;
  }
  return false;
}

static void mirror_message(char *r_message, const size_t message_len, const char *text)
{
  if (r_message != nullptr && message_len > 0) {
    BLI_strncpy(r_message, text, message_len);
  }
}

/** Seam spans as (piece, uid, start, end, direction) rows, for comparing. */
static Vector<GarmentSeamSpan> mirror_side_spans(const ListBaseT<GarmentSeamInterval> &side)
{
  Vector<GarmentSeamSpan> spans;
  for (const GarmentSeamInterval &interval : side) {
    GarmentSeamSpan span;
    span.piece_id = interval.piece_id;
    span.entity_uid = interval.entity_uid;
    span.interval_start = interval.interval_start;
    span.interval_end = interval.interval_end;
    span.direction = interval.direction;
    spans.append(span);
  }
  return spans;
}

static bool mirror_same_spans(const Span<GarmentSeamSpan> x, const Span<GarmentSeamSpan> y)
{
  if (x.size() != y.size()) {
    return false;
  }
  for (const int i : x.index_range()) {
    if (x[i].piece_id != y[i].piece_id || x[i].entity_uid != y[i].entity_uid ||
        x[i].direction != y[i].direction ||
        std::abs(x[i].interval_start - y[i].interval_start) > 1.0e-9 ||
        std::abs(x[i].interval_end - y[i].interval_end) > 1.0e-9)
    {
      return false;
    }
  }
  return true;
}

/** Where an edge's mirror is: (piece, uid). False when it has none yet. */
using MirrorFn = FunctionRef<bool(int piece_id, int uid, int &r_piece_id, int &r_uid)>;

/** Mirror images of seams and notches still missing from the document, by #MirrorFn. */
struct MirrorPlan {
  /** (source seam id, its two mirrored sides). */
  Vector<std::pair<int, std::array<Vector<GarmentSeamSpan>, 2>>> seams;
  Vector<GarmentNotch> notches;
  /** Copies of allowances onto mirror edges: a mirror keeps the entity's parameter, so the
   * record reads the same. */
  Vector<GarmentAllowance> allowances;
};

static void mirror_plan(const GarmentDocument *document,
                        const MirrorFn mirror_of,
                        MirrorPlan &r_plan)
{
  /* Seams whose every span has a mirror, unless the seam is its own mirror or has one. */
  for (const GarmentSeam &seam : document->seams) {
    const std::array<Vector<GarmentSeamSpan>, 2> sides = {mirror_side_spans(seam.side_a),
                                                          mirror_side_spans(seam.side_b)};
    std::array<Vector<GarmentSeamSpan>, 2> mirrored;
    bool all = true;
    for (const int s : {0, 1}) {
      for (const GarmentSeamSpan &span : sides[s]) {
        GarmentSeamSpan m = span;
        all &= mirror_of(span.piece_id, span.entity_uid, m.piece_id, m.entity_uid);
        mirrored[s].append(m);
      }
    }
    if (!all ||
        (mirror_same_spans(mirrored[0], sides[0]) && mirror_same_spans(mirrored[1], sides[1])))
    {
      continue;
    }
    bool exists = false;
    for (const GarmentSeam &other : document->seams) {
      const Vector<GarmentSeamSpan> oa = mirror_side_spans(other.side_a);
      const Vector<GarmentSeamSpan> ob = mirror_side_spans(other.side_b);
      exists |= (mirror_same_spans(oa, mirrored[0]) && mirror_same_spans(ob, mirrored[1])) ||
                (mirror_same_spans(oa, mirrored[1]) && mirror_same_spans(ob, mirrored[0]));
    }
    if (!exists) {
      r_plan.seams.append({seam.id, std::move(mirrored)});
    }
  }

  /* Notches: one without a pair, or a whole pair, once every notch of it has a mirror. */
  auto notch_mirror = [&](const GarmentNotch &notch, int &r_piece, int &r_uid) {
    return notch.anchor != GARMENT_ANCHOR_FEATURE && (notch.flags & GARMENT_LINK_INVALID) == 0 &&
           mirror_of(notch.piece_id, notch.entity_uid, r_piece, r_uid);
  };
  Map<int, bool> pair_ok;
  int next_pair = 1;
  for (const GarmentNotch &notch : document->notches) {
    next_pair = std::max(next_pair, notch.pair_id + 1);
    if (notch.pair_id > 0) {
      int piece = 0;
      int uid = 0;
      const bool ok = notch_mirror(notch, piece, uid);
      pair_ok.add_or_modify(
          notch.pair_id, [&](bool *value) { *value = ok; }, [&](bool *value) { *value &= ok; });
    }
  }
  Map<int, int> pair_mirror;
  for (const GarmentNotch &notch : document->notches) {
    int piece = 0;
    int uid = 0;
    if (!notch_mirror(notch, piece, uid) || (piece == notch.piece_id && uid == notch.entity_uid) ||
        (notch.pair_id > 0 && !pair_ok.lookup_default(notch.pair_id, false)))
    {
      continue;
    }
    bool exists = false;
    for (const GarmentNotch &other : document->notches) {
      exists |= other.piece_id == piece && other.entity_uid == uid &&
                other.anchor == notch.anchor && other.direction == notch.direction &&
                std::abs(other.distance_mm - notch.distance_mm) < 1.0e-6 &&
                std::abs(other.ratio - notch.ratio) < 1.0e-9;
    }
    if (exists) {
      continue;
    }
    GarmentNotch copy = notch;
    copy.piece_id = piece;
    copy.entity_uid = uid;
    if (notch.pair_id > 0) {
      copy.pair_id = pair_mirror.lookup_or_add_cb(notch.pair_id, [&]() { return next_pair++; });
    }
    r_plan.notches.append(copy);
  }

  /* Allowances whose edge has a mirror without one. */
  for (const GarmentAllowance &allowance : document->allowances) {
    int piece = 0;
    int uid = 0;
    if ((allowance.flags & GARMENT_LINK_INVALID) != 0 ||
        !mirror_of(allowance.piece_id, allowance.entity_uid, piece, uid) ||
        (piece == allowance.piece_id && uid == allowance.entity_uid))
    {
      continue;
    }
    bool exists = false;
    for (const GarmentAllowance &other : document->allowances) {
      exists |= other.piece_id == piece && other.entity_uid == uid;
    }
    if (!exists) {
      GarmentAllowance copy = allowance;
      copy.piece_id = piece;
      copy.entity_uid = uid;
      r_plan.allowances.append(copy);
    }
  }
}

/** Write \a plan into \a candidate, the piece id \a placeholder standing for \a piece_id. */
static bool mirror_write(GarmentDocument *candidate,
                         const MirrorPlan &plan,
                         const int placeholder,
                         const int piece_id)
{
  auto resolve = [&](const int id) { return id == placeholder ? piece_id : id; };
  for (const auto &[source_id, sides] : plan.seams) {
    const GarmentSeam *source = nullptr;
    for (const GarmentSeam &seam : candidate->seams) {
      if (seam.id == source_id) {
        source = &seam;
      }
    }
    GarmentSeam *seam = BKE_garment_seam_add(candidate,
                                             source != nullptr ? source->designed_ease_mm : 0.0);
    if (seam == nullptr) {
      return false;
    }
    seam->flags |= source != nullptr ? (source->flags & GARMENT_SEAM_PENDING) : 0;
    for (const int s : {0, 1}) {
      for (const GarmentSeamSpan &span : sides[s]) {
        if (BKE_garment_seam_interval_add(candidate,
                                          seam,
                                          s == 0,
                                          resolve(span.piece_id),
                                          span.entity_uid,
                                          span.interval_start,
                                          span.interval_end,
                                          span.direction) == nullptr)
        {
          return false;
        }
      }
    }
  }
  for (const GarmentNotch &notch : plan.notches) {
    if (BKE_garment_notch_add(candidate,
                              resolve(notch.piece_id),
                              notch.entity_uid,
                              notch.type,
                              notch.anchor,
                              notch.direction,
                              notch.distance_mm,
                              notch.ratio,
                              notch.feature_uid,
                              notch.pair_id) == nullptr)
    {
      return false;
    }
  }
  for (const GarmentAllowance &allowance : plan.allowances) {
    GarmentAllowance *added = BKE_garment_allowance_add(candidate,
                                                        resolve(allowance.piece_id),
                                                        allowance.entity_uid,
                                                        allowance.direction,
                                                        allowance.width_start,
                                                        allowance.width_end,
                                                        allowance.corner_start,
                                                        allowance.corner_end);
    if (added == nullptr) {
      return false;
    }
    added->interval_start = allowance.interval_start;
    added->interval_end = allowance.interval_end;
  }
  return true;
}

static bool mirror_commit(GarmentTransaction &transaction,
                          const char *fallback,
                          char *r_message,
                          const size_t message_len)
{
  BKE_garment_cache_clear(transaction.candidate);
  char message[256] = {};
  if (BKE_garment_transaction_commit(&transaction, message, sizeof(message)) != GARMENT_TXN_OK) {
    mirror_message(r_message, message_len, message[0] != '\0' ? message : fallback);
    return false;
  }
  mirror_message(r_message, message_len, "");
  return true;
}

bool BKE_garment_piece_unfold(GarmentDocument *document,
                              const int piece_id,
                              const int axis_uid,
                              int *r_seams,
                              int *r_notches,
                              char *r_message,
                              const size_t message_len)
{
  if (r_seams != nullptr) {
    *r_seams = 0;
  }
  if (r_notches != nullptr) {
    *r_notches = 0;
  }
  const GarmentPiece *official = document != nullptr ? mirror_piece(document, piece_id) : nullptr;
  if (official == nullptr) {
    mirror_message(r_message, message_len, "Piece does not exist");
    return false;
  }
  if (mirror_unfolded(*official)) {
    mirror_message(r_message, message_len, "The piece is already unfolded");
    return false;
  }
  if (official->mirror_piece_id != 0) {
    mirror_message(r_message, message_len, "The piece has a symmetric clone: it is one side");
    return false;
  }
  const GarmentGeometryRef *axis_ref = mirror_ref(*official, axis_uid);
  if (axis_ref == nullptr || axis_ref->role != GARMENT_REF_OUTER) {
    mirror_message(r_message, message_len, "The centre line must be an outer edge of the piece");
    return false;
  }
  for (const GarmentSeam &seam : document->seams) {
    for (const ListBaseT<GarmentSeamInterval> *side : {&seam.side_a, &seam.side_b}) {
      for (const GarmentSeamInterval &interval : *side) {
        if (interval.piece_id == piece_id && interval.entity_uid == axis_uid) {
          mirror_message(r_message,
                         message_len,
                         "The centre line is sewn: a sewn centre is a seam, not a fold");
          return false;
        }
      }
    }
  }
  const ::Sketch *sketch = garment_bound_sketch(document, piece_id);
  if (sketch == nullptr) {
    mirror_message(r_message, message_len, "The piece has no sketch");
    return false;
  }

  /* Mirrors: this piece about the given axis, the other pieces as they already mirror. */
  auto mirror_of = [&](const int pid, const int uid, int &r_pid, int &r_uid) {
    if (pid == piece_id) {
      r_pid = pid;
      r_uid = BKE_garment_sketch_mirror_uid(sketch, axis_uid, uid);
      return r_uid != 0;
    }
    return BKE_garment_mirror_edge(document, pid, uid, r_pid, r_uid);
  };

  /* New references for the mirrored edges. */
  struct NewRef {
    int uid;
    int role;
  };
  Vector<NewRef> refs;
  for (const GarmentGeometryRef &ref : official->refs) {
    if (!ELEM(ref.role, GARMENT_REF_OUTER, GARMENT_REF_INTERNAL, GARMENT_REF_HOLE) ||
        ref.entity_uid == axis_uid)
    {
      continue;
    }
    const int mirror = BKE_garment_sketch_mirror_uid(sketch, axis_uid, ref.entity_uid);
    if (mirror == 0) {
      mirror_message(r_message, message_len, "An edge of the piece has no mirror in its sketch");
      return false;
    }
    if (mirror != ref.entity_uid && mirror_ref(*official, mirror) == nullptr) {
      refs.append({mirror, ref.role});
    }
  }
  MirrorPlan plan;
  mirror_plan(document, mirror_of, plan);

  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    mirror_message(r_message, message_len, "Garment document failed precheck");
    return false;
  }
  GarmentDocument *candidate = transaction.candidate;
  GarmentPiece *piece = nullptr;
  for (GarmentPiece &iter : candidate->pieces) {
    if (iter.id == piece_id) {
      piece = &iter;
    }
  }
  bool ok = piece != nullptr;
  if (ok) {
    for (GarmentGeometryRef &ref : piece->refs) {
      if (ref.entity_uid == axis_uid) {
        ref.role = GARMENT_REF_SYMMETRY;
      }
    }
    piece->symmetry_entity_uid = axis_uid;
    piece->side = GARMENT_SIDE_NONE;
    for (const NewRef &ref : refs) {
      ok &= BKE_garment_geometry_ref_add_role(candidate,
                                              piece,
                                              piece->sketch_object,
                                              ref.uid,
                                              0.0,
                                              1.0,
                                              GARMENT_CURVE_DIRECTION_FORWARD,
                                              ref.role) != nullptr;
    }
  }
  ok = ok && mirror_write(candidate, plan, 0, 0);
  if (!ok) {
    BKE_garment_transaction_cancel(&transaction);
    mirror_message(r_message, message_len, "Could not write the unfolded piece");
    return false;
  }
  if (!mirror_commit(transaction, "Unfold was not committed", r_message, message_len)) {
    return false;
  }
  if (r_seams != nullptr) {
    *r_seams = int(plan.seams.size());
  }
  if (r_notches != nullptr) {
    *r_notches = int(plan.notches.size());
  }
  return true;
}

int BKE_garment_mirror_part(const int part)
{
  switch (part) {
    case GARMENT_PART_SLEEVE_RIGHT:
      return GARMENT_PART_SLEEVE_LEFT;
    case GARMENT_PART_SLEEVE_LEFT:
      return GARMENT_PART_SLEEVE_RIGHT;
    case GARMENT_PART_CUFF_RIGHT:
      return GARMENT_PART_CUFF_LEFT;
    case GARMENT_PART_CUFF_LEFT:
      return GARMENT_PART_CUFF_RIGHT;
    default:
      return part;
  }
}

int BKE_garment_piece_clone(GarmentDocument *document,
                            const int piece_id,
                            Object *clone_object,
                            const char *name,
                            const bool with_seams,
                            int *r_seams,
                            int *r_notches,
                            char *r_message,
                            const size_t message_len)
{
  if (r_seams != nullptr) {
    *r_seams = 0;
  }
  if (r_notches != nullptr) {
    *r_notches = 0;
  }
  const GarmentPiece *official = document != nullptr ? mirror_piece(document, piece_id) : nullptr;
  if (official == nullptr) {
    mirror_message(r_message, message_len, "Piece does not exist");
    return 0;
  }
  if (official->mirror_piece_id != 0) {
    mirror_message(r_message, message_len, "The piece already has a symmetric clone");
    return 0;
  }
  if (mirror_unfolded(*official)) {
    mirror_message(
        r_message, message_len, "The piece is unfolded: it is already its own mirror image");
    return 0;
  }

  /* The clone is not in the document yet: plan against a placeholder id. */
  constexpr int placeholder = -1;
  MirrorPlan plan;
  if (with_seams) {
    auto mirror_of = [&](const int pid, const int uid, int &r_pid, int &r_uid) {
      if (pid == piece_id) {
        r_pid = placeholder;
        r_uid = uid;
        return true;
      }
      return BKE_garment_mirror_edge(document, pid, uid, r_pid, r_uid);
    };
    mirror_plan(document, mirror_of, plan);
  }

  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    mirror_message(r_message, message_len, "Garment document failed precheck");
    return 0;
  }
  GarmentDocument *candidate = transaction.candidate;
  GarmentPiece *source = nullptr;
  for (GarmentPiece &iter : candidate->pieces) {
    if (iter.id == piece_id) {
      source = &iter;
    }
  }
  GarmentPiece *clone = source != nullptr ? BKE_garment_piece_add(candidate, clone_object, name) :
                                            nullptr;
  bool ok = clone != nullptr;
  if (ok) {
    clone->quantity = source->quantity;
    clone->face = source->face;
    clone->grain_angle_deg = source->grain_angle_deg;
    clone->body_part = BKE_garment_mirror_part(source->body_part);
    clone->place_flip_x = source->place_flip_x != 0 ? 0 : 1;
    clone->place_flip_y = source->place_flip_y;
    clone->mirror_piece_id = source->id;
    source->mirror_piece_id = clone->id;
    for (const GarmentGeometryRef &ref : source->refs) {
      GarmentGeometryRef *copy = BKE_garment_geometry_ref_add_role(candidate,
                                                                   clone,
                                                                   clone_object,
                                                                   ref.entity_uid,
                                                                   ref.interval_start,
                                                                   ref.interval_end,
                                                                   ref.direction,
                                                                   ref.role);
      ok &= copy != nullptr;
      if (copy != nullptr) {
        copy->flags = ref.flags;
      }
    }
  }
  const int clone_id = ok ? clone->id : 0;
  ok = ok && mirror_write(candidate, plan, placeholder, clone_id);
  if (!ok) {
    BKE_garment_transaction_cancel(&transaction);
    mirror_message(r_message, message_len, "Could not write the clone");
    return 0;
  }
  if (!mirror_commit(transaction, "Clone was not committed", r_message, message_len)) {
    return 0;
  }
  if (r_seams != nullptr) {
    *r_seams = int(plan.seams.size());
  }
  if (r_notches != nullptr) {
    *r_notches = int(plan.notches.size());
  }
  return clone_id;
}

}  // namespace blender
