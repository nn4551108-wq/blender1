/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Following a piece's edges through edits of its sketch, and carrying the
 * document's references, seams and notches with them.
 */

#include <algorithm>
#include <cmath>

#include "MEM_guardedalloc.h"

#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "BLI_string.hh"

#include "DNA_garment_types.h"
#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_remap.hh"
#include "BKE_sketch_geom.hh"

namespace blender {

/** Fractions closer than this are one. */
constexpr double REMAP_EPS = 1.0e-6;

/* -------------------------------------------------------------------- */
/** \name Following edges
 * \{ */

/** Edges an image may land on: drawn curves with a uid. */
static bool remap_candidate(const SketchEntity &e)
{
  return e.uid > 0 && e.type != SKETCH_ENT_POINT &&
         (e.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_DERIVED | SKETCH_ENT_REFERENCE |
                    SKETCH_ENT_HIDDEN)) == 0;
}

static bool remap_curve(const ::Sketch *sketch, const int uid, SketchCurve &r_curve)
{
  if (sketch == nullptr || uid <= 0) {
    return false;
  }
  for (int i = 0; i < sketch->entities_num; i++) {
    if (sketch->entities[i].uid == uid && remap_candidate(sketch->entities[i])) {
      return BKE_sketch_curve_build(sketch, i, r_curve) && r_curve.valid();
    }
  }
  return false;
}

static double2 remap_at(const SketchCurve &curve, const double fraction)
{
  return curve.eval(curve.at_frac(fraction));
}

/** Distance from \a p to the drawn span of \a curve, and the fraction there. */
static double remap_project(const SketchCurve &curve, const double2 &p, double &r_fraction)
{
  double t = 0.0;
  const double distance = BKE_sketch_curve_closest(curve, p, false, &t);
  r_fraction = std::clamp(curve.span_frac(t), 0.0, 1.0);
  return distance;
}

struct RemapCandidate {
  int uid = 0;
  SketchCurve curve;
};

static Vector<RemapCandidate> remap_candidates(const ::Sketch *sketch)
{
  Vector<RemapCandidate> candidates;
  for (int i = 0; sketch != nullptr && i < sketch->entities_num; i++) {
    RemapCandidate candidate;
    candidate.uid = sketch->entities[i].uid;
    if (remap_candidate(sketch->entities[i]) &&
        BKE_sketch_curve_build(sketch, i, candidate.curve) && candidate.curve.valid())
    {
      candidates.append(std::move(candidate));
    }
  }
  return candidates;
}

static bool remap_on_any(const Span<RemapCandidate> candidates, const double2 &p)
{
  for (const RemapCandidate &candidate : candidates) {
    double fraction = 0.0;
    if (remap_project(candidate.curve, p, fraction) <= GARMENT_REMAP_TOL_MM) {
      return true;
    }
  }
  return false;
}

/** The stretches of \a old_curve that \a candidate covers. */
static void remap_images_on(const SketchCurve &old_curve,
                            const RemapCandidate &candidate,
                            Vector<GarmentEdgeImage> &r_images)
{
  Vector<double> cuts = {0.0, 1.0};
  for (const double end : {0.0, 1.0}) {
    double fraction = 0.0;
    if (remap_project(old_curve, remap_at(candidate.curve, end), fraction) <= GARMENT_REMAP_TOL_MM)
    {
      cuts.append(fraction);
    }
  }
  std::sort(cuts.begin(), cuts.end());
  for (int i = 1; i < cuts.size(); i++) {
    const double a = cuts[i - 1];
    const double b = cuts[i];
    if (b - a <= REMAP_EPS) {
      continue;
    }
    double mid = 0.0;
    if (remap_project(candidate.curve, remap_at(old_curve, 0.5 * (a + b)), mid) >
        GARMENT_REMAP_TOL_MM)
    {
      continue;
    }
    GarmentEdgeImage image;
    image.uid = candidate.uid;
    image.old_a = a;
    image.old_b = b;
    remap_project(candidate.curve, remap_at(old_curve, a), image.new_a);
    remap_project(candidate.curve, remap_at(old_curve, b), image.new_b);
    r_images.append(image);
  }
}

void BKE_garment_edges_follow(const ::Sketch *before,
                              const ::Sketch *after,
                              const Span<int> uids,
                              Vector<GarmentEdgeMap> &r_maps)
{
  r_maps.clear();
  const Vector<RemapCandidate> candidates = remap_candidates(after);
  for (const int uid : uids) {
    GarmentEdgeMap map;
    map.old_uid = uid;
    SketchCurve old_curve;
    if (!remap_curve(before, uid, old_curve)) {
      /* Not an edge of the old sketch: nothing to follow, nothing changes. */
      map.same = true;
      r_maps.append(std::move(map));
      continue;
    }
    SketchCurve kept;
    const bool uid_kept = remap_curve(after, uid, kept);
    if (uid_kept) {
      bool unchanged = true;
      for (const double f : {0.0, 0.5, 1.0}) {
        unchanged &= math::distance(remap_at(old_curve, f), remap_at(kept, f)) <=
                     GARMENT_REMAP_TOL_MM;
      }
      /* Moved: none of it lies on the new edges any more, so it went with its points. */
      bool moved = true;
      for (const double f : {0.25, 0.5, 0.75}) {
        moved &= !remap_on_any(candidates, remap_at(old_curve, f));
      }
      if (unchanged || moved) {
        map.same = true;
        r_maps.append(std::move(map));
        continue;
      }
    }
    Vector<GarmentEdgeImage> images;
    for (const RemapCandidate &candidate : candidates) {
      remap_images_on(old_curve, candidate, images);
    }
    /* One new edge per stretch: the one with the old uid, else the first. */
    std::stable_sort(images.begin(), images.end(), [&](const auto &x, const auto &y) {
      if (std::abs(x.old_a - y.old_a) > REMAP_EPS) {
        return x.old_a < y.old_a;
      }
      return (x.uid == uid) > (y.uid == uid);
    });
    double reached = 0.0;
    for (GarmentEdgeImage image : images) {
      if (image.old_b <= reached + REMAP_EPS) {
        continue;
      }
      if (image.old_a < reached - REMAP_EPS) {
        /* Overlaps the stretch already taken: keep only what is past it. */
        const double scale = (image.new_b - image.new_a) / (image.old_b - image.old_a);
        image.new_a += (reached - image.old_a) * scale;
        image.old_a = reached;
      }
      map.images.append(image);
      reached = image.old_b;
    }
    r_maps.append(std::move(map));
  }
}

/** The fraction on an image's new edge of old fraction \a x, and back. */
static double remap_forward(const GarmentEdgeImage &image, const double x)
{
  const double span = image.old_b - image.old_a;
  return span > REMAP_EPS ? image.new_a + (x - image.old_a) * (image.new_b - image.new_a) / span :
                            image.new_a;
}

static double remap_back(const GarmentEdgeImage &image, const double y)
{
  const double span = image.new_b - image.new_a;
  return std::abs(span) > REMAP_EPS ?
             image.old_a + (y - image.new_a) * (image.old_b - image.old_a) / span :
             image.old_a;
}

void BKE_garment_edges_follow_steps(const Span<const ::Sketch *> steps,
                                    const Span<int> uids,
                                    Vector<GarmentEdgeMap> &r_maps)
{
  r_maps.clear();
  for (const int uid : uids) {
    GarmentEdgeMap map;
    map.old_uid = uid;
    map.same = true;
    GarmentEdgeImage whole;
    whole.uid = uid;
    map.images.append(whole);
    r_maps.append(std::move(map));
  }
  for (int step = 1; step < steps.size(); step++) {
    Set<int> current;
    for (const GarmentEdgeMap &map : r_maps) {
      for (const GarmentEdgeImage &image : map.images) {
        current.add(image.uid);
      }
    }
    const Vector<int> followed(current.begin(), current.end());
    Vector<GarmentEdgeMap> step_maps;
    BKE_garment_edges_follow(steps[step - 1], steps[step], followed, step_maps);
    Map<int, const GarmentEdgeMap *> by_uid;
    for (const GarmentEdgeMap &step_map : step_maps) {
      by_uid.add(step_map.old_uid, &step_map);
    }
    for (GarmentEdgeMap &map : r_maps) {
      Vector<GarmentEdgeImage> composed;
      for (const GarmentEdgeImage &first : map.images) {
        const GarmentEdgeMap *second = by_uid.lookup_default(first.uid, nullptr);
        if (second == nullptr || second->same) {
          composed.append(first);
          continue;
        }
        map.same = false;
        const double lo_first = std::min(first.new_a, first.new_b);
        const double hi_first = std::max(first.new_a, first.new_b);
        for (const GarmentEdgeImage &next : second->images) {
          const double lo = std::max(lo_first, next.old_a);
          const double hi = std::min(hi_first, next.old_b);
          if (hi - lo <= REMAP_EPS) {
            continue;
          }
          GarmentEdgeImage image;
          image.uid = next.uid;
          double x_lo = remap_back(first, lo);
          double x_hi = remap_back(first, hi);
          double y_lo = remap_forward(next, lo);
          double y_hi = remap_forward(next, hi);
          if (x_lo > x_hi) {
            std::swap(x_lo, x_hi);
            std::swap(y_lo, y_hi);
          }
          image.old_a = x_lo;
          image.old_b = x_hi;
          image.new_a = y_lo;
          image.new_b = y_hi;
          composed.append(image);
        }
      }
      std::sort(composed.begin(), composed.end(), [](const auto &x, const auto &y) {
        return x.old_a < y.old_a;
      });
      map.images = std::move(composed);
    }
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Carrying the document
 * \{ */

static const GarmentEdgeMap *remap_find(const Span<GarmentEdgeMap> maps, const int uid)
{
  for (const GarmentEdgeMap &map : maps) {
    if (map.old_uid == uid) {
      return &map;
    }
  }
  return nullptr;
}

/** Whether an edge stays exactly as it was. */
static bool remap_unchanged(const GarmentEdgeMap *map)
{
  return map == nullptr ||
         (map->same && map->images.size() == 1 && map->images[0].uid == map->old_uid);
}

/** A directed interval carried onto new edges, in walk order. */
struct RemapPart {
  int uid = 0;
  double start = 0.0;
  double end = 1.0;
  int direction = GARMENT_CURVE_DIRECTION_FORWARD;
};

/**
 * Carry the interval [\a start, \a end] of an old edge, walked in \a direction, through \a map.
 * Returns the parts in walk order and whether they cover it all.
 */
static bool remap_interval(const GarmentEdgeMap &map,
                           const double start,
                           const double end,
                           const int direction,
                           Vector<RemapPart> &r_parts)
{
  r_parts.clear();
  const double lo = std::min(start, end);
  const double hi = std::max(start, end);
  double reached = lo;
  bool covered = true;
  for (const GarmentEdgeImage &image : map.images) {
    const double a = std::max(lo, image.old_a);
    const double b = std::min(hi, image.old_b);
    if (b - a <= REMAP_EPS) {
      continue;
    }
    covered &= a <= reached + 1.0e-4;
    reached = std::max(reached, b);
    RemapPart part;
    part.uid = image.uid;
    const double ya = remap_forward(image, a);
    const double yb = remap_forward(image, b);
    part.start = std::clamp(std::min(ya, yb), 0.0, 1.0);
    part.end = std::clamp(std::max(ya, yb), 0.0, 1.0);
    const bool flipped = yb < ya;
    part.direction = flipped ? -direction : direction;
    r_parts.append(part);
  }
  covered &= reached >= hi - 1.0e-4 && !r_parts.is_empty();
  if (direction == GARMENT_CURVE_DIRECTION_REVERSE) {
    std::reverse(r_parts.begin(), r_parts.end());
  }
  return covered;
}

static void remap_dangling(GarmentDocument *document,
                           const int piece_id,
                           const int uid,
                           const double start,
                           const double end,
                           const char *message)
{
  BKE_garment_diagnostic_add(document,
                             GARMENT_DIAG_DANGLING_REFERENCE,
                             GARMENT_DIAG_ERROR,
                             piece_id,
                             uid,
                             start,
                             end,
                             message);
}

static void remap_message(char *r_message, const size_t message_len, const char *text)
{
  if (r_message != nullptr && message_len > 0) {
    BLI_strncpy(r_message, text, message_len);
  }
}

static double remap_length(const ::Sketch *sketch, const int uid, const double a, const double b)
{
  double length = 0.0;
  return BKE_garment_entity_length(sketch, uid, std::min(a, b), std::max(a, b), &length) ? length :
                                                                                           0.0;
}

/** Rewrite the references of \a piece through \a maps. */
static void remap_refs(GarmentDocument *candidate,
                       GarmentPiece &piece,
                       const Span<GarmentEdgeMap> maps)
{
  Vector<GarmentGeometryRef *> refs;
  for (GarmentGeometryRef &ref : piece.refs) {
    refs.append(&ref);
  }
  piece.refs.clear_no_delete();
  for (GarmentGeometryRef *ref : refs) {
    const GarmentEdgeMap *map = remap_find(maps, ref->entity_uid);
    if (remap_unchanged(map) || (ref->flags & GARMENT_LINK_INVALID) != 0) {
      BLI_addtail(&piece.refs, ref);
      continue;
    }
    Vector<RemapPart> parts;
    remap_interval(*map, ref->interval_start, ref->interval_end, ref->direction, parts);
    if (parts.is_empty()) {
      ref->flags |= GARMENT_LINK_INVALID;
      remap_dangling(candidate,
                     piece.id,
                     ref->entity_uid,
                     ref->interval_start,
                     ref->interval_end,
                     "The edge was removed from the sketch");
      BLI_addtail(&piece.refs, ref);
      continue;
    }
    for (const RemapPart &part : parts) {
      GarmentGeometryRef *next = MEM_new<GarmentGeometryRef>(__func__);
      *next = *ref;
      next->next = nullptr;
      next->prev = nullptr;
      next->entity_uid = part.uid;
      next->interval_start = part.start;
      next->interval_end = part.end;
      next->direction = part.direction;
      BLI_addtail(&piece.refs, next);
    }
    MEM_delete(ref);
  }
  /* The same new edge may now be referenced twice, by the pieces of two old edges it joined. */
  Set<std::pair<int, int>> seen;
  for (GarmentGeometryRef *ref = piece.refs.first(); ref != nullptr;) {
    GarmentGeometryRef *next = ref->next;
    if ((ref->flags & GARMENT_LINK_INVALID) == 0 && !seen.add({ref->entity_uid, ref->role})) {
      BLI_remlink(&piece.refs, ref);
      MEM_delete(ref);
    }
    ref = next;
  }
}

/**
 * Close the outline where an edit left it open: from each loose end of the outer edges, find the
 * shortest path of unreferenced edges of \a after to another loose end, and reference those edges
 * as outer. A segment redrawn as several edges closes the outline again; an internal line, which
 * ends inside the piece, is not taken.
 */
static int remap_close_outline(GarmentDocument *candidate,
                               GarmentPiece &piece,
                               const ::Sketch *after)
{
  struct Edge {
    int uid = 0;
    double2 a;
    double2 b;
  };
  auto near = [](const double2 &p, const double2 &q) {
    return math::distance(p, q) <= GARMENT_REMAP_TOL_MM;
  };
  int added = 0;
  for (int round = 0; round < 8; round++) {
    Vector<double2> points;
    Set<int> referenced;
    for (const GarmentGeometryRef &ref : piece.refs) {
      referenced.add(ref.entity_uid);
      double2 p0;
      double2 p1;
      if (ref.role == GARMENT_REF_OUTER && (ref.flags & GARMENT_LINK_INVALID) == 0 &&
          BKE_garment_net_point(after, ref.entity_uid, ref.interval_start, &p0.x, &p0.y) &&
          BKE_garment_net_point(after, ref.entity_uid, ref.interval_end, &p1.x, &p1.y))
      {
        points.append(p0);
        points.append(p1);
      }
    }
    /* Loose ends: outline points met by only one outer edge. */
    Vector<double2> loose;
    for (const double2 &p : points) {
      int meets = 0;
      for (const double2 &q : points) {
        meets += near(p, q) ? 1 : 0;
      }
      if (meets == 1) {
        loose.append(p);
      }
    }
    if (loose.size() < 2) {
      break;
    }
    Vector<Edge> free_edges;
    for (int i = 0; after != nullptr && i < after->entities_num; i++) {
      const SketchEntity &e = after->entities[i];
      Edge edge;
      edge.uid = e.uid;
      if (remap_candidate(e) && !referenced.contains(e.uid) &&
          BKE_garment_net_point(after, e.uid, 0.0, &edge.a.x, &edge.a.y) &&
          BKE_garment_net_point(after, e.uid, 1.0, &edge.b.x, &edge.b.y))
      {
        free_edges.append(edge);
      }
    }
    /* Breadth first from the first loose end, over free edges, to any other loose end. */
    struct Visit {
      double2 at;
      int from = -1;
      int edge = -1;
    };
    Vector<Visit> visits = {{loose[0], -1, -1}};
    Vector<bool> used(free_edges.size(), false);
    int found = -1;
    for (int head = 0; head < visits.size() && found < 0; head++) {
      const double2 at = visits[head].at;
      if (head > 0) {
        for (int k = 1; k < loose.size(); k++) {
          if (near(at, loose[k])) {
            found = head;
          }
        }
        if (found >= 0) {
          break;
        }
      }
      for (const int e : free_edges.index_range()) {
        if (used[e]) {
          continue;
        }
        const Edge &edge = free_edges[e];
        if (near(at, edge.a) || near(at, edge.b)) {
          used[e] = true;
          visits.append({near(at, edge.a) ? edge.b : edge.a, head, e});
        }
      }
    }
    if (found < 0) {
      break;
    }
    for (int v = found; v > 0; v = visits[v].from) {
      if (BKE_garment_geometry_ref_add_role(candidate,
                                            &piece,
                                            piece.sketch_object,
                                            free_edges[visits[v].edge].uid,
                                            0.0,
                                            1.0,
                                            GARMENT_CURVE_DIRECTION_FORWARD,
                                            GARMENT_REF_OUTER) != nullptr)
      {
        added++;
      }
    }
  }
  return added;
}

/** Rewrite the seam spans of \a piece_id through \a maps. */
static void remap_seams(GarmentDocument *candidate,
                        const int piece_id,
                        const Span<GarmentEdgeMap> maps,
                        GarmentRemapReport &r_report)
{
  for (GarmentSeam &seam : candidate->seams) {
    for (ListBaseT<GarmentSeamInterval> *side : {&seam.side_a, &seam.side_b}) {
      Vector<GarmentSeamInterval *> intervals;
      for (GarmentSeamInterval &interval : *side) {
        intervals.append(&interval);
      }
      side->clear_no_delete();
      for (GarmentSeamInterval *interval : intervals) {
        const GarmentEdgeMap *map = interval->piece_id == piece_id ?
                                        remap_find(maps, interval->entity_uid) :
                                        nullptr;
        if (remap_unchanged(map) || (interval->flags & GARMENT_LINK_INVALID) != 0) {
          BLI_addtail(side, interval);
          continue;
        }
        Vector<RemapPart> parts;
        if (!remap_interval(*map,
                            interval->interval_start,
                            interval->interval_end,
                            interval->direction,
                            parts))
        {
          interval->flags |= GARMENT_LINK_INVALID;
          seam.flags |= GARMENT_LINK_INVALID;
          remap_dangling(candidate,
                         piece_id,
                         interval->entity_uid,
                         interval->interval_start,
                         interval->interval_end,
                         "A sewn stretch is no longer all on the pattern's edges");
          r_report.spans_lost++;
          BLI_addtail(side, interval);
          continue;
        }
        for (const RemapPart &part : parts) {
          GarmentSeamInterval *next = MEM_new<GarmentSeamInterval>(__func__);
          *next = *interval;
          next->next = nullptr;
          next->prev = nullptr;
          next->entity_uid = part.uid;
          next->interval_start = part.start;
          next->interval_end = part.end;
          next->direction = part.direction;
          BLI_addtail(side, next);
        }
        r_report.spans_moved++;
        MEM_delete(interval);
      }
    }
  }
}

/** Move the notches of \a piece_id through \a maps, each from the same end as before. */
static void remap_notches(GarmentDocument *candidate,
                          const int piece_id,
                          const Span<GarmentEdgeMap> maps,
                          const ::Sketch *before,
                          const ::Sketch *after,
                          GarmentRemapReport &r_report)
{
  for (GarmentNotch &notch : candidate->notches) {
    const GarmentEdgeMap *map = notch.piece_id == piece_id ? remap_find(maps, notch.entity_uid) :
                                                             nullptr;
    if (remap_unchanged(map) || (notch.flags & GARMENT_LINK_INVALID) != 0 ||
        notch.anchor == GARMENT_ANCHOR_FEATURE)
    {
      continue;
    }
    const bool reverse = notch.direction == GARMENT_CURVE_DIRECTION_REVERSE;
    /* Where it is, as an entity fraction of the old edge: the arc length from the end it is
     * measured from, as #BKE_garment_notch_locate reads it. */
    const double start = reverse ? notch.interval_end : notch.interval_start;
    const double end = reverse ? notch.interval_start : notch.interval_end;
    const double old_length = remap_length(before, notch.entity_uid, start, end);
    const double walked = notch.anchor == GARMENT_ANCHOR_DISTANCE ? notch.distance_mm :
                                                                    notch.ratio * old_length;
    double x = -1.0;
    if (!(old_length > REMAP_EPS) ||
        !BKE_garment_entity_fraction_at_length(
            before, notch.entity_uid, start, end, std::clamp(walked, 0.0, old_length), &x))
    {
      x = -1.0;
    }
    const GarmentEdgeImage *home = nullptr;
    for (const GarmentEdgeImage &image : map->images) {
      if (x >= image.old_a - REMAP_EPS && x <= image.old_b + REMAP_EPS) {
        home = &image;
        break;
      }
    }
    if (home == nullptr || x < -REMAP_EPS || x > 1.0 + REMAP_EPS) {
      notch.flags |= GARMENT_LINK_INVALID;
      remap_dangling(candidate,
                     piece_id,
                     notch.entity_uid,
                     notch.interval_start,
                     notch.interval_end,
                     "The notch's edge was removed from the sketch");
      r_report.notches_lost++;
      continue;
    }
    const double y = std::clamp(remap_forward(*home, x), 0.0, 1.0);
    const bool flipped = home->new_b < home->new_a;
    /* Measured from the same end of the cloth as before, over the whole new edge. */
    const bool from_end = reverse != flipped;
    const double new_length = remap_length(after, home->uid, 0.0, 1.0);
    const double new_walked = from_end ? remap_length(after, home->uid, y, 1.0) :
                                         remap_length(after, home->uid, 0.0, y);
    notch.entity_uid = home->uid;
    notch.direction = from_end ? GARMENT_CURVE_DIRECTION_REVERSE : GARMENT_CURVE_DIRECTION_FORWARD;
    notch.interval_start = 0.0;
    notch.interval_end = 1.0;
    if (notch.anchor == GARMENT_ANCHOR_RATIO) {
      notch.ratio = new_length > REMAP_EPS ? new_walked / new_length : 0.0;
    }
    else {
      notch.distance_mm = new_walked;
    }
    r_report.notches_moved++;
  }
}

/** Allowances follow an edge that went whole onto one new edge; others are marked invalid. */
static void remap_allowances(GarmentDocument *candidate,
                             const int piece_id,
                             const Span<GarmentEdgeMap> maps)
{
  for (GarmentAllowance &allowance : candidate->allowances) {
    const GarmentEdgeMap *map = allowance.piece_id == piece_id ?
                                    remap_find(maps, allowance.entity_uid) :
                                    nullptr;
    if (remap_unchanged(map) || (allowance.flags & GARMENT_LINK_INVALID) != 0) {
      continue;
    }
    Vector<RemapPart> parts;
    if (remap_interval(
            *map, allowance.interval_start, allowance.interval_end, allowance.direction, parts) &&
        parts.size() == 1)
    {
      allowance.entity_uid = parts[0].uid;
      allowance.interval_start = parts[0].start;
      allowance.interval_end = parts[0].end;
      allowance.direction = parts[0].direction;
      continue;
    }
    allowance.flags |= GARMENT_LINK_INVALID;
    remap_dangling(candidate,
                   piece_id,
                   allowance.entity_uid,
                   allowance.interval_start,
                   allowance.interval_end,
                   "A seam allowance's edge was split or removed");
  }
}

void BKE_garment_piece_remap_candidate(GarmentDocument *candidate,
                                       const int piece_id,
                                       const Span<GarmentEdgeMap> maps,
                                       const ::Sketch *before,
                                       const ::Sketch *after,
                                       GarmentRemapReport &r_report)
{
  r_report = GarmentRemapReport();
  int twin_id = 0;
  for (const GarmentPiece &piece : candidate->pieces) {
    twin_id = piece.id == piece_id ? piece.mirror_piece_id : twin_id;
  }
  for (const GarmentEdgeMap &map : maps) {
    if (!remap_unchanged(&map)) {
      (map.images.is_empty() ? r_report.gone_edges : r_report.moved_edges)++;
    }
  }
  for (GarmentPiece &piece : candidate->pieces) {
    if (piece.id != piece_id && (twin_id == 0 || piece.id != twin_id)) {
      continue;
    }
    remap_refs(candidate, piece, maps);
    r_report.refs_added += remap_close_outline(candidate, piece, after);
    remap_seams(candidate, piece.id, maps, r_report);
    remap_notches(candidate, piece.id, maps, before, after, r_report);
    remap_allowances(candidate, piece.id, maps);
  }
}

bool BKE_garment_piece_remap(GarmentDocument *document,
                             const int piece_id,
                             const Span<GarmentEdgeMap> maps,
                             const ::Sketch *before,
                             const ::Sketch *after,
                             GarmentRemapReport &r_report,
                             char *r_message,
                             const size_t message_len)
{
  r_report = GarmentRemapReport();
  remap_message(r_message, message_len, "");
  const GarmentPiece *official = nullptr;
  if (document != nullptr) {
    for (const GarmentPiece &piece : document->pieces) {
      official = piece.id == piece_id ? &piece : official;
    }
  }
  if (official == nullptr) {
    remap_message(r_message, message_len, "Piece does not exist");
    return false;
  }
  for (const GarmentEdgeMap &map : maps) {
    if (!remap_unchanged(&map)) {
      (map.images.is_empty() ? r_report.gone_edges : r_report.moved_edges)++;
    }
  }
  if (r_report.moved_edges == 0 && r_report.gone_edges == 0) {
    return true;
  }
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    remap_message(r_message, message_len, "Garment document failed precheck");
    return false;
  }
  GarmentDocument *candidate = transaction.candidate;
  BKE_garment_piece_remap_candidate(candidate, piece_id, maps, before, after, r_report);
  BKE_garment_cache_clear(candidate);
  char message[256] = {};
  if (BKE_garment_transaction_commit(&transaction, message, sizeof(message)) != GARMENT_TXN_OK) {
    remap_message(
        r_message, message_len, message[0] != '\0' ? message : "The remap was not committed");
    return false;
  }
  return true;
}

/** \} */

}  // namespace blender
