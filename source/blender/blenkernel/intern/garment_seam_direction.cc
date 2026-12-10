/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Sewing direction. A seam side is one sewing line. Where one interval of the
 * side ends and the next begins, the two pattern points must be the same point
 * or must be sewn together by the ends of seams. Then each junction is carried
 * to the other side by arc length between paired notches, so a sleeve cap top
 * can be checked against the shoulder seam.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

#include "BLI_disjoint_set.hh"
#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_vector.hh"

#include "DNA_garment_types.h"
#include "DNA_sketch_types.h"

#include "BKE_garment.hh"

#include "garment_internal.hh"

namespace blender {

/** Two interval ends on one piece closer than this are one pattern point. */
constexpr double GARMENT_JUNCTION_SAME_MM = 0.01;
constexpr int GARMENT_NOTCH_SEARCH_STEPS = 256;

namespace {

struct JunctionNode {
  int piece_id = 0;
  double2 point = double2(0.0);
};

struct WalkSpan {
  int piece_id = 0;
  int entity_uid = 0;
  /** Entity fractions. The walk goes from #walk_start to #walk_end. */
  double walk_start = 0.0;
  double walk_end = 1.0;
  double length = 0.0;
  int start_node = -1;
  int end_node = -1;
  /** Arc-length fractions of the side where the span starts and ends. */
  double from = 0.0;
  double to = 0.0;
};

struct SideWalk {
  Vector<WalkSpan> spans;
  double length = 0.0;
  /** Notch pair key and its arc-length fraction along the side. */
  Vector<std::pair<int, double>> notches;
  /** Fraction of each junction, one per span boundary. */
  Vector<double> junctions;
};

}  // namespace

static int junction_node(Vector<JunctionNode> &nodes, const int piece_id, const double2 &point)
{
  for (const int i : nodes.index_range()) {
    if (nodes[i].piece_id == piece_id &&
        math::distance(nodes[i].point, point) <= GARMENT_JUNCTION_SAME_MM)
    {
      return i;
    }
  }
  nodes.append({piece_id, point});
  return int(nodes.size()) - 1;
}

/** Arc length from #from to #to on one entity, in either order. */
static bool span_length(const Sketch *sketch, const int uid, const double from, const double to, double &r_length)
{
  return BKE_garment_entity_length(sketch, uid, std::min(from, to), std::max(from, to), &r_length);
}

/** Entity fraction in [lo, hi] nearest to #point. Coarse samples, then a finer pass. */
static double nearest_fraction(const Sketch *sketch, const int uid, const double lo, const double hi, const double2 &point)
{
  auto dist = [&](const double f) {
    double x = 0.0;
    double y = 0.0;
    if (!BKE_garment_net_point(sketch, uid, f, &x, &y)) {
      return 1.0e300;
    }
    return math::distance(double2(x, y), point);
  };
  double best = lo;
  double best_dist = dist(lo);
  for (int step = 1; step <= GARMENT_NOTCH_SEARCH_STEPS; step++) {
    const double f = lo + (hi - lo) * double(step) / double(GARMENT_NOTCH_SEARCH_STEPS);
    const double d = dist(f);
    if (d < best_dist) {
      best_dist = d;
      best = f;
    }
  }
  const double cell = (hi - lo) / double(GARMENT_NOTCH_SEARCH_STEPS);
  const double a = std::max(lo, best - cell);
  const double b = std::min(hi, best + cell);
  for (int step = 0; step <= 64; step++) {
    const double f = a + (b - a) * double(step) / 64.0;
    const double d = dist(f);
    if (d < best_dist) {
      best_dist = d;
      best = f;
    }
  }
  return best;
}

static bool walk_side(const GarmentDocument *document,
                      const ListBaseT<GarmentSeamInterval> &side,
                      Vector<JunctionNode> &nodes,
                      SideWalk &r_walk)
{
  for (const GarmentSeamInterval &interval : side) {
    if ((interval.flags & GARMENT_LINK_INVALID) != 0) {
      return false;
    }
    const Sketch *sketch = garment_bound_sketch(document, interval.piece_id);
    if (sketch == nullptr) {
      return false;
    }
    /* Same order as the chain walk that couples the mesh: forward goes up the fraction. */
    const double lo = std::min(interval.interval_start, interval.interval_end);
    const double hi = std::max(interval.interval_start, interval.interval_end);
    const bool forward = interval.direction != GARMENT_CURVE_DIRECTION_REVERSE;
    WalkSpan span;
    span.piece_id = interval.piece_id;
    span.entity_uid = interval.entity_uid;
    span.walk_start = forward ? lo : hi;
    span.walk_end = forward ? hi : lo;
    if (!span_length(sketch, interval.entity_uid, lo, hi, span.length)) {
      return false;
    }
    double2 start;
    double2 end;
    if (!BKE_garment_net_point(sketch, interval.entity_uid, span.walk_start, &start.x, &start.y) ||
        !BKE_garment_net_point(sketch, interval.entity_uid, span.walk_end, &end.x, &end.y))
    {
      return false;
    }
    span.start_node = junction_node(nodes, interval.piece_id, start);
    span.end_node = junction_node(nodes, interval.piece_id, end);
    r_walk.spans.append(span);
    r_walk.length += span.length;
  }
  if (r_walk.spans.is_empty() || !(r_walk.length > 1.0e-9)) {
    return false;
  }
  double along = 0.0;
  for (const int i : r_walk.spans.index_range()) {
    r_walk.spans[i].from = along / r_walk.length;
    along += r_walk.spans[i].length;
    r_walk.spans[i].to = along / r_walk.length;
    if (i + 1 < r_walk.spans.size()) {
      r_walk.junctions.append(along / r_walk.length);
    }
  }

  /* Notches on this side, keyed like the mesh coupler: the pair id, or the notch id. */
  for (const GarmentNotch &notch : document->notches) {
    if ((notch.flags & GARMENT_LINK_INVALID) != 0) {
      continue;
    }
    const int key = notch.pair_id > 0 ? notch.pair_id : notch.id;
    bool seen = false;
    for (const std::pair<int, double> &known : r_walk.notches) {
      seen = seen || known.first == key;
    }
    if (seen) {
      continue;
    }
    GarmentNotchPlace place;
    if (!BKE_garment_notch_locate(document, &notch, place) || !place.ok) {
      continue;
    }
    double before = 0.0;
    for (const WalkSpan &span : r_walk.spans) {
      if (span.piece_id == notch.piece_id && span.entity_uid == notch.entity_uid) {
        const Sketch *sketch = garment_bound_sketch(document, span.piece_id);
        const double lo = std::min(span.walk_start, span.walk_end);
        const double hi = std::max(span.walk_start, span.walk_end);
        const double f = nearest_fraction(sketch, span.entity_uid, lo, hi, double2(place.x, place.y));
        double part = 0.0;
        if (span_length(sketch, span.entity_uid, span.walk_start, f, part)) {
          r_walk.notches.append({key, (before + part) / r_walk.length});
        }
        break;
      }
      before += span.length;
    }
  }
  return true;
}

/** Carry a fraction of side #from to side #to through the notches both sides share. */
static double map_fraction(const SideWalk &from, const SideWalk &to, const double param)
{
  Vector<double2> knots;
  knots.append(double2(0.0, 0.0));
  for (const std::pair<int, double> &mark : from.notches) {
    for (const std::pair<int, double> &other : to.notches) {
      if (other.first == mark.first) {
        knots.append(double2(mark.second, other.second));
        break;
      }
    }
  }
  knots.append(double2(1.0, 1.0));
  std::sort(knots.begin(), knots.end(), [](const double2 &a, const double2 &b) { return a.x < b.x; });
  for (int i = 0; i + 1 < knots.size(); i++) {
    if (param <= knots[i + 1].x || i + 2 == knots.size()) {
      const double span = knots[i + 1].x - knots[i].x;
      const double t = span > 1.0e-12 ? std::clamp((param - knots[i].x) / span, 0.0, 1.0) : 0.0;
      return knots[i].y + t * (knots[i + 1].y - knots[i].y);
    }
  }
  return param;
}

/** Both sides of every valid seam. False when some side cannot be walked. */
static bool walk_seams(const GarmentDocument *document,
                       Vector<JunctionNode> &nodes,
                       Vector<const GarmentSeam *> &r_seams,
                       Vector<std::array<SideWalk, 2>> &r_walks)
{
  bool all = true;
  for (const GarmentSeam &seam : document->seams) {
    if ((seam.flags & GARMENT_LINK_INVALID) != 0) {
      continue;
    }
    std::array<SideWalk, 2> walk;
    if (!walk_side(document, seam.side_a, nodes, walk[0]) ||
        !walk_side(document, seam.side_b, nodes, walk[1]))
    {
      all = false;
      continue;
    }
    r_seams.append(&seam);
    r_walks.append(std::move(walk));
  }
  return all;
}

bool BKE_garment_seam_junctions(const GarmentDocument *document,
                                Vector<GarmentSeamJunction> &r_junctions)
{
  r_junctions.clear();
  if (document == nullptr) {
    return false;
  }
  Vector<JunctionNode> nodes;
  Vector<const GarmentSeam *> seams;
  Vector<std::array<SideWalk, 2>> walks;
  const bool all = walk_seams(document, nodes, seams, walks);

  /* The ends of a seam sew start to start and end to end. */
  DisjointSet<int> sewn(nodes.size());
  for (const std::array<SideWalk, 2> &walk : walks) {
    sewn.join(walk[0].spans.first().start_node, walk[1].spans.first().start_node);
    sewn.join(walk[0].spans.last().end_node, walk[1].spans.last().end_node);
  }

  for (const int s : seams.index_range()) {
    for (const int side : IndexRange(2)) {
      const SideWalk &walk = walks[s][side];
      const SideWalk &other = walks[s][1 - side];
      for (const int k : walk.junctions.index_range()) {
        const WalkSpan &before = walk.spans[k];
        const WalkSpan &after = walk.spans[k + 1];
        GarmentSeamJunction junction;
        junction.seam_id = seams[s]->id;
        junction.side = side;
        junction.interval = k;
        junction.piece_end = before.piece_id;
        junction.end_x = nodes[before.end_node].point.x;
        junction.end_y = nodes[before.end_node].point.y;
        junction.piece_start = after.piece_id;
        junction.start_x = nodes[after.start_node].point.x;
        junction.start_y = nodes[after.start_node].point.y;
        junction.joined = sewn.in_same_set(before.end_node, after.start_node) ? 1 : 0;
        junction.param = walk.junctions[k];
        junction.mapped_param = map_fraction(walk, other, junction.param);
        double best = -1.0;
        for (const double param : other.junctions) {
          if (best < 0.0 || std::abs(param - junction.mapped_param) < std::abs(best - junction.mapped_param)) {
            best = param;
          }
        }
        if (best >= 0.0) {
          junction.other_param = best;
          junction.offset_mm = (junction.mapped_param - best) * other.length;
        }
        r_junctions.append(junction);
      }
    }
  }
  return all;
}

/* -------------------------------------------------------------------- */
/** \name Fabric face
 * \{ */

constexpr int GARMENT_OUTLINE_STEPS = 64;
/** Probe distance from an edge into the piece, millimetres. */
constexpr double GARMENT_OUTLINE_PROBE_MM = 0.1;
/** Sewn spans must share at least this much of a side before they say anything about faces. */
constexpr double GARMENT_FACE_OVERLAP_MM = 2.0;

using OutlineSegments = Vector<std::array<double2, 2>>;

/** Every drawn curve of the piece except internal, grain, and cut lines. */
static void piece_outline(const GarmentPiece &piece, const Sketch *sketch, OutlineSegments &r_segments)
{
  Vector<int> skip;
  for (const GarmentGeometryRef &ref : piece.refs) {
    if (ref.role == GARMENT_REF_INTERNAL || ref.role == GARMENT_REF_GRAIN || ref.role == GARMENT_REF_CUT) {
      skip.append(ref.entity_uid);
    }
  }
  for (int i = 0; i < sketch->entities_num; i++) {
    const SketchEntity &entity = sketch->entities[i];
    if (entity.type == SKETCH_ENT_POINT || entity.uid <= 0 || skip.contains(entity.uid) ||
        (entity.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_REFERENCE)) != 0)
    {
      continue;
    }
    double2 prev;
    for (int step = 0; step <= GARMENT_OUTLINE_STEPS; step++) {
      double2 point;
      if (!BKE_garment_net_point(
              sketch, entity.uid, double(step) / double(GARMENT_OUTLINE_STEPS), &point.x, &point.y))
      {
        break;
      }
      if (step > 0) {
        r_segments.append({prev, point});
      }
      prev = point;
    }
  }
}

/** Crossing parity, so the drawing direction of the outline does not matter. */
static bool outline_contains(const OutlineSegments &segments, const double2 &point)
{
  bool inside = false;
  for (const std::array<double2, 2> &segment : segments) {
    const double2 &a = segment[0];
    const double2 &b = segment[1];
    if ((a.y > point.y) != (b.y > point.y)) {
      const double x = a.x + (point.y - a.y) * (b.x - a.x) / (b.y - a.y);
      if (point.x < x) {
        inside = !inside;
      }
    }
  }
  return inside;
}

/**
 * +1 when the entity's forward direction runs counter-clockwise around the
 * piece, that is, the piece is on its left. 0 when neither side is inside.
 */
static int entity_turn(const Sketch *sketch, const int uid, const OutlineSegments &outline)
{
  double2 a;
  double2 m;
  double2 b;
  if (!BKE_garment_net_point(sketch, uid, 0.499, &a.x, &a.y) ||
      !BKE_garment_net_point(sketch, uid, 0.5, &m.x, &m.y) ||
      !BKE_garment_net_point(sketch, uid, 0.501, &b.x, &b.y))
  {
    return 0;
  }
  const double2 tangent = b - a;
  const double len = math::length(tangent);
  if (!(len > 1.0e-12)) {
    return 0;
  }
  const double2 left = double2(-tangent.y, tangent.x) / len * GARMENT_OUTLINE_PROBE_MM;
  const bool left_in = outline_contains(outline, m + left);
  const bool right_in = outline_contains(outline, m - left);
  if (left_in == right_in) {
    return 0;
  }
  return left_in ? 1 : -1;
}

namespace {

/** Union-find that also keeps whether an element shows the same face as its root. */
struct FaceSets {
  Vector<int> parent;
  /** 0: same face as the parent. 1: the other face. */
  Vector<int> flip;

  explicit FaceSets(const int size) : parent(size), flip(size, 0)
  {
    for (const int i : parent.index_range()) {
      parent[i] = i;
    }
  }

  int root(const int i, int &r_flip)
  {
    r_flip = 0;
    int at = i;
    while (parent[at] != at) {
      r_flip ^= flip[at];
      at = parent[at];
    }
    return at;
  }

  /** False when #a and #b are already joined with the other answer. */
  bool join(const int a, const int b, const int opposite)
  {
    int flip_a = 0;
    int flip_b = 0;
    const int root_a = root(a, flip_a);
    const int root_b = root(b, flip_b);
    if (root_a == root_b) {
      return (flip_a ^ flip_b) == opposite;
    }
    parent[root_b] = root_a;
    flip[root_b] = flip_a ^ flip_b ^ opposite;
    return true;
  }
};

}  // namespace

bool BKE_garment_piece_faces(const GarmentDocument *document,
                             Vector<GarmentPieceFace> &r_faces,
                             Vector<GarmentFaceConflict> &r_conflicts)
{
  r_faces.clear();
  r_conflicts.clear();
  if (document == nullptr) {
    return false;
  }
  Vector<int> piece_ids;
  Vector<OutlineSegments> outlines;
  for (const GarmentPiece &piece : document->pieces) {
    piece_ids.append(piece.id);
    outlines.append({});
    if (const Sketch *sketch = garment_bound_sketch(document, piece.id)) {
      piece_outline(piece, sketch, outlines.last());
    }
  }
  /* Direction of a walked span around its piece: +1 counter-clockwise, -1 clockwise. */
  auto span_turn = [&](const WalkSpan &span) {
    const int index = piece_ids.first_index_of_try(span.piece_id);
    const Sketch *sketch = garment_bound_sketch(document, span.piece_id);
    if (index < 0 || sketch == nullptr) {
      return 0;
    }
    const int turn = entity_turn(sketch, span.entity_uid, outlines[index]);
    return span.walk_end >= span.walk_start ? turn : -turn;
  };

  Vector<JunctionNode> nodes;
  Vector<const GarmentSeam *> seams;
  Vector<std::array<SideWalk, 2>> walks;
  const bool all = walk_seams(document, nodes, seams, walks);
  FaceSets sets(piece_ids.size());
  for (const int s : seams.index_range()) {
    const SideWalk &side_a = walks[s][0];
    const SideWalk &side_b = walks[s][1];
    for (const WalkSpan &a : side_a.spans) {
      const int turn_a = span_turn(a);
      const double from = map_fraction(side_a, side_b, a.from);
      const double to = map_fraction(side_a, side_b, a.to);
      for (const WalkSpan &b : side_b.spans) {
        const double shared = (std::min(to, b.to) - std::max(from, b.from)) * side_b.length;
        const int turn_b = span_turn(b);
        if (shared < GARMENT_FACE_OVERLAP_MM || turn_a == 0 || turn_b == 0) {
          continue;
        }
        /* Same face out needs opposite turns, so equal turns mean opposite faces. */
        const int opposite = turn_a == turn_b ? 1 : 0;
        const int index_a = piece_ids.first_index_of(a.piece_id);
        const int index_b = piece_ids.first_index_of(b.piece_id);
        if (!sets.join(index_a, index_b, opposite)) {
          r_conflicts.append({seams[s]->id, a.piece_id, b.piece_id});
        }
      }
    }
  }

  for (const int i : piece_ids.index_range()) {
    int flip = 0;
    const int root = sets.root(i, flip);
    GarmentPieceFace face;
    face.piece_id = piece_ids[i];
    /* Report against the group's first piece, not the arbitrary root. */
    for (const int j : piece_ids.index_range()) {
      int flip_j = 0;
      if (sets.root(j, flip_j) == root) {
        face.group_piece_id = piece_ids[j];
        face.face = (flip ^ flip_j) == 0 ? 1 : -1;
        break;
      }
    }
    r_faces.append(face);
  }
  return all;
}

/** \} */

}  // namespace blender
