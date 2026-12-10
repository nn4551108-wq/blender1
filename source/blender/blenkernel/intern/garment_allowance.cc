/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Seam allowances: edits on a document, and the cut line they make. The cut line follows the
 * piece's outline walk: every edge is sampled and offset out of the piece by its own width,
 * convex corners are joined as their corner says, and the outer boundary of that loop together
 * with the net is the cut line. Where an allowance is wider than a bay is deep, the loop
 * crosses itself; the union keeps only its outside.
 */

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

#include "MEM_guardedalloc.h"

#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"

#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_allowance.hh"
#include "BKE_garment_mirror.hh"
#include "BKE_garment_sew.hh"
#include "BKE_sketch_geom.hh"

#include "GEO_garment_offset.hh"

#include "garment_internal.hh"

#include "clipper2/clipper.h"

namespace blender {

/** Curved edges are sampled at least this often, in millimetres of arc. */
constexpr double CUT_STEP_MM = 1.0;
constexpr int CUT_SAMPLES_MIN = 16;
constexpr int CUT_SAMPLES_MAX = 4096;
/** Decimal places the union keeps: a micrometre is well under any cutting tolerance. */
constexpr int CUT_PRECISION = 6;
/** Cut points closer than this are one. */
constexpr double CUT_MERGE_MM = 1.0e-4;

static const GarmentPiece *allowance_piece(const GarmentDocument *document, const int piece_id)
{
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.id == piece_id) {
      return &piece;
    }
  }
  return nullptr;
}

static void allowance_message(char *r_message, const size_t message_len, const char *text)
{
  if (r_message != nullptr && message_len > 0) {
    BLI_strncpy(r_message, text, message_len);
  }
}

/** The corner as the neighbour across it sees it. */
static int allowance_corner_flip(const int corner)
{
  switch (corner) {
    case GARMENT_CORNER_RIGHT_SELF:
      return GARMENT_CORNER_RIGHT_OTHER;
    case GARMENT_CORNER_RIGHT_OTHER:
      return GARMENT_CORNER_RIGHT_SELF;
    case GARMENT_CORNER_MIRROR_SELF:
      return GARMENT_CORNER_MIRROR_OTHER;
    case GARMENT_CORNER_MIRROR_OTHER:
      return GARMENT_CORNER_MIRROR_SELF;
    case GARMENT_CORNER_CONCAVE:
      return GARMENT_CORNER_MITER;
    default:
      return corner;
  }
}

/** What an edge's allowance or hem record says, in the record's own direction. */
struct EdgeRecord {
  bool found = false;
  int direction = GARMENT_CURVE_DIRECTION_FORWARD;
  double width_start = 0.0;
  double width_end = 0.0;
  int corner_start = GARMENT_CORNER_MITER;
  int corner_end = GARMENT_CORNER_MITER;

  /** Seen along a walk that runs \a walk_dir over the entity. */
  void along(const int walk_dir, double &r_ws, double &r_we, int &r_cs, int &r_ce) const
  {
    const bool same = direction == walk_dir;
    r_ws = same ? width_start : width_end;
    r_we = same ? width_end : width_start;
    r_cs = same ? corner_start : corner_end;
    r_ce = same ? corner_end : corner_start;
  }
};

/** A hem wins over an allowance on the same edge: the fold is what is cut. */
static EdgeRecord allowance_record(const GarmentDocument *document,
                                   const int piece_id,
                                   const int entity_uid)
{
  EdgeRecord record;
  for (const GarmentHem &hem : document->hems) {
    if (hem.piece_id == piece_id && hem.entity_uid == entity_uid &&
        (hem.flags & GARMENT_LINK_INVALID) == 0)
    {
      record.found = true;
      record.direction = hem.direction;
      record.width_start = record.width_end = hem.fold_depth_mm;
      record.corner_start = hem.corner_start;
      record.corner_end = hem.corner_end;
      return record;
    }
  }
  for (const GarmentAllowance &allowance : document->allowances) {
    if (allowance.piece_id == piece_id && allowance.entity_uid == entity_uid &&
        (allowance.flags & GARMENT_LINK_INVALID) == 0)
    {
      record.found = true;
      record.direction = allowance.direction;
      record.width_start = allowance.width_start;
      record.width_end = allowance.width_end;
      record.corner_start = allowance.corner_start;
      record.corner_end = allowance.corner_end;
      return record;
    }
  }
  return record;
}

static bool allowance_curve(const Sketch *sketch, const int entity_uid, SketchCurve &r_curve)
{
  if (sketch == nullptr || entity_uid <= 0) {
    return false;
  }
  for (int i = 0; i < sketch->entities_num; i++) {
    if (sketch->entities[i].uid == entity_uid) {
      return BKE_sketch_curve_build(sketch, i, r_curve) && r_curve.valid();
    }
  }
  return false;
}

/* -------------------------------------------------------------------- */
/** \name Cut line
 * \{ */

/** One outline edge, sampled along the walk. */
struct CutEdge {
  int entity_uid = 0;
  bool line = false;
  Vector<double2> net;
  /** Unit normals out of the piece, right of the walk. */
  Vector<double2> normal;
  /** Arc length from the edge's start. */
  Vector<double> s;
  double ws = 0.0;
  double we = 0.0;
  int cs = GARMENT_CORNER_MITER;
  int ce = GARMENT_CORNER_MITER;
  bool has_record = false;

  double2 dir_start() const
  {
    return double2(-normal.first().y, normal.first().x);
  }
  double2 dir_end() const
  {
    return double2(-normal.last().y, normal.last().x);
  }
  double width(const int i) const
  {
    const double length = s.last();
    return length > 1.0e-12 ? ws + (we - ws) * (s[i] / length) : ws;
  }
  double2 offset(const int i) const
  {
    return net[i] + normal[i] * width(i);
  }
  /** Direction of the cut line at the start or the end: off the seam line's when the width
   * changes along the edge. */
  double2 cut_dir(const bool end) const
  {
    if (line) {
      const int last = int(net.size()) - 1;
      const double2 step = end ? offset(last) - offset(last - 1) : offset(1) - offset(0);
      if (math::length(step) > 1.0e-9) {
        return math::normalize(step);
      }
    }
    /* On a curve the seam line's tangent, leaned out by how fast the width grows; the chord of
     * the first sample would be off by the curve's turn over it. */
    const double length = s.last();
    const double slope = length > 1.0e-12 ? (we - ws) / length : 0.0;
    return math::normalize(end ? dir_end() + normal.last() * slope :
                                 dir_start() + normal.first() * slope);
  }
};

static bool cut_sample(const SketchCurve &curve,
                       const GarmentSeamSpan &span,
                       const int samples,
                       CutEdge &r_edge)
{
  /* A clockwise arc runs its parameter down from its start: its derivative points backwards. */
  const bool backwards = curve.at_frac(1.0) < curve.at_frac(0.0);
  const bool reverse = span.direction == GARMENT_CURVE_DIRECTION_REVERSE;
  const int n = r_edge.line ? 1 : samples;
  r_edge.net.clear();
  r_edge.normal.clear();
  r_edge.s.clear();
  double s = 0.0;
  for (int i = 0; i <= n; i++) {
    const double f = double(i) / double(n);
    const double along = reverse ? 1.0 - f : f;
    const double fraction = span.interval_start +
                            along * (span.interval_end - span.interval_start);
    const double t = curve.at_frac(fraction);
    double2 p;
    double2 d1;
    double2 d2;
    curve.derivs(t, p, d1, d2);
    /* The tangent toward a growing span fraction. */
    double2 forward = backwards ? -d1 : d1;
    if (!(math::length(forward) > 1.0e-12)) {
      /* A cusp or a degenerate end: the tangent from a little step along. */
      const double step = fraction < 0.5 ? 1.0e-4 : -1.0e-4;
      forward = (curve.eval(curve.at_frac(std::clamp(fraction + step, 0.0, 1.0))) - p) *
                (step > 0.0 ? 1.0 : -1.0);
      if (!(math::length(forward) > 1.0e-15)) {
        return false;
      }
    }
    double2 tangent = math::normalize(forward);
    if (reverse) {
      tangent = -tangent;
    }
    if (i > 0) {
      s += math::distance(r_edge.net.last(), p);
    }
    r_edge.net.append(p);
    r_edge.normal.append(double2(tangent.y, -tangent.x));
    r_edge.s.append(s);
  }
  return s > 1.0e-9;
}

/** Largest distance of the offset at odd samples from the chord of their neighbours. */
static double cut_chord_error(const CutEdge &edge)
{
  double worst = 0.0;
  for (int i = 1; i + 1 < edge.net.size(); i += 2) {
    const double2 a = edge.offset(i - 1);
    const double2 b = edge.offset(i + 1);
    const double2 p = edge.offset(i);
    const double2 ab = b - a;
    const double len2 = math::dot(ab, ab);
    const double t = len2 > 1.0e-20 ? std::clamp(math::dot(p - a, ab) / len2, 0.0, 1.0) : 0.0;
    worst = std::max(worst, math::distance(p, a + ab * t));
  }
  /* The polyline keeps every sample, so its own error is about a quarter of this. */
  return 0.25 * worst;
}

static bool cut_lines_meet(const double2 &p,
                           const double2 &r,
                           const double2 &q,
                           const double2 &s,
                           double2 &r_hit,
                           double *r_t = nullptr)
{
  const double den = r.x * s.y - r.y * s.x;
  if (std::abs(den) < 1.0e-12) {
    return false;
  }
  const double2 qp = q - p;
  const double t = (qp.x * s.y - qp.y * s.x) / den;
  r_hit = p + r * t;
  if (r_t != nullptr) {
    *r_t = t;
  }
  return std::isfinite(r_hit.x) && std::isfinite(r_hit.y);
}

static double2 cut_reflect(const double2 &v, const double2 &axis)
{
  return axis * (2.0 * math::dot(v, axis)) - v;
}

/** How the corner between incoming \a a and outgoing \a b is joined. */
enum class CutJoin { Miter, Bevel, RightA, RightB, MirrorA, MirrorB };

static CutJoin cut_join(const CutEdge &a, const CutEdge &b)
{
  /* The incoming edge's record wins; both are written alike by #BKE_garment_allowance_set. */
  int corner = GARMENT_CORNER_MITER;
  if (a.has_record) {
    corner = a.ce;
  }
  else if (b.has_record) {
    corner = allowance_corner_flip(b.cs);
  }
  switch (corner) {
    case GARMENT_CORNER_SQUARE:
      return CutJoin::Bevel;
    case GARMENT_CORNER_RIGHT_SELF:
      return CutJoin::RightA;
    case GARMENT_CORNER_RIGHT_OTHER:
      return CutJoin::RightB;
    case GARMENT_CORNER_MIRROR_SELF:
      return CutJoin::MirrorA;
    case GARMENT_CORNER_MIRROR_OTHER:
      return CutJoin::MirrorB;
    default:
      return CutJoin::Miter;
  }
}

/**
 * Points between the end of \a a's offset and the start of \a b's at their shared vertex.
 * Concave and straight-through corners get none: where the offsets overlap, the union cuts
 * them back to their crossing.
 */
static void cut_corner(const CutEdge &a, const CutEdge &b, Vector<double2> &r_points)
{
  const double2 v = a.net.last();
  const double2 da = a.dir_end();
  const double2 db = b.dir_start();
  const double2 na = a.normal.last();
  const double2 nb = b.normal.first();
  const double wa = a.we;
  const double wb = b.ws;
  const double2 pa = a.offset(int(a.net.size()) - 1);
  const double2 pb = b.offset(0);
  if (da.x * db.y - da.y * db.x <= 1.0e-9 || (wa <= 0.0 && wb <= 0.0)) {
    return;
  }
  /* Seam lines run along da and db through v; cut lines along ta and tb through pa and pb. */
  const double2 ta = a.cut_dir(true);
  const double2 tb = b.cut_dir(false);
  double2 hit;
  const bool met = cut_lines_meet(pa, ta, pb, tb, hit);
  auto miter = [&]() {
    if (met) {
      r_points.append(hit);
    }
  };
  const CutJoin join = cut_join(a, b);
  double2 p;
  double2 q;
  double t = 0.0;
  switch (join) {
    case CutJoin::Miter:
      miter();
      return;
    case CutJoin::Bevel:
      if (met && math::distance(hit, v) <= std::sqrt(2.0) * std::max(wa, wb) + 1.0e-7) {
        r_points.append(hit);
      }
      return;
    case CutJoin::RightA:
    case CutJoin::MirrorA: {
      /* Where b's cut line crosses a's seam line, beyond the corner; from there square to a's
       * seam line, or along b's cut line folded over it, out to a's cut line. */
      const double2 across = join == CutJoin::RightA ? na : cut_reflect(tb, da);
      if (!cut_lines_meet(v, da, pb, tb, p, &t) || t < -1.0e-9 ||
          !cut_lines_meet(p, across, pa, ta, q))
      {
        miter();
        return;
      }
      r_points.append(q);
      r_points.append(p);
      return;
    }
    case CutJoin::RightB:
    case CutJoin::MirrorB: {
      /* Where a's cut line crosses b's seam line, before the corner, then out to b's. */
      const double2 across = join == CutJoin::RightB ? nb : cut_reflect(ta, db);
      if (!cut_lines_meet(v, db, pa, ta, p, &t) || t > 1.0e-9 ||
          !cut_lines_meet(p, across, pb, tb, q))
      {
        miter();
        return;
      }
      r_points.append(p);
      r_points.append(q);
      return;
    }
  }
}

static void cut_fail(GarmentDocument *document,
                     const int piece_id,
                     const int code,
                     const int entity_uid,
                     const double2 &loc,
                     const double error,
                     GarmentCutLine &r_cut,
                     Vector<double2> &r_points,
                     const bool write_diagnostic)
{
  r_points.clear();
  r_cut.ok = 0;
  r_cut.piece_id = piece_id;
  r_cut.code = code;
  r_cut.entity_uid = entity_uid;
  r_cut.loc_x = loc.x;
  r_cut.loc_y = loc.y;
  r_cut.error = error;
  if (write_diagnostic && document != nullptr) {
    const char *message = code == GARMENT_DIAG_OFFSET_TOLERANCE ?
                              "Spline offset exceeded the published tolerance" :
                          code == GARMENT_DIAG_SELF_INTERSECTION ? "Cut line intersects itself" :
                                                                   "Cut line could not be derived";
    GarmentDiagnostic *diag = BKE_garment_diagnostic_add(
        document, code, GARMENT_DIAG_ERROR, piece_id, entity_uid, 0.0, 1.0, message);
    if (diag != nullptr) {
      diag->loc_x = loc.x;
      diag->loc_y = loc.y;
    }
  }
}

bool BKE_garment_piece_cut_line(GarmentDocument *document,
                                const int piece_id,
                                GarmentCutLine &r_cut,
                                Vector<double2> &r_points,
                                const bool write_diagnostic)
{
  r_cut = GarmentCutLine();
  r_cut.piece_id = piece_id;
  r_points.clear();
  const GarmentPiece *piece = document != nullptr ? allowance_piece(document, piece_id) : nullptr;
  const Sketch *sketch = garment_bound_sketch(document, piece_id);
  if (piece == nullptr || sketch == nullptr) {
    r_cut.code = GARMENT_DIAG_MISSING_SKETCH;
    return false;
  }
  int first_uid = 0;
  for (const GarmentGeometryRef &ref : piece->refs) {
    if (ref.role == GARMENT_REF_OUTER && (ref.flags & GARMENT_LINK_INVALID) == 0) {
      first_uid = ref.entity_uid;
      break;
    }
  }
  if (first_uid == 0) {
    r_cut.code = GARMENT_DIAG_INVALID_REFERENCE;
    return false;
  }
  GarmentOutline outline;
  if (!BKE_garment_outline(document, piece_id, outline) || outline.samples.size() < 3 ||
      math::distance(outline.samples.first().point, outline.samples.last().point) >
          GARMENT_SEW_JOIN_MM)
  {
    cut_fail(document,
             piece_id,
             GARMENT_DIAG_INVALID_REFERENCE,
             first_uid,
             outline.samples.is_empty() ? double2(0.0) : outline.samples.last().point,
             0.0,
             r_cut,
             r_points,
             write_diagnostic);
    return false;
  }

  /* Sample every edge along the walk, finer until the offset is within tolerance. */
  Vector<CutEdge> edges;
  double error = 0.0;
  for (const GarmentSeamSpan &span : outline.spans) {
    SketchCurve curve;
    if (!allowance_curve(sketch, span.entity_uid, curve)) {
      r_cut.code = GARMENT_DIAG_MISSING_UID;
      r_cut.entity_uid = span.entity_uid;
      return false;
    }
    CutEdge edge;
    edge.entity_uid = span.entity_uid;
    edge.line = curve.type == SKETCH_CURVE_LINE;
    const EdgeRecord record = allowance_record(document, piece_id, span.entity_uid);
    edge.has_record = record.found;
    record.along(span.direction, edge.ws, edge.we, edge.cs, edge.ce);
    const double extent = std::abs(span.interval_end - span.interval_start);
    int samples = std::clamp(
        int(std::ceil(curve.length * extent / CUT_STEP_MM)), CUT_SAMPLES_MIN, CUT_SAMPLES_MAX / 4);
    double edge_error = 0.0;
    while (true) {
      if (!cut_sample(curve, span, samples, edge)) {
        cut_fail(document,
                 piece_id,
                 GARMENT_DIAG_INVALID_REFERENCE,
                 span.entity_uid,
                 curve.start(),
                 0.0,
                 r_cut,
                 r_points,
                 write_diagnostic);
        return false;
      }
      edge_error = edge.line ? 0.0 : cut_chord_error(edge);
      if (edge_error <= 0.1 * GARMENT_SPLINE_OFFSET_TOLERANCE_MM || samples >= CUT_SAMPLES_MAX) {
        break;
      }
      samples *= 2;
    }
    if (edge_error > GARMENT_SPLINE_OFFSET_TOLERANCE_MM) {
      cut_fail(document,
               piece_id,
               GARMENT_DIAG_OFFSET_TOLERANCE,
               span.entity_uid,
               edge.net[edge.net.size() / 2],
               edge_error,
               r_cut,
               r_points,
               write_diagnostic);
      return false;
    }
    error = std::max(error, edge_error);
    edges.append(std::move(edge));
  }

  /* A net that crosses itself has no inside to cut around. */
  Vector<double2> net;
  for (const CutEdge &edge : edges) {
    net.extend(edge.net.as_span().drop_back(1));
  }
  double2 crossing;
  if (geometry::GEO_garment_self_intersects(net, true, crossing)) {
    cut_fail(document,
             piece_id,
             GARMENT_DIAG_SELF_INTERSECTION,
             first_uid,
             crossing,
             0.0,
             r_cut,
             r_points,
             write_diagnostic);
    return false;
  }

  /* The offset loop with its corners, then the outside of it and the net together. */
  Vector<double2> loop;
  for (const int k : edges.index_range()) {
    const CutEdge &edge = edges[k];
    for (const int i : edge.net.index_range()) {
      loop.append(edge.offset(i));
    }
    cut_corner(edge, edges[(k + 1) % edges.size()], loop);
  }
  Clipper2Lib::PathD raw;
  Clipper2Lib::PathD inside;
  for (const double2 &p : loop) {
    raw.emplace_back(p.x, p.y);
  }
  for (const double2 &p : net) {
    inside.emplace_back(p.x, p.y);
  }
  const Clipper2Lib::PathsD united = Clipper2Lib::Union(Clipper2Lib::PathsD{raw},
                                                        Clipper2Lib::PathsD{inside},
                                                        Clipper2Lib::FillRule::Positive,
                                                        CUT_PRECISION);
  const Clipper2Lib::PathD *outer = nullptr;
  double outer_area = 0.0;
  for (const Clipper2Lib::PathD &path : united) {
    const double area = Clipper2Lib::Area(path);
    if (area > outer_area) {
      outer_area = area;
      outer = &path;
    }
  }
  if (outer == nullptr || outer->size() < 3) {
    cut_fail(document,
             piece_id,
             GARMENT_DIAG_INVALID_REFERENCE,
             first_uid,
             net.first(),
             error,
             r_cut,
             r_points,
             write_diagnostic);
    return false;
  }
  /* Start where the loop starts, so the cut line begins at the first edge as before. */
  int start = 0;
  double nearest = std::numeric_limits<double>::max();
  for (const int i : IndexRange(outer->size())) {
    const double d = math::distance(double2((*outer)[i].x, (*outer)[i].y), loop.first());
    if (d < nearest) {
      nearest = d;
      start = i;
    }
  }
  /* The union can give a crossing twice, a rounding apart. */
  for (const int i : IndexRange(outer->size())) {
    const Clipper2Lib::PointD &p = (*outer)[(start + i) % outer->size()];
    const double2 point(p.x, p.y);
    if (r_points.is_empty() || math::distance(r_points.last(), point) > CUT_MERGE_MM) {
      r_points.append(point);
    }
  }
  while (r_points.size() > 3 && math::distance(r_points.last(), r_points.first()) <= CUT_MERGE_MM)
  {
    r_points.remove_last();
  }
  r_cut.ok = 1;
  r_cut.code = GARMENT_DIAG_OK;
  r_cut.error = error;
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Edits
 * \{ */

/** A piece's outline walk, read once per edit. */
struct AllowanceWalk {
  bool ok = false;
  GarmentOutline outline;

  int index(const int entity_uid) const
  {
    for (const int i : outline.spans.index_range()) {
      if (outline.spans[i].entity_uid == entity_uid) {
        return i;
      }
    }
    return -1;
  }
};

struct AllowanceWalks {
  const GarmentDocument *document = nullptr;
  Map<int, std::unique_ptr<AllowanceWalk>> walks;

  const AllowanceWalk &get(const int piece_id)
  {
    return *walks.lookup_or_add_cb(piece_id, [&]() {
      auto walk = std::make_unique<AllowanceWalk>();
      walk->ok = BKE_garment_outline(document, piece_id, walk->outline);
      return walk;
    });
  }
};

static GarmentAllowance *allowance_find(GarmentDocument *document,
                                        const int piece_id,
                                        const int entity_uid)
{
  for (GarmentAllowance &allowance : document->allowances) {
    if (allowance.piece_id == piece_id && allowance.entity_uid == entity_uid &&
        (allowance.flags & GARMENT_LINK_INVALID) == 0)
    {
      return &allowance;
    }
  }
  return nullptr;
}

/** An allowance as written: in the record's direction, which is its walk's. */
struct AllowancePlan {
  int piece_id = 0;
  int entity_uid = 0;
  int direction = GARMENT_CURVE_DIRECTION_FORWARD;
  double width_start = 0.0;
  double width_end = 0.0;
  int corner_start = GARMENT_CORNER_MITER;
  int corner_end = GARMENT_CORNER_MITER;
};

/** The corner at the walk-\a end (or start) of edge \a index of \a walk, from its record. */
static bool allowance_corner_at(const GarmentDocument *document,
                                const AllowanceWalk &walk,
                                const int index,
                                const bool end,
                                int &r_corner)
{
  const GarmentSeamSpan &span = walk.outline.spans[index];
  const EdgeRecord record = allowance_record(document, walk.outline.piece_id, span.entity_uid);
  if (!record.found) {
    return false;
  }
  double ws;
  double we;
  int cs;
  int ce;
  record.along(span.direction, ws, we, cs, ce);
  r_corner = end ? ce : cs;
  return true;
}

static bool allowance_corner_ok(const int corner)
{
  return corner == GARMENT_ALLOWANCE_CORNER_KEEP ||
         (corner >= GARMENT_CORNER_MITER && corner <= GARMENT_CORNER_MIRROR_OTHER);
}

bool BKE_garment_allowance_get(const GarmentDocument *document,
                               const int piece_id,
                               const int entity_uid,
                               GarmentAllowanceSpec &r_spec)
{
  r_spec = GarmentAllowanceSpec();
  r_spec.piece_id = piece_id;
  r_spec.entity_uid = entity_uid;
  if (document == nullptr) {
    return false;
  }
  const GarmentAllowance *found = nullptr;
  for (const GarmentAllowance &allowance : document->allowances) {
    if (allowance.piece_id == piece_id && allowance.entity_uid == entity_uid &&
        (allowance.flags & GARMENT_LINK_INVALID) == 0)
    {
      found = &allowance;
      break;
    }
  }
  if (found == nullptr) {
    return false;
  }
  EdgeRecord record;
  record.found = true;
  record.direction = found->direction;
  record.width_start = found->width_start;
  record.width_end = found->width_end;
  record.corner_start = found->corner_start;
  record.corner_end = found->corner_end;
  int walk_dir = found->direction;
  GarmentOutline outline;
  if (BKE_garment_outline(document, piece_id, outline)) {
    for (const GarmentSeamSpan &span : outline.spans) {
      if (span.entity_uid == entity_uid) {
        walk_dir = span.direction;
      }
    }
  }
  record.along(
      walk_dir, r_spec.width_start, r_spec.width_end, r_spec.corner_start, r_spec.corner_end);
  return true;
}

static bool allowance_commit(GarmentTransaction &transaction,
                             const char *fallback,
                             char *r_message,
                             const size_t message_len)
{
  BKE_garment_cache_clear(transaction.candidate);
  char message[256] = {};
  if (BKE_garment_transaction_commit(&transaction, message, sizeof(message)) != GARMENT_TXN_OK) {
    allowance_message(r_message, message_len, message[0] != '\0' ? message : fallback);
    return false;
  }
  allowance_message(r_message, message_len, "");
  return true;
}

bool BKE_garment_allowance_set(GarmentDocument *document,
                               const Span<GarmentAllowanceSpec> specs,
                               char *r_message,
                               const size_t message_len)
{
  if (document == nullptr || specs.is_empty()) {
    allowance_message(r_message, message_len, "Nothing to set");
    return false;
  }
  AllowanceWalks walks;
  walks.document = document;

  /* Each spec in its walk's direction, its kept corners filled in. */
  Vector<AllowancePlan> plans;
  for (const GarmentAllowanceSpec &spec : specs) {
    const GarmentPiece *piece = allowance_piece(document, spec.piece_id);
    const AllowanceWalk &walk = walks.get(spec.piece_id);
    const int index = walk.ok ? walk.index(spec.entity_uid) : -1;
    if (piece == nullptr || index < 0) {
      allowance_message(r_message, message_len, "The edge is not on its piece's closed outline");
      return false;
    }
    if (!std::isfinite(spec.width_start) || !std::isfinite(spec.width_end) ||
        spec.width_start < 0.0 || spec.width_end < 0.0 ||
        spec.width_start > GARMENT_ALLOWANCE_MAX_MM || spec.width_end > GARMENT_ALLOWANCE_MAX_MM)
    {
      allowance_message(r_message, message_len, "Allowance width is out of range");
      return false;
    }
    if (!allowance_corner_ok(spec.corner_start) || !allowance_corner_ok(spec.corner_end)) {
      allowance_message(r_message, message_len, "Allowance corner is invalid");
      return false;
    }
    AllowancePlan plan;
    plan.piece_id = spec.piece_id;
    plan.entity_uid = spec.entity_uid;
    plan.direction = walk.outline.spans[index].direction;
    plan.width_start = spec.width_start;
    plan.width_end = spec.width_end;
    plan.corner_start = spec.corner_start;
    plan.corner_end = spec.corner_end;
    plans.append(plan);
  }
  /* Corners by vertex, as the edge coming into it sees them: given ones first, a later spec
   * over an earlier one, so two edges set together cannot disagree at the corner they share. */
  Map<std::pair<int, int>, int> vertices;
  auto vertex_of = [&](const AllowancePlan &plan, const bool end) {
    const AllowanceWalk &walk = walks.get(plan.piece_id);
    const int count = int(walk.outline.spans.size());
    const int index = walk.index(plan.entity_uid);
    return std::pair<int, int>(plan.piece_id, end ? index : (index + count - 1) % count);
  };
  for (const AllowancePlan &plan : plans) {
    if (plan.corner_end != GARMENT_ALLOWANCE_CORNER_KEEP) {
      vertices.add_overwrite(vertex_of(plan, true), plan.corner_end);
    }
    if (plan.corner_start != GARMENT_ALLOWANCE_CORNER_KEEP) {
      vertices.add_overwrite(vertex_of(plan, false), allowance_corner_flip(plan.corner_start));
    }
  }
  for (AllowancePlan &plan : plans) {
    const AllowanceWalk &walk = walks.get(plan.piece_id);
    const int count = int(walk.outline.spans.size());
    const int index = walk.index(plan.entity_uid);
    for (const bool end : {false, true}) {
      int &corner = end ? plan.corner_end : plan.corner_start;
      const int neighbour = (index + (end ? 1 : count - 1)) % count;
      int found = GARMENT_CORNER_MITER;
      if (const int *given = vertices.lookup_ptr(vertex_of(plan, end))) {
        corner = end ? *given : allowance_corner_flip(*given);
      }
      else if (allowance_corner_at(document, walk, index, end, found)) {
        corner = found;
      }
      else if (neighbour != index && allowance_corner_at(document, walk, neighbour, !end, found)) {
        corner = allowance_corner_flip(found);
      }
      else {
        corner = GARMENT_CORNER_MITER;
      }
    }
  }
  /* Mirror images, as copies in the entity's terms: a mirror keeps the parameter. */
  const int explicit_count = int(plans.size());
  for (const int i : IndexRange(explicit_count)) {
    AllowancePlan twin = plans[i];
    if (!BKE_garment_mirror_edge(
            document, plans[i].piece_id, plans[i].entity_uid, twin.piece_id, twin.entity_uid) ||
        (twin.piece_id == plans[i].piece_id && twin.entity_uid == plans[i].entity_uid))
    {
      continue;
    }
    bool given = false;
    for (const AllowancePlan &plan : plans) {
      given |= plan.piece_id == twin.piece_id && plan.entity_uid == twin.entity_uid;
    }
    const AllowanceWalk &walk = walks.get(twin.piece_id);
    if (!given && walk.ok && walk.index(twin.entity_uid) >= 0) {
      plans.append(twin);
    }
  }

  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    allowance_message(r_message, message_len, "Garment document failed precheck");
    return false;
  }
  GarmentDocument *candidate = transaction.candidate;
  for (const AllowancePlan &plan : plans) {
    GarmentAllowance *allowance = allowance_find(candidate, plan.piece_id, plan.entity_uid);
    if (allowance == nullptr) {
      allowance = BKE_garment_allowance_add(candidate,
                                            plan.piece_id,
                                            plan.entity_uid,
                                            plan.direction,
                                            plan.width_start,
                                            plan.width_end,
                                            plan.corner_start,
                                            plan.corner_end);
    }
    if (allowance == nullptr) {
      BKE_garment_transaction_cancel(&transaction);
      allowance_message(r_message, message_len, "Could not add the allowance");
      return false;
    }
    allowance->direction = plan.direction;
    allowance->interval_start = 0.0;
    allowance->interval_end = 1.0;
    allowance->width_start = plan.width_start;
    allowance->width_end = plan.width_end;
    allowance->corner_start = plan.corner_start;
    allowance->corner_end = plan.corner_end;
  }
  /* Each corner on the neighbour across it too, as that neighbour sees it. */
  for (const AllowancePlan &plan : plans) {
    const AllowanceWalk &walk = walks.get(plan.piece_id);
    const int index = walk.index(plan.entity_uid);
    const int count = int(walk.outline.spans.size());
    const int walk_dir = walk.outline.spans[index].direction;
    const bool same = walk_dir == plan.direction;
    for (const bool end : {false, true}) {
      const int neighbour = (index + (end ? 1 : count - 1)) % count;
      if (neighbour == index) {
        continue;
      }
      const GarmentSeamSpan &span = walk.outline.spans[neighbour];
      GarmentAllowance *other = allowance_find(candidate, plan.piece_id, span.entity_uid);
      if (other == nullptr) {
        continue;
      }
      const int corner = (end == same) ? plan.corner_end : plan.corner_start;
      /* The neighbour's end at this vertex: its walk start when this is our end. */
      const bool other_end = !end;
      const bool other_same = other->direction == span.direction;
      ((other_end == other_same) ? other->corner_end :
                                   other->corner_start) = allowance_corner_flip(corner);
    }
  }
  return allowance_commit(transaction, "Allowance was not committed", r_message, message_len);
}

bool BKE_garment_allowance_remove(GarmentDocument *document,
                                  const Span<GarmentAllowanceEdge> edges,
                                  char *r_message,
                                  const size_t message_len)
{
  if (document == nullptr || edges.is_empty()) {
    allowance_message(r_message, message_len, "Nothing to remove");
    return false;
  }
  Vector<GarmentAllowanceEdge> all(edges);
  for (const GarmentAllowanceEdge &edge : edges) {
    GarmentAllowanceEdge twin;
    if (BKE_garment_mirror_edge(
            document, edge.piece_id, edge.entity_uid, twin.piece_id, twin.entity_uid))
    {
      all.append(twin);
    }
  }
  bool any = false;
  for (const GarmentAllowanceEdge &edge : all) {
    any |= allowance_find(document, edge.piece_id, edge.entity_uid) != nullptr;
  }
  if (!any) {
    allowance_message(r_message, message_len, "The edge has no allowance");
    return false;
  }
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    allowance_message(r_message, message_len, "Garment document failed precheck");
    return false;
  }
  for (const GarmentAllowanceEdge &edge : all) {
    while (GarmentAllowance *allowance = allowance_find(
               transaction.candidate, edge.piece_id, edge.entity_uid))
    {
      BLI_remlink(&transaction.candidate->allowances, allowance);
      allowance->samples.free_no_destruct();
      MEM_delete(allowance);
    }
  }
  return allowance_commit(transaction, "Allowance was not removed", r_message, message_len);
}

double BKE_garment_allowance_width_at(const GarmentDocument *document,
                                      const int piece_id,
                                      const int entity_uid,
                                      const double from_start_mm)
{
  if (document == nullptr) {
    return 0.0;
  }
  const EdgeRecord record = allowance_record(document, piece_id, entity_uid);
  double length = 0.0;
  if (!record.found ||
      !BKE_garment_entity_length(
          garment_bound_sketch(document, piece_id), entity_uid, 0.0, 1.0, &length) ||
      !(length > 1.0e-9))
  {
    return record.found ? record.width_start : 0.0;
  }
  double f = std::clamp(from_start_mm / length, 0.0, 1.0);
  if (record.direction == GARMENT_CURVE_DIRECTION_REVERSE) {
    f = 1.0 - f;
  }
  return record.width_start + (record.width_end - record.width_start) * f;
}

/** \} */

}  // namespace blender
