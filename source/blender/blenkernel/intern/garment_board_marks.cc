/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Board marks from the garment document, in pattern millimetres. Every mark
 * comes from document data through the same queries the checks use: spans
 * from references and seam intervals, notches from #BKE_garment_notch_locate,
 * the cut line from #BKE_garment_piece_cut_line.
 */

#include <algorithm>
#include <cmath>

#include "BLI_listbase.hh"
#include "BLI_math_constants.hh"
#include "BLI_math_vector.hh"

#include "BKE_garment.hh"
#include "BKE_garment_allowance.hh"
#include "BKE_garment_board.hh"

#include "garment_internal.hh"

namespace blender {

/** Samples per whole entity. Lines come out straight, arcs and splines smooth enough. */
constexpr int BOARD_SAMPLES = 48;

static double2 board_point(const Sketch *sketch, const int uid, const double fraction)
{
  double x = 0.0;
  double y = 0.0;
  BKE_garment_net_point(sketch, uid, std::clamp(fraction, 0.0, 1.0), &x, &y);
  return double2(x, y);
}

/** Points from \a start to \a end of the entity, walked backwards when \a direction is reverse. */
static Vector<double2> board_sample(
    const Sketch *sketch, const int uid, const double start, const double end, const int direction)
{
  const int count = std::max(2, int(std::ceil(BOARD_SAMPLES * std::abs(end - start))) + 1);
  Vector<double2> points;
  for (int i = 0; i < count; i++) {
    const double f = double(i) / double(count - 1);
    const double along = (direction == GARMENT_CURVE_DIRECTION_REVERSE) ? 1.0 - f : f;
    points.append(board_point(sketch, uid, start + along * (end - start)));
  }
  return points;
}

static double board_length(const Span<double2> points)
{
  double length = 0.0;
  for (int i = 1; i < points.size(); i++) {
    length += math::distance(points[i - 1], points[i]);
  }
  return length;
}

/** Point and unit tangent at arc length \a s along \a points. */
static void board_at(const Span<double2> points, double s, double2 &r_point, double2 &r_tangent)
{
  for (int i = 1; i < points.size(); i++) {
    const double2 d = points[i] - points[i - 1];
    const double len = math::length(d);
    if (len <= 1.0e-12) {
      continue;
    }
    if (s <= len || i == points.size() - 1) {
      r_tangent = d / len;
      r_point = points[i - 1] + r_tangent * std::min(s, len);
      return;
    }
    s -= len;
  }
  r_point = points.last();
  r_tangent = double2(1.0, 0.0);
}

/** Even-odd test against unordered outline segments; the outer references need not form a chain.
 */
static bool board_inside(const Span<std::pair<double2, double2>> segments, const double2 &p)
{
  bool inside = false;
  for (const std::pair<double2, double2> &segment : segments) {
    const double2 &a = segment.first;
    const double2 &b = segment.second;
    if ((a.y > p.y) != (b.y > p.y)) {
      const double x = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
      if (x > p.x) {
        inside = !inside;
      }
    }
  }
  return inside;
}

struct BoardPiece {
  const GarmentPiece *piece = nullptr;
  const Sketch *sketch = nullptr;
  Vector<std::pair<double2, double2>> outline;
  double2 low{1.0e300, 1.0e300};
  double2 high{-1.0e300, -1.0e300};
};

static void board_piece_spans(const BoardPiece &bp, GarmentBoardMarks &r_marks)
{
  for (const GarmentGeometryRef &ref : bp.piece->refs) {
    if ((ref.flags & GARMENT_LINK_INVALID) != 0) {
      continue;
    }
    int kind = -1;
    if (ref.role == GARMENT_REF_OUTER) {
      kind = GARMENT_BOARD_OPEN;
    }
    else if (ref.role == GARMENT_REF_INTERNAL) {
      kind = GARMENT_BOARD_INTERNAL;
    }
    else if (ref.role == GARMENT_REF_HOLE) {
      kind = GARMENT_BOARD_HOLE;
    }
    else if (ref.role == GARMENT_REF_SYMMETRY) {
      kind = GARMENT_BOARD_SYMMETRY;
    }
    if (kind < 0) {
      continue;
    }
    GarmentBoardSpan span;
    span.piece_id = bp.piece->id;
    span.entity_uid = ref.entity_uid;
    span.kind = kind;
    span.points = board_sample(bp.sketch,
                               ref.entity_uid,
                               ref.interval_start,
                               ref.interval_end,
                               GARMENT_CURVE_DIRECTION_FORWARD);
    r_marks.spans.append(std::move(span));
  }
}

static void board_seam_arrows(const GarmentBoardSpan &span, GarmentBoardMarks &r_marks)
{
  const double length = board_length(span.points);
  if (!(length > 1.0e-6)) {
    return;
  }
  const int count = std::max(1, int(length / GARMENT_BOARD_ARROW_STEP_MM));
  const double step = length / count;
  for (int i = 0; i < count; i++) {
    double2 point;
    double2 tangent;
    board_at(span.points, step * (i + 0.5), point, tangent);
    const double2 normal(-tangent.y, tangent.x);
    GarmentBoardArrow arrow;
    arrow.piece_id = span.piece_id;
    arrow.seam_id = span.seam_id;
    arrow.tip = point + tangent * (0.5 * GARMENT_BOARD_ARROW_SIZE_MM);
    const double2 back = point - tangent * (0.5 * GARMENT_BOARD_ARROW_SIZE_MM);
    arrow.left = back + normal * (0.6 * GARMENT_BOARD_ARROW_SIZE_MM);
    arrow.right = back - normal * (0.6 * GARMENT_BOARD_ARROW_SIZE_MM);
    r_marks.arrows.append(arrow);
  }
}

static const BoardPiece *board_find(const Span<BoardPiece> pieces, const int piece_id)
{
  for (const BoardPiece &bp : pieces) {
    if (bp.piece->id == piece_id) {
      return &bp;
    }
  }
  return nullptr;
}

static void board_seams(const GarmentDocument *document,
                        const Span<BoardPiece> pieces,
                        GarmentBoardMarks &r_marks)
{
  for (const GarmentSeam &seam : document->seams) {
    if ((seam.flags & GARMENT_LINK_INVALID) != 0) {
      continue;
    }
    for (const int side : {0, 1}) {
      for (const GarmentSeamInterval &interval : side == 0 ? seam.side_a : seam.side_b) {
        const BoardPiece *bp = board_find(pieces, interval.piece_id);
        if (bp == nullptr || (interval.flags & GARMENT_LINK_INVALID) != 0) {
          continue;
        }
        GarmentBoardSpan span;
        span.piece_id = interval.piece_id;
        span.entity_uid = interval.entity_uid;
        span.kind = GARMENT_BOARD_SEWN;
        span.seam_id = seam.id;
        span.seam_side = side;
        span.pending = (seam.flags & GARMENT_SEAM_PENDING) != 0;
        span.points = board_sample(bp->sketch,
                                   interval.entity_uid,
                                   interval.interval_start,
                                   interval.interval_end,
                                   interval.direction);
        board_seam_arrows(span, r_marks);
        GarmentBoardSeamEnd end;
        end.piece_id = span.piece_id;
        end.seam_id = seam.id;
        end.seam_side = side;
        end.start = span.points.first();
        double2 tangent;
        board_at(span.points, 0.5 * board_length(span.points), end.middle, tangent);
        r_marks.seam_ends.append(end);
        r_marks.spans.append(std::move(span));
      }
    }
  }
}

static void board_notches(const GarmentDocument *document,
                          const Span<BoardPiece> pieces,
                          GarmentBoardMarks &r_marks)
{
  for (const GarmentNotch &notch : document->notches) {
    const BoardPiece *bp = board_find(pieces, notch.piece_id);
    GarmentNotchPlace place;
    if (bp == nullptr || !BKE_garment_notch_locate(document, &notch, place) || place.ok == 0) {
      continue;
    }
    /* The fraction of the entity the notch sits at, for its tangent there. */
    const double along = (notch.direction == GARMENT_CURVE_DIRECTION_REVERSE) ?
                             1.0 - place.arc_ratio :
                             place.arc_ratio;
    const double at = notch.interval_start + along * (notch.interval_end - notch.interval_start);
    constexpr double eps = 1.0e-3;
    const double2 before = board_point(bp->sketch, notch.entity_uid, at - eps);
    const double2 after = board_point(bp->sketch, notch.entity_uid, at + eps);
    const double2 base(place.x, place.y);
    double2 tangent = after - before;
    if (!(math::length(tangent) > 1.0e-12)) {
      continue;
    }
    tangent = math::normalize(tangent);
    double2 out(-tangent.y, tangent.x);
    if (board_inside(bp->outline, base + out * 0.5)) {
      out = -out;
    }
    GarmentBoardNotch mark;
    mark.piece_id = notch.piece_id;
    mark.notch_id = notch.id;
    mark.pair_id = notch.pair_id;
    mark.type = notch.type;
    mark.base = base;
    mark.tip = base + out * GARMENT_BOARD_NOTCH_MM;
    /* With an allowance the notch is cut in from the cut line, toward the seam line. */
    double from_start = 0.0;
    BKE_garment_entity_length(bp->sketch, notch.entity_uid, 0.0, at, &from_start);
    const double width = BKE_garment_allowance_width_at(
        document, notch.piece_id, notch.entity_uid, from_start);
    if (width > 0.0) {
      mark.base = base + out * width;
      mark.tip = mark.base - out * std::min(GARMENT_BOARD_NOTCH_MM, width);
    }
    mark.bar_a = mark.tip;
    mark.bar_b = mark.tip;
    if (notch.type == GARMENT_NOTCH_T) {
      mark.bar_a = mark.tip + tangent * (0.5 * GARMENT_BOARD_NOTCH_BAR_MM);
      mark.bar_b = mark.tip - tangent * (0.5 * GARMENT_BOARD_NOTCH_BAR_MM);
    }
    r_marks.notches.append(mark);
  }
}

static void board_grain(const BoardPiece &bp, GarmentBoardMarks &r_marks)
{
  if (bp.outline.is_empty()) {
    return;
  }
  const double angle = DEG2RAD(bp.piece->grain_angle_deg);
  const double2 dir(std::cos(angle), std::sin(angle));
  const double2 centre = (bp.low + bp.high) * 0.5;
  double reach_low = 1.0e300;
  double reach_high = -1.0e300;
  for (const std::pair<double2, double2> &segment : bp.outline) {
    for (const double2 &p : {segment.first, segment.second}) {
      const double s = math::dot(p - centre, dir);
      reach_low = std::min(reach_low, s);
      reach_high = std::max(reach_high, s);
    }
  }
  const double half = 0.3 * (reach_high - reach_low);
  const double mid = 0.5 * (reach_low + reach_high);
  GarmentBoardGrain grain;
  grain.piece_id = bp.piece->id;
  grain.from = centre + dir * (mid - half);
  grain.to = centre + dir * (mid + half);
  r_marks.grains.append(grain);
}

static bool board_has_allowance(const GarmentDocument *document, const int piece_id)
{
  for (const GarmentAllowance &allowance : document->allowances) {
    if (allowance.piece_id == piece_id) {
      return true;
    }
  }
  for (const GarmentHem &hem : document->hems) {
    if (hem.piece_id == piece_id) {
      return true;
    }
  }
  return false;
}

void BKE_garment_board_marks(const GarmentDocument *document, GarmentBoardMarks &r_marks)
{
  r_marks = GarmentBoardMarks();
  if (document == nullptr) {
    return;
  }
  Vector<BoardPiece> pieces;
  for (const GarmentPiece &piece : document->pieces) {
    BoardPiece bp;
    bp.piece = &piece;
    bp.sketch = garment_bound_sketch(document, piece.id);
    if (bp.sketch == nullptr) {
      continue;
    }
    for (const GarmentGeometryRef &ref : piece.refs) {
      if (ref.role != GARMENT_REF_OUTER || (ref.flags & GARMENT_LINK_INVALID) != 0) {
        continue;
      }
      const Vector<double2> points = board_sample(bp.sketch,
                                                  ref.entity_uid,
                                                  ref.interval_start,
                                                  ref.interval_end,
                                                  GARMENT_CURVE_DIRECTION_FORWARD);
      for (int i = 1; i < points.size(); i++) {
        bp.outline.append({points[i - 1], points[i]});
      }
      for (const double2 &p : points) {
        bp.low = math::min(bp.low, p);
        bp.high = math::max(bp.high, p);
      }
    }
    pieces.append(std::move(bp));
  }

  for (const BoardPiece &bp : pieces) {
    board_piece_spans(bp, r_marks);
    board_grain(bp, r_marks);
    if (board_has_allowance(document, bp.piece->id)) {
      GarmentCutLine cut;
      Vector<double2> points;
      /* Read-only with write_diagnostic false; the call is not const only for the writing case. */
      if (BKE_garment_piece_cut_line(
              const_cast<GarmentDocument *>(document), bp.piece->id, cut, points, false) &&
          points.size() >= 2)
      {
        r_marks.cut_lines.append({bp.piece->id, std::move(points)});
      }
    }
  }
  board_seams(document, pieces, r_marks);
  board_notches(document, pieces, r_marks);
}

float3 BKE_garment_seam_color(const int seam_id)
{
  /* Saturated and apart from each other. Clear of the notch red, the grain green, and the
   * viewport's orange selection outline, which a seam on the selected preview sits next to. */
  static const float3 palette[] = {
      float3(0.16f, 0.42f, 0.95f),
      float3(0.80f, 0.20f, 0.75f),
      float3(0.05f, 0.70f, 0.75f),
      float3(0.55f, 0.30f, 0.90f),
      float3(0.20f, 0.20f, 0.65f),
      float3(0.60f, 0.62f, 0.10f),
      float3(0.55f, 0.35f, 0.20f),
      float3(0.35f, 0.65f, 1.00f),
  };
  constexpr int count = int(sizeof(palette) / sizeof(palette[0]));
  const int index = ((seam_id - 1) % count + count) % count;
  return palette[index];
}

}  // namespace blender
