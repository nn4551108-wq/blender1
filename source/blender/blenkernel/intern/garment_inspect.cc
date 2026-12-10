/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * The inspection panel's readouts: one edge in detail, and the document's open
 * outline edges and seam issues.
 */

#include <algorithm>
#include <cmath>

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"

#include "DNA_garment_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_inspect.hh"
#include "BKE_garment_sew.hh"

#include "garment_internal.hh"

namespace blender {

/** Samples along an edge for its bend. */
constexpr int INSPECT_SAMPLES = 32;

static const GarmentPiece *inspect_piece(const GarmentDocument *document, const int piece_id)
{
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.id == piece_id) {
      return &piece;
    }
  }
  return nullptr;
}

static Vector<GarmentSeamSpan> inspect_side(const ListBaseT<GarmentSeamInterval> &side)
{
  Vector<GarmentSeamSpan> spans;
  for (const GarmentSeamInterval &interval : side) {
    spans.append({interval.piece_id,
                  interval.entity_uid,
                  interval.interval_start,
                  interval.interval_end,
                  interval.direction});
  }
  return spans;
}

static bool inspect_side_invalid(const ListBaseT<GarmentSeamInterval> &side)
{
  for (const GarmentSeamInterval &interval : side) {
    if ((interval.flags & GARMENT_LINK_INVALID) != 0) {
      return true;
    }
  }
  return false;
}

/** The edge's place in its piece's outline walk, from 1, and its walk direction. */
static int inspect_outline_index(const GarmentOutline &outline, const int entity_uid, int &r_dir)
{
  for (const int i : outline.spans.index_range()) {
    if (outline.spans[i].entity_uid == entity_uid) {
      r_dir = outline.spans[i].direction;
      return i + 1;
    }
  }
  r_dir = GARMENT_CURVE_DIRECTION_FORWARD;
  return 0;
}

/** "Front 3" for an edge, by its piece's outline number when it has one. */
static std::string inspect_edge_name(const GarmentDocument *document,
                                     const int piece_id,
                                     const int entity_uid)
{
  const GarmentPiece *piece = inspect_piece(document, piece_id);
  std::string name = piece != nullptr ? piece->name : "?";
  GarmentOutline outline;
  int dir = 0;
  const int index = BKE_garment_outline(document, piece_id, outline) ?
                        inspect_outline_index(outline, entity_uid, dir) :
                        0;
  name += " " + std::to_string(index > 0 ? index : entity_uid);
  if (index == 0) {
    name += "*";
  }
  return name;
}

/**
 * Which way the edge bends seen from inside the piece: the signed distance of its samples from
 * its chord, positive out of the piece. The outline runs counter-clockwise, so inside is left
 * of the walk.
 */
static void inspect_bend(const Sketch *sketch,
                         const int entity_uid,
                         const int walk_dir,
                         int &r_bend,
                         double &r_out,
                         double &r_in)
{
  double2 a;
  double2 b;
  BKE_garment_net_point(sketch, entity_uid, 0.0, &a.x, &a.y);
  BKE_garment_net_point(sketch, entity_uid, 1.0, &b.x, &b.y);
  if (walk_dir == GARMENT_CURVE_DIRECTION_REVERSE) {
    std::swap(a, b);
  }
  const double2 chord = b - a;
  const double len = math::length(chord);
  double out_max = 0.0;
  double in_max = 0.0;
  for (int k = 1; k < INSPECT_SAMPLES; k++) {
    double2 p;
    BKE_garment_net_point(sketch, entity_uid, double(k) / INSPECT_SAMPLES, &p.x, &p.y);
    /* Right of the walk is outside: cross(chord, p - a) < 0. */
    const double side = len > 1.0e-9 ? -(chord.x * (p - a).y - chord.y * (p - a).x) / len :
                                       math::distance(p, a);
    out_max = std::max(out_max, side);
    in_max = std::max(in_max, -side);
  }
  const bool out = out_max > GARMENT_INSPECT_STRAIGHT_MM;
  const bool in = in_max > GARMENT_INSPECT_STRAIGHT_MM;
  r_out = out_max;
  r_in = in_max;
  r_bend = out && in ? GARMENT_BEND_MIXED :
           out       ? GARMENT_BEND_CONVEX :
           in        ? GARMENT_BEND_CONCAVE :
                       GARMENT_BEND_STRAIGHT;
}

bool BKE_garment_inspect_edge(const GarmentDocument *document,
                              const int piece_id,
                              const int entity_uid,
                              GarmentInspectEdge &r_edge)
{
  r_edge = GarmentInspectEdge();
  if (!BKE_garment_entity_info(document, piece_id, entity_uid, r_edge.info)) {
    return false;
  }
  const Sketch *sketch = garment_bound_sketch(document, piece_id);
  GarmentOutline outline;
  int walk_dir = GARMENT_CURVE_DIRECTION_FORWARD;
  if (BKE_garment_outline(document, piece_id, outline)) {
    r_edge.outline_index = inspect_outline_index(outline, entity_uid, walk_dir);
  }
  inspect_bend(sketch, entity_uid, walk_dir, r_edge.bend, r_edge.out_mm, r_edge.in_mm);

  for (const GarmentSeam &seam : document->seams) {
    const Vector<GarmentSeamSpan> sides[2] = {inspect_side(seam.side_a),
                                              inspect_side(seam.side_b)};
    for (const int side : {0, 1}) {
      bool on = false;
      for (const GarmentSeamSpan &span : sides[side]) {
        on |= span.piece_id == piece_id && span.entity_uid == entity_uid;
      }
      if (!on) {
        continue;
      }
      GarmentInspectSeam entry;
      entry.seam_id = seam.id;
      entry.side = side;
      entry.this_length_mm = BKE_garment_spans_length(document, sides[side]);
      entry.other_length_mm = BKE_garment_spans_length(document, sides[1 - side]);
      entry.designed_ease_mm = seam.designed_ease_mm;
      entry.leftover_mm = std::abs(entry.this_length_mm - entry.other_length_mm) -
                          std::abs(seam.designed_ease_mm);
      entry.pending = (seam.flags & GARMENT_SEAM_PENDING) != 0;
      entry.invalid = (seam.flags & GARMENT_LINK_INVALID) != 0 ||
                      inspect_side_invalid(seam.side_a) || inspect_side_invalid(seam.side_b);
      for (const GarmentSeamSpan &span : sides[1 - side]) {
        if (!entry.other.empty()) {
          entry.other += ", ";
        }
        entry.other += inspect_edge_name(document, span.piece_id, span.entity_uid);
      }
      r_edge.seams.append(std::move(entry));
    }
  }

  for (const GarmentNotch &notch : document->notches) {
    GarmentNotchPlace place;
    if (notch.piece_id != piece_id || notch.entity_uid != entity_uid ||
        !BKE_garment_notch_locate(document, &notch, place) || !place.ok)
    {
      continue;
    }
    const double fraction = notch.direction == GARMENT_CURVE_DIRECTION_REVERSE ?
                                notch.interval_end -
                                    place.arc_ratio * (notch.interval_end - notch.interval_start) :
                                notch.interval_start +
                                    place.arc_ratio * (notch.interval_end - notch.interval_start);
    GarmentInspectNotch entry;
    entry.notch_id = notch.id;
    entry.pair_id = notch.pair_id;
    BKE_garment_entity_length(sketch, entity_uid, 0.0, fraction, &entry.from_start_mm);
    r_edge.notches.append(entry);
  }
  std::sort(r_edge.notches.begin(), r_edge.notches.end(), [](const auto &x, const auto &y) {
    return x.from_start_mm < y.from_start_mm;
  });
  return true;
}

void BKE_garment_inspect_document(const GarmentDocument *document, GarmentInspectDocument &r_doc)
{
  r_doc = GarmentInspectDocument();
  if (document == nullptr) {
    return;
  }
  for (const GarmentPiece &piece : document->pieces) {
    GarmentOutline outline;
    if (!BKE_garment_outline(document, piece.id, outline)) {
      continue;
    }
    const Sketch *sketch = garment_bound_sketch(document, piece.id);
    for (const int i : outline.spans.index_range()) {
      const int uid = outline.spans[i].entity_uid;
      /* The sewn share of the edge, from every seam side over it. */
      Vector<std::pair<double, double>> sewn;
      for (const GarmentSeam &seam : document->seams) {
        for (const ListBaseT<GarmentSeamInterval> *side : {&seam.side_a, &seam.side_b}) {
          for (const GarmentSeamInterval &interval : *side) {
            if (interval.piece_id == piece.id && interval.entity_uid == uid &&
                (interval.flags & GARMENT_LINK_INVALID) == 0)
            {
              sewn.append({std::min(interval.interval_start, interval.interval_end),
                           std::max(interval.interval_start, interval.interval_end)});
            }
          }
        }
      }
      std::sort(sewn.begin(), sewn.end());
      double open = 0.0;
      double reached = 0.0;
      for (const auto &[a, b] : sewn) {
        if (a > reached) {
          open += [&]() {
            double length = 0.0;
            BKE_garment_entity_length(sketch, uid, reached, a, &length);
            return length;
          }();
        }
        reached = std::max(reached, b);
      }
      if (reached < 1.0) {
        double length = 0.0;
        BKE_garment_entity_length(sketch, uid, reached, 1.0, &length);
        open += length;
      }
      if (open > GARMENT_INSPECT_STRAIGHT_MM) {
        r_doc.open_edges.append({piece.id, uid, i + 1, open});
        r_doc.open_mm += open;
      }
    }
  }
  std::stable_sort(r_doc.open_edges.begin(),
                   r_doc.open_edges.end(),
                   [](const auto &x, const auto &y) { return x.length_mm > y.length_mm; });

  for (const GarmentSeam &seam : document->seams) {
    GarmentSeamIssue issue;
    issue.seam_id = seam.id;
    issue.length_a_mm = BKE_garment_spans_length(document, inspect_side(seam.side_a));
    issue.length_b_mm = BKE_garment_spans_length(document, inspect_side(seam.side_b));
    issue.designed_ease_mm = seam.designed_ease_mm;
    issue.leftover_mm = std::abs(issue.length_a_mm - issue.length_b_mm) -
                        std::abs(seam.designed_ease_mm);
    issue.pending = (seam.flags & GARMENT_SEAM_PENDING) != 0;
    issue.invalid = (seam.flags & GARMENT_LINK_INVALID) != 0 ||
                    inspect_side_invalid(seam.side_a) || inspect_side_invalid(seam.side_b);
    if (issue.pending || issue.invalid ||
        std::abs(issue.leftover_mm) > GARMENT_INSPECT_SEAM_TOL_MM)
    {
      r_doc.seam_issues.append(issue);
    }
  }
}

}  // namespace blender
