/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Picking a piece edge on the pattern board, and describing it. Both work in
 * pattern millimetres on bound sketches; the editor turns the cursor into a
 * point on the piece and a pixel tolerance into millimetres.
 */

#include <algorithm>
#include <cmath>

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"

#include "BKE_garment.hh"
#include "BKE_garment_board.hh"
#include "BKE_sketch_geom.hh"

#include "garment_internal.hh"

namespace blender {

/** Samples per whole entity, as the board marks use. */
constexpr int PICK_SAMPLES = 48;

static bool pick_drawn_role(const int role)
{
  return role == GARMENT_REF_OUTER || role == GARMENT_REF_INTERNAL || role == GARMENT_REF_HOLE;
}

static double2 pick_point(const Sketch *sketch, const int uid, const double fraction)
{
  double x = 0.0;
  double y = 0.0;
  BKE_garment_net_point(sketch, uid, std::clamp(fraction, 0.0, 1.0), &x, &y);
  return double2(x, y);
}

bool BKE_garment_board_pick(const GarmentDocument *document,
                            const int piece_id,
                            const double2 &point_mm,
                            const double max_mm,
                            GarmentBoardPick &r_pick)
{
  r_pick = GarmentBoardPick();
  if (document == nullptr) {
    return false;
  }
  const Sketch *sketch = garment_bound_sketch(document, piece_id);
  if (sketch == nullptr) {
    return false;
  }
  double best = max_mm;
  bool found = false;
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.id != piece_id) {
      continue;
    }
    for (const GarmentGeometryRef &ref : piece.refs) {
      if (!pick_drawn_role(ref.role) || (ref.flags & GARMENT_LINK_INVALID) != 0) {
        continue;
      }
      const double a = ref.interval_start;
      const double b = ref.interval_end;
      const int count = std::max(2, int(std::ceil(PICK_SAMPLES * std::abs(b - a))) + 1);
      double2 prev = pick_point(sketch, ref.entity_uid, a);
      for (int i = 1; i < count; i++) {
        const double f1 = a + (b - a) * (double(i) / double(count - 1));
        const double f0 = a + (b - a) * (double(i - 1) / double(count - 1));
        const double2 next = pick_point(sketch, ref.entity_uid, f1);
        const double2 d = next - prev;
        const double len2 = math::dot(d, d);
        const double u = len2 > 1.0e-18 ?
                             std::clamp(math::dot(point_mm - prev, d) / len2, 0.0, 1.0) :
                             0.0;
        const double2 near = prev + d * u;
        const double dist = math::distance(point_mm, near);
        if (dist <= best) {
          best = dist;
          found = true;
          r_pick.piece_id = piece_id;
          r_pick.entity_uid = ref.entity_uid;
          r_pick.role = ref.role;
          r_pick.t = f0 + (f1 - f0) * u;
          r_pick.distance_mm = dist;
          r_pick.point = near;
        }
        prev = next;
      }
    }
  }
  return found;
}

static int entity_shape(const Sketch *sketch, const int entity_uid)
{
  if (sketch == nullptr || sketch->entities == nullptr) {
    return GARMENT_SHAPE_OTHER;
  }
  for (int i = 0; i < sketch->entities_num; i++) {
    if (sketch->entities[i].uid != entity_uid) {
      continue;
    }
    SketchCurve curve;
    if (!BKE_sketch_curve_build(sketch, i, curve) || !curve.valid()) {
      return GARMENT_SHAPE_OTHER;
    }
    switch (curve.type) {
      case SKETCH_CURVE_LINE:
        return GARMENT_SHAPE_LINE;
      case SKETCH_CURVE_CIRCLE:
        /* A circle drawn whole spans one period; an arc spans less. */
        return (curve.periodic && curve.t1 - curve.t0 >= curve.period - 1.0e-9) ?
                   GARMENT_SHAPE_CIRCLE :
                   GARMENT_SHAPE_ARC;
      case SKETCH_CURVE_ELLIPSE:
        return GARMENT_SHAPE_ELLIPSE;
      case SKETCH_CURVE_SPLINE:
        return GARMENT_SHAPE_SPLINE;
      default:
        return GARMENT_SHAPE_OTHER;
    }
  }
  return GARMENT_SHAPE_OTHER;
}

bool BKE_garment_entity_info(const GarmentDocument *document,
                             const int piece_id,
                             const int entity_uid,
                             GarmentEntityInfo &r_info)
{
  r_info = GarmentEntityInfo();
  if (document == nullptr) {
    return false;
  }
  const Sketch *sketch = garment_bound_sketch(document, piece_id);
  if (sketch == nullptr ||
      !BKE_garment_entity_length(sketch, entity_uid, 0.0, 1.0, &r_info.length_mm))
  {
    return false;
  }
  r_info.shape = entity_shape(sketch, entity_uid);
  bool referenced = false;
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.id != piece_id) {
      continue;
    }
    for (const GarmentGeometryRef &ref : piece.refs) {
      if (ref.entity_uid == entity_uid) {
        r_info.role = ref.role;
        referenced = true;
        break;
      }
    }
  }
  if (!referenced) {
    return false;
  }
  for (const GarmentSeam &seam : document->seams) {
    for (const int side : {0, 1}) {
      for (const GarmentSeamInterval &interval : side == 0 ? seam.side_a : seam.side_b) {
        if (interval.piece_id != piece_id || interval.entity_uid != entity_uid) {
          continue;
        }
        GarmentEntitySeam entry;
        entry.seam_id = seam.id;
        entry.side = side;
        entry.interval_start = interval.interval_start;
        entry.interval_end = interval.interval_end;
        entry.direction = interval.direction;
        r_info.seams.append(entry);
      }
    }
  }
  for (const GarmentNotch &notch : document->notches) {
    r_info.notches += notch.piece_id == piece_id && notch.entity_uid == entity_uid;
  }
  return true;
}

}  // namespace blender
