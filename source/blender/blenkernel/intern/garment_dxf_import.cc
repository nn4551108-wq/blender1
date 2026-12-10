/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * DXF import: a new document with one owned sketch per piece. Each edge entity becomes one
 * sketch entity in the same direction as it was exported (lines, arcs, circles, splines with
 * their knots and weights; a polyline becomes a degree one spline), with new UIDs and ends that
 * meet shared. Roles, notch rules, seam allowances, the grain and the body part come from the
 * text records (see GEO_garment_io.hh). A piece with allowance records derives its cut line
 * again, so its CUT layer is not read; a file without them keeps its cut line as CUT edges.
 */

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <type_traits>

#include "MEM_guardedalloc.h"

#include "BLI_listbase.hh"
#include "BLI_math_constants.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"

#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_sketch.hh"
#include "BKE_sketch_geom.hh"

#include "GEO_garment_io.hh"

#include "garment_internal.hh"

namespace blender {

using namespace geometry;

/** Edge ends closer than this are one sketch point. */
constexpr double IMPORT_SHARE_MM = 1.0e-4;

static void import_message(char *r_message, const size_t message_len, const char *text)
{
  if (r_message != nullptr && message_len > 0) {
    BLI_strncpy(r_message, text, message_len);
  }
}

/** A sketch built entity by entity, its arrays made once at the end. */
struct ImportSketch {
  Vector<SketchPoint> points;
  Vector<SketchEntity> entities;
  Vector<int> extra;
  Vector<float> knots;
  int next_uid = 1;

  /** A point; an edge end shares a point already there. */
  int point(const double2 &co, const bool share, const double weight = 1.0)
  {
    if (share) {
      for (const int i : points.index_range()) {
        if (math::distance(double2(points[i].co[0], points[i].co[1]), co) <= IMPORT_SHARE_MM &&
            std::abs(BKE_sketch_point_weight(points[i]) - 1.0f) < 1.0e-6f)
        {
          return i;
        }
      }
    }
    SketchPoint p{};
    p.co[0] = float(co.x);
    p.co[1] = float(co.y);
    p.weight = std::abs(weight - 1.0) > 1.0e-12 ? float(weight) : 0.0f;
    points.append(p);
    return int(points.size()) - 1;
  }

  int add(SketchEntity entity)
  {
    entity.uid = next_uid++;
    entities.append(entity);
    return entity.uid;
  }

  int line(const double2 &a, const double2 &b)
  {
    SketchEntity e{};
    e.type = SKETCH_ENT_LINE;
    e.p0 = point(a, true);
    e.p1 = point(b, true);
    e.p2 = -1;
    return add(e);
  }

  /** Counter-clockwise from \a a0 to \a a1 degrees, or the other way round when \a flip. */
  int arc(const double2 &centre, const double radius, double a0, double a1, const bool flip)
  {
    double sweep = std::fmod(a1 - a0, 360.0);
    sweep = sweep <= 1.0e-12 ? sweep + 360.0 : sweep;
    const double2 from = centre + double2(std::cos(DEG2RAD(a0)), std::sin(DEG2RAD(a0))) * radius;
    const double2 to = centre + double2(std::cos(DEG2RAD(a1)), std::sin(DEG2RAD(a1))) * radius;
    SketchEntity e{};
    e.type = SKETCH_ENT_ARC;
    e.p0 = point(centre, false);
    e.p1 = point(flip ? to : from, true);
    e.p2 = point(flip ? from : to, true);
    /* The curve is evaluated from the radius and sweep; the ends are what joins it. */
    e.radius = float(radius);
    e.sweep = float(DEG2RAD(flip ? -sweep : sweep));
    return add(e);
  }

  int circle(const double2 &centre, const double radius)
  {
    SketchEntity e{};
    e.type = SKETCH_ENT_ARC;
    e.p0 = point(centre, false);
    e.p1 = -1;
    e.p2 = -1;
    e.radius = float(radius);
    return add(e);
  }

  int spline(const int degree,
             const Span<double2> cps,
             const Span<double> weights,
             const Span<double> knot_values)
  {
    SketchEntity e{};
    e.type = SKETCH_ENT_SPLINE;
    e.p0 = int(extra.size());
    e.p1 = int(cps.size());
    e.p2 = int(knots.size());
    e._pad = degree + 1;
    for (const int i : cps.index_range()) {
      const bool end = i == 0 || i + 1 == cps.size();
      const double w = weights.is_empty() ? 1.0 : weights[i];
      /* Only unweighted ends meet other edges. */
      extra.append(point(cps[i], end && std::abs(w - 1.0) < 1.0e-12, w));
    }
    for (const double k : knot_values) {
      knots.append(float(k));
    }
    return add(e);
  }

  /** A polyline as a degree one spline, its knots by length so fractions follow arc length. */
  int polyline(Span<double2> vertices, const bool closed)
  {
    Vector<double2> cps(vertices);
    if (closed) {
      cps.append(vertices.first());
    }
    Vector<double> knot_values = {0.0, 0.0};
    double s = 0.0;
    for (const int i : cps.index_range().drop_front(1).drop_back(1)) {
      s += math::distance(cps[i - 1], cps[i]);
      knot_values.append(s);
    }
    s += math::distance(cps[cps.size() - 2], cps.last());
    knot_values.extend({s, s});
    /* A closed one's last point is its first: the end shares it. */
    return spline(1, cps, {}, knot_values);
  }

  Sketch *finish()
  {
    Sketch *sketch = BKE_sketch_new();
    auto copy = [](auto *&r_array, int &r_num, const auto &values) {
      using T = std::remove_reference_t<decltype(*r_array)>;
      r_num = int(values.size());
      if (r_num > 0) {
        r_array = MEM_calloc_arrayN<T>(size_t(r_num), __func__);
        memcpy(r_array, values.data(), sizeof(T) * size_t(r_num));
      }
    };
    copy(sketch->points, sketch->points_num, points);
    copy(sketch->entities, sketch->entities_num, entities);
    copy(sketch->extra_pts, sketch->extra_pts_num, extra);
    copy(sketch->knots, sketch->knots_num, knots);
    sketch->next_uid = next_uid;
    return sketch;
  }
};

/** The entity for an edge item: its uid, or 0 when the item is not an edge. */
static int import_entity(ImportSketch &build, const GEO_GarmentDxfItem &item)
{
  if (item.has_line) {
    return build.line(double2(item.x0, item.y0), double2(item.x1, item.y1));
  }
  if (!item.has_curve) {
    return 0;
  }
  const GEO_GarmentCurve &c = item.curve;
  switch (c.kind) {
    case GEO_GARMENT_CURVE_ARC:
      return build.arc(c.centre, c.radius, c.angle_start_deg, c.angle_end_deg, item.flip);
    case GEO_GARMENT_CURVE_CIRCLE:
      return build.circle(c.centre, c.radius);
    case GEO_GARMENT_CURVE_SPLINE:
      return build.spline(c.degree, c.cps, c.weights, c.knots);
    default:
      return build.polyline(c.cps, item.closed);
  }
}

static int import_role(const GEO_GarmentDxfItem &item)
{
  switch (item.layer) {
    case GEO_GARMENT_LAYER_GRAIN:
      return GARMENT_REF_GRAIN;
    case GEO_GARMENT_LAYER_INTERNAL:
      return GARMENT_REF_INTERNAL;
    case GEO_GARMENT_LAYER_CUT:
      return GARMENT_REF_CUT;
    default:
      return item.role == GARMENT_REF_HOLE ? GARMENT_REF_HOLE : GARMENT_REF_OUTER;
  }
}

GarmentDocument *BKE_garment_import_dxf(const std::string &dxf,
                                        char *r_message,
                                        const size_t message_len)
{
  Vector<GEO_GarmentDxfItem> items;
  if (!GEO_garment_read_dxf(dxf, items)) {
    import_message(r_message, message_len, "DXF could not be read");
    return nullptr;
  }
  int piece_max = -1;
  for (const GEO_GarmentDxfItem &item : items) {
    piece_max = std::max(piece_max, item.piece_index);
  }
  if (piece_max < 0) {
    import_message(r_message, message_len, "DXF did not contain a piece");
    return nullptr;
  }

  GarmentDocument *document = BKE_garment_document_new();
  for (int index = 0; index <= piece_max; index++) {
    const GEO_GarmentDxfItem *header = nullptr;
    bool allowances = false;
    for (const GEO_GarmentDxfItem &item : items) {
      if (item.piece_index == index) {
        header = item.piece_header ? &item : header;
        allowances |= item.has_allowance;
      }
    }
    GarmentPiece *piece = BKE_garment_piece_add(
        document,
        nullptr,
        header != nullptr && header->piece_name[0] != '\0' ? header->piece_name : "Piece");
    const int piece_id = piece->id;
    if (header != nullptr && header->body_part >= GARMENT_PART_NONE &&
        header->body_part <= GARMENT_PART_CUFF_LEFT)
    {
      piece->body_part = header->body_part;
    }

    ImportSketch build;
    Vector<int> net_uids;
    for (const GEO_GarmentDxfItem &item : items) {
      if (item.piece_index != index || item.piece_header || item.has_rule || item.has_allowance ||
          item.layer == GEO_GARMENT_LAYER_NOTCH ||
          (allowances && item.layer == GEO_GARMENT_LAYER_CUT))
      {
        continue;
      }
      if (item.has_angle && item.layer == GEO_GARMENT_LAYER_GRAIN) {
        piece->grain_angle_deg = item.grain_angle_deg;
      }
      /* A grain arrow without an edge record only carries the angle. */
      if (item.layer == GEO_GARMENT_LAYER_GRAIN && item.edge_ordinal < 0) {
        continue;
      }
      const int uid = import_entity(build, item);
      if (uid == 0) {
        continue;
      }
      BKE_garment_geometry_ref_add_role(document,
                                        piece,
                                        nullptr,
                                        uid,
                                        0.0,
                                        1.0,
                                        GARMENT_CURVE_DIRECTION_FORWARD,
                                        import_role(item));
      if (item.layer == GEO_GARMENT_LAYER_NET && item.edge_ordinal >= 0) {
        if (net_uids.size() <= item.edge_ordinal) {
          net_uids.resize(item.edge_ordinal + 1, 0);
        }
        net_uids[item.edge_ordinal] = net_uids[item.edge_ordinal] == 0 ?
                                          uid :
                                          net_uids[item.edge_ordinal];
      }
    }
    auto net_uid = [&](const int ordinal) {
      return ordinal >= 0 && ordinal < net_uids.size() ? net_uids[ordinal] : 0;
    };

    for (const GEO_GarmentDxfItem &item : items) {
      if (item.piece_index != index || !item.has_rule || net_uid(item.edge_ordinal) == 0) {
        continue;
      }
      int feature_uid = 0;
      if (item.notch_anchor == GARMENT_ANCHOR_FEATURE) {
        SketchEntity e{};
        e.type = SKETCH_ENT_POINT;
        e.p0 = build.point(double2(item.x0, item.y0), false);
        e.p1 = -1;
        e.p2 = -1;
        feature_uid = build.add(e);
      }
      BKE_garment_notch_add(document,
                            piece_id,
                            net_uid(item.edge_ordinal),
                            item.notch_type,
                            item.notch_anchor,
                            item.notch_direction == GARMENT_CURVE_DIRECTION_REVERSE ?
                                GARMENT_CURVE_DIRECTION_REVERSE :
                                GARMENT_CURVE_DIRECTION_FORWARD,
                            item.notch_anchor == GARMENT_ANCHOR_DISTANCE ? item.notch_value : 0.0,
                            item.notch_anchor == GARMENT_ANCHOR_RATIO ? item.notch_value : 0.0,
                            feature_uid,
                            item.notch_pair);
    }
    for (const GEO_GarmentDxfItem &item : items) {
      if (item.piece_index != index || !item.has_allowance || net_uid(item.edge_ordinal) == 0) {
        continue;
      }
      const auto corner = [](const int value) {
        return value >= GARMENT_CORNER_MITER && value <= GARMENT_CORNER_MIRROR_OTHER ?
                   value :
                   int(GARMENT_CORNER_MITER);
      };
      const int direction = item.allow_direction == GARMENT_CURVE_DIRECTION_REVERSE ?
                                GARMENT_CURVE_DIRECTION_REVERSE :
                                GARMENT_CURVE_DIRECTION_FORWARD;
      if (item.allow_hem) {
        if (GarmentHem *hem = BKE_garment_hem_add(document,
                                                  piece_id,
                                                  net_uid(item.edge_ordinal),
                                                  direction,
                                                  std::max(0.0, item.allow_width_start)))
        {
          hem->corner_start = corner(item.allow_corner_start);
          hem->corner_end = corner(item.allow_corner_end);
        }
        continue;
      }
      BKE_garment_allowance_add(document,
                                piece_id,
                                net_uid(item.edge_ordinal),
                                direction,
                                std::max(0.0, item.allow_width_start),
                                std::max(0.0, item.allow_width_end),
                                corner(item.allow_corner_start),
                                corner(item.allow_corner_end));
    }
    for (const GEO_GarmentDxfItem &item : items) {
      if (item.piece_index == index && item.has_point && item.layer == GEO_GARMENT_LAYER_DRILL) {
        BKE_garment_drill_add(document, piece_id, item.px, item.py);
      }
    }
    garment_own_sketch(document, piece_id, build.finish());
  }

  import_message(r_message, message_len, "");
  return document;
}

const ::Sketch *BKE_garment_import_sketch(const GarmentDocument *imported, const int index)
{
  int i = 0;
  for (const GarmentPiece &piece : imported->pieces) {
    if (i++ == index) {
      return garment_bound_sketch(imported, piece.id);
    }
  }
  return nullptr;
}

bool BKE_garment_import_merge(GarmentDocument *document,
                              const GarmentDocument *imported,
                              const Span<Object *> objects,
                              Vector<int> &r_piece_ids,
                              char *r_message,
                              const size_t message_len)
{
  r_piece_ids.clear();
  if (document == nullptr || imported == nullptr || objects.size() != imported->pieces.count()) {
    import_message(r_message, message_len, "One object is needed for each imported piece");
    return false;
  }
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    import_message(r_message, message_len, "Garment document failed precheck");
    return false;
  }
  GarmentDocument *candidate = transaction.candidate;
  bool ok = true;
  int index = 0;
  for (const GarmentPiece &source : imported->pieces) {
    Object *object = objects[index++];
    GarmentPiece *piece = BKE_garment_piece_add(candidate, object, source.name);
    if (piece == nullptr) {
      ok = false;
      break;
    }
    const int piece_id = piece->id;
    piece->body_part = source.body_part;
    piece->grain_angle_deg = source.grain_angle_deg;
    for (const GarmentGeometryRef &ref : source.refs) {
      ok &= BKE_garment_geometry_ref_add_role(candidate,
                                              piece,
                                              object,
                                              ref.entity_uid,
                                              ref.interval_start,
                                              ref.interval_end,
                                              ref.direction,
                                              ref.role) != nullptr;
    }
    for (const GarmentNotch &notch : imported->notches) {
      if (notch.piece_id == source.id) {
        ok &= BKE_garment_notch_add(candidate,
                                    piece_id,
                                    notch.entity_uid,
                                    notch.type,
                                    notch.anchor,
                                    notch.direction,
                                    notch.distance_mm,
                                    notch.ratio,
                                    notch.feature_uid,
                                    notch.pair_id) != nullptr;
      }
    }
    for (const GarmentAllowance &allowance : imported->allowances) {
      if (allowance.piece_id == source.id) {
        ok &= BKE_garment_allowance_add(candidate,
                                        piece_id,
                                        allowance.entity_uid,
                                        allowance.direction,
                                        allowance.width_start,
                                        allowance.width_end,
                                        allowance.corner_start,
                                        allowance.corner_end) != nullptr;
      }
    }
    for (const GarmentHem &hem : imported->hems) {
      if (hem.piece_id == source.id) {
        GarmentHem *added = BKE_garment_hem_add(
            candidate, piece_id, hem.entity_uid, hem.direction, hem.fold_depth_mm);
        ok &= added != nullptr;
        if (added != nullptr) {
          added->corner_start = hem.corner_start;
          added->corner_end = hem.corner_end;
        }
      }
    }
    for (const GarmentDrill &drill : imported->drills) {
      if (drill.piece_id == source.id) {
        ok &= BKE_garment_drill_add(candidate, piece_id, drill.x, drill.y) != nullptr;
      }
    }
    r_piece_ids.append(piece_id);
  }
  if (!ok) {
    BKE_garment_transaction_cancel(&transaction);
    r_piece_ids.clear();
    import_message(r_message, message_len, "Could not add the imported pieces");
    return false;
  }
  BKE_garment_cache_clear(candidate);
  char message[256] = {};
  if (BKE_garment_transaction_commit(&transaction, message, sizeof(message)) != GARMENT_TXN_OK) {
    r_piece_ids.clear();
    import_message(
        r_message, message_len, message[0] != '\0' ? message : "Import was not committed");
    return false;
  }
  import_message(r_message, message_len, "");
  return true;
}

}  // namespace blender
