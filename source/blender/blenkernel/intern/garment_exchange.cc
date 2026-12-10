/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * SVG and DXF export. Geometry text is produced by GEO_garment_io. Each edge is written exactly
 * (see #GEO_GarmentCurve), with the records that let #BKE_garment_import_dxf
 * (garment_dxf_import.cc) build the same pattern again: notch rules with their direction, seam
 * allowances, the grain, and each piece's body part.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "MEM_guardedalloc.h"

#include "BLI_listbase.hh"
#include "BLI_math_constants.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"

#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_board.hh"
#include "BKE_sketch.hh"
#include "BKE_sketch_geom.hh"

#include "GEO_garment_io.hh"

#include "garment_internal.hh"

namespace blender {

using namespace geometry;

/** Curved edges are sampled this finely for the SVG and for curves DXF cannot hold exactly. */
constexpr double EXCHANGE_SAMPLE_MM = 2.0;

static bool garment_blocked(const GarmentDocument *document)
{
  if (document == nullptr) {
    return true;
  }
  for (const GarmentDiagnostic &diag : document->diagnostics) {
    if (diag.severity >= GARMENT_DIAG_ERROR) {
      return true;
    }
  }
  return false;
}

static void garment_message(char *r_message, const size_t message_len, const char *text)
{
  if (r_message != nullptr && message_len > 0) {
    BLI_strncpy(r_message, text != nullptr ? text : "", message_len);
  }
}

/** Samples along \a ref's stretch of its entity, in the entity's own direction. */
static Vector<double2> exchange_samples(const Sketch *sketch, const GarmentGeometryRef &ref)
{
  double length = 0.0;
  BKE_garment_entity_length(sketch, ref.entity_uid, ref.interval_start, ref.interval_end, &length);
  const int count = std::clamp(int(std::ceil(length / EXCHANGE_SAMPLE_MM)), 1, 4096);
  Vector<double2> points;
  for (int i = 0; i <= count; i++) {
    const double f = ref.interval_start + (ref.interval_end - ref.interval_start) * i / count;
    double2 p;
    BKE_garment_net_point(sketch, ref.entity_uid, f, &p.x, &p.y);
    points.append(p);
  }
  return points;
}

/**
 * \a ref's edge as the DXF entity that holds it exactly, in the entity's own direction: a line,
 * an arc (written counter-clockwise, flipped when it turns the other way), a circle, or an open
 * spline with its knots and weights. Anything else, or a part of an entity, is sampled.
 */
static void exchange_curve(const Sketch *sketch,
                           const GarmentGeometryRef &ref,
                           geometry::GEO_GarmentExportItem &r_item)
{
  r_item.points = exchange_samples(sketch, ref);
  int index = -1;
  for (int i = 0; i < sketch->entities_num; i++) {
    index = sketch->entities[i].uid == ref.entity_uid ? i : index;
  }
  SketchCurve curve;
  const bool whole = ref.interval_start <= 1.0e-12 && ref.interval_end >= 1.0 - 1.0e-12;
  if (index < 0 || !whole || !BKE_sketch_curve_build(sketch, index, curve) || !curve.valid()) {
    return;
  }
  const SketchEntity &entity = sketch->entities[index];
  GEO_GarmentCurve &out = r_item.curve;
  if (entity.type == SKETCH_ENT_LINE) {
    r_item.points = {r_item.points.first(), r_item.points.last()};
  }
  else if (entity.type == SKETCH_ENT_ARC && entity.p1 >= 0 && entity.p2 >= 0) {
    const double2 centre(sketch->points[entity.p0].co[0], sketch->points[entity.p0].co[1]);
    const double2 start = r_item.points.first();
    const double2 end = r_item.points.last();
    const bool ccw = entity.sweep > 0.0f;
    const double2 from = ccw ? start : end;
    const double2 to = ccw ? end : start;
    out.kind = GEO_GARMENT_CURVE_ARC;
    out.centre = centre;
    out.radius = math::distance(start, centre);
    out.angle_start_deg = RAD2DEG(std::atan2(from.y - centre.y, from.x - centre.x));
    out.angle_end_deg = RAD2DEG(std::atan2(to.y - centre.y, to.x - centre.x));
    r_item.flip = !ccw;
  }
  else if (entity.type == SKETCH_ENT_ARC) {
    out.kind = GEO_GARMENT_CURVE_CIRCLE;
    out.centre = curve.c;
    out.radius = curve.rx;
  }
  else if (curve.type == SKETCH_CURVE_SPLINE && !curve.periodic &&
           curve.knots.size() == curve.cp.size() + curve.degree + 1)
  {
    out.kind = GEO_GARMENT_CURVE_SPLINE;
    out.degree = curve.degree;
    out.cps = curve.cp;
    out.knots = curve.knots;
    bool rational = false;
    for (const double w : curve.w) {
      rational |= std::abs(w - 1.0) > 1.0e-12;
    }
    if (rational) {
      out.weights = curve.w;
    }
  }
}

/** The net ordinal of \a entity_uid: its place among the piece's valid outer and hole edges. */
static int garment_net_ordinal(const GarmentPiece &piece, const int entity_uid)
{
  int ordinal = 0;
  for (const GarmentGeometryRef &ref : piece.refs) {
    if ((ref.role != GARMENT_REF_OUTER && ref.role != GARMENT_REF_HOLE) ||
        (ref.flags & GARMENT_LINK_INVALID) != 0)
    {
      continue;
    }
    if (ref.entity_uid == entity_uid) {
      return ordinal;
    }
    ordinal++;
  }
  return -1;
}

static void garment_collect_items(const GarmentDocument *document,
                                  const bool include_cut,
                                  Vector<geometry::GEO_GarmentExportItem> &r_items)
{
  /* Notch marks and grain arrows as the board draws them. */
  GarmentBoardMarks marks;
  BKE_garment_board_marks(document, marks);
  int piece_index = 0;
  for (const GarmentPiece &piece : document->pieces) {
    geometry::GEO_GarmentExportItem header;
    header.piece_header = true;
    header.layer = GEO_GARMENT_LAYER_NET;
    header.piece_index = piece_index;
    header.body_part = piece.body_part;
    STRNCPY(header.piece_name, piece.name);
    r_items.append(header);

    const Sketch *sketch = garment_bound_sketch(document, piece.id);
    int ordinal = 0;
    bool grain_ref = false;
    if (sketch != nullptr) {
      for (const GarmentGeometryRef &ref : piece.refs) {
        if ((ref.flags & GARMENT_LINK_INVALID) != 0) {
          continue;
        }
        if (ref.role != GARMENT_REF_OUTER && ref.role != GARMENT_REF_HOLE &&
            ref.role != GARMENT_REF_GRAIN && ref.role != GARMENT_REF_INTERNAL)
        {
          continue;
        }
        geometry::GEO_GarmentExportItem item;
        item.piece_index = piece_index;
        item.role = ref.role;
        exchange_curve(sketch, ref, item);
        if (ref.role == GARMENT_REF_OUTER || ref.role == GARMENT_REF_HOLE) {
          item.layer = GEO_GARMENT_LAYER_NET;
          item.edge_ordinal = ordinal++;
        }
        else if (ref.role == GARMENT_REF_GRAIN) {
          item.layer = GEO_GARMENT_LAYER_GRAIN;
          item.has_angle = true;
          item.grain_angle_deg = piece.grain_angle_deg;
          item.edge_ordinal = 0;
          grain_ref = true;
        }
        else {
          item.layer = GEO_GARMENT_LAYER_INTERNAL;
          item.edge_ordinal = 0;
        }
        r_items.append(item);
      }
    }
    /* Without a grain line in the sketch, the board's arrow carries the angle. */
    for (const GarmentBoardGrain &grain : marks.grains) {
      if (grain.piece_id == piece.id && !grain_ref) {
        geometry::GEO_GarmentExportItem item;
        item.layer = GEO_GARMENT_LAYER_GRAIN;
        item.piece_index = piece_index;
        item.has_angle = true;
        item.grain_angle_deg = piece.grain_angle_deg;
        item.points = {grain.from, grain.to};
        r_items.append(item);
      }
    }

    bool allowed = false;
    for (const GarmentAllowance &allowance : document->allowances) {
      allowed |= allowance.piece_id == piece.id;
    }
    for (const GarmentHem &hem : document->hems) {
      allowed |= hem.piece_id == piece.id;
    }
    /* Without allowances the net is the cut line: no CUT layer. */
    if (include_cut && sketch != nullptr && allowed) {
      GarmentCutLine cut;
      Vector<double2> points;
      if (BKE_garment_piece_cut_line(const_cast<GarmentDocument *>(document),
                                     piece.id,
                                     cut,
                                     points,
                                     false) &&
          points.size() >= 2)
      {
        geometry::GEO_GarmentExportItem item;
        item.layer = GEO_GARMENT_LAYER_CUT;
        item.piece_index = piece_index;
        item.role = GARMENT_REF_CUT;
        item.edge_ordinal = 0;
        item.closed = true;
        item.points = std::move(points);
        r_items.append(item);
      }
      /* The allowances that make it, so the cut line can be derived again. */
      for (const GarmentAllowance &allowance : document->allowances) {
        const int net = garment_net_ordinal(piece, allowance.entity_uid);
        if (allowance.piece_id != piece.id || (allowance.flags & GARMENT_LINK_INVALID) != 0 ||
            net < 0)
        {
          continue;
        }
        geometry::GEO_GarmentExportItem item;
        item.layer = GEO_GARMENT_LAYER_CUT;
        item.piece_index = piece_index;
        item.edge_ordinal = net;
        item.has_allowance = true;
        item.allow_width_start = allowance.width_start;
        item.allow_width_end = allowance.width_end;
        item.allow_corner_start = allowance.corner_start;
        item.allow_corner_end = allowance.corner_end;
        item.allow_direction = allowance.direction;
        r_items.append(item);
      }
      for (const GarmentHem &hem : document->hems) {
        const int net = garment_net_ordinal(piece, hem.entity_uid);
        if (hem.piece_id != piece.id || (hem.flags & GARMENT_LINK_INVALID) != 0 || net < 0) {
          continue;
        }
        geometry::GEO_GarmentExportItem item;
        item.layer = GEO_GARMENT_LAYER_CUT;
        item.piece_index = piece_index;
        item.edge_ordinal = net;
        item.has_allowance = true;
        item.allow_hem = true;
        item.allow_width_start = item.allow_width_end = hem.fold_depth_mm;
        item.allow_corner_start = hem.corner_start;
        item.allow_corner_end = hem.corner_end;
        item.allow_direction = hem.direction;
        r_items.append(item);
      }
    }

    if (sketch != nullptr) {
      for (const GarmentNotch &notch : document->notches) {
        if (notch.piece_id != piece.id || (notch.flags & GARMENT_LINK_INVALID) != 0) {
          continue;
        }
        const GarmentBoardNotch *mark = nullptr;
        for (const GarmentBoardNotch &iter : marks.notches) {
          mark = iter.notch_id == notch.id ? &iter : mark;
        }
        if (mark == nullptr) {
          continue;
        }
        geometry::GEO_GarmentExportItem item;
        item.layer = GEO_GARMENT_LAYER_NOTCH;
        item.piece_index = piece_index;
        item.has_rule = true;
        item.edge_ordinal = garment_net_ordinal(piece, notch.entity_uid);
        item.notch_type = notch.type;
        item.notch_anchor = notch.anchor;
        item.notch_pair = notch.pair_id;
        item.notch_direction = notch.direction;
        if (notch.anchor == GARMENT_ANCHOR_DISTANCE) {
          item.notch_value = notch.distance_mm;
        }
        else if (notch.anchor == GARMENT_ANCHOR_RATIO) {
          item.notch_value = notch.ratio;
        }
        /* The DXF cuts notches in from the cut line, as the board draws them. The SVG has only
         * the net, so there a notch is a slit into the piece from the net line; so is a feature
         * notch, whose first point is its feature point when it is read back. */
        GarmentNotchPlace place;
        const bool from_cut = include_cut && notch.anchor != GARMENT_ANCHOR_FEATURE;
        if (from_cut || !BKE_garment_notch_locate(document, &notch, place) || place.ok == 0) {
          item.points = {mark->base, mark->tip};
        }
        else {
          const double2 net(place.x, place.y);
          const double2 out = math::distance(mark->base, net) > 1.0e-6 ?
                                  math::normalize(mark->base - net) :
                                  math::normalize(mark->tip - mark->base);
          item.points = {net, net - out * GARMENT_BOARD_NOTCH_MM};
        }
        r_items.append(item);
      }
    }

    for (const GarmentDrill &drill : document->drills) {
      if (drill.piece_id != piece.id || (drill.flags & GARMENT_LINK_INVALID) != 0) {
        continue;
      }
      geometry::GEO_GarmentExportItem item;
      item.layer = GEO_GARMENT_LAYER_DRILL;
      item.piece_index = piece_index;
      item.points.append(double2{drill.x, drill.y});
      r_items.append(item);
    }
    piece_index++;
  }
}

bool BKE_garment_export_svg(const GarmentDocument *document,
                            std::string &r_svg,
                            char *r_message,
                            const size_t message_len)
{
  r_svg.clear();
  if (garment_blocked(document)) {
    garment_message(r_message, message_len, "SVG export refused because a diagnostic has an error");
    return false;
  }
  Vector<geometry::GEO_GarmentExportItem> items;
  garment_collect_items(document, false, items);
  r_svg = geometry::GEO_garment_write_svg(items);
  garment_message(r_message, message_len, "");
  return r_svg.find("mm") != std::string::npos;
}

bool BKE_garment_export_dxf(const GarmentDocument *document,
                            std::string &r_dxf,
                            char *r_message,
                            const size_t message_len)
{
  r_dxf.clear();
  if (garment_blocked(document)) {
    garment_message(r_message, message_len, "DXF export refused because a diagnostic has an error");
    return false;
  }
  Vector<geometry::GEO_GarmentExportItem> items;
  garment_collect_items(document, true, items);
  r_dxf = geometry::GEO_garment_write_dxf(items);
  if (!geometry::GEO_garment_dxf_layers_ok(r_dxf)) {
    r_dxf.clear();
    garment_message(r_message, message_len, "DXF contained a layer outside the pattern set");
    return false;
  }
  garment_message(r_message, message_len, "");
  return true;
}

static bool garment_write_text(const char *filepath, const std::string &text)
{
  if (filepath == nullptr || filepath[0] == '\0') {
    return false;
  }
  FILE *file = fopen(filepath, "wb");
  if (file == nullptr) {
    return false;
  }
  const size_t written = fwrite(text.data(), 1, text.size(), file);
  fclose(file);
  return written == text.size();
}

bool BKE_garment_export_svg_file(const GarmentDocument *document,
                                 const char *filepath,
                                 char *r_message,
                                 const size_t message_len)
{
  std::string svg;
  if (!BKE_garment_export_svg(document, svg, r_message, message_len)) {
    return false;
  }
  if (!garment_write_text(filepath, svg)) {
    garment_message(r_message, message_len, "Could not write the SVG file");
    return false;
  }
  return true;
}

bool BKE_garment_export_dxf_file(const GarmentDocument *document,
                                 const char *filepath,
                                 char *r_message,
                                 const size_t message_len)
{
  std::string dxf;
  if (!BKE_garment_export_dxf(document, dxf, r_message, message_len)) {
    return false;
  }
  if (!garment_write_text(filepath, dxf)) {
    garment_message(r_message, message_len, "Could not write the DXF file");
    return false;
  }
  return true;
}

}  // namespace blender
