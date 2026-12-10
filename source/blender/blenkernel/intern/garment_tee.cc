/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"

#include "DNA_object_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_mirror.hh"
#include "BKE_garment_sew.hh"
#include "BKE_garment_tee.hh"
#include "BKE_sketch.hh"
#include "BKE_sketch_geom.hh"

#include "GEO_garment_offset.hh"

#include "garment_internal.hh"

namespace blender {

static const GarmentTeeParameter tee_parameters[] = {
    {"bust", "人体胸围 (mm)", &GarmentTeeSpec::bust_mm, 700, 1300},
    {"neck", "人体颈围 (mm)", &GarmentTeeSpec::neck_mm, 280, 500},
    {"back_width", "人体背宽 (mm)", &GarmentTeeSpec::back_width_mm, 280, 480},
    {"armscye_depth", "制版袖窿深 (mm)", &GarmentTeeSpec::armscye_depth_mm, 150, 300},
    {"chest_ease", "胸围松量 (mm)", &GarmentTeeSpec::chest_ease_mm, 40, 160},
    {"length", "颈肩点到下摆 (mm)", &GarmentTeeSpec::length_mm, 450, 850},
    {"sleeve_length", "袖中线长 (mm)", &GarmentTeeSpec::sleeve_length_mm, 160, 350},
    {"cap_height", "袖山高 (mm)", &GarmentTeeSpec::cap_height_mm, 60, 140},
    {"sleeve_width", "袖肥 (mm)", &GarmentTeeSpec::sleeve_width_mm, 320, 520},
    {"cap_ease", "袖山吃势 (mm)", &GarmentTeeSpec::cap_ease_mm, 0, 20},
    {"hem_flare", "半片下摆外放 (mm)", &GarmentTeeSpec::hem_flare_mm, 0, 30},
    {"sleeve_taper", "袖口单侧收进 (mm)", &GarmentTeeSpec::sleeve_taper_mm, 0, 30},
};

Span<GarmentTeeParameter> BKE_garment_tee_parameters()
{
  return {tee_parameters, ARRAY_SIZE(tee_parameters)};
}

static void tee_message(char *r_message, const size_t len, const char *text)
{
  if (r_message != nullptr && len > 0) {
    BLI_strncpy(r_message, text, len);
  }
}

bool BKE_garment_tee_spec_validate(const GarmentTeeSpec &spec,
                                   char *r_message,
                                   const size_t message_len)
{
  for (const GarmentTeeParameter &p : tee_parameters) {
    const double v = spec.*p.value;
    if (!std::isfinite(v) || v < p.min || v > p.max) {
      char text[192];
      SNPRINTF(text, "%s must be finite and within %g..%g mm", p.identifier, p.min, p.max);
      tee_message(r_message, message_len, text);
      return false;
    }
  }
  if (spec.sleeve_length_mm <= spec.cap_height_mm + 30.0 ||
      0.5 * spec.back_width_mm + 10.0 >= 0.25 * (spec.bust_mm + spec.chest_ease_mm) - 15.0)
  {
    tee_message(
        r_message, message_len, "Sleeve length or back width is incompatible with the draft");
    return false;
  }
  tee_message(r_message, message_len, "");
  return true;
}

static const GarmentPiece *tee_piece(const GarmentDocument *doc, const int id)
{
  if (doc != nullptr) {
    for (const GarmentPiece &piece : doc->pieces) {
      if (piece.id == id) {
        return &piece;
      }
    }
  }
  return nullptr;
}

static double2 tee_rotated(const double2 &v, const double angle)
{
  return {std::cos(angle) * v.x - std::sin(angle) * v.y,
          std::sin(angle) * v.x + std::cos(angle) * v.y};
}

/** Solve the circular hem's perpendicular junction with the flared side seam. */
static double2 tee_hem_side(const double2 &underarm, const double flare)
{
  if (flare == 0.0) {
    return {underarm.x, 0.0};
  }
  const double k = underarm.x / flare;
  const double a = 2.0 * k + 1.0;
  const double b = -2.0 * underarm.y * k;
  const double c = std::pow(underarm.x + flare, 2) - underarm.y * underarm.y;
  const double drop = (-b + std::sqrt(b * b - 4.0 * a * c)) / (2.0 * a);
  return {underarm.x + flare, underarm.y - drop};
}

static std::ostringstream tee_text()
{
  std::ostringstream text;
  text.imbue(std::locale::classic());
  text << std::fixed << std::setprecision(6);
  return text;
}

static void tee_points(std::ostringstream &text, const Span<double2> points, const int free_point)
{
  for (const int i : points.index_range()) {
    text << "point " << points[i].x << ' ' << points[i].y;
    text << (i == free_point ? "\n" : " fixed\n");
  }
}

static std::string tee_body_definition(const GarmentTeeSpec &s, const bool front)
{
  const double width = (s.bust_mm + s.chest_ease_mm) / 4.0;
  const double nx = s.neck_mm / 5.0 + 12.5;
  const double sx = s.back_width_mm / 2.0 + 10.0;
  const double neck_scale = s.neck_mm / 380.0;
  const double depth_scale = s.armscye_depth_mm / 214.0;
  const double2 ua(width, s.length_mm - s.armscye_depth_mm - 16.498);
  const double2 sp(sx, s.length_mm - (sx - nx) * (34.498 / 98.5));
  const double2 hnp(nx, s.length_mm);
  const double2 neck(0, s.length_mm - (front ? 77.498 : 16.498) * neck_scale);
  const double2 hem = tee_hem_side(ua, s.hem_flare_mm);
  const double angle = std::atan2(s.hem_flare_mm, ua.y - hem.y) - std::atan2(10.0, 412.851628);
  const double2 c1 = ua + tee_rotated(double2(-49.485, -1.199), angle) * depth_scale;
  const double2 c2 = sp + double2(-22.841, -65.216) * depth_scale;
  const double2 nc1 = hnp +
                      (front ? double2(-14.213, -40.583) : double2(-5.619, -16.044)) * neck_scale;
  const double2 nc2((front ? 49.0 : 55.0) * nx / 88.5, neck.y);
  /* The default definitions retain the six-decimal fixture and its free arc endpoint. */
  const double2 center = s.hem_flare_mm == 0.0 ?
                             double2(0) :
                             double2(0, ua.y + ua.x / s.hem_flare_mm * (ua.y - hem.y));
  const std::array<double2, 11> points = {
      double2(0), hem, ua, sp, hnp, neck, center, c1, c2, nc1, nc2};
  auto text = tee_text();
  tee_points(text, points, s.hem_flare_mm == 0.0 ? -1 : 1);
  if (s.hem_flare_mm == 0.0) {
    text << "line 0 1\n";
  }
  else {
    const double sweep = std::atan2(hem.x, center.y - hem.y) * 180.0 / M_PI;
    text << "arc 6 0 1 " << sweep << '\n';
  }
  text << "line 1 2\nspline 4 2 7 8 3\nline 3 4\nspline 4 4 9 10 5\nline 5 0\n";
  return text.str();
}

static double tee_bezier_length(const std::array<double2, 4> &p)
{
  double len = 0.0;
  double2 prev = p[0];
  for (int i = 1; i <= 1024; i++) {
    const double t = double(i) / 1024;
    const double u = 1.0 - t;
    const double2 next = u * u * u * p[0] + 3 * u * u * t * p[1] + 3 * u * t * t * p[2] +
                         t * t * t * p[3];
    len += math::distance(prev, next);
    prev = next;
  }
  return len;
}

/** Scale tangent handles together, preserving end tangents and the cap's permitted S shape. */
static bool tee_fit_cap(std::array<double2, 4> &p, const double target)
{
  if (std::abs(tee_bezier_length(p) - target) < 0.0001) {
    return true;
  }
  const double2 v1 = p[1] - p[0];
  const double2 v2 = p[2] - p[3];
  auto at = [&](const double scale) {
    return std::array<double2, 4>{p[0], p[0] + scale * v1, p[3] + scale * v2, p[3]};
  };
  if (target <= math::distance(p[0], p[3]) || target > tee_bezier_length(at(2.5))) {
    return false;
  }
  double lo = 0.0;
  double hi = 2.5;
  for (int i = 0; i < 48; i++) {
    const double mid = (lo + hi) / 2;
    (tee_bezier_length(at(mid)) < target ? lo : hi) = mid;
  }
  p = at((lo + hi) / 2);
  return true;
}

static bool tee_sleeve_definition(const GarmentTeeSpec &s,
                                  const double armhole,
                                  std::string &r_definition)
{
  const double half = s.sleeve_width_mm / 2.0;
  const double hem_x = half - s.sleeve_taper_mm;
  const double ua_y = s.sleeve_length_mm - s.cap_height_mm;
  const double angle = std::atan2(s.sleeve_taper_mm, ua_y) - std::atan2(15.0, 112.4);
  const double2 offset = tee_rotated(double2(59.949, 8.0), angle);
  std::array<double2, 4> front = {double2(210 - half, ua_y),
                                  double2(210 - half, ua_y) + offset,
                                  double2(210 - 82.921 * half / 201.6, s.sleeve_length_mm),
                                  double2(210, s.sleeve_length_mm)};
  std::array<double2, 4> back = {double2(210 + half, ua_y),
                                 double2(210 + half - offset.x, ua_y + offset.y),
                                 double2(210 + 98.769 * half / 201.6, s.sleeve_length_mm),
                                 double2(210, s.sleeve_length_mm)};
  if (!tee_fit_cap(front, armhole + s.cap_ease_mm * 0.45) ||
      !tee_fit_cap(back, armhole + s.cap_ease_mm * 0.55))
  {
    return false;
  }
  const double2 center = s.sleeve_taper_mm == 0.0 ?
                             double2(210, 0) :
                             double2(210, ua_y - ua_y * half / s.sleeve_taper_mm);
  const std::array<double2, 10> points = {front[0],
                                          front[3],
                                          back[0],
                                          double2(210 + hem_x, 0),
                                          double2(210 - hem_x, 0),
                                          front[1],
                                          front[2],
                                          back[2],
                                          back[1],
                                          center};
  auto text = tee_text();
  tee_points(text, points, s.sleeve_taper_mm == 0.0 ? -1 : 4);
  text << "spline 4 0 5 6 1\nspline 4 1 7 8 2\nline 2 3\n";
  if (s.sleeve_taper_mm == 0.0) {
    text << "line 3 4\n";
  }
  else {
    const double sweep = (std::atan2(points[4].y - center.y, points[4].x - center.x) -
                          std::atan2(points[3].y - center.y, points[3].x - center.x)) *
                         180.0 / M_PI;
    text << "arc 9 3 4 " << sweep << '\n';
  }
  text << "line 4 0\n";
  r_definition = text.str();
  return true;
}

static Sketch *tee_sketch(const std::string &definition, char *r_message, const size_t len)
{
  Sketch *sketch = BKE_sketch_new();
  const char *err = nullptr;
  if (!BKE_sketch_parse(sketch, definition.c_str(), 24, &err) ||
      !BKE_sketch_solve(sketch, nullptr, &err))
  {
    tee_message(r_message, len, err != nullptr ? err : "Could not draft the sketch");
    BKE_sketch_free(sketch);
    return nullptr;
  }
  for (int i = 0; i < sketch->entities_num; i++) {
    sketch->entities[i].uid = i + 1;
  }
  sketch->next_uid = sketch->entities_num + 1;
  return sketch;
}

static bool tee_read_refs(const GarmentDocument *doc, GarmentTeeRefs &r_refs)
{
  r_refs = {};
  if (doc == nullptr || doc->pieces.count() != 4) {
    return false;
  }
  int i = 0;
  for (const GarmentPiece &piece : doc->pieces) {
    r_refs.pieces[i] = piece.id;
    int j = 0;
    for (const GarmentGeometryRef &ref : piece.refs) {
      if (i < 2 && j < 6) {
        r_refs.body[i][j] = ref.entity_uid;
      }
      else if (i == 2 && j < 5) {
        r_refs.sleeve[j] = ref.entity_uid;
      }
      j++;
    }
    i++;
  }
  return true;
}

GarmentDocument *BKE_garment_tee_create(const GarmentTeeSpec &spec,
                                        GarmentTeeRefs &r_refs,
                                        char *r_message,
                                        const size_t message_len)
{
  r_refs = {};
  if (!BKE_garment_tee_spec_validate(spec, r_message, message_len)) {
    return nullptr;
  }
  GarmentDocument *doc = BKE_garment_document_new();
  auto fail = [&]() -> GarmentDocument * {
    BKE_garment_document_free(doc);
    r_refs = {};
    return nullptr;
  };
  for (int i = 0; i < 3; i++) {
    std::string definition;
    if (i < 2) {
      definition = tee_body_definition(spec, i == 0);
    }
    else {
      /* Integrate the actual solved armhole, rather than an approximate edge length. */
      const Sketch *body = BKE_garment_import_sketch(doc, 0);
      SketchCurve curve;
      BKE_sketch_curve_build(body, 2, curve);
      double length = 0.0;
      double2 prev = curve.start();
      for (int k = 1; k <= 1024; k++) {
        const double2 next = curve.eval(curve.at_frac(double(k) / 1024));
        length += math::distance(prev, next);
        prev = next;
      }
      if (!tee_sleeve_definition(spec, length, definition)) {
        tee_message(
            r_message, message_len, "Sleeve width/height cannot match the armhole and ease");
        return fail();
      }
    }
    Sketch *sketch = tee_sketch(definition, r_message, message_len);
    if (sketch == nullptr) {
      return fail();
    }
    GarmentPiece *piece = BKE_garment_piece_add(doc,
                                                nullptr,
                                                i == 0 ? "Front" :
                                                i == 1 ? "Back" :
                                                         "Sleeve");
    piece->body_part = i == 0 ? GARMENT_PART_FRONT :
                       i == 1 ? GARMENT_PART_BACK :
                                GARMENT_PART_SLEEVE_LEFT;
    piece->grain_angle_deg = 90.0;
    for (int e = 0; e < sketch->entities_num; e++) {
      BKE_garment_geometry_ref_add_role(
          doc, piece, nullptr, sketch->entities[e].uid, 0, 1, 1, GARMENT_REF_OUTER);
    }
    garment_own_sketch(doc, piece->id, sketch);
    r_refs.pieces[i] = piece->id;
    for (int e = 0; e < sketch->entities_num; e++) {
      (i < 2 ? r_refs.body[i][e] : r_refs.sleeve[e]) = sketch->entities[e].uid;
    }
  }
  auto seam = [&](const std::initializer_list<std::array<int, 3>> a,
                  const std::initializer_list<std::array<int, 3>> b,
                  const double ease) {
    GarmentSeam *s = BKE_garment_seam_add(doc, ease);
    for (const bool side : {true, false}) {
      for (const auto &span : side ? a : b) {
        const int p = span[0];
        const int uid = p < 2 ? r_refs.body[p][span[1]] : r_refs.sleeve[span[1]];
        BKE_garment_seam_interval_add(doc, s, side, r_refs.pieces[p], uid, 0, 1, span[2]);
      }
    }
  };
  seam({{0, 3, 1}}, {{1, 3, 1}}, 0);
  seam({{2, 0, 1}, {2, 1, 1}}, {{0, 2, 1}, {1, 2, -1}}, spec.cap_ease_mm);
  seam({{2, 2, 1}}, {{2, 4, -1}}, 0);
  seam({{0, 1, 1}}, {{1, 1, 1}}, 0);
  auto notch = [&](const int p,
                   const int edge,
                   const int pair,
                   const bool ratio,
                   const double v,
                   const int dir) {
    const int uid = p < 2 ? r_refs.body[p][edge] : r_refs.sleeve[edge];
    BKE_garment_notch_add(doc,
                          r_refs.pieces[p],
                          uid,
                          GARMENT_NOTCH_SLIT,
                          ratio ? GARMENT_ANCHOR_RATIO : GARMENT_ANCHOR_DISTANCE,
                          dir,
                          ratio ? 0 : v,
                          ratio ? v : 0,
                          0,
                          pair);
  };
  notch(0, 2, 1, false, 80, 1);
  notch(2, 0, 1, false, 80, 1);
  notch(1, 2, 2, false, 100, 1);
  notch(1, 2, 3, false, 110, 1);
  notch(2, 1, 2, false, 100, -1);
  notch(2, 1, 3, false, 110, -1);
  notch(0, 2, 4, true, 1, 1);
  notch(2, 0, 4, true, 1, 1);
  for (int i = 0; i < 2; i++) {
    Sketch *sketch = const_cast<Sketch *>(BKE_garment_import_sketch(doc, i));
    Vector<int> uids;
    for (int e = 0; e < 5; e++) {
      uids.append(r_refs.body[i][e]);
    }
    Vector<std::pair<int, int>> pairs;
    const char *err = nullptr;
    if (!BKE_garment_sketch_unfold(sketch, r_refs.body[i][5], uids, pairs, &err) ||
        !BKE_sketch_solve(sketch, nullptr, &err))
    {
      tee_message(r_message, message_len, err != nullptr ? err : "Could not unfold the draft");
      return fail();
    }
    if (!BKE_garment_piece_unfold(
            doc, r_refs.pieces[i], r_refs.body[i][5], nullptr, nullptr, r_message, message_len))
    {
      return fail();
    }
  }
  const int mirror = BKE_garment_piece_clone(
      doc, r_refs.pieces[2], nullptr, "Sleeve.R", true, nullptr, nullptr, r_message, message_len);
  if (mirror == 0) {
    return fail();
  }
  r_refs.pieces[3] = mirror;
  BKE_garment_sketch_bind(doc, mirror, BKE_garment_import_sketch(doc, 2));
  Vector<GarmentTeeRule> rules;
  if (!BKE_garment_tee_check(doc, spec, r_refs, rules)) {
    const auto bad = std::find_if(
        rules.begin(), rules.end(), [](const auto &r) { return !r.passed; });
    if (bad != rules.end()) {
      char text[256];
      SNPRINTF(text,
               "Rule %d: %s = %.4g %s (expected %.4g..%.4g)",
               bad->number,
               bad->label.c_str(),
               bad->value,
               bad->unit.c_str(),
               bad->lower,
               bad->upper);
      tee_message(r_message, message_len, text);
    }
    else {
      tee_message(r_message, message_len, "Invalid tee draft");
    }
    return fail();
  }
  tee_message(r_message, message_len, "");
  return doc;
}

bool BKE_garment_tee_merge(GarmentDocument *document,
                           const GarmentDocument *draft,
                           const Span<Object *> objects,
                           GarmentTeeRefs &r_refs,
                           char *r_message,
                           const size_t message_len)
{
  GarmentTeeRefs source_refs;
  r_refs = {};
  if (!tee_read_refs(draft, source_refs) || objects.size() != 4) {
    tee_message(
        r_message, message_len, "A four-piece tee draft and four sketch objects are required");
    return false;
  }
  if (std::any_of(objects.begin(), objects.end(), [](const Object *o) { return o != nullptr; })) {
    for (int j = 0; j < 4; j++) {
      if (objects[j] == nullptr || objects[j]->data == nullptr ||
          !BKE_sketch_id_has(static_cast<const ID *>(objects[j]->data)))
      {
        tee_message(r_message, message_len, "Every tee piece must have a sketch object");
        return false;
      }
      for (int k = 0; k < j; k++) {
        if (objects[j] == objects[k]) {
          tee_message(r_message, message_len, "Tee pieces require four distinct objects");
          return false;
        }
      }
    }
    if (objects[2]->data != objects[3]->data) {
      tee_message(r_message, message_len, "The two sleeves must share their sketch data");
      return false;
    }
  }
  GarmentTransaction tx;
  if (!BKE_garment_transaction_begin(document, &tx)) {
    tee_message(r_message, message_len, "Garment document failed precheck");
    return false;
  }
  auto *candidate = tx.candidate;
  r_refs = source_refs;
  int i = 0;
  for (const GarmentPiece &source : draft->pieces) {
    auto *piece = BKE_garment_piece_add(candidate, objects[i], source.name);
    r_refs.pieces[i++] = piece->id;
    piece->body_part = source.body_part;
    piece->grain_angle_deg = source.grain_angle_deg;
    piece->symmetry_entity_uid = source.symmetry_entity_uid;
    piece->place_flip_x = source.place_flip_x;
    for (const GarmentGeometryRef &ref : source.refs) {
      BKE_garment_geometry_ref_add_role(candidate,
                                        piece,
                                        piece->sketch_object,
                                        ref.entity_uid,
                                        ref.interval_start,
                                        ref.interval_end,
                                        ref.direction,
                                        ref.role);
    }
  }
  auto mapped_id = [&](const int id) {
    for (int j = 0; j < 4; j++) {
      if (source_refs.pieces[j] == id) {
        return r_refs.pieces[j];
      }
    }
    return 0;
  };
  for (GarmentPiece &piece : candidate->pieces) {
    if (piece.id == r_refs.pieces[2]) {
      piece.mirror_piece_id = r_refs.pieces[3];
    }
    if (piece.id == r_refs.pieces[3]) {
      piece.mirror_piece_id = r_refs.pieces[2];
    }
  }
  for (const GarmentSeam &source : draft->seams) {
    auto *seam = BKE_garment_seam_add(candidate, source.designed_ease_mm);
    for (const bool side : {true, false}) {
      for (const GarmentSeamInterval &iv : side ? source.side_a : source.side_b) {
        BKE_garment_seam_interval_add(candidate,
                                      seam,
                                      side,
                                      mapped_id(iv.piece_id),
                                      iv.entity_uid,
                                      iv.interval_start,
                                      iv.interval_end,
                                      iv.direction);
      }
    }
  }
  int pair_base = 0;
  for (const GarmentNotch &n : document->notches) {
    pair_base = std::max(pair_base, n.pair_id);
  }
  for (const GarmentNotch &n : draft->notches) {
    BKE_garment_notch_add(candidate,
                          mapped_id(n.piece_id),
                          n.entity_uid,
                          n.type,
                          n.anchor,
                          n.direction,
                          n.distance_mm,
                          n.ratio,
                          n.feature_uid,
                          n.pair_id == 0 ? 0 : pair_base + n.pair_id);
  }
  candidate->active_piece_id = r_refs.pieces[0];
  BKE_garment_cache_clear(candidate);
  candidate->simulation_state = candidate->marker_state = candidate->consumption_state =
      candidate->release_state = GARMENT_PRODUCT_EXPIRED;
  if (BKE_garment_transaction_commit(&tx, r_message, message_len) != GARMENT_TXN_OK) {
    r_refs = {};
    return false;
  }
  tee_message(r_message, message_len, "");
  return true;
}

/** Evaluates a semantic edge by UID; an invalid role or interval cannot borrow a nearby edge. */
static bool tee_curve(const GarmentDocument *doc,
                      const int pid,
                      const int uid,
                      SketchCurve &r_curve)
{
  const GarmentPiece *piece = tee_piece(doc, pid);
  const Sketch *sketch = garment_bound_sketch(doc, pid);
  if (piece == nullptr || sketch == nullptr) {
    return false;
  }
  bool referenced = false;
  for (const GarmentGeometryRef &ref : piece->refs) {
    referenced |= ref.entity_uid == uid && ref.flags == 0 && ref.interval_start == 0.0 &&
                  ref.interval_end == 1.0 &&
                  ELEM(ref.role, GARMENT_REF_OUTER, GARMENT_REF_SYMMETRY);
  }
  for (int i = 0; referenced && i < sketch->entities_num; i++) {
    if (sketch->entities[i].uid == uid) {
      return BKE_sketch_curve_build(sketch, i, r_curve) && r_curve.valid();
    }
  }
  return false;
}

static double tee_length(const SketchCurve &curve)
{
  double len = 0.0;
  double2 prev = curve.start();
  for (int i = 1; i <= 1024; i++) {
    const double2 next = curve.eval(curve.at_frac(double(i) / 1024));
    len += math::distance(prev, next);
    prev = next;
  }
  return len;
}

static double tee_angle(const double2 &a, const double2 &b)
{
  const double denom = math::length(a) * math::length(b);
  return denom > 1.0e-12 ? std::acos(std::clamp(math::dot(a, b) / denom, -1.0, 1.0)) * 180 / M_PI :
                           std::numeric_limits<double>::quiet_NaN();
}

bool BKE_garment_tee_check(const GarmentDocument *doc,
                           const GarmentTeeSpec &spec,
                           const GarmentTeeRefs &refs,
                           Vector<GarmentTeeRule> &r_rules)
{
  r_rules.clear();
  auto add = [&](const char *label,
                 const double value,
                 const double lo,
                 const double hi,
                 const char *unit,
                 const int piece,
                 const int uid,
                 const int seam = 0) {
    GarmentTeeRule rule;
    rule.number = int(r_rules.size()) + 1;
    rule.piece_id = piece;
    rule.entity_uid = uid;
    rule.seam_id = seam;
    rule.label = label;
    rule.value = value;
    rule.lower = lo;
    rule.upper = hi;
    rule.unit = unit;
    rule.passed = std::isfinite(value) && value >= lo && value <= hi;
    r_rules.append(std::move(rule));
  };
  SketchCurve body[2][6];
  SketchCurve sleeve[5];
  for (int p = 0; p < 3; p++) {
    for (int e = 0; e < (p < 2 ? 6 : 5); e++) {
      const int uid = p < 2 ? refs.body[p][e] : refs.sleeve[e];
      if (!tee_curve(doc, refs.pieces[p], uid, p < 2 ? body[p][e] : sleeve[e])) {
        add("原型语义边缺失或失效", 0, 1, 1, "", refs.pieces[p], uid);
        return false;
      }
    }
  }
  for (int p = 0; p < 2; p++) {
    auto *c = body[p];
    const int pid = refs.pieces[p];
    auto angle = [&](const char *label,
                     const double2 &a,
                     const double2 &b,
                     const double tol,
                     const int edge) {
      add(label, tee_angle(a, b), 90 - tol, 90 + tol, "deg", pid, refs.body[p][edge]);
    };
    angle("袖窿与侧缝垂直", c[1].tangent(c[1].t1), c[2].tangent(c[2].t0), 3, 2);
    angle("袖窿与肩缝垂直", c[2].tangent(c[2].t1), c[3].tangent(c[3].t0), 5, 2);
    auto concave = [&](const char *label, const int edge) {
      double k = -std::numeric_limits<double>::infinity();
      for (int i = 0; i <= 256; i++) {
        k = std::max(k, c[edge].curvature(c[edge].at_frac(double(i) / 256)));
      }
      add(label, k, -1.0e6, 1.0e-10, "1/mm", pid, refs.body[p][edge]);
    };
    concave("袖窿分段曲率内凹", 2);
    angle("领窝与中线垂直", c[4].tangent(c[4].t1), c[5].tangent(c[5].t0), 2, 4);
    angle("领窝与肩缝垂直", c[4].tangent(c[4].t0), -c[3].tangent(c[3].t1), 5, 4);
    concave("领窝分段曲率内凹", 4);
    angle("下摆与侧缝垂直", c[0].tangent(c[0].t1), c[1].tangent(c[1].t0), 1, 0);
  }
  const int fp = refs.pieces[0];
  const int sp = refs.pieces[2];
  auto difference =
      [&](const char *label, const double d, const double tol, const int pid, const int uid) {
        add(label, d, -tol, tol, "mm", pid, uid);
      };
  difference(
      "前后侧缝等长", tee_length(body[0][1]) - tee_length(body[1][1]), .5, fp, refs.body[0][1]);
  difference(
      "前后肩缝等长", tee_length(body[0][3]) - tee_length(body[1][3]), .5, fp, refs.body[0][3]);
  difference("前后领宽一致", body[0][4].start().x - body[1][4].start().x, .5, fp, refs.body[0][4]);
  const double front_ease = tee_length(sleeve[0]) - tee_length(body[0][2]);
  const double back_ease = tee_length(sleeve[1]) - tee_length(body[1][2]);
  add("袖山总吃势",
      front_ease + back_ease,
      spec.cap_ease_mm - .1,
      spec.cap_ease_mm + .1,
      "mm",
      sp,
      refs.sleeve[0]);
  add("前袖山吃势", front_ease, -.01, spec.cap_ease_mm + .01, "mm", sp, refs.sleeve[0]);
  add("后袖山吃势", back_ease, -.01, spec.cap_ease_mm + .01, "mm", sp, refs.sleeve[1]);
  difference(
      "袖底两侧等长", tee_length(sleeve[2]) - tee_length(sleeve[4]), .5, sp, refs.sleeve[2]);
  difference("袖山两端同高", sleeve[0].start().y - sleeve[1].end().y, .1, sp, refs.sleeve[0]);
  add("前袖山与袖底垂直",
      tee_angle(sleeve[0].tangent(sleeve[0].t0), -sleeve[4].tangent(sleeve[4].t1)),
      87,
      93,
      "deg",
      sp,
      refs.sleeve[0]);
  add("后袖山与袖底垂直",
      tee_angle(-sleeve[1].tangent(sleeve[1].t1), sleeve[2].tangent(sleeve[2].t0)),
      87,
      93,
      "deg",
      sp,
      refs.sleeve[1]);
  add("袖山顶切向连续",
      tee_angle(sleeve[0].tangent(sleeve[0].t1), sleeve[1].tangent(sleeve[1].t0)),
      0,
      1,
      "deg",
      sp,
      refs.sleeve[0]);
  add("袖山高",
      sleeve[0].end().y - sleeve[0].start().y,
      spec.cap_height_mm - .1,
      spec.cap_height_mm + .1,
      "mm",
      sp,
      refs.sleeve[0]);
  add("袖肥",
      sleeve[1].end().x - sleeve[0].start().x,
      spec.sleeve_width_mm - .1,
      spec.sleeve_width_mm + .1,
      "mm",
      sp,
      refs.sleeve[0]);
  const double chest = 4 * (body[0][2].start().x - body[0][5].start().x);
  add("成衣胸围",
      chest,
      spec.bust_mm + spec.chest_ease_mm - .1,
      spec.bust_mm + spec.chest_ease_mm + .1,
      "mm",
      fp,
      refs.body[0][2]);
  add("颈肩点到下摆",
      body[0][4].start().y - body[0][0].start().y,
      spec.length_mm - .1,
      spec.length_mm + .1,
      "mm",
      fp,
      refs.body[0][4]);
  /* Check structure beyond the 29 reference measurements, including the opposite halves. */
  for (int p = 0; p < 4; p++) {
    const auto *piece = tee_piece(doc, refs.pieces[p]);
    GarmentOutline outline;
    bool simple = BKE_garment_outline(doc, refs.pieces[p], outline);
    Vector<double2> polygon;
    for (const auto &sample : outline.samples.as_span().drop_back(simple ? 1 : 0)) {
      polygon.append(sample.point);
    }
    double2 hit;
    simple &= !geometry::GEO_garment_self_intersects(polygon, true, hit);
    add("裁片闭合且无自交",
        simple ? 1 : 0,
        1,
        1,
        "",
        refs.pieces[p],
        p < 2 ? refs.body[p][0] : refs.sleeve[0]);
    add("布纹沿纸样纵向",
        piece != nullptr ? piece->grain_angle_deg : 0,
        89.99,
        90.01,
        "deg",
        refs.pieces[p],
        0);
    if (p < 2 && piece != nullptr) {
      double err = piece->symmetry_entity_uid == refs.body[p][5] ? 0 : 1.0e6;
      const Sketch *sketch = garment_bound_sketch(doc, piece->id);
      for (int e = 0; e < 5; e++) {
        const int mirror = BKE_garment_mirror_uid(doc, piece->id, refs.body[p][e]);
        SketchCurve c;
        if (!tee_curve(doc, piece->id, mirror, c)) {
          err = 1.0e6;
          continue;
        }
        for (int k = 0; k <= 32; k++) {
          const double t = double(k) / 32;
          const double2 original = body[p][e].eval(body[p][e].at_frac(t));
          double2 a, b;
          BKE_garment_net_point(sketch, refs.body[p][5], 0, &a.x, &a.y);
          BKE_garment_net_point(sketch, refs.body[p][5], 1, &b.x, &b.y);
          err = std::max(
              err, math::distance(BKE_garment_mirror_point(a, b, original), c.eval(c.at_frac(t))));
        }
      }
      add("整片关于中线对称", err, 0, .02, "mm", piece->id, refs.body[p][5]);
    }
  }
  const auto *left = tee_piece(doc, refs.pieces[2]);
  const auto *right = tee_piece(doc, refs.pieces[3]);
  add("左右袖对称关联",
      left != nullptr && right != nullptr && left->mirror_piece_id == right->id &&
              right->mirror_piece_id == left->id && right->place_flip_x != left->place_flip_x ?
          1 :
          0,
      1,
      1,
      "",
      refs.pieces[3],
      refs.sleeve[0]);
  double sleeve_error = 0.0;
  if (left != nullptr && right != nullptr &&
      (left->sketch_object != nullptr || right->sketch_object != nullptr))
  {
    if (left->sketch_object == nullptr || right->sketch_object == nullptr ||
        left->sketch_object->data != right->sketch_object->data)
    {
      sleeve_error = 1.0e6;
    }
  }
  for (int e = 0; e < 5; e++) {
    SketchCurve other;
    if (!tee_curve(doc, refs.pieces[3], refs.sleeve[e], other)) {
      sleeve_error = 1.0e6;
      continue;
    }
    for (int k = 0; k <= 32; k++) {
      const double t = double(k) / 32;
      sleeve_error = std::max(
          sleeve_error,
          math::distance(sleeve[e].eval(sleeve[e].at_frac(t)), other.eval(other.at_frac(t))));
    }
  }
  add("左右袖共用版型", sleeve_error, 0, .001, "mm", refs.pieces[3], refs.sleeve[0]);
  auto belongs = [&](const int pid) {
    return std::find(refs.pieces.begin(), refs.pieces.end(), pid) != refs.pieces.end();
  };
  /* Lengths alone cannot detect an equal-length edge sewn to the wrong edge or backwards.
   * Match the semantic sewing graph, permitting side exchange and reversal of both walks. */
  using Edge = std::array<int, 3>; /* Piece id, entity uid, walk direction. */
  auto edge = [&](const int p, const int e, const int dir) {
    return Edge{refs.pieces[p], p < 2 ? refs.body[p][e] : refs.sleeve[e], dir};
  };
  auto mirrored = [&](const Edge &v) {
    Edge result = v;
    BKE_garment_mirror_edge(doc, v[0], v[1], result[0], result[1]);
    return result;
  };
  auto matches = [&](const ListBaseT<GarmentSeamInterval> &side,
                     const Vector<Edge> &want,
                     const bool reverse) {
    if (side.count() != want.size()) {
      return false;
    }
    int i = 0;
    for (const GarmentSeamInterval &iv : side) {
      const Edge &v = want[reverse ? want.size() - 1 - i : i];
      if (iv.piece_id != v[0] || iv.entity_uid != v[1] ||
          iv.direction != (reverse ? -v[2] : v[2]) || iv.flags != 0 || iv.interval_start != 0 ||
          iv.interval_end != 1)
      {
        return false;
      }
      i++;
    }
    return true;
  };
  auto check_seam = [&](Vector<Edge> a, Vector<Edge> b, const double ease) {
    for (const bool mirror : {false, true}) {
      if (mirror) {
        for (Edge &v : a) {
          v = mirrored(v);
        }
        for (Edge &v : b) {
          v = mirrored(v);
        }
      }
      int count = 0;
      int seam_id = 0;
      for (const GarmentSeam &s : doc->seams) {
        if (s.flags != 0 || std::abs(s.designed_ease_mm - ease) > .001) {
          continue;
        }
        bool match = false;
        for (const bool reverse : {false, true}) {
          match |= (matches(s.side_a, a, reverse) && matches(s.side_b, b, reverse)) ||
                   (matches(s.side_b, a, reverse) && matches(s.side_a, b, reverse));
        }
        if (match) {
          count++;
          seam_id = s.id;
        }
      }
      add("缝线连接、方向与吃势", count, 1, 1, "", a[0][0], a[0][1], seam_id);
    }
  };
  check_seam({edge(0, 3, 1)}, {edge(1, 3, 1)}, 0);
  check_seam({edge(0, 1, 1)}, {edge(1, 1, 1)}, 0);
  check_seam({edge(2, 0, 1), edge(2, 1, 1)}, {edge(0, 2, 1), edge(1, 2, -1)}, spec.cap_ease_mm);
  check_seam({edge(2, 2, 1)}, {edge(2, 4, -1)}, 0);

  auto check_notch = [&](Edge a, Edge b, const bool ratio, const double v) {
    for (const bool mirror : {false, true}) {
      if (mirror) {
        a = mirrored(a);
        b = mirrored(b);
      }
      auto find = [&](const Edge &e) -> const GarmentNotch * {
        const GarmentNotch *found = nullptr;
        for (const GarmentNotch &n : doc->notches) {
          if (n.piece_id == e[0] && n.entity_uid == e[1] && n.direction == e[2] && n.flags == 0 &&
              n.type == GARMENT_NOTCH_SLIT && n.feature_uid == 0 && n.interval_start == 0 &&
              n.interval_end == 1 &&
              n.anchor == (ratio ? GARMENT_ANCHOR_RATIO : GARMENT_ANCHOR_DISTANCE) &&
              std::abs((ratio ? n.ratio : n.distance_mm) - v) < .001)
          {
            if (found != nullptr) {
              return nullptr;
            }
            found = &n;
          }
        }
        return found;
      };
      const GarmentNotch *na = find(a);
      const GarmentNotch *nb = find(b);
      bool valid = na != nullptr && nb != nullptr && na->pair_id > 0 && na->pair_id == nb->pair_id;
      int count = 0;
      if (valid) {
        for (const GarmentNotch &n : doc->notches) {
          count += n.pair_id == na->pair_id;
        }
      }
      valid &= count == 2;
      add(ratio ? "袖山顶与肩点配对" : "前单后双刀口位置与配对",
          valid ? 1 : 0,
          1,
          1,
          "",
          a[0],
          a[1]);
    }
  };
  check_notch(edge(0, 2, 1), edge(2, 0, 1), false, 80);
  check_notch(edge(1, 2, 1), edge(2, 1, -1), false, 100);
  check_notch(edge(1, 2, 1), edge(2, 1, -1), false, 110);
  check_notch(edge(0, 2, 1), edge(2, 0, 1), true, 1);
  int seam_count = 0;
  int notch_count = 0;
  for (const GarmentSeam &seam : doc->seams) {
    bool relevant = false;
    bool valid = (seam.flags & (GARMENT_LINK_INVALID | GARMENT_SEAM_PENDING)) == 0;
    double lengths[2] = {};
    for (int side = 0; side < 2; side++) {
      const auto &intervals = side == 0 ? seam.side_a : seam.side_b;
      valid &= !intervals.is_empty();
      for (const GarmentSeamInterval &iv : intervals) {
        relevant |= belongs(iv.piece_id);
        SketchCurve c;
        const bool edge_ok = belongs(iv.piece_id) && iv.flags == 0 && iv.interval_start == 0 &&
                             iv.interval_end == 1 && tee_curve(doc, iv.piece_id, iv.entity_uid, c);
        valid &= edge_ok;
        if (edge_ok) {
          lengths[side] += tee_length(c);
        }
      }
    }
    if (relevant) {
      seam_count++;
      const auto *iv = seam.side_a.first();
      add("缝长与设计吃势相符",
          valid ? std::abs(lengths[0] - lengths[1]) - std::abs(seam.designed_ease_mm) : 1.0e6,
          -.1,
          .1,
          "mm",
          iv != nullptr ? iv->piece_id : fp,
          iv != nullptr ? iv->entity_uid : 0,
          seam.id);
    }
  }
  for (const GarmentNotch &notch : doc->notches) {
    if (!belongs(notch.piece_id)) {
      continue;
    }
    notch_count++;
    GarmentNotchPlace place;
    bool paired = false;
    for (const GarmentNotch &other : doc->notches) {
      paired |= other.id != notch.id && other.pair_id == notch.pair_id && belongs(other.piece_id);
    }
    add("刀口有效且成对",
        paired && BKE_garment_notch_locate(doc, &notch, place) && place.ok ? 1 : 0,
        1,
        1,
        "",
        notch.piece_id,
        notch.entity_uid);
  }
  add("整件业务缝数量", seam_count, 8, 8, "", fp, 0);
  add("整件刀口数量", notch_count, 16, 16, "", fp, 0);
  return std::all_of(r_rules.begin(), r_rules.end(), [](const auto &r) { return r.passed; });
}

}  // namespace blender
