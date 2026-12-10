/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * G1.1 through G1.6 garment pattern tests. They call the C++ API, not operators.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "MEM_guardedalloc.h"

#include "DNA_ID.h"

#include "BLI_listbase.hh"

#include "BKE_garment.hh"
#include "BKE_idprop.hh"
#include "BKE_sketch.hh"

#include "garment_internal.hh"

#include "GEO_garment_io.hh"
#include "GEO_garment_offset.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

using namespace blender::geometry;

static Sketch *load_sketch(const char *text)
{
  Sketch *sketch = BKE_sketch_new();
  const char *err = nullptr;
  if (!BKE_sketch_parse(sketch, text, 16, &err) || !BKE_sketch_solve(sketch, nullptr, &err)) {
    ADD_FAILURE() << (err != nullptr ? err : "sketch parse or solve failed");
    BKE_sketch_free(sketch);
    return nullptr;
  }
  int next = 1;
  for (int i = 0; i < sketch->entities_num; i++) {
    if (sketch->entities[i].uid <= 0) {
      sketch->entities[i].uid = next++;
    }
    else {
      next = std::max(next, sketch->entities[i].uid + 1);
    }
  }
  sketch->next_uid = next;
  return sketch;
}

static void assign_uids(Sketch *sketch, const int base)
{
  for (int i = 0; i < sketch->entities_num; i++) {
    sketch->entities[i].uid = base + i;
  }
  sketch->next_uid = base + sketch->entities_num;
}

static bool commit_candidate(GarmentDocument *official, GarmentDocument *candidate)
{
  GarmentTransaction transaction;
  transaction.official = official;
  transaction.candidate = candidate;
  char message[256] = {};
  const eGarmentTransactionStatus status = BKE_garment_transaction_commit(
      &transaction, message, sizeof(message));
  if (status != GARMENT_TXN_OK) {
    ADD_FAILURE() << message;
    return false;
  }
  return true;
}

static bool begin_and_keep(GarmentDocument *official, GarmentTransaction &transaction)
{
  if (!BKE_garment_transaction_begin(official, &transaction)) {
    ADD_FAILURE() << "precheck failed";
    return false;
  }
  return true;
}

static bool near_point(const Span<double2> points, const double x, const double y, const double tol)
{
  for (const double2 &point : points) {
    if (std::hypot(point.x - x, point.y - y) <= tol) {
      return true;
    }
  }
  return false;
}

static double point_sum(const Span<double2> points)
{
  double sum = 0.0;
  for (const double2 &point : points) {
    sum += point.x + point.y;
  }
  return sum;
}

static geometry::GEO_GarmentLineEdge line_edge(const double ax,
                                               const double ay,
                                               const double bx,
                                               const double by,
                                               const double width_start,
                                               const double width_end,
                                               const int corner)
{
  geometry::GEO_GarmentLineEdge edge;
  edge.ax = ax;
  edge.ay = ay;
  edge.bx = bx;
  edge.by = by;
  edge.width_start = width_start;
  edge.width_end = width_end;
  edge.corner_end = corner;
  return edge;
}

TEST(garment_piece, SplineHoleInternalGrainPlacement)
{
  const char *script =
      "point 0 0 fixed\n"
      "point 120 0 fixed\n"
      "point 120 80 fixed\n"
      "point 0 80 fixed\n"
      "point 60 40 fixed\n"
      "point 20 20 fixed\n"
      "point 90 20 fixed\n"
      "point 60 15 fixed\n"
      "point 60 65 fixed\n"
      "cspline 4 0 1 2 3\n"
      "circle 4 12\n"
      "line 5 6\n"
      "line 7 8\n";
  Sketch *sketch = load_sketch(script);
  ASSERT_NE(sketch, nullptr);
  assign_uids(sketch, 501);
  const float x0 = sketch->points[0].co[0];
  const float y0 = sketch->points[0].co[1];
  EXPECT_EQ(sketch->entities[0].type, SKETCH_ENT_SPLINE);
  EXPECT_EQ(sketch->entities[1].type, SKETCH_ENT_ARC);
  EXPECT_EQ(sketch->entities[2].type, SKETCH_ENT_LINE);
  EXPECT_EQ(sketch->entities[3].type, SKETCH_ENT_LINE);

  ID id{};
  ASSERT_TRUE(BKE_sketch_write_id(&id, sketch));
  const char *read_err = nullptr;
  Sketch *reloaded = BKE_sketch_read_id(&id, &read_err);
  ASSERT_NE(reloaded, nullptr) << (read_err != nullptr ? read_err : "");
  EXPECT_EQ(reloaded->entities[0].uid, 501);
  EXPECT_EQ(reloaded->entities[1].uid, 502);
  EXPECT_EQ(reloaded->entities[0].type, SKETCH_ENT_SPLINE);
  BKE_sketch_free(reloaded);
  if (id.system_properties != nullptr) {
    IDP_FreeProperty(id.system_properties);
  }

  SketchRegions *regions = BKE_sketch_regions_new(sketch);
  if (regions != nullptr) {
    BKE_sketch_regions_free(regions);
  }

  GarmentDocument *document = BKE_garment_document_new();
  GarmentTransaction transaction;
  ASSERT_TRUE(begin_and_keep(document, transaction));
  GarmentPiece *piece = BKE_garment_piece_add(transaction.candidate, nullptr, "Panel");
  ASSERT_NE(piece, nullptr);
  const int piece_id = piece->id;
  piece->quantity = 2;
  piece->side = GARMENT_SIDE_MIRROR;
  piece->face = GARMENT_FACE_FRONT;
  piece->grain_angle_deg = 90.0;
  piece->symmetry_entity_uid = 504;
  piece->body_part = GARMENT_PART_SLEEVE_LEFT;
  ASSERT_NE(BKE_garment_geometry_ref_add_role(transaction.candidate,
                                              piece,
                                              nullptr,
                                              501,
                                              0.0,
                                              1.0,
                                              GARMENT_CURVE_DIRECTION_FORWARD,
                                              GARMENT_REF_OUTER),
            nullptr);
  ASSERT_NE(BKE_garment_geometry_ref_add_role(transaction.candidate,
                                              piece,
                                              nullptr,
                                              502,
                                              0.0,
                                              1.0,
                                              GARMENT_CURVE_DIRECTION_FORWARD,
                                              GARMENT_REF_HOLE),
            nullptr);
  ASSERT_NE(BKE_garment_geometry_ref_add_role(transaction.candidate,
                                              piece,
                                              nullptr,
                                              503,
                                              0.0,
                                              1.0,
                                              GARMENT_CURVE_DIRECTION_FORWARD,
                                              GARMENT_REF_INTERNAL),
            nullptr);
  ASSERT_NE(BKE_garment_geometry_ref_add_role(transaction.candidate,
                                              piece,
                                              nullptr,
                                              504,
                                              0.0,
                                              1.0,
                                              GARMENT_CURVE_DIRECTION_FORWARD,
                                              GARMENT_REF_GRAIN),
            nullptr);
  ASSERT_TRUE(commit_candidate(document, transaction.candidate));

  BKE_garment_sketch_bind(document, piece_id, sketch);
  double net_x = 0.0;
  double net_y = 0.0;
  ASSERT_TRUE(BKE_garment_net_point(sketch, 501, 0.0, &net_x, &net_y));
  const double net_x_before = net_x;
  const double net_y_before = net_y;

  ASSERT_TRUE(begin_and_keep(document, transaction));
  GarmentPiece *placed = nullptr;
  for (GarmentPiece &iter : transaction.candidate->pieces) {
    if (iter.id == piece_id) {
      placed = &iter;
    }
  }
  ASSERT_NE(placed, nullptr);
  BKE_garment_piece_set_placement(placed, 30.0, -10.0, 15.0, true, false);
  ASSERT_TRUE(commit_candidate(document, transaction.candidate));

  const GarmentPiece *saved = nullptr;
  for (const GarmentPiece &iter : document->pieces) {
    if (iter.id == piece_id) {
      saved = &iter;
    }
  }
  ASSERT_NE(saved, nullptr);
  EXPECT_EQ(saved->id, piece_id);
  EXPECT_EQ(saved->quantity, 2);
  EXPECT_EQ(saved->side, GARMENT_SIDE_MIRROR);
  EXPECT_NEAR(saved->grain_angle_deg, 90.0, 1.0e-9);
  EXPECT_NEAR(saved->place_x, 30.0, 1.0e-9);
  EXPECT_EQ(saved->place_flip_x, 1);
  EXPECT_FLOAT_EQ(sketch->points[0].co[0], x0);
  EXPECT_FLOAT_EQ(sketch->points[0].co[1], y0);
  ASSERT_TRUE(BKE_garment_net_point(sketch, 501, 0.0, &net_x, &net_y));
  EXPECT_NEAR(net_x, net_x_before, 1.0e-6);
  EXPECT_NEAR(net_y, net_y_before, 1.0e-6);

  int roles[4] = {};
  int uids[4] = {};
  int count = 0;
  for (const GarmentGeometryRef &ref : saved->refs) {
    ASSERT_LT(count, 4);
    roles[count] = ref.role;
    uids[count] = ref.entity_uid;
    count++;
  }
  EXPECT_EQ(count, 4);
  EXPECT_EQ(roles[0], GARMENT_REF_OUTER);
  EXPECT_EQ(roles[1], GARMENT_REF_HOLE);
  EXPECT_EQ(roles[2], GARMENT_REF_INTERNAL);
  EXPECT_EQ(roles[3], GARMENT_REF_GRAIN);

  Vector<uint8_t> bytes;
  BKE_garment_document_serialize(document, bytes);
  GarmentDocument *loaded = BKE_garment_document_deserialize(bytes);
  ASSERT_NE(loaded, nullptr);
  const GarmentPiece *round = nullptr;
  for (const GarmentPiece &iter : loaded->pieces) {
    if (iter.id == piece_id) {
      round = &iter;
    }
  }
  ASSERT_NE(round, nullptr);
  EXPECT_EQ(round->id, piece_id);
  EXPECT_NEAR(round->place_x, 30.0, 1.0e-9);
  EXPECT_EQ(round->body_part, GARMENT_PART_SLEEVE_LEFT);
  EXPECT_NEAR(round->grain_angle_deg, 90.0, 1.0e-9);
  int round_count = 0;
  for (const GarmentGeometryRef &ref : round->refs) {
    EXPECT_EQ(ref.role, roles[round_count]);
    EXPECT_EQ(ref.entity_uid, uids[round_count]);
    round_count++;
  }
  EXPECT_EQ(round_count, 4);
  BKE_garment_document_free(loaded);
  BKE_garment_document_free(document);
  BKE_sketch_free(sketch);
}

TEST(garment_seam, ChainsNotchesEaseAndFailures)
{
  Sketch *lines = load_sketch(
      "point 0 0 fixed\n"
      "point 100 0 fixed\n"
      "point 0 10 fixed\n"
      "point 100 10 fixed\n"
      "point 0 20 fixed\n"
      "point 40 20 fixed\n"
      "point 40 20 fixed\n"
      "point 100 20 fixed\n"
      "point 0 30 fixed\n"
      "point 80 30 fixed\n"
      "point 0 40 fixed\n"
      "point 65 40 fixed\n"
      "point 0 50 fixed\n"
      "point 50 50 fixed\n"
      "point 0 60 fixed\n"
      "point 30 60 fixed\n"
      "point 40 0 fixed\n"
      "line 0 1\n"
      "line 2 3\n"
      "line 4 5\n"
      "line 6 7\n"
      "line 8 9\n"
      "line 10 11\n"
      "line 12 13\n"
      "line 14 15\n"
      "vertex 16\n");
  ASSERT_NE(lines, nullptr);
  assign_uids(lines, 11);

  GarmentDocument *document = BKE_garment_document_new();
  GarmentTransaction transaction;
  ASSERT_TRUE(begin_and_keep(document, transaction));
  GarmentPiece *piece = BKE_garment_piece_add(transaction.candidate, nullptr, "Seams");
  const int piece_id = piece->id;

  GarmentSeam *full = BKE_garment_seam_add(transaction.candidate, 0.0);
  BKE_garment_seam_interval_add(
      transaction.candidate, full, true, piece_id, 11, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      transaction.candidate, full, false, piece_id, 12, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);

  GarmentSeam *partial = BKE_garment_seam_add(transaction.candidate, 0.0);
  BKE_garment_seam_interval_add(transaction.candidate,
                                partial,
                                true,
                                piece_id,
                                11,
                                0.2,
                                0.5,
                                GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      transaction.candidate, partial, false, piece_id, 18, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);

  GarmentSeam *multi = BKE_garment_seam_add(transaction.candidate, 0.0);
  BKE_garment_seam_interval_add(
      transaction.candidate, multi, true, piece_id, 13, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      transaction.candidate, multi, true, piece_id, 14, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      transaction.candidate, multi, false, piece_id, 11, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);

  GarmentSeam *reversed = BKE_garment_seam_add(transaction.candidate, 0.0);
  BKE_garment_seam_interval_add(
      transaction.candidate, reversed, true, piece_id, 11, 0.0, 1.0, GARMENT_CURVE_DIRECTION_REVERSE);
  BKE_garment_seam_interval_add(
      transaction.candidate, reversed, false, piece_id, 12, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);

  GarmentSeam *many = BKE_garment_seam_add(transaction.candidate, 0.0);
  BKE_garment_seam_interval_add(
      transaction.candidate, many, true, piece_id, 11, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      transaction.candidate, many, false, piece_id, 13, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      transaction.candidate, many, false, piece_id, 14, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);

  GarmentSeam *eased = BKE_garment_seam_add(transaction.candidate, 15.0);
  BKE_garment_seam_interval_add(
      transaction.candidate, eased, true, piece_id, 16, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      transaction.candidate, eased, false, piece_id, 17, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);

  GarmentSeam *bad_reverse = BKE_garment_seam_add(transaction.candidate, 4.5);
  BKE_garment_seam_interval_add(transaction.candidate,
                                bad_reverse,
                                true,
                                piece_id,
                                11,
                                0.2,
                                1.4,
                                GARMENT_CURVE_DIRECTION_REVERSE);
  BKE_garment_seam_interval_add(
      transaction.candidate, bad_reverse, false, piece_id, 12, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);

  GarmentSeam *bad_many = BKE_garment_seam_add(transaction.candidate, 3.0);
  BKE_garment_seam_interval_add(
      transaction.candidate, bad_many, true, piece_id, 11, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      transaction.candidate, bad_many, false, piece_id, 13, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      transaction.candidate, bad_many, false, piece_id, 14, 0.0, 1.25, GARMENT_CURVE_DIRECTION_FORWARD);

  BKE_garment_notch_add(transaction.candidate,
                        piece_id,
                        11,
                        GARMENT_NOTCH_SLIT,
                        GARMENT_ANCHOR_DISTANCE,
                        GARMENT_CURVE_DIRECTION_FORWARD,
                        25.0,
                        0.0,
                        0,
                        0);
  BKE_garment_notch_add(transaction.candidate,
                        piece_id,
                        11,
                        GARMENT_NOTCH_SLIT,
                        GARMENT_ANCHOR_RATIO,
                        GARMENT_CURVE_DIRECTION_FORWARD,
                        0.0,
                        0.3,
                        0,
                        0);
  BKE_garment_notch_add(transaction.candidate,
                        piece_id,
                        11,
                        GARMENT_NOTCH_T,
                        GARMENT_ANCHOR_FEATURE,
                        GARMENT_CURVE_DIRECTION_FORWARD,
                        0.0,
                        0.0,
                        19,
                        0);
  BKE_garment_drill_add(transaction.candidate, piece_id, 10.0, 4.0);
  ASSERT_TRUE(commit_candidate(document, transaction.candidate));
  BKE_garment_sketch_bind(document, piece_id, lines);

  auto walk = [&](const char * /*label*/, const int which) {
    const GarmentSeam *seam = nullptr;
    int index = 0;
    for (const GarmentSeam &iter : document->seams) {
      if (index == which) {
        seam = &iter;
        break;
      }
      index++;
    }
    GarmentEaseReport report;
    const bool ok = BKE_garment_seam_walk(document, seam, report);
    return std::pair<bool, GarmentEaseReport>{ok, report};
  };

  {
    const auto [ok, report] = walk("full", 0);
    EXPECT_TRUE(ok);
    EXPECT_NEAR(report.side_a_length, 100.0, 0.05);
    EXPECT_NEAR(report.error, 0.0, 0.05);
  }
  {
    const auto [ok, report] = walk("partial", 1);
    EXPECT_TRUE(ok);
    EXPECT_NEAR(report.side_a_length, 30.0, 0.05);
    EXPECT_NEAR(report.side_b_length, 30.0, 0.05);
    EXPECT_NEAR(report.error, 0.0, 0.05);
  }
  {
    const auto [ok, report] = walk("multi", 2);
    EXPECT_TRUE(ok);
    EXPECT_NEAR(report.side_a_length, 100.0, 0.05);
    EXPECT_NEAR(report.error, 0.0, 0.05);
  }
  {
    const auto [ok, report] = walk("reversed", 3);
    EXPECT_TRUE(ok);
    EXPECT_NEAR(std::abs(report.side_a_length - report.side_b_length), 0.0, 0.05);
    EXPECT_NEAR(report.error, 0.0, 0.05);
    EXPECT_NEAR(report.designed_ease, 0.0, 1.0e-12);
  }
  {
    const auto [ok, report] = walk("many", 4);
    EXPECT_TRUE(ok);
    EXPECT_NEAR(report.side_b_length, 100.0, 0.05);
    EXPECT_NEAR(report.error, 0.0, 0.05);
  }
  {
    const GarmentSeam *eased_seam = nullptr;
    int index = 0;
    for (const GarmentSeam &iter : document->seams) {
      if (index == 5) {
        eased_seam = &iter;
      }
      index++;
    }
    ASSERT_NE(eased_seam, nullptr);
    const double stored = eased_seam->designed_ease_mm;
    const auto [ok, report] = walk("eased", 5);
    EXPECT_TRUE(ok);
    EXPECT_NEAR(report.designed_ease, 15.0, 1.0e-9);
    EXPECT_NEAR(report.error, 0.0, 0.05);
    EXPECT_NEAR(std::abs(report.length_delta), report.designed_ease, 0.05);
    EXPECT_NEAR(eased_seam->designed_ease_mm, stored, 0.0);
    EXPECT_NEAR(stored, 15.0, 1.0e-12);
  }
  {
    const auto [ok, report] = walk("bad reverse", 6);
    EXPECT_FALSE(ok);
    EXPECT_EQ(report.entity_uid, 11);
    EXPECT_NEAR(report.interval_start, 0.2, 1.0e-12);
    EXPECT_NEAR(report.interval_end, 1.4, 1.0e-12);
    const GarmentSeam *seam = nullptr;
    int index = 0;
    for (const GarmentSeam &iter : document->seams) {
      if (index == 6) {
        seam = &iter;
      }
      index++;
    }
    EXPECT_NEAR(seam->designed_ease_mm, 4.5, 1.0e-12);
  }
  {
    const auto [ok, report] = walk("bad many", 7);
    EXPECT_FALSE(ok);
    EXPECT_EQ(report.entity_uid, 14);
    EXPECT_NEAR(report.interval_start, 0.0, 1.0e-12);
    EXPECT_NEAR(report.interval_end, 1.25, 1.0e-12);
  }

  const GarmentNotch *distance = nullptr;
  const GarmentNotch *ratio = nullptr;
  const GarmentNotch *feature = nullptr;
  for (const GarmentNotch &notch : document->notches) {
    if (notch.anchor == GARMENT_ANCHOR_DISTANCE) {
      distance = &notch;
    }
    else if (notch.anchor == GARMENT_ANCHOR_RATIO) {
      ratio = &notch;
    }
    else if (notch.anchor == GARMENT_ANCHOR_FEATURE) {
      feature = &notch;
    }
  }
  ASSERT_NE(distance, nullptr);
  ASSERT_NE(ratio, nullptr);
  ASSERT_NE(feature, nullptr);
  EXPECT_EQ(distance->type, GARMENT_NOTCH_SLIT);
  EXPECT_EQ(feature->type, GARMENT_NOTCH_T);
  EXPECT_EQ(document->drills.count(), 1);
  EXPECT_EQ(document->notches.count(), 3);

  GarmentNotchPlace place;
  ASSERT_TRUE(BKE_garment_notch_locate(document, distance, place));
  EXPECT_NEAR(place.x, 25.0, 0.05);
  ASSERT_TRUE(BKE_garment_notch_locate(document, ratio, place));
  EXPECT_NEAR(place.x, 30.0, 0.05);
  EXPECT_NEAR(place.arc_ratio, 0.3, 1.0e-6);
  ASSERT_TRUE(BKE_garment_notch_locate(document, feature, place));
  EXPECT_NEAR(place.x, 40.0, 0.2);
  EXPECT_EQ(feature->feature_uid, 19);

  lines->points[1].co[0] = 180.0f;
  EXPECT_NEAR(ratio->ratio, 0.3, 0.0);
  ASSERT_TRUE(BKE_garment_notch_locate(document, ratio, place));
  EXPECT_NEAR(ratio->ratio, 0.3, 0.0);
  EXPECT_NEAR(place.arc_ratio, 0.3, 1.0e-5);
  EXPECT_NEAR(place.x, 54.0, 0.05);
  ASSERT_TRUE(BKE_garment_notch_locate(document, distance, place));
  EXPECT_NEAR(distance->distance_mm, 25.0, 0.0);
  EXPECT_NEAR(place.x, 25.0, 0.05);

  BKE_garment_document_free(document);
  BKE_sketch_free(lines);
}

TEST(garment_allowance, RectangleVariableConcaveHemArcSpline)
{
  Vector<geometry::GEO_GarmentLineEdge> rect;
  rect.append(line_edge(0, 0, 100, 0, 10, 10, GEO_GARMENT_CORNER_MITER));
  rect.append(line_edge(100, 0, 100, 60, 20, 20, GEO_GARMENT_CORNER_MITER));
  rect.append(line_edge(100, 60, 0, 60, 5, 5, GEO_GARMENT_CORNER_MITER));
  rect.append(line_edge(0, 60, 0, 0, 15, 15, GEO_GARMENT_CORNER_MITER));
  geometry::GEO_GarmentOffset miter = geometry::GEO_garment_offset_lines(rect);
  EXPECT_EQ(miter.status, GEO_GARMENT_OFFSET_OK);
  EXPECT_TRUE(near_point(miter.points, -15, -10, 1.0e-6));
  EXPECT_TRUE(near_point(miter.points, 120, -10, 1.0e-6));
  EXPECT_TRUE(near_point(miter.points, 120, 65, 1.0e-6));
  EXPECT_TRUE(near_point(miter.points, -15, 65, 1.0e-6));

  for (geometry::GEO_GarmentLineEdge &edge : rect) {
    edge.corner_end = GEO_GARMENT_CORNER_SQUARE;
  }
  geometry::GEO_GarmentOffset square = geometry::GEO_garment_offset_lines(rect);
  EXPECT_EQ(square.status, GEO_GARMENT_OFFSET_OK);
  EXPECT_TRUE(near_point(square.points, -15, -10, 1.0e-6));
  EXPECT_TRUE(near_point(square.points, 120, 65, 1.0e-6));

  Vector<geometry::GEO_GarmentLineEdge> sharp;
  sharp.append(line_edge(0, 0, 100, 0, 8, 8, GEO_GARMENT_CORNER_MITER));
  sharp.append(line_edge(100, 0, 50, 4, 8, 8, GEO_GARMENT_CORNER_MITER));
  sharp.append(line_edge(50, 4, 0, 0, 8, 8, GEO_GARMENT_CORNER_MITER));
  geometry::GEO_GarmentOffset sharp_miter = geometry::GEO_garment_offset_lines(sharp);
  for (geometry::GEO_GarmentLineEdge &edge : sharp) {
    edge.corner_end = GEO_GARMENT_CORNER_SQUARE;
  }
  geometry::GEO_GarmentOffset sharp_square = geometry::GEO_garment_offset_lines(sharp);
  EXPECT_EQ(sharp_miter.status, GEO_GARMENT_OFFSET_OK);
  EXPECT_EQ(sharp_square.status, GEO_GARMENT_OFFSET_OK);
  double miter_far = 0.0;
  double square_far = 0.0;
  for (const double2 &point : sharp_miter.points) {
    miter_far = std::max(miter_far, std::hypot(point.x - 50.0, point.y - 4.0));
  }
  for (const double2 &point : sharp_square.points) {
    square_far = std::max(square_far, std::hypot(point.x - 50.0, point.y - 4.0));
  }
  EXPECT_LT(square_far, miter_far - 1.0);

  Vector<geometry::GEO_GarmentLineEdge> variable;
  variable.append(line_edge(0, 0, 100, 0, 10, 30, GEO_GARMENT_CORNER_MITER));
  variable.append(line_edge(100, 0, 100, 50, 20, 20, GEO_GARMENT_CORNER_MITER));
  variable.append(line_edge(100, 50, 0, 50, 10, 10, GEO_GARMENT_CORNER_MITER));
  variable.append(line_edge(0, 50, 0, 0, 10, 10, GEO_GARMENT_CORNER_MITER));
  geometry::GEO_GarmentOffset varied = geometry::GEO_garment_offset_lines(variable);
  EXPECT_EQ(varied.status, GEO_GARMENT_OFFSET_OK);
  EXPECT_TRUE(near_point(varied.points, -10, -8, 1.0e-5));
  EXPECT_TRUE(near_point(varied.points, 120, -34, 1.0e-5));
  EXPECT_TRUE(near_point(varied.points, 120, 60, 1.0e-5));
  EXPECT_TRUE(near_point(varied.points, -10, 60, 1.0e-5));

  Vector<geometry::GEO_GarmentLineEdge> concave;
  concave.append(line_edge(0, 0, 100, 0, 10, 10, GEO_GARMENT_CORNER_CONCAVE));
  concave.append(line_edge(100, 0, 100, 40, 10, 10, GEO_GARMENT_CORNER_CONCAVE));
  concave.append(line_edge(100, 40, 40, 40, 10, 10, GEO_GARMENT_CORNER_CONCAVE));
  concave.append(line_edge(40, 40, 40, 100, 10, 10, GEO_GARMENT_CORNER_CONCAVE));
  concave.append(line_edge(40, 100, 0, 100, 10, 10, GEO_GARMENT_CORNER_CONCAVE));
  concave.append(line_edge(0, 100, 0, 0, 10, 10, GEO_GARMENT_CORNER_CONCAVE));
  geometry::GEO_GarmentOffset legal = geometry::GEO_garment_offset_lines(concave);
  EXPECT_EQ(legal.status, GEO_GARMENT_OFFSET_OK);
  EXPECT_TRUE(near_point(legal.points, 50, 50, 1.0e-5));

  Vector<geometry::GEO_GarmentLineEdge> bowtie;
  bowtie.append(line_edge(0, 0, 10, 10, 0, 0, GEO_GARMENT_CORNER_MITER));
  bowtie.append(line_edge(10, 10, 0, 10, 0, 0, GEO_GARMENT_CORNER_MITER));
  bowtie.append(line_edge(0, 10, 10, 0, 0, 0, GEO_GARMENT_CORNER_MITER));
  bowtie.append(line_edge(10, 0, 0, 0, 0, 0, GEO_GARMENT_CORNER_MITER));
  geometry::GEO_GarmentOffset crossed = geometry::GEO_garment_offset_lines(bowtie);
  EXPECT_EQ(crossed.status, GEO_GARMENT_OFFSET_SELF_INTERSECTION);
  EXPECT_TRUE(crossed.points.is_empty());
  EXPECT_NEAR(crossed.loc_x, 5.0, 1.0e-6);
  EXPECT_NEAR(crossed.loc_y, 5.0, 1.0e-6);

  Vector<geometry::GEO_GarmentLineEdge> hem;
  hem.append(line_edge(0, 0, 100, 0, 25, 25, GEO_GARMENT_CORNER_SQUARE));
  hem.append(line_edge(100, 0, 100, 40, 10, 10, GEO_GARMENT_CORNER_SQUARE));
  hem.append(line_edge(100, 40, 0, 40, 10, 10, GEO_GARMENT_CORNER_SQUARE));
  hem.append(line_edge(0, 40, 0, 0, 10, 10, GEO_GARMENT_CORNER_SQUARE));
  geometry::GEO_GarmentOffset hem_cut = geometry::GEO_garment_offset_lines(hem);
  EXPECT_EQ(hem_cut.status, GEO_GARMENT_OFFSET_OK);
  EXPECT_TRUE(near_point(hem_cut.points, -10, -25, 1.0e-6));

  geometry::GEO_GarmentOffset arc = geometry::GEO_garment_offset_arc(
      0.0, 0.0, 50.0, 0.0, 1.5707963267948966, 10.0, 8);
  EXPECT_EQ(arc.status, GEO_GARMENT_OFFSET_OK);
  EXPECT_NEAR(arc.points.first().x, 60.0, 1.0e-6);
  EXPECT_NEAR(arc.points.first().y, 0.0, 1.0e-6);
  EXPECT_NEAR(arc.points.last().x, 0.0, 1.0e-6);
  EXPECT_NEAR(arc.points.last().y, 60.0, 1.0e-6);

  Vector<double2> samples;
  Vector<double2> normals;
  for (const double deg : {0.0, 60.0, 120.0, 180.0}) {
    const double rad = deg * 0.017453292519943295;
    samples.append(double2{4.0 * std::cos(rad), 4.0 * std::sin(rad)});
    normals.append(double2{std::cos(rad), std::sin(rad)});
  }
  geometry::GEO_GarmentOffset spline = geometry::GEO_garment_offset_spline(
      samples, normals, 10.0, GEO_GARMENT_SPLINE_OFFSET_TOLERANCE_MM, false);
  EXPECT_EQ(spline.status, GEO_GARMENT_OFFSET_TOLERANCE);
  EXPECT_TRUE(spline.points.is_empty());
  EXPECT_GT(spline.error, GARMENT_SPLINE_OFFSET_TOLERANCE_MM);

  Sketch *rect_sk = load_sketch(
      "point 0 0 fixed\n"
      "point 100 0 fixed\n"
      "point 100 60 fixed\n"
      "point 0 60 fixed\n"
      "line 0 1\n"
      "line 1 2\n"
      "line 2 3\n"
      "line 3 0\n");
  ASSERT_NE(rect_sk, nullptr);
  assign_uids(rect_sk, 1);
  GarmentDocument *document = BKE_garment_document_new();
  GarmentTransaction transaction;
  ASSERT_TRUE(begin_and_keep(document, transaction));
  GarmentPiece *piece = BKE_garment_piece_add(transaction.candidate, nullptr, "Rect");
  const int piece_id = piece->id;
  const double widths[4][2] = {{10, 10}, {20, 20}, {5, 5}, {15, 15}};
  for (int i = 0; i < 4; i++) {
    ASSERT_NE(BKE_garment_geometry_ref_add_role(transaction.candidate,
                                                piece,
                                                nullptr,
                                                1 + i,
                                                0.0,
                                                1.0,
                                                GARMENT_CURVE_DIRECTION_FORWARD,
                                                GARMENT_REF_OUTER),
              nullptr);
    if (i == 0) {
      BKE_garment_hem_add(
          transaction.candidate, piece_id, 1, GARMENT_CURVE_DIRECTION_FORWARD, 25.0);
    }
    else {
      BKE_garment_allowance_add(transaction.candidate,
                                piece_id,
                                1 + i,
                                GARMENT_CURVE_DIRECTION_FORWARD,
                                widths[i][0],
                                widths[i][1],
                                GARMENT_CORNER_MITER,
                                GARMENT_CORNER_MITER);
    }
  }
  ASSERT_TRUE(commit_candidate(document, transaction.candidate));
  EXPECT_EQ(document->hems.count(), 1);
  EXPECT_EQ(document->allowances.count(), 3);
  bool hem_is_allowance = false;
  for (const GarmentAllowance &allowance : document->allowances) {
    if (allowance.entity_uid == 1) {
      hem_is_allowance = true;
    }
  }
  EXPECT_FALSE(hem_is_allowance);
  BKE_garment_sketch_bind(document, piece_id, rect_sk);
  GarmentCutLine cut;
  Vector<double2> points;
  EXPECT_TRUE(BKE_garment_piece_cut_line(document, piece_id, cut, points, true));
  EXPECT_EQ(cut.ok, 1);
  EXPECT_TRUE(near_point(points, -15, -25, 1.0e-3));

  Sketch *circle = load_sketch("point 0 0 fixed\ncircle 0 40\n");
  ASSERT_NE(circle, nullptr);
  assign_uids(circle, 7);
  GarmentDocument *round = BKE_garment_document_new();
  ASSERT_TRUE(begin_and_keep(round, transaction));
  GarmentPiece *disc = BKE_garment_piece_add(transaction.candidate, nullptr, "Disc");
  BKE_garment_geometry_ref_add_role(transaction.candidate,
                                    disc,
                                    nullptr,
                                    7,
                                    0.0,
                                    1.0,
                                    GARMENT_CURVE_DIRECTION_FORWARD,
                                    GARMENT_REF_OUTER);
  BKE_garment_allowance_add(transaction.candidate,
                            disc->id,
                            7,
                            GARMENT_CURVE_DIRECTION_FORWARD,
                            5,
                            5,
                            GARMENT_CORNER_MITER,
                            GARMENT_CORNER_MITER);
  const int disc_id = disc->id;
  ASSERT_TRUE(commit_candidate(round, transaction.candidate));
  BKE_garment_sketch_bind(round, disc_id, circle);
  EXPECT_TRUE(BKE_garment_piece_cut_line(round, disc_id, cut, points, true));
  ASSERT_FALSE(points.is_empty());
  for (const double2 &point : points) {
    EXPECT_NEAR(std::hypot(point.x, point.y), 45.0, 0.05);
  }

  Sketch *wiggly = load_sketch(
      "point 0 0 fixed\n"
      "point 30 0 fixed\n"
      "point 0 2 fixed\n"
      "point 30 2 fixed\n"
      "point 0 4 fixed\n"
      "point 30 4 fixed\n"
      "point 0 6 fixed\n"
      "point 30 6 fixed\n"
      "cspline 4 0 1 2 3 4 5 6 7\n");
  ASSERT_NE(wiggly, nullptr);
  assign_uids(wiggly, 8);
  GarmentDocument *spline_doc = BKE_garment_document_new();
  ASSERT_TRUE(begin_and_keep(spline_doc, transaction));
  GarmentPiece *hook = BKE_garment_piece_add(transaction.candidate, nullptr, "Hook");
  BKE_garment_geometry_ref_add_role(transaction.candidate,
                                    hook,
                                    nullptr,
                                    8,
                                    0.0,
                                    1.0,
                                    GARMENT_CURVE_DIRECTION_FORWARD,
                                    GARMENT_REF_OUTER);
  BKE_garment_allowance_add(transaction.candidate,
                            hook->id,
                            8,
                            GARMENT_CURVE_DIRECTION_FORWARD,
                            12,
                            12,
                            GARMENT_CORNER_MITER,
                            GARMENT_CORNER_MITER);
  const int hook_id = hook->id;
  ASSERT_TRUE(commit_candidate(spline_doc, transaction.candidate));
  BKE_garment_sketch_bind(spline_doc, hook_id, wiggly);
  EXPECT_FALSE(BKE_garment_piece_cut_line(spline_doc, hook_id, cut, points, true));
  EXPECT_EQ(cut.ok, 0);
  EXPECT_TRUE(points.is_empty());
  EXPECT_NE(cut.code, GARMENT_DIAG_OK);
  EXPECT_GT(spline_doc->diagnostics.count(), 0);

  BKE_garment_document_free(spline_doc);
  BKE_garment_document_free(round);
  BKE_garment_document_free(document);
  BKE_sketch_free(wiggly);
  BKE_sketch_free(circle);
  BKE_sketch_free(rect_sk);
}

TEST(garment_remap, SplitRewritesAndDeleteDoesNotBorrow)
{
  Sketch *sketch = load_sketch(
      "point 0 0 fixed\n"
      "point 100 0 fixed\n"
      "point 0 10 fixed\n"
      "point 100 10 fixed\n"
      "point 0 20 fixed\n"
      "point 40 20 fixed\n"
      "line 0 1\n"
      "line 2 3\n"
      "line 4 5\n");
  ASSERT_NE(sketch, nullptr);
  assign_uids(sketch, 10);
  GarmentDocument *document = BKE_garment_document_new();
  GarmentTransaction transaction;
  ASSERT_TRUE(begin_and_keep(document, transaction));
  GarmentPiece *piece = BKE_garment_piece_add(transaction.candidate, nullptr, "Split");
  const int piece_id = piece->id;
  BKE_garment_geometry_ref_add_role(transaction.candidate,
                                    piece,
                                    nullptr,
                                    10,
                                    0.0,
                                    1.0,
                                    GARMENT_CURVE_DIRECTION_FORWARD,
                                    GARMENT_REF_OUTER);
  BKE_garment_geometry_ref_add_role(transaction.candidate,
                                    piece,
                                    nullptr,
                                    11,
                                    0.0,
                                    1.0,
                                    GARMENT_CURVE_DIRECTION_FORWARD,
                                    GARMENT_REF_OUTER);
  GarmentSeam *seam = BKE_garment_seam_add(transaction.candidate, 6.0);
  BKE_garment_seam_interval_add(
      transaction.candidate, seam, true, piece_id, 10, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      transaction.candidate, seam, false, piece_id, 11, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_notch_add(transaction.candidate,
                        piece_id,
                        10,
                        GARMENT_NOTCH_SLIT,
                        GARMENT_ANCHOR_RATIO,
                        GARMENT_CURVE_DIRECTION_FORWARD,
                        0.0,
                        0.2,
                        0,
                        1);
  BKE_garment_allowance_add(transaction.candidate,
                            piece_id,
                            10,
                            GARMENT_CURVE_DIRECTION_FORWARD,
                            10.0,
                            30.0,
                            GARMENT_CORNER_MITER,
                            GARMENT_CORNER_SQUARE);
  ASSERT_TRUE(commit_candidate(document, transaction.candidate));
  BKE_garment_sketch_bind(document, piece_id, sketch);

  ASSERT_TRUE(begin_and_keep(document, transaction));
  GarmentEdgeSplit split;
  split.piece_id = piece_id;
  split.old_uid = 10;
  split.uid_a = 101;
  split.uid_b = 102;
  split.split_param = 0.4;
  ASSERT_TRUE(BKE_garment_remap_split(transaction.candidate, split));
  ASSERT_TRUE(commit_candidate(document, transaction.candidate));

  const GarmentSeam *split_seam = document->seams.first();
  ASSERT_NE(split_seam, nullptr);
  EXPECT_NEAR(split_seam->designed_ease_mm, 6.0, 0.0);
  EXPECT_EQ(split_seam->side_a.count(), 2);
  int seen = 0;
  for (const GarmentSeamInterval &interval : split_seam->side_a) {
    EXPECT_TRUE(interval.entity_uid == 101 || interval.entity_uid == 102);
    EXPECT_NE(interval.entity_uid, 11);
    EXPECT_EQ(interval.direction, GARMENT_CURVE_DIRECTION_FORWARD);
    EXPECT_NEAR(interval.interval_start, 0.0, 1.0e-9);
    EXPECT_NEAR(interval.interval_end, 1.0, 1.0e-9);
    seen++;
  }
  EXPECT_EQ(seen, 2);
  EXPECT_EQ(split_seam->side_a.first()->entity_uid, 101);
  EXPECT_EQ(split_seam->side_a.last()->entity_uid, 102);
  const GarmentNotch *notch = document->notches.first();
  ASSERT_NE(notch, nullptr);
  EXPECT_EQ(notch->entity_uid, 101);
  EXPECT_NEAR(notch->ratio, 0.5, 1.0e-9);
  bool saw_widths = false;
  for (const GarmentAllowance &allowance : document->allowances) {
    if (allowance.entity_uid == 101) {
      EXPECT_NEAR(allowance.width_start, 10.0, 1.0e-9);
      EXPECT_NEAR(allowance.width_end, 18.0, 1.0e-9);
      saw_widths = true;
    }
    if (allowance.entity_uid == 102) {
      EXPECT_NEAR(allowance.width_start, 18.0, 1.0e-9);
      EXPECT_NEAR(allowance.width_end, 30.0, 1.0e-9);
    }
    EXPECT_NE(allowance.entity_uid, 11);
  }
  EXPECT_TRUE(saw_widths);

  ASSERT_TRUE(begin_and_keep(document, transaction));
  ASSERT_TRUE(BKE_garment_remap_delete(transaction.candidate, piece_id, 101));
  ASSERT_TRUE(commit_candidate(document, transaction.candidate));
  const GarmentSeam *deleted = document->seams.first();
  EXPECT_NE(deleted->flags & GARMENT_LINK_INVALID, 0);
  EXPECT_NEAR(deleted->designed_ease_mm, 6.0, 0.0);
  bool kept_deleted_uid = false;
  for (const GarmentSeamInterval &interval : deleted->side_a) {
    EXPECT_NE(interval.entity_uid, 11);
    if (interval.entity_uid == 101) {
      kept_deleted_uid = true;
      EXPECT_NE(interval.flags & GARMENT_LINK_INVALID, 0);
    }
  }
  EXPECT_TRUE(kept_deleted_uid);
  bool dangling = false;
  for (const GarmentDiagnostic &diag : document->diagnostics) {
    if (diag.code == GARMENT_DIAG_DANGLING_REFERENCE && diag.entity_uid == 101) {
      dangling = true;
      EXPECT_EQ(diag.severity, GARMENT_DIAG_ERROR);
    }
    EXPECT_NE(diag.entity_uid, 11);
  }
  EXPECT_TRUE(dangling);

  BKE_garment_document_free(document);
  BKE_sketch_free(sketch);
}

struct TeeFixture {
  GarmentDocument *document = nullptr;
  Sketch *front = nullptr;
  Sketch *back = nullptr;
  Sketch *sleeve = nullptr;
  int front_id = 0;
  int back_id = 0;
  int sleeve_id = 0;
  int front_armhole = 0;
  int back_armhole = 0;
  int front_shoulder = 0;
  int back_shoulder = 0;
  int cap_left = 0;
  int cap_right = 0;
  double cap_ease = 0.0;
};

static void free_tee(TeeFixture &tee)
{
  BKE_garment_document_free(tee.document);
  BKE_sketch_free(tee.front);
  BKE_sketch_free(tee.back);
  BKE_sketch_free(tee.sleeve);
  tee = TeeFixture();
}

static TeeFixture build_tee()
{
  TeeFixture tee;
  const char *body =
      "point 0 0 fixed\n"
      "point 200 0 fixed\n"
      "point 200 250 fixed\n"
      "point 160 400 fixed\n"
      "point 40 400 fixed\n"
      "point 0 400 fixed\n"
      "point 100 80 fixed\n"
      "point 100 320 fixed\n"
      "point 30 120 fixed\n"
      "point 90 120 fixed\n"
      "point 100 400 fixed\n"
      "line 0 1\n"
      "line 1 2\n"
      "line 2 3\n"
      "line 3 4\n"
      "line 4 5\n"
      "line 5 0\n"
      "line 6 7\n"
      "line 8 9\n"
      "vertex 10\n";
  tee.front = load_sketch(body);
  tee.back = load_sketch(
      "point 0 0 fixed\n"
      "point 200 0 fixed\n"
      "point 200 250 fixed\n"
      "point 160 400 fixed\n"
      "point 40 400 fixed\n"
      "point 0 400 fixed\n"
      "line 0 1\n"
      "line 1 2\n"
      "line 2 3\n"
      "line 3 4\n"
      "line 4 5\n"
      "line 5 0\n");
  if (tee.front == nullptr || tee.back == nullptr) {
    free_tee(tee);
    return tee;
  }
  assign_uids(tee.front, 101);
  assign_uids(tee.back, 201);
  tee.front_armhole = 103;
  tee.back_armhole = 203;
  tee.front_shoulder = 104;
  tee.back_shoulder = 204;
  double armhole = 0.0;
  if (!BKE_garment_entity_length(tee.front, tee.front_armhole, 0.0, 1.0, &armhole)) {
    ADD_FAILURE() << "front armhole length";
    free_tee(tee);
    return tee;
  }
  char sleeve_text[768];
  snprintf(sleeve_text,
           sizeof(sleeve_text),
           "point %.8f 0 fixed\n"
           "point 0 80 fixed\n"
           "point %.8f 0 fixed\n"
           "point %.8f -180 fixed\n"
           "point %.8f -180 fixed\n"
           "line 0 1\n"
           "line 1 2\n"
           "line 2 3\n"
           "line 3 4\n"
           "line 4 0\n",
           -armhole,
           armhole,
           armhole,
           -armhole);
  tee.sleeve = load_sketch(sleeve_text);
  if (tee.sleeve == nullptr) {
    free_tee(tee);
    return tee;
  }
  assign_uids(tee.sleeve, 301);
  tee.cap_left = 301;
  tee.cap_right = 302;
  double cap_l = 0.0;
  double cap_r = 0.0;
  double back_ah = 0.0;
  BKE_garment_entity_length(tee.sleeve, tee.cap_left, 0.0, 1.0, &cap_l);
  BKE_garment_entity_length(tee.sleeve, tee.cap_right, 0.0, 1.0, &cap_r);
  BKE_garment_entity_length(tee.back, tee.back_armhole, 0.0, 1.0, &back_ah);
  tee.cap_ease = (cap_l + cap_r) - (armhole + back_ah);

  tee.document = BKE_garment_document_new();
  GarmentTransaction transaction;
  if (!begin_and_keep(tee.document, transaction)) {
    free_tee(tee);
    return tee;
  }
  GarmentDocument *candidate = transaction.candidate;
  GarmentPiece *front = BKE_garment_piece_add(candidate, nullptr, "Front");
  GarmentPiece *back = BKE_garment_piece_add(candidate, nullptr, "Back");
  GarmentPiece *sleeve = BKE_garment_piece_add(candidate, nullptr, "Sleeve");
  tee.front_id = front->id;
  tee.back_id = back->id;
  tee.sleeve_id = sleeve->id;
  front->quantity = 1;
  back->quantity = 1;
  sleeve->quantity = 2;
  front->side = GARMENT_SIDE_MIRROR;
  front->face = GARMENT_FACE_FRONT;
  back->face = GARMENT_FACE_BACK;
  front->grain_angle_deg = 90.0;
  front->symmetry_entity_uid = 106;
  const int front_roles[] = {GARMENT_REF_OUTER,
                             GARMENT_REF_OUTER,
                             GARMENT_REF_OUTER,
                             GARMENT_REF_OUTER,
                             GARMENT_REF_OUTER,
                             GARMENT_REF_OUTER,
                             GARMENT_REF_GRAIN,
                             GARMENT_REF_INTERNAL};
  for (int i = 0; i < 8; i++) {
    BKE_garment_geometry_ref_add_role(candidate,
                                      front,
                                      nullptr,
                                      101 + i,
                                      0.0,
                                      1.0,
                                      GARMENT_CURVE_DIRECTION_FORWARD,
                                      front_roles[i]);
  }
  for (int i = 0; i < 6; i++) {
    BKE_garment_geometry_ref_add_role(candidate,
                                      back,
                                      nullptr,
                                      201 + i,
                                      0.0,
                                      1.0,
                                      GARMENT_CURVE_DIRECTION_FORWARD,
                                      GARMENT_REF_OUTER);
  }
  for (int i = 0; i < 5; i++) {
    BKE_garment_geometry_ref_add_role(candidate,
                                      sleeve,
                                      nullptr,
                                      301 + i,
                                      0.0,
                                      1.0,
                                      GARMENT_CURVE_DIRECTION_FORWARD,
                                      GARMENT_REF_OUTER);
  }
  for (int uid = 101; uid <= 106; uid++) {
    BKE_garment_allowance_add(candidate,
                              tee.front_id,
                              uid,
                              GARMENT_CURVE_DIRECTION_FORWARD,
                              10.0,
                              10.0,
                              GARMENT_CORNER_MITER,
                              GARMENT_CORNER_MITER);
  }
  GarmentSeam *shoulder = BKE_garment_seam_add(candidate, 0.0);
  BKE_garment_seam_interval_add(candidate,
                                shoulder,
                                true,
                                tee.front_id,
                                tee.front_shoulder,
                                0.0,
                                1.0,
                                GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      candidate, shoulder, false, tee.back_id, tee.back_shoulder, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  GarmentSeam *cap = BKE_garment_seam_add(candidate, tee.cap_ease);
  BKE_garment_seam_interval_add(
      candidate, cap, true, tee.sleeve_id, tee.cap_left, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      candidate, cap, true, tee.sleeve_id, tee.cap_right, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(candidate,
                                cap,
                                false,
                                tee.front_id,
                                tee.front_armhole,
                                0.0,
                                1.0,
                                GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      candidate, cap, false, tee.back_id, tee.back_armhole, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_notch_add(candidate,
                        tee.front_id,
                        tee.front_armhole,
                        GARMENT_NOTCH_SLIT,
                        GARMENT_ANCHOR_RATIO,
                        GARMENT_CURVE_DIRECTION_FORWARD,
                        0.0,
                        0.35,
                        0,
                        1);
  BKE_garment_notch_add(candidate,
                        tee.sleeve_id,
                        tee.cap_left,
                        GARMENT_NOTCH_SLIT,
                        GARMENT_ANCHOR_RATIO,
                        GARMENT_CURVE_DIRECTION_FORWARD,
                        0.0,
                        0.35,
                        0,
                        1);
  BKE_garment_notch_add(candidate,
                        tee.back_id,
                        tee.back_armhole,
                        GARMENT_NOTCH_T,
                        GARMENT_ANCHOR_DISTANCE,
                        GARMENT_CURVE_DIRECTION_FORWARD,
                        40.0,
                        0.0,
                        0,
                        2);
  BKE_garment_notch_add(candidate,
                        tee.sleeve_id,
                        tee.cap_right,
                        GARMENT_NOTCH_T,
                        GARMENT_ANCHOR_DISTANCE,
                        GARMENT_CURVE_DIRECTION_FORWARD,
                        40.0,
                        0.0,
                        0,
                        2);
  BKE_garment_notch_add(candidate,
                        tee.front_id,
                        tee.front_shoulder,
                        GARMENT_NOTCH_SLIT,
                        GARMENT_ANCHOR_FEATURE,
                        GARMENT_CURVE_DIRECTION_FORWARD,
                        0.0,
                        0.0,
                        109,
                        0);
  BKE_garment_drill_add(candidate, tee.front_id, 80.0, 150.0);
  BKE_garment_measure_set(candidate, GARMENT_MEASURE_HALF_BUST, 200.0, "half_bust");
  BKE_garment_measure_set(candidate, GARMENT_MEASURE_LENGTH, 400.0, "length");
  BKE_garment_measure_set(candidate, GARMENT_MEASURE_SHOULDER, 120.0, "shoulder");
  BKE_garment_measure_set(candidate, GARMENT_MEASURE_NECK, 40.0, "neck");
  BKE_garment_measure_set(candidate, GARMENT_MEASURE_ARMHOLE_DEPTH, 150.0, "armhole_depth");
  BKE_garment_measure_set(candidate, GARMENT_MEASURE_SLEEVE_LENGTH, 180.0, "sleeve_length");
  BKE_garment_measure_set(candidate, GARMENT_MEASURE_CAP_HEIGHT, 80.0, "cap_height");
  BKE_garment_measure_set(candidate, GARMENT_MEASURE_CAP_EASE, tee.cap_ease, "cap_ease");
  if (!commit_candidate(tee.document, transaction.candidate)) {
    free_tee(tee);
    return tee;
  }
  BKE_garment_sketch_bind(tee.document, tee.front_id, tee.front);
  BKE_garment_sketch_bind(tee.document, tee.back_id, tee.back);
  BKE_garment_sketch_bind(tee.document, tee.sleeve_id, tee.sleeve);
  return tee;
}

TEST(garment_sample, TeeAndSecondTopology)
{
  TeeFixture tee = build_tee();
  ASSERT_NE(tee.document, nullptr);
  EXPECT_GT(tee.cap_ease, 1.0);
  int front_edges = 0;
  for (const GarmentPiece &piece : tee.document->pieces) {
    if (piece.id != tee.front_id) {
      continue;
    }
    for (const GarmentGeometryRef &ref : piece.refs) {
      if (ref.role == GARMENT_REF_OUTER) {
        front_edges++;
      }
    }
  }
  EXPECT_EQ(front_edges, 6);

  const GarmentSeam *shoulder = tee.document->seams.first();
  const GarmentSeam *cap = shoulder->next;
  GarmentEaseReport shoulder_walk;
  GarmentEaseReport cap_walk;
  EXPECT_TRUE(BKE_garment_seam_walk(tee.document, shoulder, shoulder_walk));
  EXPECT_TRUE(BKE_garment_seam_walk(tee.document, cap, cap_walk));
  EXPECT_NEAR(shoulder_walk.side_a_length, 120.0, 0.05);
  EXPECT_NEAR(shoulder_walk.side_b_length, 120.0, 0.05);
  EXPECT_NEAR(shoulder_walk.error, 0.0, 0.05);
  const double cap_error = std::abs(cap_walk.length_delta);
  EXPECT_NEAR(cap_error, cap_walk.designed_ease, 0.05);
  EXPECT_NEAR(cap_walk.error, 0.0, 0.05);
  EXPECT_NEAR(cap->designed_ease_mm, tee.cap_ease, 1.0e-9);

  int pair_slit = 0;
  int pair_t = 0;
  for (const GarmentNotch &notch : tee.document->notches) {
    if (notch.pair_id == 1 && notch.type == GARMENT_NOTCH_SLIT && notch.anchor == GARMENT_ANCHOR_RATIO) {
      EXPECT_NEAR(notch.ratio, 0.35, 1.0e-12);
      pair_slit++;
    }
    if (notch.pair_id == 2 && notch.type == GARMENT_NOTCH_T && notch.anchor == GARMENT_ANCHOR_DISTANCE) {
      EXPECT_NEAR(notch.distance_mm, 40.0, 1.0e-12);
      pair_t++;
    }
  }
  EXPECT_EQ(pair_slit, 2);
  EXPECT_EQ(pair_t, 2);
  EXPECT_EQ(tee.document->drills.count(), 1);

  BKE_garment_cache_rebuild(tee.document);
  GarmentEaseReport cached;
  ASSERT_TRUE(BKE_garment_cache_ease(tee.document, cap->id, cached));
  EXPECT_NEAR(cached.error, 0.0, 0.05);
  Vector<double2> cut_before;
  ASSERT_TRUE(BKE_garment_cache_cut_points(tee.document, tee.front_id, cut_before));
  const double sum_before = point_sum(cut_before);
  EXPECT_EQ(tee.document->simulation_state, GARMENT_PRODUCT_NONE);
  tee.document->marker_state = GARMENT_PRODUCT_CURRENT;

  tee.front->points[2].co[1] = 220.0f;
  const int revision = tee.document->revision;
  const int undo_before = BKE_garment_undo_depth(tee.document);
  GarmentTransaction transaction;
  ASSERT_TRUE(begin_and_keep(tee.document, transaction));
  ASSERT_NE(BKE_garment_measure_set(
                transaction.candidate, GARMENT_MEASURE_ARMHOLE_DEPTH, 180.0, "armhole_depth"),
            nullptr);
  const int cap_id = cap->id;
  ASSERT_TRUE(commit_candidate(tee.document, transaction.candidate));
  /* The commit replaces the document's lists: look the seam up again. */
  cap = tee.document->seams.first()->next;
  ASSERT_EQ(cap->id, cap_id);
  EXPECT_EQ(tee.document->revision, revision + 1);
  EXPECT_EQ(BKE_garment_undo_depth(tee.document), undo_before + 1);
  EXPECT_NEAR(cap->designed_ease_mm, tee.cap_ease, 1.0e-9);
  GarmentEaseReport after;
  ASSERT_TRUE(BKE_garment_cache_ease(tee.document, cap->id, after));
  EXPECT_GT(std::abs(after.error), 0.5);
  EXPECT_NEAR(after.designed_ease, tee.cap_ease, 1.0e-6);
  Vector<double2> cut_after;
  ASSERT_TRUE(BKE_garment_cache_cut_points(tee.document, tee.front_id, cut_after));
  EXPECT_GT(std::abs(point_sum(cut_after) - sum_before), 5.0);
  EXPECT_EQ(tee.document->simulation_state, GARMENT_PRODUCT_EXPIRED);
  EXPECT_EQ(tee.document->marker_state, GARMENT_PRODUCT_EXPIRED);
  EXPECT_EQ(tee.document->consumption_state, GARMENT_PRODUCT_EXPIRED);
  EXPECT_EQ(tee.document->release_state, GARMENT_PRODUCT_EXPIRED);
  EXPECT_NE(tee.document->simulation_state, GARMENT_PRODUCT_CURRENT);

  free_tee(tee);

  Sketch *holed = load_sketch(
      "point 0 0 fixed\n"
      "point 100 0 fixed\n"
      "point 100 80 fixed\n"
      "point 0 80 fixed\n"
      "point 30 30 fixed\n"
      "point 70 30 fixed\n"
      "point 70 50 fixed\n"
      "point 30 50 fixed\n"
      "point 0 200 fixed\n"
      "point 50 200 fixed\n"
      "point 0 220 fixed\n"
      "point 80 220 fixed\n"
      "point 0 240 fixed\n"
      "point 60 240 fixed\n"
      "line 0 1\n"
      "line 1 2\n"
      "line 2 3\n"
      "line 3 0\n"
      "line 4 5\n"
      "line 5 6\n"
      "line 6 7\n"
      "line 7 4\n"
      "line 8 9\n"
      "line 10 11\n"
      "line 12 13\n");
  ASSERT_NE(holed, nullptr);
  assign_uids(holed, 1);
  GarmentDocument *second = BKE_garment_document_new();
  ASSERT_TRUE(begin_and_keep(second, transaction));
  GarmentPiece *panel = BKE_garment_piece_add(transaction.candidate, nullptr, "Holed");
  const int panel_id = panel->id;
  for (int uid = 1; uid <= 4; uid++) {
    BKE_garment_geometry_ref_add_role(transaction.candidate,
                                      panel,
                                      nullptr,
                                      uid,
                                      0.0,
                                      1.0,
                                      GARMENT_CURVE_DIRECTION_FORWARD,
                                      GARMENT_REF_OUTER);
  }
  for (int uid = 5; uid <= 8; uid++) {
    BKE_garment_geometry_ref_add_role(transaction.candidate,
                                      panel,
                                      nullptr,
                                      uid,
                                      0.0,
                                      1.0,
                                      GARMENT_CURVE_DIRECTION_FORWARD,
                                      GARMENT_REF_HOLE);
  }
  const int edges = int(panel->refs.count());
  EXPECT_EQ(edges, 8);
  EXPECT_NE(edges, front_edges);
  GarmentSeam *partial = BKE_garment_seam_add(transaction.candidate, 0.0);
  BKE_garment_seam_interval_add(
      transaction.candidate, partial, true, panel_id, 1, 0.25, 0.75, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      transaction.candidate, partial, false, panel_id, 9, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  GarmentSeam *reversed = BKE_garment_seam_add(transaction.candidate, 0.0);
  BKE_garment_seam_interval_add(
      transaction.candidate, reversed, true, panel_id, 2, 0.0, 1.0, GARMENT_CURVE_DIRECTION_REVERSE);
  BKE_garment_seam_interval_add(
      transaction.candidate, reversed, false, panel_id, 10, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  GarmentSeam *many = BKE_garment_seam_add(transaction.candidate, 0.0);
  BKE_garment_seam_interval_add(
      transaction.candidate, many, true, panel_id, 5, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      transaction.candidate, many, true, panel_id, 6, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  BKE_garment_seam_interval_add(
      transaction.candidate, many, false, panel_id, 11, 0.0, 1.0, GARMENT_CURVE_DIRECTION_FORWARD);
  ASSERT_TRUE(commit_candidate(second, transaction.candidate));
  BKE_garment_sketch_bind(second, panel_id, holed);
  int which = 0;
  for (const GarmentSeam &seam : second->seams) {
    GarmentEaseReport report;
    EXPECT_TRUE(BKE_garment_seam_walk(second, &seam, report)) << which;
    EXPECT_NEAR(report.error, 0.0, 0.05) << which;
    which++;
  }
  ASSERT_TRUE(begin_and_keep(second, transaction));
  GarmentEdgeSplit split;
  split.piece_id = panel_id;
  split.old_uid = 2;
  split.uid_a = 21;
  split.uid_b = 22;
  split.split_param = 0.5;
  ASSERT_TRUE(BKE_garment_remap_split(transaction.candidate, split));
  ASSERT_TRUE(commit_candidate(second, transaction.candidate));
  const GarmentSeam *rewritten = second->seams.first()->next;
  ASSERT_EQ(rewritten->side_a.count(), 2);
  EXPECT_EQ(rewritten->side_a.first()->entity_uid, 22);
  EXPECT_EQ(rewritten->side_a.last()->entity_uid, 21);
  EXPECT_EQ(rewritten->side_a.first()->direction, GARMENT_CURVE_DIRECTION_REVERSE);
  ASSERT_TRUE(begin_and_keep(second, transaction));
  ASSERT_TRUE(BKE_garment_remap_delete(transaction.candidate, panel_id, 1));
  ASSERT_TRUE(commit_candidate(second, transaction.candidate));
  const GarmentSeam *gone = second->seams.first();
  EXPECT_NE(gone->flags & GARMENT_LINK_INVALID, 0);
  for (const GarmentSeamInterval &interval : gone->side_a) {
    EXPECT_EQ(interval.entity_uid, 1);
    EXPECT_NE(interval.entity_uid, 2);
    EXPECT_NE(interval.entity_uid, 3);
  }

  BKE_garment_document_free(second);
  BKE_sketch_free(holed);
}

static void net_bounds(const GarmentDocument *document, double &min_x, double &min_y, double &max_x, double &max_y)
{
  bool any = false;
  for (const GarmentPiece &piece : document->pieces) {
    const Sketch *sketch = blender::garment_bound_sketch(document, piece.id);
    if (sketch == nullptr || sketch->points == nullptr) {
      continue;
    }
    for (int i = 0; i < sketch->points_num; i++) {
      const double x = sketch->points[i].co[0];
      const double y = sketch->points[i].co[1];
      if (!any) {
        min_x = max_x = x;
        min_y = max_y = y;
        any = true;
      }
      else {
        min_x = std::min(min_x, x);
        min_y = std::min(min_y, y);
        max_x = std::max(max_x, x);
        max_y = std::max(max_y, y);
      }
    }
  }
  for (const GarmentDrill &drill : document->drills) {
    min_x = std::min(min_x, drill.x);
    min_y = std::min(min_y, drill.y);
    max_x = std::max(max_x, drill.x);
    max_y = std::max(max_y, drill.y);
  }
  EXPECT_TRUE(any);
}

TEST(garment_io, SvgDxfRoundTripAndRefusal)
{
  TeeFixture tee = build_tee();
  ASSERT_NE(tee.document, nullptr);
  std::string svg;
  char message[256] = {};
  ASSERT_TRUE(BKE_garment_export_svg(tee.document, svg, message, sizeof(message))) << message;
  EXPECT_NE(svg.find("mm"), std::string::npos);
  double min_x = 0, min_y = 0, max_x = 0, max_y = 0;
  net_bounds(tee.document, min_x, min_y, max_x, max_y);
  double svg_min_x = 0, svg_min_y = 0, svg_max_x = 0, svg_max_y = 0;
  ASSERT_TRUE(geometry::GEO_garment_svg_bounds(svg, svg_min_x, svg_min_y, svg_max_x, svg_max_y));
  EXPECT_NEAR(svg_min_x, min_x, 1.0);
  EXPECT_NEAR(svg_min_y, min_y, 1.0);
  EXPECT_NEAR(svg_max_x, max_x, 1.0);
  EXPECT_NEAR(svg_max_y, max_y, 1.0);

  GarmentDocument *blocked = BKE_garment_document_copy(tee.document);
  BKE_garment_diagnostic_add(blocked,
                             GARMENT_DIAG_EXPORT_BLOCKED,
                             GARMENT_DIAG_ERROR,
                             tee.front_id,
                             103,
                             0.0,
                             1.0,
                             "blocked");
  std::string refused;
  EXPECT_FALSE(BKE_garment_export_svg(blocked, refused, message, sizeof(message)));
  EXPECT_TRUE(refused.empty());
  BKE_garment_document_free(blocked);

  std::string dxf;
  ASSERT_TRUE(BKE_garment_export_dxf(tee.document, dxf, message, sizeof(message))) << message;
  EXPECT_TRUE(geometry::GEO_garment_dxf_layers_ok(dxf));
  GarmentDocument *imported = BKE_garment_import_dxf(dxf, message, sizeof(message));
  ASSERT_NE(imported, nullptr) << message;

  auto lengths = [](const GarmentDocument *document, const int role) {
    std::vector<double> values;
    for (const GarmentPiece &piece : document->pieces) {
      const Sketch *sketch = blender::garment_bound_sketch(document, piece.id);
      for (const GarmentGeometryRef &ref : piece.refs) {
        if (ref.role != role) {
          continue;
        }
        double length = 0.0;
        if (sketch != nullptr &&
            BKE_garment_entity_length(sketch, ref.entity_uid, ref.interval_start, ref.interval_end, &length))
        {
          values.push_back(length);
        }
      }
    }
    std::sort(values.begin(), values.end());
    return values;
  };
  const int roles[] = {GARMENT_REF_OUTER, GARMENT_REF_GRAIN, GARMENT_REF_INTERNAL};
  for (const int role : roles) {
    const std::vector<double> source = lengths(tee.document, role);
    const std::vector<double> again = lengths(imported, role);
    ASSERT_EQ(source.size(), again.size()) << role;
    for (size_t i = 0; i < source.size(); i++) {
      EXPECT_NEAR(source[i], again[i], 0.1) << role;
    }
  }
  int source_uid = 0;
  int imported_uid = 0;
  for (const GarmentGeometryRef &ref : tee.document->pieces.first()->refs) {
    if (ref.role == GARMENT_REF_OUTER) {
      source_uid = ref.entity_uid;
      break;
    }
  }
  for (const GarmentGeometryRef &ref : imported->pieces.first()->refs) {
    if (ref.role == GARMENT_REF_OUTER) {
      imported_uid = ref.entity_uid;
      break;
    }
  }
  EXPECT_NE(source_uid, imported_uid);

  struct Rule {
    int type;
    int anchor;
    int pair;
    double value;
    bool operator<(const Rule &other) const
    {
      if (pair != other.pair) {
        return pair < other.pair;
      }
      if (type != other.type) {
        return type < other.type;
      }
      if (anchor != other.anchor) {
        return anchor < other.anchor;
      }
      return value < other.value;
    }
  };
  auto rules = [](const GarmentDocument *document) {
    std::vector<Rule> values;
    for (const GarmentNotch &notch : document->notches) {
      Rule rule;
      rule.type = notch.type;
      rule.anchor = notch.anchor;
      rule.pair = notch.pair_id;
      rule.value = notch.anchor == GARMENT_ANCHOR_DISTANCE ? notch.distance_mm :
                   notch.anchor == GARMENT_ANCHOR_RATIO    ? notch.ratio :
                                                             0.0;
      values.push_back(rule);
    }
    std::sort(values.begin(), values.end());
    return values;
  };
  const std::vector<Rule> source_rules = rules(tee.document);
  const std::vector<Rule> imported_rules = rules(imported);
  ASSERT_EQ(source_rules.size(), imported_rules.size());
  for (size_t i = 0; i < source_rules.size(); i++) {
    EXPECT_EQ(source_rules[i].type, imported_rules[i].type);
    EXPECT_EQ(source_rules[i].anchor, imported_rules[i].anchor);
    EXPECT_EQ(source_rules[i].pair, imported_rules[i].pair);
    EXPECT_NEAR(source_rules[i].value, imported_rules[i].value, 1.0e-5);
  }
  EXPECT_EQ(imported->drills.count(), tee.document->drills.count());

  auto perimeter = [](const Span<double2> points) {
    double length = 0.0;
    if (points.size() < 2) {
      return length;
    }
    for (int i = 1; i < points.size(); i++) {
      length += std::hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
    }
    length += std::hypot(points.last().x - points.first().x, points.last().y - points.first().y);
    return length;
  };
  const GarmentPiece *source_piece = tee.document->pieces.first();
  const GarmentPiece *imported_piece = imported->pieces.first();
  while (source_piece != nullptr && imported_piece != nullptr) {
    GarmentCutLine cut;
    Vector<double2> points;
    EXPECT_TRUE(BKE_garment_piece_cut_line(
        tee.document, source_piece->id, cut, points, false));
    /* The allowances came back, so the cut line is derived again, not read as CUT edges. */
    for (const GarmentGeometryRef &ref : imported_piece->refs) {
      EXPECT_NE(ref.role, GARMENT_REF_CUT);
    }
    GarmentCutLine imported_cut;
    Vector<double2> imported_points;
    EXPECT_TRUE(BKE_garment_piece_cut_line(
        imported, imported_piece->id, imported_cut, imported_points, false));
    EXPECT_NEAR(perimeter(points), perimeter(imported_points), 0.01);
    source_piece = source_piece->next;
    imported_piece = imported_piece->next;
  }

  BKE_garment_document_free(imported);
  free_tee(tee);
}

}  // namespace blender::bke::tests
