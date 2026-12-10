/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * DXF round trip: a piece of lines, arcs turning both ways and a rational spline, with notches
 * measured from either end, seam allowances with their corners, a hem, an internal curve, its
 * grain and body part, comes back the same: each edge the same curve the same way round, so
 * every fraction on it means the same point.
 */

#include <cmath>
#include <string>

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_vector.hh"

#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_allowance.hh"
#include "BKE_garment_sew.hh"
#include "BKE_sketch.hh"

#include "garment_internal.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

constexpr int FWD = GARMENT_CURVE_DIRECTION_FORWARD;
constexpr int REV = GARMENT_CURVE_DIRECTION_REVERSE;

/**
 * Counter-clockwise from the origin: 1 bottom line, 2 a right side bulging out (an arc turning
 * left), 3 a rational spline top, 4 a left side bowed in (an arc turning right), 5 an internal
 * spline. Points 9..12 weigh the top's middle control points.
 */
static Sketch *dxf_sketch()
{
  Sketch *sketch = BKE_sketch_new();
  const char *err = nullptr;
  const char *text =
      "point 0 0 fixed\n"
      "point 200 0 fixed\n"
      "point 200 300 fixed\n"
      "point 0 300 fixed\n"
      "point 140 150 fixed\n"
      "point 150 380 fixed\n"
      "point 50 340 fixed\n"
      "point -120 150 fixed\n"
      "point 60 120 fixed\n"
      "point 100 160 fixed\n"
      "point 140 200 fixed\n"
      "line 0 1\n"
      "arc 4 1 2 136.397181\n"
      "spline 4 2 5 6 3\n"
      "arc 7 3 0 -102.680383\n"
      "spline 3 8 9 10\n";
  /* Not solved: every point is fixed, and the arcs' typed sweeps are as exact as they print. */
  if (!BKE_sketch_parse(sketch, text, 16, &err)) {
    ADD_FAILURE() << (err != nullptr ? err : "parse failed");
    BKE_sketch_free(sketch);
    return nullptr;
  }
  /* The top weighs its inner control points. */
  sketch->points[5].weight = 2.0f;
  sketch->points[6].weight = 0.5f;
  for (int i = 0; i < sketch->entities_num; i++) {
    sketch->entities[i].uid = 1 + i;
  }
  sketch->next_uid = 1 + sketch->entities_num;
  return sketch;
}

static double2 at(const Sketch *sketch, const int uid, const double f)
{
  double2 p(0.0);
  BKE_garment_net_point(sketch, uid, f, &p.x, &p.y);
  return p;
}

static const GarmentGeometryRef *nth_ref(const GarmentPiece &piece, const int role, const int n)
{
  int k = 0;
  for (const GarmentGeometryRef &ref : piece.refs) {
    if (ref.role == role && k++ == n) {
      return &ref;
    }
  }
  return nullptr;
}

TEST(garment_dxf, RoundTripKeepsCurvesNotchesAllowancesGrain)
{
  Sketch *sketch = dxf_sketch();
  ASSERT_NE(sketch, nullptr);
  GarmentDocument *document = BKE_garment_document_new();
  GarmentPiece *piece = BKE_garment_piece_add(document, nullptr, "Panel");
  const int piece_id = piece->id;
  piece->body_part = GARMENT_PART_FRONT;
  piece->grain_angle_deg = 75.0;
  for (int uid = 1; uid <= 4; uid++) {
    BKE_garment_geometry_ref_add_role(document, piece, nullptr, uid, 0, 1, FWD, GARMENT_REF_OUTER);
  }
  BKE_garment_geometry_ref_add_role(document, piece, nullptr, 5, 0, 1, FWD, GARMENT_REF_INTERNAL);
  BKE_garment_notch_add(
      document, piece_id, 2, GARMENT_NOTCH_SLIT, GARMENT_ANCHOR_DISTANCE, REV, 40.0, 0, 0, 3);
  BKE_garment_notch_add(
      document, piece_id, 3, GARMENT_NOTCH_T, GARMENT_ANCHOR_RATIO, FWD, 0, 0.3, 0, 0);
  BKE_garment_hem_add(document, piece_id, 1, FWD, 30.0);
  BKE_garment_sketch_bind(document, piece_id, sketch);
  GarmentAllowanceSpec specs[3];
  for (int i = 0; i < 3; i++) {
    specs[i].piece_id = piece_id;
    specs[i].entity_uid = 2 + i;
    specs[i].width_start = 10.0 + i;
    specs[i].width_end = 15.0 + i;
  }
  specs[1].corner_end = GARMENT_CORNER_RIGHT_SELF;
  char message[256] = {};
  ASSERT_TRUE(BKE_garment_allowance_set(document, Span(specs, 3), message, sizeof(message)))
      << message;

  std::string dxf;
  ASSERT_TRUE(BKE_garment_export_dxf(document, dxf, message, sizeof(message))) << message;
  EXPECT_NE(dxf.find("\nARC\n"), std::string::npos);
  EXPECT_NE(dxf.find("\nSPLINE\n"), std::string::npos);
  GarmentDocument *imported = BKE_garment_import_dxf(dxf, message, sizeof(message));
  ASSERT_NE(imported, nullptr) << message;
  const GarmentPiece *back = imported->pieces.first();
  ASSERT_NE(back, nullptr);
  const Sketch *again = garment_bound_sketch(imported, back->id);
  ASSERT_NE(again, nullptr);
  EXPECT_STREQ(back->name, "Panel");
  EXPECT_EQ(back->body_part, GARMENT_PART_FRONT);
  EXPECT_DOUBLE_EQ(back->grain_angle_deg, 75.0);

  /* Each edge, outer and internal, the same curve the same way round. */
  for (const int role : {GARMENT_REF_OUTER, GARMENT_REF_INTERNAL}) {
    for (int n = 0;; n++) {
      const GarmentGeometryRef *a = nth_ref(*document->pieces.first(), role, n);
      const GarmentGeometryRef *b = nth_ref(*back, role, n);
      if (a == nullptr) {
        EXPECT_EQ(b, nullptr);
        break;
      }
      ASSERT_NE(b, nullptr);
      for (const double f : {0.0, 0.1, 0.3, 0.5, 0.7, 0.9, 1.0}) {
        EXPECT_LT(math::distance(at(sketch, a->entity_uid, f), at(again, b->entity_uid, f)),
                  1.0e-3)
            << "role " << role << " edge " << n << " at " << f;
      }
    }
  }
  /* Ends that meet share a point: four corners, not eight. */
  int corners = 0;
  for (int i = 0; i < again->points_num; i++) {
    const double2 p(again->points[i].co[0], again->points[i].co[1]);
    for (const double2 &corner :
         {double2(0, 0), double2(200, 0), double2(200, 300), double2(0, 300)})
    {
      corners += math::distance(p, corner) < 1.0e-3 ? 1 : 0;
    }
  }
  EXPECT_EQ(corners, 4);
  GarmentOutline outline;
  EXPECT_TRUE(BKE_garment_outline(imported, back->id, outline));

  /* Notches where they were, measured from the same end; allowances, the hem, the cut line. */
  ASSERT_EQ(imported->notches.count(), 2);
  const GarmentNotch *n_source = document->notches.first();
  const GarmentNotch *n_back = imported->notches.first();
  for (; n_source != nullptr; n_source = n_source->next, n_back = n_back->next) {
    EXPECT_EQ(n_back->direction, n_source->direction);
    EXPECT_EQ(n_back->type, n_source->type);
    EXPECT_EQ(n_back->pair_id, n_source->pair_id);
    GarmentNotchPlace p_source;
    GarmentNotchPlace p_back;
    ASSERT_TRUE(BKE_garment_notch_locate(document, n_source, p_source));
    ASSERT_TRUE(BKE_garment_notch_locate(imported, n_back, p_back));
    EXPECT_LT(math::distance(double2(p_source.x, p_source.y), double2(p_back.x, p_back.y)),
              1.0e-3);
  }
  for (int n = 0; n < 4; n++) {
    const int uid_a = nth_ref(*document->pieces.first(), GARMENT_REF_OUTER, n)->entity_uid;
    const int uid_b = nth_ref(*back, GARMENT_REF_OUTER, n)->entity_uid;
    GarmentAllowanceSpec sa;
    GarmentAllowanceSpec sb;
    const bool has_a = BKE_garment_allowance_get(document, piece_id, uid_a, sa);
    const bool has_b = BKE_garment_allowance_get(imported, back->id, uid_b, sb);
    ASSERT_EQ(has_a, has_b) << n;
    EXPECT_DOUBLE_EQ(sa.width_start, sb.width_start) << n;
    EXPECT_DOUBLE_EQ(sa.width_end, sb.width_end) << n;
    EXPECT_EQ(sa.corner_start, sb.corner_start) << n;
    EXPECT_EQ(sa.corner_end, sb.corner_end) << n;
  }
  ASSERT_EQ(imported->hems.count(), 1);
  EXPECT_DOUBLE_EQ(imported->hems.first()->fold_depth_mm, 30.0);
  GarmentCutLine cut_a;
  GarmentCutLine cut_b;
  Vector<double2> points_a;
  Vector<double2> points_b;
  ASSERT_TRUE(BKE_garment_piece_cut_line(document, piece_id, cut_a, points_a, false));
  ASSERT_TRUE(BKE_garment_piece_cut_line(imported, back->id, cut_b, points_b, false));
  double worst = 0.0;
  for (const double2 &p : points_a) {
    double nearest = 1.0e9;
    for (const double2 &q : points_b) {
      nearest = std::min(nearest, math::distance(p, q));
    }
    worst = std::max(worst, nearest);
  }
  EXPECT_LT(worst, 0.05);

  BKE_garment_document_free(imported);
  BKE_garment_document_free(document);
  BKE_sketch_free(sketch);
}

TEST(garment_dxf, PolylineEdgeAndOldRules)
{
  /* A foreign file: one piece, a closed polyline outline, a cut line, a notch rule written
   * before directions were, no allowance records. */
  const std::string dxf =
      "0\nSECTION\n2\nENTITIES\n"
      "0\nTEXT\n8\nNET\n10\n0\n20\n0\n40\n1\n1\nPIECE 0 Old\n"
      "0\nTEXT\n8\nNET\n10\n0\n20\n0\n40\n1\n1\nEDGE 0 1\n"
      "0\nLWPOLYLINE\n8\nNET\n90\n4\n70\n1\n10\n0\n20\n0\n10\n100\n20\n0\n10\n100\n20\n50\n10\n0\n"
      "20\n50\n"
      "0\nTEXT\n8\nCUT\n10\n0\n20\n0\n40\n1\n1\nEDGE 0 6\n"
      "0\nLWPOLYLINE\n8\nCUT\n90\n4\n70\n1\n10\n-5\n20\n-5\n10\n105\n20\n-"
      "5\n10\n105\n20\n55\n10\n-5\n20\n55\n"
      "0\nTEXT\n8\nNOTCH\n10\n0\n20\n0\n40\n1\n1\nRULE 0 0 0 30.0 0\n"
      "0\nLINE\n8\nNOTCH\n10\n30\n20\n0\n11\n30\n21\n0.4\n"
      "0\nENDSEC\n0\nEOF\n";
  char message[256] = {};
  GarmentDocument *imported = BKE_garment_import_dxf(dxf, message, sizeof(message));
  ASSERT_NE(imported, nullptr) << message;
  const GarmentPiece *piece = imported->pieces.first();
  const Sketch *sketch = garment_bound_sketch(imported, piece->id);
  int outer = 0;
  int cut = 0;
  for (const GarmentGeometryRef &ref : piece->refs) {
    outer += ref.role == GARMENT_REF_OUTER ? 1 : 0;
    cut += ref.role == GARMENT_REF_CUT ? 1 : 0;
  }
  /* One closed edge, its length the polyline's; the cut line kept as one CUT edge. */
  EXPECT_EQ(outer, 1);
  EXPECT_EQ(cut, 1);
  double length = 0.0;
  BKE_garment_entity_length(
      sketch, nth_ref(*piece, GARMENT_REF_OUTER, 0)->entity_uid, 0, 1, &length);
  EXPECT_NEAR(length, 300.0, 1.0e-6);
  /* Fractions follow arc length: a quarter round is the first corner past the start. */
  EXPECT_LT(
      math::distance(at(sketch, nth_ref(*piece, GARMENT_REF_OUTER, 0)->entity_uid, 1.0 / 3.0),
                     double2(100.0, 0.0)),
      1.0e-6);
  ASSERT_EQ(imported->notches.count(), 1);
  EXPECT_EQ(imported->notches.first()->direction, FWD);
  GarmentNotchPlace place;
  ASSERT_TRUE(BKE_garment_notch_locate(imported, imported->notches.first(), place));
  EXPECT_NEAR(place.x, 30.0, 1.0e-6);
  BKE_garment_document_free(imported);
}

}  // namespace blender::bke::tests
