/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Sewing direction on a small set-in sleeve: front and back bodice halves, a
 * shoulder seam, and a sleeve whose cap runs front underarm, cap top, back
 * underarm. Bodice outlines are drawn counter-clockwise, the sleeve clockwise,
 * as in tests/garment/tee_stage.py.
 */

#include "BLI_vector.hh"

#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_sketch.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

/** Fixed points, so the solver keeps them. Entity UIDs are #base + entity index. */
static Sketch *fixed_sketch(const char *text, const int base)
{
  Sketch *sketch = BKE_sketch_new();
  const char *err = nullptr;
  if (!BKE_sketch_parse(sketch, text, 16, &err) || !BKE_sketch_solve(sketch, nullptr, &err)) {
    ADD_FAILURE() << (err != nullptr ? err : "sketch parse or solve failed");
    BKE_sketch_free(sketch);
    return nullptr;
  }
  for (int i = 0; i < sketch->entities_num; i++) {
    sketch->entities[i].uid = base + i;
  }
  sketch->next_uid = base + sketch->entities_num;
  return sketch;
}

constexpr int FWD = GARMENT_CURVE_DIRECTION_FORWARD;
constexpr int REV = GARMENT_CURVE_DIRECTION_REVERSE;

/* Front: hem 10, side 11, armhole 12 from the side (0, 0) to the shoulder (0, 100),
 * shoulder 13, neck 14, centre front 15. The back is the same with the shoulder at
 * (0, 120): armhole 22, shoulder 23. Sleeve: cap front 30 from the front underarm
 * (0, 0) to the top (100, 60), cap back 31 to the back underarm (200, 0), back
 * underarm seam 32, wrist 33, front underarm seam 34 from the wrist up. */
constexpr int CAP_SEAM = 2;

struct SleeveFixture {
  GarmentDocument *document = nullptr;
  Sketch *front = nullptr;
  Sketch *back = nullptr;
  Sketch *sleeve = nullptr;
  int front_id = 0;
  int back_id = 0;
  int sleeve_id = 0;

  SleeveFixture(const int back_armhole, const int front_underarm)
  {
    front = fixed_sketch(
        "point -100 -100 fixed\npoint 0 -100 fixed\npoint 0 0 fixed\npoint 0 100 fixed\n"
        "point -50 110 fixed\npoint -100 110 fixed\n"
        "line 0 1\nline 1 2\nline 2 3\nline 3 4\nline 4 5\nline 5 0\n",
        10);
    back = fixed_sketch(
        "point -100 -100 fixed\npoint 0 -100 fixed\npoint 0 0 fixed\npoint 0 120 fixed\n"
        "point -50 130 fixed\npoint -100 130 fixed\n"
        "line 0 1\nline 1 2\nline 2 3\nline 3 4\nline 4 5\nline 5 0\n",
        20);
    sleeve = fixed_sketch(
        "point 0 0 fixed\npoint 100 60 fixed\npoint 200 0 fixed\npoint 190 -150 fixed\n"
        "point 10 -150 fixed\nline 0 1\nline 1 2\nline 2 3\nline 3 4\nline 4 0\n",
        30);
    document = BKE_garment_document_new();
    front_id = BKE_garment_piece_add(document, nullptr, "Front")->id;
    back_id = BKE_garment_piece_add(document, nullptr, "Back")->id;
    sleeve_id = BKE_garment_piece_add(document, nullptr, "Sleeve")->id;
    BKE_garment_sketch_bind(document, front_id, front);
    BKE_garment_sketch_bind(document, back_id, back);
    BKE_garment_sketch_bind(document, sleeve_id, sleeve);

    GarmentSeam *shoulder = BKE_garment_seam_add(document, 0.0);
    BKE_garment_seam_interval_add(document, shoulder, true, front_id, 13, 0.0, 1.0, FWD);
    BKE_garment_seam_interval_add(document, shoulder, false, back_id, 23, 0.0, 1.0, FWD);
    GarmentSeam *cap = BKE_garment_seam_add(document, 13.2);
    BKE_garment_seam_interval_add(document, cap, true, sleeve_id, 30, 0.0, 1.0, FWD);
    BKE_garment_seam_interval_add(document, cap, true, sleeve_id, 31, 0.0, 1.0, FWD);
    BKE_garment_seam_interval_add(document, cap, false, front_id, 12, 0.0, 1.0, FWD);
    BKE_garment_seam_interval_add(document, cap, false, back_id, 22, 0.0, 1.0, back_armhole);
    GarmentSeam *underarm = BKE_garment_seam_add(document, 0.0);
    BKE_garment_seam_interval_add(document, underarm, true, sleeve_id, 32, 0.0, 1.0, FWD);
    BKE_garment_seam_interval_add(document, underarm, false, sleeve_id, 34, 0.0, 1.0, front_underarm);
  }

  ~SleeveFixture()
  {
    BKE_garment_document_free(document);
    BKE_sketch_free(front);
    BKE_sketch_free(back);
    BKE_sketch_free(sleeve);
  }

  static const GarmentSeamJunction *cap_junction(const Vector<GarmentSeamJunction> &junctions,
                                                 const int side)
  {
    for (const GarmentSeamJunction &junction : junctions) {
      if (junction.seam_id == CAP_SEAM && junction.side == side) {
        return &junction;
      }
    }
    return nullptr;
  }

  static int face_of(const Vector<GarmentPieceFace> &faces, const int piece_id)
  {
    for (const GarmentPieceFace &face : faces) {
      if (face.piece_id == piece_id) {
        return face.face;
      }
    }
    return 0;
  }
};

/** The back armhole walked side to shoulder pairs the cap top with the back side seam. */
TEST(garment_seam_direction, BackArmholeDoublesBack)
{
  SleeveFixture fixture(FWD, REV);
  Vector<GarmentSeamJunction> junctions;
  ASSERT_TRUE(BKE_garment_seam_junctions(fixture.document, junctions));
  ASSERT_EQ(junctions.size(), 2);
  const GarmentSeamJunction *bodice = SleeveFixture::cap_junction(junctions, 1);
  ASSERT_NE(bodice, nullptr);
  EXPECT_EQ(bodice->joined, 0);
  EXPECT_EQ(bodice->piece_end, fixture.front_id);
  EXPECT_NEAR(bodice->end_y, 100.0, 1.0e-6);
  EXPECT_EQ(bodice->piece_start, fixture.back_id);
  EXPECT_NEAR(bodice->start_y, 0.0, 1.0e-6);
  const GarmentSeamJunction *top = SleeveFixture::cap_junction(junctions, 0);
  ASSERT_NE(top, nullptr);
  EXPECT_EQ(top->joined, 1);
}

/** Walked shoulder to side, the back armhole meets the front at the shoulder seam. */
TEST(garment_seam_direction, CapTopMeetsShoulder)
{
  SleeveFixture fixture(REV, REV);
  Vector<GarmentSeamJunction> junctions;
  ASSERT_TRUE(BKE_garment_seam_junctions(fixture.document, junctions));
  ASSERT_EQ(junctions.size(), 2);
  const GarmentSeamJunction *top = SleeveFixture::cap_junction(junctions, 0);
  const GarmentSeamJunction *bodice = SleeveFixture::cap_junction(junctions, 1);
  ASSERT_NE(top, nullptr);
  ASSERT_NE(bodice, nullptr);
  EXPECT_EQ(top->joined, 1);
  EXPECT_EQ(bodice->joined, 1);
  EXPECT_NEAR(bodice->start_y, 120.0, 1.0e-6);
  /* Cap halves are equal, so the top is halfway. The bodice junction is 100 of 220 mm. */
  EXPECT_NEAR(top->param, 0.5, 1.0e-9);
  EXPECT_NEAR(bodice->param, 100.0 / 220.0, 1.0e-9);
  /* No notches: the cap top lands at 110 mm, 10 mm past the shoulder seam. */
  EXPECT_NEAR(top->mapped_param, 0.5, 1.0e-9);
  EXPECT_NEAR(top->other_param, 100.0 / 220.0, 1.0e-9);
  EXPECT_NEAR(top->offset_mm, 10.0, 1.0e-6);
}

/** Paired notches move the cap top toward the shoulder seam. */
TEST(garment_seam_direction, NotchesCarryTheCapTop)
{
  SleeveFixture fixture(REV, REV);
  /* Halfway up the front armhole and halfway up the front cap. */
  BKE_garment_notch_add(fixture.document,
                        fixture.front_id,
                        12,
                        GARMENT_NOTCH_SLIT,
                        GARMENT_ANCHOR_RATIO,
                        FWD,
                        0.0,
                        0.5,
                        0,
                        1);
  BKE_garment_notch_add(fixture.document,
                        fixture.sleeve_id,
                        30,
                        GARMENT_NOTCH_SLIT,
                        GARMENT_ANCHOR_RATIO,
                        FWD,
                        0.0,
                        0.5,
                        0,
                        1);
  Vector<GarmentSeamJunction> junctions;
  ASSERT_TRUE(BKE_garment_seam_junctions(fixture.document, junctions));
  const GarmentSeamJunction *top = SleeveFixture::cap_junction(junctions, 0);
  ASSERT_NE(top, nullptr);
  /* Knot (0.25, 50 / 220). The cap top at 0.5 maps a third of the way on to 1. */
  const double knot = 50.0 / 220.0;
  const double mapped = knot + (0.25 / 0.75) * (1.0 - knot);
  EXPECT_NEAR(top->mapped_param, mapped, 1.0e-6);
  EXPECT_NEAR(top->offset_mm, (mapped - 100.0 / 220.0) * 220.0, 1.0e-4);
}

/**
 * Both bodice halves are drawn the same way round, so the shoulder seam turns
 * the back over. The sleeve keeps the front's face.
 */
TEST(garment_seam_direction, FacesFollowTheSeams)
{
  SleeveFixture fixture(REV, REV);
  Vector<GarmentPieceFace> faces;
  Vector<GarmentFaceConflict> conflicts;
  ASSERT_TRUE(BKE_garment_piece_faces(fixture.document, faces, conflicts));
  EXPECT_TRUE(conflicts.is_empty());
  ASSERT_EQ(faces.size(), 3);
  EXPECT_EQ(SleeveFixture::face_of(faces, fixture.front_id), 1);
  EXPECT_EQ(SleeveFixture::face_of(faces, fixture.back_id), -1);
  EXPECT_EQ(SleeveFixture::face_of(faces, fixture.sleeve_id), 1);
  for (const GarmentPieceFace &face : faces) {
    EXPECT_EQ(face.group_piece_id, fixture.front_id);
  }
}

/** The doubled-back armhole asks the back to show both faces. */
TEST(garment_seam_direction, TwistedCapConflicts)
{
  SleeveFixture fixture(FWD, REV);
  Vector<GarmentPieceFace> faces;
  Vector<GarmentFaceConflict> conflicts;
  ASSERT_TRUE(BKE_garment_piece_faces(fixture.document, faces, conflicts));
  ASSERT_FALSE(conflicts.is_empty());
  for (const GarmentFaceConflict &conflict : conflicts) {
    EXPECT_EQ(conflict.seam_id, CAP_SEAM);
  }
}

/** Wrist sewn to underarm turns the sleeve tube inside out halfway: a twist on one piece. */
TEST(garment_seam_direction, TwistedUnderarmConflicts)
{
  SleeveFixture fixture(REV, FWD);
  Vector<GarmentPieceFace> faces;
  Vector<GarmentFaceConflict> conflicts;
  ASSERT_TRUE(BKE_garment_piece_faces(fixture.document, faces, conflicts));
  ASSERT_EQ(conflicts.size(), 1);
  EXPECT_EQ(conflicts[0].seam_id, 3);
  EXPECT_EQ(conflicts[0].piece_a, fixture.sleeve_id);
  EXPECT_EQ(conflicts[0].piece_b, fixture.sleeve_id);
}

}  // namespace blender::bke::tests
