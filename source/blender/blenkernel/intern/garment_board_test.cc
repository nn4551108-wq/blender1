/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Board marks follow the document: sewn spans walk their seam's direction,
 * notches sit where #BKE_garment_notch_locate puts them and point out of the
 * piece, and the grain follows the piece's angle.
 */

#include <algorithm>
#include <cmath>

#include "BLI_listbase.hh"
#include "BLI_math_constants.hh"
#include "BLI_math_vector.hh"

#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_board.hh"
#include "BKE_sketch.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

constexpr int FWD = GARMENT_CURVE_DIRECTION_FORWARD;
constexpr int REV = GARMENT_CURVE_DIRECTION_REVERSE;

static Sketch *board_sketch(const char *text, const int base)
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

/**
 * A 100 x 200 panel (entities 10 bottom, 11 right, 12 top, 13 left, counter-clockwise)
 * and a 100 x 100 panel to its right (20 bottom, 21 right, 22 top, 23 left).
 * Seam 1 sews panel 1's right edge, walked down, to panel 2's left edge from 0.25 up.
 */
struct BoardFixture {
  GarmentDocument *document = nullptr;
  Sketch *tall = nullptr;
  Sketch *square = nullptr;
  int tall_id = 0;
  int square_id = 0;

  BoardFixture()
  {
    tall = board_sketch(
        "point 0 0 fixed\npoint 100 0 fixed\npoint 100 200 fixed\npoint 0 200 fixed\n"
        "line 0 1\nline 1 2\nline 2 3\nline 3 0\n",
        10);
    square = board_sketch(
        "point 0 0 fixed\npoint 100 0 fixed\npoint 100 100 fixed\npoint 0 100 fixed\n"
        "line 0 1\nline 1 2\nline 2 3\nline 3 0\n",
        20);
    document = BKE_garment_document_new();
    GarmentPiece *a = BKE_garment_piece_add(document, nullptr, "Tall");
    GarmentPiece *b = BKE_garment_piece_add(document, nullptr, "Square");
    tall_id = a->id;
    square_id = b->id;
    for (int i = 0; i < 4; i++) {
      BKE_garment_geometry_ref_add_role(
          document, a, nullptr, 10 + i, 0.0, 1.0, FWD, GARMENT_REF_OUTER);
      BKE_garment_geometry_ref_add_role(
          document, b, nullptr, 20 + i, 0.0, 1.0, FWD, GARMENT_REF_OUTER);
    }
    a->grain_angle_deg = 90.0;
    BKE_garment_sketch_bind(document, tall_id, tall);
    BKE_garment_sketch_bind(document, square_id, square);

    GarmentSeam *seam = BKE_garment_seam_add(document, 0.0);
    BKE_garment_seam_interval_add(document, seam, true, tall_id, 11, 0.0, 1.0, REV);
    /* Entity 23 runs (0, 100) to (0, 0); 0.25 to 1 of it, reversed, walks up from y = 0. */
    BKE_garment_seam_interval_add(document, seam, false, square_id, 23, 0.25, 1.0, REV);
  }

  ~BoardFixture()
  {
    BKE_garment_document_free(document);
    BKE_sketch_free(tall);
    BKE_sketch_free(square);
  }
};

static const GarmentBoardSpan *sewn(const GarmentBoardMarks &marks, const int piece_id)
{
  for (const GarmentBoardSpan &span : marks.spans) {
    if (span.kind == GARMENT_BOARD_SEWN && span.piece_id == piece_id) {
      return &span;
    }
  }
  return nullptr;
}

TEST(garment_board, SewnSpansWalkTheSeam)
{
  BoardFixture fixture;
  GarmentBoardMarks marks;
  BKE_garment_board_marks(fixture.document, marks);

  int open = 0;
  for (const GarmentBoardSpan &span : marks.spans) {
    open += span.kind == GARMENT_BOARD_OPEN;
  }
  EXPECT_EQ(open, 8);

  const GarmentBoardSpan *a = sewn(marks, fixture.tall_id);
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->seam_id, 1);
  EXPECT_EQ(a->seam_side, 0);
  EXPECT_NEAR(a->points.first().x, 100.0, 1.0e-9);
  EXPECT_NEAR(a->points.first().y, 200.0, 1.0e-9);
  EXPECT_NEAR(a->points.last().y, 0.0, 1.0e-9);

  const GarmentBoardSpan *b = sewn(marks, fixture.square_id);
  ASSERT_NE(b, nullptr);
  EXPECT_EQ(b->seam_side, 1);
  EXPECT_NEAR(b->points.first().x, 0.0, 1.0e-9);
  EXPECT_NEAR(b->points.first().y, 0.0, 1.0e-9);
  EXPECT_NEAR(b->points.last().y, 75.0, 1.0e-9);

  /* Every arrow on the tall panel points down, every arrow on the square one up. */
  int down = 0;
  int up = 0;
  for (const GarmentBoardArrow &arrow : marks.arrows) {
    const double rise = arrow.tip.y - 0.5 * (arrow.left.y + arrow.right.y);
    if (arrow.piece_id == fixture.tall_id) {
      EXPECT_LT(rise, 0.0);
      down++;
    }
    else {
      EXPECT_GT(rise, 0.0);
      up++;
    }
  }
  EXPECT_EQ(down, 5);
  EXPECT_EQ(up, 1);

  ASSERT_EQ(marks.seam_ends.size(), 2);
  EXPECT_NEAR(marks.seam_ends[0].middle.y, 100.0, 1.0e-6);
  EXPECT_NEAR(marks.seam_ends[1].middle.y, 37.5, 1.0e-6);
}

TEST(garment_board, NotchesSitOnTheNetAndPointOut)
{
  BoardFixture fixture;
  /* Ratio 0.25 on the right edge; 40 mm from the end of the top edge, as a T. */
  BKE_garment_notch_add(fixture.document,
                        fixture.tall_id,
                        11,
                        GARMENT_NOTCH_SLIT,
                        GARMENT_ANCHOR_RATIO,
                        FWD,
                        0.0,
                        0.25,
                        0,
                        1);
  BKE_garment_notch_add(fixture.document,
                        fixture.tall_id,
                        12,
                        GARMENT_NOTCH_T,
                        GARMENT_ANCHOR_DISTANCE,
                        REV,
                        40.0,
                        0.0,
                        0,
                        2);
  GarmentBoardMarks marks;
  BKE_garment_board_marks(fixture.document, marks);
  ASSERT_EQ(marks.notches.size(), 2);

  int index = 0;
  for (const GarmentNotch &notch : fixture.document->notches) {
    GarmentNotchPlace place;
    ASSERT_TRUE(BKE_garment_notch_locate(fixture.document, &notch, place));
    const GarmentBoardNotch &mark = marks.notches[index++];
    EXPECT_LT(math::distance(mark.base, double2(place.x, place.y)), 1.0e-9);
    EXPECT_NEAR(math::distance(mark.base, mark.tip), GARMENT_BOARD_NOTCH_MM, 1.0e-9);
  }
  /* Right edge at y = 50: out is +X. Top edge 40 mm from its end (0, 200): out is +Y. */
  EXPECT_NEAR(marks.notches[0].base.y, 50.0, 1.0e-6);
  EXPECT_NEAR(marks.notches[0].tip.x, 100.0 + GARMENT_BOARD_NOTCH_MM, 1.0e-6);
  EXPECT_EQ(marks.notches[0].bar_a.x, marks.notches[0].bar_b.x);
  EXPECT_NEAR(marks.notches[1].base.x, 40.0, 1.0e-6);
  EXPECT_NEAR(marks.notches[1].tip.y, 200.0 + GARMENT_BOARD_NOTCH_MM, 1.0e-6);
  EXPECT_NEAR(math::distance(marks.notches[1].bar_a, marks.notches[1].bar_b),
              GARMENT_BOARD_NOTCH_BAR_MM,
              1.0e-6);
}

TEST(garment_board, GrainAndCutFollowThePiece)
{
  BoardFixture fixture;
  GarmentBoardMarks marks;
  BKE_garment_board_marks(fixture.document, marks);
  ASSERT_EQ(marks.grains.size(), 2);
  const GarmentBoardGrain &grain = marks.grains[0];
  EXPECT_EQ(grain.piece_id, fixture.tall_id);
  EXPECT_NEAR(grain.from.x, 50.0, 1.0e-6);
  EXPECT_NEAR(grain.to.x, 50.0, 1.0e-6);
  /* 60 % of the 200 mm height, centred. */
  EXPECT_NEAR(grain.from.y, 40.0, 1.0e-6);
  EXPECT_NEAR(grain.to.y, 160.0, 1.0e-6);
  /* The square keeps grain 0: along pattern X. */
  EXPECT_NEAR(marks.grains[1].from.y, marks.grains[1].to.y, 1.0e-9);

  /* No allowance, no separate cut line. */
  EXPECT_TRUE(marks.cut_lines.is_empty());
  for (int uid = 20; uid < 24; uid++) {
    BKE_garment_allowance_add(fixture.document,
                              fixture.square_id,
                              uid,
                              FWD,
                              10.0,
                              10.0,
                              GARMENT_CORNER_MITER,
                              GARMENT_CORNER_MITER);
  }
  BKE_garment_board_marks(fixture.document, marks);
  ASSERT_EQ(marks.cut_lines.size(), 1);
  EXPECT_EQ(marks.cut_lines[0].first, fixture.square_id);
  for (const double2 &p : marks.cut_lines[0].second) {
    const double out = std::max({-p.x, p.x - 100.0, -p.y, p.y - 100.0});
    EXPECT_NEAR(out, 10.0, 1.0e-6);
  }

  /* With an allowance a notch is cut in from the cut line, as deep as its mark or the
   * allowance, whichever is less. */
  BKE_garment_notch_add(fixture.document,
                        fixture.square_id,
                        21,
                        GARMENT_NOTCH_SLIT,
                        GARMENT_ANCHOR_RATIO,
                        FWD,
                        0.0,
                        0.5,
                        0,
                        0);
  BKE_garment_board_marks(fixture.document, marks);
  const GarmentBoardNotch *cut_notch = nullptr;
  for (const GarmentBoardNotch &mark : marks.notches) {
    cut_notch = mark.piece_id == fixture.square_id ? &mark : cut_notch;
  }
  ASSERT_NE(cut_notch, nullptr);
  EXPECT_NEAR(cut_notch->base.x, 110.0, 1.0e-6);
  EXPECT_NEAR(cut_notch->base.y, 50.0, 1.0e-6);
  EXPECT_NEAR(cut_notch->tip.x, 110.0 - std::min(GARMENT_BOARD_NOTCH_MM, 10.0), 1.0e-6);
}

TEST(garment_board, PickFindsTheNearestEdge)
{
  BoardFixture fixture;
  GarmentBoardPick pick;
  /* 3 mm right of the tall panel's right edge (11, (100, 0) to (100, 200)), a quarter up. */
  ASSERT_TRUE(
      BKE_garment_board_pick(fixture.document, fixture.tall_id, double2(103.0, 50.0), 5.0, pick));
  EXPECT_EQ(pick.piece_id, fixture.tall_id);
  EXPECT_EQ(pick.entity_uid, 11);
  EXPECT_EQ(pick.role, GARMENT_REF_OUTER);
  EXPECT_NEAR(pick.t, 0.25, 1.0e-9);
  EXPECT_NEAR(pick.distance_mm, 3.0, 1.0e-9);
  EXPECT_NEAR(pick.point.x, 100.0, 1.0e-9);

  /* Near the top-left corner the top edge (12, (100, 200) to (0, 200)) is closer. */
  ASSERT_TRUE(
      BKE_garment_board_pick(fixture.document, fixture.tall_id, double2(10.0, 198.0), 5.0, pick));
  EXPECT_EQ(pick.entity_uid, 12);
  EXPECT_NEAR(pick.t, 0.9, 1.0e-9);

  /* The middle of either panel is far from every edge, and an unknown piece picks nothing. */
  EXPECT_FALSE(
      BKE_garment_board_pick(fixture.document, fixture.tall_id, double2(50.0, 100.0), 5.0, pick));
  EXPECT_FALSE(
      BKE_garment_board_pick(fixture.document, fixture.square_id, double2(50.0, 50.0), 5.0, pick));
  EXPECT_FALSE(BKE_garment_board_pick(fixture.document, 99, double2(103.0, 50.0), 5.0, pick));
}

TEST(garment_board, EntityInfoNamesShapeSeamAndNotches)
{
  BoardFixture fixture;
  BKE_garment_notch_add(fixture.document,
                        fixture.square_id,
                        23,
                        GARMENT_NOTCH_SLIT,
                        GARMENT_ANCHOR_RATIO,
                        FWD,
                        0.0,
                        0.5,
                        0,
                        1);
  GarmentEntityInfo info;
  ASSERT_TRUE(BKE_garment_entity_info(fixture.document, fixture.square_id, 23, info));
  EXPECT_EQ(info.shape, GARMENT_SHAPE_LINE);
  EXPECT_NEAR(info.length_mm, 100.0, 1.0e-9);
  EXPECT_EQ(info.role, GARMENT_REF_OUTER);
  ASSERT_EQ(info.seams.size(), 1);
  EXPECT_EQ(info.seams[0].seam_id, 1);
  EXPECT_EQ(info.seams[0].side, 1);
  EXPECT_DOUBLE_EQ(info.seams[0].interval_start, 0.25);
  EXPECT_EQ(info.seams[0].direction, REV);
  EXPECT_EQ(info.notches, 1);

  ASSERT_TRUE(BKE_garment_entity_info(fixture.document, fixture.square_id, 20, info));
  EXPECT_TRUE(info.seams.is_empty());
  EXPECT_EQ(info.notches, 0);
  EXPECT_FALSE(BKE_garment_entity_info(fixture.document, fixture.square_id, 11, info));

  /* An arc and a whole circle. */
  Sketch *round = board_sketch(
      "point 0 0 fixed\npoint 50 0 fixed\npoint 0 50 fixed\narc 0 1 2 90\n"
      "point 200 0 fixed\ncircle 3 30\n",
      40);
  ASSERT_NE(round, nullptr);
  GarmentPiece *piece = BKE_garment_piece_add(fixture.document, nullptr, "Round");
  BKE_garment_geometry_ref_add_role(
      fixture.document, piece, nullptr, 40, 0.0, 1.0, FWD, GARMENT_REF_OUTER);
  BKE_garment_geometry_ref_add_role(
      fixture.document, piece, nullptr, 41, 0.0, 1.0, FWD, GARMENT_REF_HOLE);
  BKE_garment_sketch_bind(fixture.document, piece->id, round);
  ASSERT_TRUE(BKE_garment_entity_info(fixture.document, piece->id, 40, info));
  EXPECT_EQ(info.shape, GARMENT_SHAPE_ARC);
  EXPECT_NEAR(info.length_mm, 0.5 * M_PI * 50.0, 1.0e-3);
  ASSERT_TRUE(BKE_garment_entity_info(fixture.document, piece->id, 41, info));
  EXPECT_EQ(info.shape, GARMENT_SHAPE_CIRCLE);
  EXPECT_EQ(info.role, GARMENT_REF_HOLE);
  BKE_garment_sketch_bind(fixture.document, piece->id, nullptr);
  BKE_sketch_free(round);
}

TEST(garment_board, SeamColorsAreStableAndDistinct)
{
  for (int a = 1; a <= 8; a++) {
    EXPECT_EQ(BKE_garment_seam_color(a), BKE_garment_seam_color(a + 8));
    for (int b = a + 1; b <= 8; b++) {
      EXPECT_GT(math::distance(BKE_garment_seam_color(a), BKE_garment_seam_color(b)), 0.2f)
          << a << " " << b;
    }
  }
}

}  // namespace blender::bke::tests
