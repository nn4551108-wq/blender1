/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Sewing tool geometry and seam edits: the outline walk, segments between
 * notches, the side chain, and pending ease.
 */

#include <cmath>

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_vector.hh"

#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_sew.hh"
#include "BKE_sketch.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

constexpr int FWD = GARMENT_CURVE_DIRECTION_FORWARD;
constexpr int REV = GARMENT_CURVE_DIRECTION_REVERSE;

static Sketch *sew_sketch(const char *text, const int base)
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
 * Left: a 100 x 200 panel drawn counter-clockwise, entities 10 bottom, 11 right
 * ((100, 0) to (100, 200)), 12 top, 13 left. Right: a 100 x 102 panel drawn
 * clockwise, entities 20 left up ((0, 0) to (0, 102)), 21 top, 22 right down, 23 bottom.
 */
struct SewFixture {
  GarmentDocument *document = nullptr;
  Sketch *left = nullptr;
  Sketch *right = nullptr;
  int left_id = 0;
  int right_id = 0;

  SewFixture()
  {
    left = sew_sketch(
        "point 0 0 fixed\npoint 100 0 fixed\npoint 100 200 fixed\npoint 0 200 fixed\n"
        "line 0 1\nline 1 2\nline 2 3\nline 3 0\n",
        10);
    right = sew_sketch(
        "point 0 0 fixed\npoint 0 102 fixed\npoint 100 102 fixed\npoint 100 0 fixed\n"
        "line 0 1\nline 1 2\nline 2 3\nline 3 0\n",
        20);
    document = BKE_garment_document_new();
    GarmentPiece *a = BKE_garment_piece_add(document, nullptr, "Left");
    GarmentPiece *b = BKE_garment_piece_add(document, nullptr, "Right");
    left_id = a->id;
    right_id = b->id;
    for (int i = 0; i < 4; i++) {
      BKE_garment_geometry_ref_add_role(
          document, a, nullptr, 10 + i, 0.0, 1.0, FWD, GARMENT_REF_OUTER);
      BKE_garment_geometry_ref_add_role(
          document, b, nullptr, 20 + i, 0.0, 1.0, FWD, GARMENT_REF_OUTER);
    }
    BKE_garment_sketch_bind(document, left_id, left);
    BKE_garment_sketch_bind(document, right_id, right);
  }

  ~SewFixture()
  {
    BKE_garment_document_free(document);
    BKE_sketch_free(left);
    BKE_sketch_free(right);
  }
};

static GarmentSeamSpan whole(const int piece_id, const int uid, const int direction = FWD)
{
  GarmentSeamSpan span;
  span.piece_id = piece_id;
  span.entity_uid = uid;
  span.direction = direction;
  return span;
}

TEST(garment_sew, OutlineWalksCounterClockwise)
{
  SewFixture fixture;
  GarmentOutline left;
  ASSERT_TRUE(BKE_garment_outline(fixture.document, fixture.left_id, left));
  EXPECT_NEAR(left.length, 600.0, 1.0e-6);
  ASSERT_EQ(left.spans.size(), 4);
  EXPECT_EQ(left.spans[0].entity_uid, 10);
  EXPECT_EQ(left.spans[0].direction, FWD);

  /* The clockwise panel is walked the other way round, every span reversed. */
  GarmentOutline right;
  ASSERT_TRUE(BKE_garment_outline(fixture.document, fixture.right_id, right));
  EXPECT_NEAR(right.length, 404.0, 1.0e-6);
  for (const GarmentSeamSpan &span : right.spans) {
    EXPECT_EQ(span.direction, REV);
  }

  /* Right edge 11, a quarter up: 100 along the bottom, then 50. */
  double s = 0.0;
  ASSERT_TRUE(BKE_garment_outline_locate(left, 11, 0.25, s));
  EXPECT_NEAR(s, 150.0, 1.0e-6);
  int uid = 0;
  double t = 0.0;
  double2 point;
  BKE_garment_outline_at(left, 150.0, uid, t, point);
  EXPECT_EQ(uid, 11);
  EXPECT_NEAR(t, 0.25, 1.0e-9);
  EXPECT_NEAR(point.y, 50.0, 1.0e-6);
  /* Past the end wraps to the start. */
  BKE_garment_outline_at(left, 650.0, uid, t, point);
  EXPECT_EQ(uid, 10);
  EXPECT_NEAR(point.x, 50.0, 1.0e-6);
}

TEST(garment_sew, WalkCrossesCornersBothWays)
{
  SewFixture fixture;
  GarmentOutline left;
  ASSERT_TRUE(BKE_garment_outline(fixture.document, fixture.left_id, left));
  /* From the middle of the bottom, 120 forward: 50 of the bottom, then 70 up the right. */
  Vector<GarmentSeamSpan> spans = BKE_garment_outline_walk(left, 50.0, 120.0);
  ASSERT_EQ(spans.size(), 2);
  EXPECT_EQ(spans[0].entity_uid, 10);
  EXPECT_NEAR(spans[0].interval_start, 0.5, 1.0e-9);
  EXPECT_NEAR(spans[0].interval_end, 1.0, 1.0e-9);
  EXPECT_EQ(spans[0].direction, FWD);
  EXPECT_EQ(spans[1].entity_uid, 11);
  EXPECT_NEAR(spans[1].interval_end, 0.35, 1.0e-9);
  EXPECT_NEAR(BKE_garment_spans_length(fixture.document, spans), 120.0, 1.0e-6);

  /* Backward from the same point: 50 of the bottom reversed, then down the left edge. */
  spans = BKE_garment_outline_walk(left, 50.0, -120.0);
  ASSERT_EQ(spans.size(), 2);
  EXPECT_EQ(spans[0].entity_uid, 10);
  EXPECT_EQ(spans[0].direction, REV);
  EXPECT_NEAR(spans[0].interval_start, 0.0, 1.0e-9);
  EXPECT_NEAR(spans[0].interval_end, 0.5, 1.0e-9);
  EXPECT_EQ(spans[1].entity_uid, 13);
  EXPECT_EQ(spans[1].direction, REV);
  int piece = 0;
  const double2 end = BKE_garment_spans_point_at(fixture.document, spans, 120.0, piece);
  EXPECT_EQ(piece, fixture.left_id);
  EXPECT_NEAR(end.x, 0.0, 1.0e-6);
  EXPECT_NEAR(end.y, 70.0, 1.0e-6);

  /* Across the outline's own start: from the left edge back onto the bottom. */
  spans = BKE_garment_outline_walk(left, 590.0, 30.0);
  ASSERT_EQ(spans.size(), 2);
  EXPECT_EQ(spans[0].entity_uid, 13);
  EXPECT_EQ(spans[1].entity_uid, 10);
  EXPECT_NEAR(spans[1].interval_end, 0.2, 1.0e-9);
}

TEST(garment_sew, SegmentsStopAtNotchesAndStartNearTheClick)
{
  SewFixture fixture;
  GarmentSeamSpan span;
  /* No notch: the whole right edge, walked up from a click near the bottom. */
  ASSERT_TRUE(BKE_garment_sew_segment(fixture.document, fixture.left_id, 11, 0.2, span));
  EXPECT_NEAR(span.interval_start, 0.0, 1.0e-12);
  EXPECT_NEAR(span.interval_end, 1.0, 1.0e-12);
  EXPECT_EQ(span.direction, FWD);
  ASSERT_TRUE(BKE_garment_sew_segment(fixture.document, fixture.left_id, 11, 0.8, span));
  EXPECT_EQ(span.direction, REV);

  /* A notch 60 mm up splits the edge. */
  BKE_garment_notch_add(fixture.document,
                        fixture.left_id,
                        11,
                        GARMENT_NOTCH_SLIT,
                        GARMENT_ANCHOR_DISTANCE,
                        FWD,
                        60.0,
                        0.0,
                        0,
                        1);
  ASSERT_TRUE(BKE_garment_sew_segment(fixture.document, fixture.left_id, 11, 0.2, span));
  EXPECT_NEAR(span.interval_start, 0.0, 1.0e-12);
  EXPECT_NEAR(span.interval_end, 0.3, 1.0e-12);
  EXPECT_EQ(span.direction, REV);
  ASSERT_TRUE(BKE_garment_sew_segment(fixture.document, fixture.left_id, 11, 0.5, span));
  EXPECT_NEAR(span.interval_start, 0.3, 1.0e-12);
  EXPECT_NEAR(span.interval_end, 1.0, 1.0e-12);
  EXPECT_EQ(span.direction, FWD);
  EXPECT_NEAR(BKE_garment_span_length(fixture.document, span), 140.0, 1.0e-6);

  /* An entity the piece does not reference picks nothing. */
  EXPECT_FALSE(BKE_garment_sew_segment(fixture.document, fixture.left_id, 21, 0.5, span));
}

TEST(garment_sew, ChainedSegmentWalksOnFromTheSharedEnd)
{
  SewFixture fixture;
  GarmentSeamSpan first;
  /* The bottom edge walked right, then the right edge: a click near its top would start
   * there, but it shares the bottom's end, so it walks up. */
  ASSERT_TRUE(BKE_garment_sew_segment(fixture.document, fixture.left_id, 10, 0.1, first));
  EXPECT_EQ(first.direction, FWD);
  GarmentSeamSpan next;
  ASSERT_TRUE(
      BKE_garment_sew_segment_after(fixture.document, first, fixture.left_id, 11, 0.9, next));
  EXPECT_EQ(next.direction, FWD);
  /* Not joined: the nearer end rule. */
  ASSERT_TRUE(
      BKE_garment_sew_segment_after(fixture.document, first, fixture.left_id, 12, 0.9, next));
  EXPECT_EQ(next.direction, REV);
  /* The left panel's left edge, walked down, ends at (0, 0), where the right panel's left
   * edge starts; but on another piece a shared point does not join. */
  GarmentSeamSpan left_edge;
  ASSERT_TRUE(BKE_garment_sew_segment(fixture.document, fixture.left_id, 13, 0.1, left_edge));
  EXPECT_EQ(left_edge.direction, FWD);
  ASSERT_TRUE(
      BKE_garment_sew_segment_after(fixture.document, left_edge, fixture.right_id, 20, 0.9, next));
  EXPECT_EQ(next.direction, REV);
}

TEST(garment_sew, MergeJoinsSegmentsOfOneEdge)
{
  auto span = [](const int uid, const double a, const double b, const int direction) {
    GarmentSeamSpan s;
    s.piece_id = 1;
    s.entity_uid = uid;
    s.interval_start = a;
    s.interval_end = b;
    s.direction = direction;
    return s;
  };
  Vector<GarmentSeamSpan> spans = {span(5, 0.0, 0.3, FWD),
                                   span(5, 0.3, 1.0, FWD),
                                   span(6, 0.6, 1.0, REV),
                                   span(6, 0.4, 0.6, REV),
                                   span(6, 0.0, 0.4, REV),
                                   span(7, 0.0, 0.5, FWD),
                                   span(7, 0.6, 1.0, FWD)};
  BKE_garment_spans_merge(spans);
  ASSERT_EQ(spans.size(), 4);
  EXPECT_DOUBLE_EQ(spans[0].interval_start, 0.0);
  EXPECT_DOUBLE_EQ(spans[0].interval_end, 1.0);
  EXPECT_EQ(spans[1].entity_uid, 6);
  EXPECT_DOUBLE_EQ(spans[1].interval_start, 0.0);
  EXPECT_DOUBLE_EQ(spans[1].interval_end, 1.0);
  EXPECT_EQ(spans[1].direction, REV);
  /* A gap is not joined. */
  EXPECT_EQ(spans[2].entity_uid, 7);
  EXPECT_EQ(spans[3].entity_uid, 7);
}

TEST(garment_sew, PendingEaseIsResolvedOnce)
{
  SewFixture fixture;
  char message[256] = {};
  double delta = 0.0;
  /* 200 against 102: pending. */
  const Vector<GarmentSeamSpan> a = {whole(fixture.left_id, 11)};
  const Vector<GarmentSeamSpan> b = {whole(fixture.right_id, 20)};
  const int seam_id = BKE_garment_seam_sew(
      fixture.document, a, b, &delta, message, sizeof(message));
  ASSERT_GT(seam_id, 0) << message;
  EXPECT_NEAR(delta, 98.0, 1.0e-6);
  const GarmentSeam *seam = fixture.document->seams.first();
  EXPECT_NE(seam->flags & GARMENT_SEAM_PENDING, 0);
  EXPECT_DOUBLE_EQ(seam->designed_ease_mm, 0.0);
  /* One edit, one undo step. */
  EXPECT_EQ(BKE_garment_undo_depth(fixture.document), 1);

  ASSERT_TRUE(BKE_garment_seam_resolve(fixture.document, seam_id, true, message, sizeof(message)));
  seam = fixture.document->seams.first();
  EXPECT_EQ(seam->flags & GARMENT_SEAM_PENDING, 0);
  EXPECT_NEAR(seam->designed_ease_mm, 98.0, 1.0e-6);
  ASSERT_TRUE(BKE_garment_undo(fixture.document));
  seam = fixture.document->seams.first();
  EXPECT_NE(seam->flags & GARMENT_SEAM_PENDING, 0);
  ASSERT_TRUE(
      BKE_garment_seam_resolve(fixture.document, seam_id, false, message, sizeof(message)));
  seam = fixture.document->seams.first();
  EXPECT_EQ(seam->flags & GARMENT_SEAM_PENDING, 0);
  EXPECT_DOUBLE_EQ(seam->designed_ease_mm, 0.0);

  /* 102 against 102: sewn with no ease and not pending. */
  const Vector<GarmentSeamSpan> c = {whole(fixture.right_id, 22)};
  const int even = BKE_garment_seam_sew(fixture.document, b, c, &delta, message, sizeof(message));
  ASSERT_GT(even, 0);
  EXPECT_NEAR(delta, 0.0, 1.0e-9);
  EXPECT_EQ(fixture.document->seams.last()->flags & GARMENT_SEAM_PENDING, 0);
}

TEST(garment_sew, ReverseDeleteAndReplaceASide)
{
  SewFixture fixture;
  char message[256] = {};
  const Vector<GarmentSeamSpan> a = {whole(fixture.left_id, 10), whole(fixture.left_id, 11)};
  const Vector<GarmentSeamSpan> b = {whole(fixture.right_id, 20)};
  const int seam_id = BKE_garment_seam_create(
      fixture.document, a, b, 0.0, message, sizeof(message));
  ASSERT_GT(seam_id, 0);

  ASSERT_TRUE(BKE_garment_seam_reverse(fixture.document, seam_id, 0, message, sizeof(message)));
  const GarmentSeam *seam = fixture.document->seams.first();
  ASSERT_EQ(seam->side_a.count(), 2);
  EXPECT_EQ(seam->side_a.first()->entity_uid, 11);
  EXPECT_EQ(seam->side_a.first()->direction, REV);
  EXPECT_EQ(seam->side_a.last()->entity_uid, 10);
  EXPECT_EQ(seam->side_b.first()->direction, FWD);
  EXPECT_EQ(seam->id, seam_id);

  GarmentSeamSpan part = whole(fixture.right_id, 22, REV);
  part.interval_start = 0.25;
  const Vector<GarmentSeamSpan> side = {part};
  ASSERT_TRUE(
      BKE_garment_seam_side_set(fixture.document, seam_id, 1, side, message, sizeof(message)));
  seam = fixture.document->seams.first();
  EXPECT_EQ(seam->side_b.first()->entity_uid, 22);
  EXPECT_DOUBLE_EQ(seam->side_b.first()->interval_start, 0.25);
  EXPECT_EQ(seam->side_a.count(), 2);

  ASSERT_TRUE(BKE_garment_seam_delete(fixture.document, seam_id, message, sizeof(message)));
  EXPECT_TRUE(fixture.document->seams.is_empty());
  EXPECT_FALSE(BKE_garment_seam_delete(fixture.document, seam_id, message, sizeof(message)));
  ASSERT_TRUE(BKE_garment_undo(fixture.document));
  EXPECT_EQ(fixture.document->seams.count(), 1);
}

}  // namespace blender::bke::tests
