/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Seams, references and notches follow a piece's edges through sketch edits:
 * a split carries a sewn stretch onto both halves in walk order, a move keeps
 * fractions, a deleted edge marks what was on it invalid, and steps compose.
 */

#include <cmath>
#include <string>

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_vector.hh"

#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_remap.hh"
#include "BKE_garment_sew.hh"
#include "BKE_sketch.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

constexpr int FWD = GARMENT_CURVE_DIRECTION_FORWARD;
constexpr int REV = GARMENT_CURVE_DIRECTION_REVERSE;

/** A sketch from text, its entities numbered from \a base in order, unsolved. */
static Sketch *remap_sketch(const std::string &text, const Vector<int> &uids)
{
  Sketch *sketch = BKE_sketch_new();
  const char *err = nullptr;
  if (!BKE_sketch_parse(sketch, text.c_str(), 16, &err)) {
    ADD_FAILURE() << (err != nullptr ? err : "parse failed") << "\n" << text;
    BKE_sketch_free(sketch);
    return nullptr;
  }
  EXPECT_EQ(sketch->entities_num, uids.size());
  int next = 1;
  for (int i = 0; i < sketch->entities_num && i < uids.size(); i++) {
    sketch->entities[i].uid = uids[i];
    next = std::max(next, uids[i] + 1);
  }
  sketch->next_uid = next;
  return sketch;
}

/* A 100 x 200 panel: 10 bottom, 11 right (100,0)-(100,200), 12 top, 13 left. */
static const char *PANEL_POINTS = "point 0 0\npoint 100 0\npoint 100 200\npoint 0 200\n";

static Sketch *panel()
{
  return remap_sketch(std::string(PANEL_POINTS) + "line 0 1\nline 1 2\nline 2 3\nline 3 0\n",
                      {10, 11, 12, 13});
}

/** The right edge split at y = 80: 11 keeps (100,0)-(100,80), 20 is (100,80)-(100,200). */
static Sketch *panel_split()
{
  return remap_sketch(std::string(PANEL_POINTS) +
                          "point 100 80\nline 0 1\nline 1 4\nline 4 2\nline 2 3\nline 3 0\n",
                      {10, 11, 20, 12, 13});
}

TEST(garment_remap, FollowSplitAndMove)
{
  Sketch *before = panel();
  Sketch *split = panel_split();
  Vector<GarmentEdgeMap> maps;
  BKE_garment_edges_follow(before, split, Span<int>({10, 11, 12}), maps);
  ASSERT_EQ(maps.size(), 3);
  EXPECT_TRUE(maps[0].same);
  EXPECT_FALSE(maps[1].same);
  ASSERT_EQ(maps[1].images.size(), 2);
  EXPECT_EQ(maps[1].images[0].uid, 11);
  EXPECT_NEAR(maps[1].images[0].old_b, 0.4, 1.0e-6);
  EXPECT_NEAR(maps[1].images[0].new_b, 1.0, 1.0e-6);
  EXPECT_EQ(maps[1].images[1].uid, 20);
  EXPECT_NEAR(maps[1].images[1].old_a, 0.4, 1.0e-6);
  EXPECT_NEAR(maps[1].images[1].new_a, 0.0, 1.0e-6);
  EXPECT_TRUE(maps[2].same);

  /* Moving the top right corner keeps the edges: same uid, same fractions. */
  Sketch *moved = remap_sketch(
      "point 0 0\npoint 100 0\npoint 130 210\npoint 0 200\nline 0 1\nline 1 2\nline 2 3\n"
      "line 3 0\n",
      {10, 11, 12, 13});
  BKE_garment_edges_follow(before, moved, Span<int>({11, 12}), maps);
  EXPECT_TRUE(maps[0].same);
  EXPECT_TRUE(maps[1].same);

  /* Move, then split the moved edge: composed over the steps. */
  Sketch *moved_split = remap_sketch(
      "point 0 0\npoint 100 0\npoint 130 210\npoint 0 200\npoint 112 84\nline 0 1\nline 1 4\n"
      "line 4 2\nline 2 3\nline 3 0\n",
      {10, 11, 20, 12, 13});
  const Sketch *steps[3] = {before, moved, moved_split};
  BKE_garment_edges_follow_steps(Span<const Sketch *>(steps, 3), Span<int>({11, 12}), maps);
  ASSERT_EQ(maps[0].images.size(), 2);
  EXPECT_FALSE(maps[0].same);
  EXPECT_NEAR(maps[0].images[0].old_b, 0.4, 1.0e-4);
  EXPECT_EQ(maps[0].images[1].uid, 20);
  EXPECT_TRUE(maps[1].same);

  /* Deleted: the right edge replaced by nothing. */
  Sketch *deleted = remap_sketch(std::string(PANEL_POINTS) + "line 0 1\nline 2 3\nline 3 0\n",
                                 {10, 12, 13});
  BKE_garment_edges_follow(before, deleted, Span<int>({11}), maps);
  EXPECT_FALSE(maps[0].same);
  EXPECT_TRUE(maps[0].images.is_empty());

  /* The upper half redrawn downward: the image runs backward. */
  Sketch *reversed = remap_sketch(std::string(PANEL_POINTS) +
                                      "point 100 80\nline 0 1\nline 1 4\nline 2 4\nline 2 3\n"
                                      "line 3 0\n",
                                  {10, 11, 20, 12, 13});
  BKE_garment_edges_follow(before, reversed, Span<int>({11}), maps);
  ASSERT_EQ(maps[0].images.size(), 2);
  EXPECT_NEAR(maps[0].images[1].new_a, 1.0, 1.0e-6);
  EXPECT_NEAR(maps[0].images[1].new_b, 0.0, 1.0e-6);

  for (Sketch *sketch : {before, split, moved, moved_split, deleted, reversed}) {
    BKE_sketch_free(sketch);
  }
}

/** A panel sewn on its right edge to another panel's left edge, with a notch pair. */
struct RemapFixture {
  GarmentDocument *document = nullptr;
  Sketch *before = nullptr;
  Sketch *other = nullptr;
  int panel_id = 0;
  int other_id = 0;

  RemapFixture()
  {
    before = panel();
    other = remap_sketch(std::string(PANEL_POINTS) + "line 0 1\nline 1 2\nline 2 3\nline 3 0\n",
                         {30, 31, 32, 33});
    document = BKE_garment_document_new();
    GarmentPiece *a = BKE_garment_piece_add(document, nullptr, "Panel");
    GarmentPiece *b = BKE_garment_piece_add(document, nullptr, "Other");
    panel_id = a->id;
    other_id = b->id;
    for (int i = 0; i < 4; i++) {
      BKE_garment_geometry_ref_add_role(
          document, a, nullptr, 10 + i, 0, 1, FWD, GARMENT_REF_OUTER);
      BKE_garment_geometry_ref_add_role(
          document, b, nullptr, 30 + i, 0, 1, FWD, GARMENT_REF_OUTER);
    }
    /* Panel's right edge walked down, (100,200) to (100,0), against Other's left edge up. */
    GarmentSeam *seam = BKE_garment_seam_add(document, 0.0);
    BKE_garment_seam_interval_add(document, seam, true, panel_id, 11, 0.0, 1.0, REV);
    BKE_garment_seam_interval_add(document, seam, false, other_id, 33, 0.0, 1.0, REV);
    /* 150 mm up the right edge, by distance and by ratio; 60 mm down from the top. */
    BKE_garment_notch_add(
        document, panel_id, 11, GARMENT_NOTCH_SLIT, GARMENT_ANCHOR_DISTANCE, FWD, 150.0, 0, 0, 1);
    BKE_garment_notch_add(
        document, panel_id, 11, GARMENT_NOTCH_SLIT, GARMENT_ANCHOR_RATIO, FWD, 0, 0.25, 0, 2);
    BKE_garment_notch_add(
        document, panel_id, 11, GARMENT_NOTCH_SLIT, GARMENT_ANCHOR_DISTANCE, REV, 60.0, 0, 0, 3);
    BKE_garment_sketch_bind(document, other_id, other);
  }

  ~RemapFixture()
  {
    BKE_garment_document_free(document);
    BKE_sketch_free(before);
    BKE_sketch_free(other);
  }

  const GarmentNotch *notch(const int pair) const
  {
    for (const GarmentNotch &n : document->notches) {
      if (n.pair_id == pair) {
        return &n;
      }
    }
    return nullptr;
  }

  double2 notch_point(const int pair) const
  {
    GarmentNotchPlace place;
    EXPECT_TRUE(BKE_garment_notch_locate(document, notch(pair), place));
    return double2(place.x, place.y);
  }
};

TEST(garment_remap, SplitCarriesSeamsAndNotches)
{
  RemapFixture fixture;
  Sketch *after = panel_split();
  BKE_garment_sketch_bind(fixture.document, fixture.panel_id, fixture.before);
  const double2 notch_before[3] = {
      fixture.notch_point(1), fixture.notch_point(2), fixture.notch_point(3)};
  const int depth = BKE_garment_undo_depth(fixture.document);

  Vector<GarmentEdgeMap> maps;
  const Sketch *steps[2] = {fixture.before, after};
  BKE_garment_edges_follow_steps(Span<const Sketch *>(steps, 2), {10, 11, 12, 13}, maps);
  GarmentRemapReport report;
  char message[256] = {};
  ASSERT_TRUE(BKE_garment_piece_remap(fixture.document,
                                      fixture.panel_id,
                                      maps,
                                      fixture.before,
                                      after,
                                      report,
                                      message,
                                      sizeof(message)))
      << message;
  BKE_garment_sketch_bind(fixture.document, fixture.panel_id, after);
  EXPECT_EQ(BKE_garment_undo_depth(fixture.document), depth + 1);
  EXPECT_EQ(report.moved_edges, 1);
  EXPECT_EQ(report.spans_moved, 1);
  EXPECT_EQ(report.notches_moved, 3);

  /* The outline is the five edges and still closes. */
  GarmentOutline outline;
  ASSERT_TRUE(BKE_garment_outline(fixture.document, fixture.panel_id, outline));
  EXPECT_EQ(outline.spans.size(), 5);
  EXPECT_NEAR(outline.length, 600.0, 1.0e-3);

  /* The sewn side walks down the top part first, then the bottom part: same length. */
  const GarmentSeam *seam = fixture.document->seams.first();
  Vector<GarmentSeamSpan> side_a;
  for (const GarmentSeamInterval &interval : seam->side_a) {
    side_a.append({interval.piece_id,
                   interval.entity_uid,
                   interval.interval_start,
                   interval.interval_end,
                   interval.direction});
  }
  ASSERT_EQ(side_a.size(), 2);
  EXPECT_EQ(side_a[0].entity_uid, 20);
  EXPECT_EQ(side_a[0].direction, REV);
  EXPECT_EQ(side_a[1].entity_uid, 11);
  EXPECT_NEAR(BKE_garment_spans_length(fixture.document, side_a), 200.0, 1.0e-3);
  EXPECT_EQ(seam->flags & GARMENT_LINK_INVALID, 0);

  /* Each notch is where it was, measured from the same end. */
  for (const int pair : {1, 2, 3}) {
    EXPECT_NEAR(math::distance(fixture.notch_point(pair), notch_before[pair - 1]), 0.0, 1.0e-3)
        << "pair " << pair;
  }
  EXPECT_EQ(fixture.notch(1)->entity_uid, 20);
  EXPECT_NEAR(fixture.notch(1)->distance_mm, 70.0, 1.0e-3);
  EXPECT_EQ(fixture.notch(3)->entity_uid, 20);
  EXPECT_EQ(fixture.notch(3)->direction, REV);
  EXPECT_NEAR(fixture.notch(3)->distance_mm, 60.0, 1.0e-3);

  /* Nothing changed: no transaction. */
  const int depth_after = BKE_garment_undo_depth(fixture.document);
  const Sketch *same_steps[2] = {after, after};
  BKE_garment_edges_follow_steps(Span<const Sketch *>(same_steps, 2), {10, 11, 20, 12, 13}, maps);
  ASSERT_TRUE(BKE_garment_piece_remap(
      fixture.document, fixture.panel_id, maps, after, after, report, message, sizeof(message)));
  EXPECT_EQ(BKE_garment_undo_depth(fixture.document), depth_after);
  BKE_sketch_free(after);
}

TEST(garment_remap, NotchDistanceIsArcLength)
{
  /* A strongly uneven cubic: its parameter runs far from its arc length. */
  Sketch *sketch = remap_sketch(
      "point 0 0\npoint 10 0\npoint 20 0\npoint 300 0\npoint 300 100\npoint 0 100\n"
      "spline 4 0 1 2 3\nline 3 4\nline 4 5\nline 5 0\n",
      {10, 11, 12, 13});
  ASSERT_NE(sketch, nullptr);
  GarmentDocument *document = BKE_garment_document_new();
  GarmentPiece *piece = BKE_garment_piece_add(document, nullptr, "Curve");
  const int piece_id = piece->id;
  for (int i = 0; i < 4; i++) {
    BKE_garment_geometry_ref_add_role(
        document, piece, nullptr, 10 + i, 0, 1, FWD, GARMENT_REF_OUTER);
  }
  BKE_garment_notch_add(
      document, piece_id, 10, GARMENT_NOTCH_SLIT, GARMENT_ANCHOR_DISTANCE, FWD, 50.0, 0, 0, 0);
  BKE_garment_notch_add(
      document, piece_id, 10, GARMENT_NOTCH_SLIT, GARMENT_ANCHOR_DISTANCE, REV, 50.0, 0, 0, 0);
  BKE_garment_notch_add(
      document, piece_id, 10, GARMENT_NOTCH_SLIT, GARMENT_ANCHOR_RATIO, FWD, 0, 0.25, 0, 0);
  BKE_garment_sketch_bind(document, piece_id, sketch);
  double total = 0.0;
  ASSERT_TRUE(BKE_garment_entity_length(sketch, 10, 0.0, 1.0, &total));
  int index = 0;
  const double want[3] = {50.0, total - 50.0, 0.25 * total};
  for (const GarmentNotch &notch : document->notches) {
    GarmentNotchPlace place;
    ASSERT_TRUE(BKE_garment_notch_locate(document, &notch, place));
    /* The located point's arc length from the entity's start. */
    const double fraction = notch.direction == REV ? 1.0 - place.arc_ratio : place.arc_ratio;
    double walked = 0.0;
    ASSERT_TRUE(BKE_garment_entity_length(sketch, 10, 0.0, fraction, &walked));
    EXPECT_NEAR(walked, want[index], 0.05) << "notch " << index;
    index++;
  }
  /* The parameter fraction alone would put the first notch far off. */
  double x = 0.0;
  double y = 0.0;
  ASSERT_TRUE(BKE_garment_net_point(sketch, 10, 50.0 / total, &x, &y));
  GarmentNotchPlace first;
  ASSERT_TRUE(BKE_garment_notch_locate(document, document->notches.first(), first));
  EXPECT_GT(std::abs(first.x - x), 5.0);
  BKE_garment_document_free(document);
  BKE_sketch_free(sketch);
}

TEST(garment_remap, DeletedAndReplacedEdges)
{
  RemapFixture fixture;
  /* The right edge deleted and drawn again as two lines meeting at (120, 100). */
  Sketch *after = remap_sketch(std::string(PANEL_POINTS) +
                                   "point 120 100\nline 0 1\nline 2 3\nline 3 0\nline 1 4\n"
                                   "line 4 2\n",
                               {10, 12, 13, 40, 41});
  BKE_garment_sketch_bind(fixture.document, fixture.panel_id, fixture.before);
  Vector<GarmentEdgeMap> maps;
  const Sketch *steps[2] = {fixture.before, after};
  BKE_garment_edges_follow_steps(Span<const Sketch *>(steps, 2), {10, 11, 12, 13}, maps);
  GarmentRemapReport report;
  char message[256] = {};
  ASSERT_TRUE(BKE_garment_piece_remap(fixture.document,
                                      fixture.panel_id,
                                      maps,
                                      fixture.before,
                                      after,
                                      report,
                                      message,
                                      sizeof(message)))
      << message;
  BKE_garment_sketch_bind(fixture.document, fixture.panel_id, after);
  EXPECT_EQ(report.gone_edges, 1);
  EXPECT_EQ(report.spans_lost, 1);
  EXPECT_EQ(report.notches_lost, 3);
  /* The two new edges close the outline again. */
  EXPECT_EQ(report.refs_added, 2);
  GarmentOutline outline;
  ASSERT_TRUE(BKE_garment_outline(fixture.document, fixture.panel_id, outline));
  /* The seam is marked, with a diagnostic, not moved onto a guess. */
  const GarmentSeam *seam = fixture.document->seams.first();
  EXPECT_NE(seam->flags & GARMENT_LINK_INVALID, 0);
  int dangling = 0;
  for (const GarmentDiagnostic &diag : fixture.document->diagnostics) {
    dangling += diag.code == GARMENT_DIAG_DANGLING_REFERENCE ? 1 : 0;
  }
  EXPECT_GE(dangling, 5);
  BKE_sketch_free(after);
}

}  // namespace blender::bke::tests
