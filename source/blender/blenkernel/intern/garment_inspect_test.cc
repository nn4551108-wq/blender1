/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * The inspection readouts: an edge's bend seen from its piece, the other side
 * of its seam with both lengths and the leftover after ease, its notches by
 * distance; the document's open outline and its seam issues.
 */

#include <cmath>
#include <string>

#include "BLI_listbase.hh"
#include "BLI_vector.hh"

#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_inspect.hh"
#include "BKE_sketch.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

constexpr int FWD = GARMENT_CURVE_DIRECTION_FORWARD;
constexpr int REV = GARMENT_CURVE_DIRECTION_REVERSE;

static Sketch *inspect_sketch(const char *text, const int base)
{
  Sketch *sketch = BKE_sketch_new();
  const char *err = nullptr;
  if (!BKE_sketch_parse(sketch, text, 16, &err)) {
    ADD_FAILURE() << (err != nullptr ? err : "parse failed");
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
 * Panel A, counter-clockwise: 10 bottom, 11 right edge bulging out (a spline to x = 130),
 * 12 top, 13 left edge bowed in (a spline to x = 20). Panel B: a 100 x 210 rectangle,
 * 20 bottom, 21 right, 22 top, 23 left.
 */
struct InspectFixture {
  GarmentDocument *document = nullptr;
  Sketch *a = nullptr;
  Sketch *b = nullptr;
  int a_id = 0;
  int b_id = 0;

  InspectFixture()
  {
    a = inspect_sketch(
        "point 0 0\npoint 100 0\npoint 100 200\npoint 0 200\n"
        "point 140 60\npoint 140 140\npoint 30 140\npoint 30 60\n"
        "line 0 1\nspline 4 1 4 5 2\nline 2 3\nspline 4 3 6 7 0\n",
        10);
    b = inspect_sketch(
        "point 0 0\npoint 100 0\npoint 100 210\npoint 0 210\n"
        "line 0 1\nline 1 2\nline 2 3\nline 3 0\n",
        20);
    document = BKE_garment_document_new();
    GarmentPiece *pa = BKE_garment_piece_add(document, nullptr, "A");
    GarmentPiece *pb = BKE_garment_piece_add(document, nullptr, "B");
    a_id = pa->id;
    b_id = pb->id;
    for (int i = 0; i < 4; i++) {
      BKE_garment_geometry_ref_add_role(
          document, pa, nullptr, 10 + i, 0, 1, FWD, GARMENT_REF_OUTER);
      BKE_garment_geometry_ref_add_role(
          document, pb, nullptr, 20 + i, 0, 1, FWD, GARMENT_REF_OUTER);
    }
    /* A's bulging right edge to B's left edge, with 3 mm designed ease. */
    GarmentSeam *seam = BKE_garment_seam_add(document, 3.0);
    BKE_garment_seam_interval_add(document, seam, true, a_id, 11, 0.0, 1.0, FWD);
    BKE_garment_seam_interval_add(document, seam, false, b_id, 23, 0.0, 1.0, REV);
    /* A's bottom sewn halfway to B's bottom. */
    GarmentSeam *half = BKE_garment_seam_add(document, 0.0);
    BKE_garment_seam_interval_add(document, half, true, a_id, 10, 0.0, 0.5, FWD);
    BKE_garment_seam_interval_add(document, half, false, b_id, 20, 0.0, 0.5, FWD);
    BKE_garment_notch_add(
        document, a_id, 11, GARMENT_NOTCH_SLIT, GARMENT_ANCHOR_DISTANCE, FWD, 40.0, 0, 0, 7);
    BKE_garment_sketch_bind(document, a_id, a);
    BKE_garment_sketch_bind(document, b_id, b);
  }

  ~InspectFixture()
  {
    BKE_garment_document_free(document);
    BKE_sketch_free(a);
    BKE_sketch_free(b);
  }
};

TEST(garment_inspect, EdgeBendSeamAndNotches)
{
  InspectFixture fixture;
  GarmentInspectEdge right;
  ASSERT_TRUE(BKE_garment_inspect_edge(fixture.document, fixture.a_id, 11, right));
  EXPECT_EQ(right.info.shape, GARMENT_SHAPE_SPLINE);
  EXPECT_EQ(right.bend, GARMENT_BEND_CONVEX);
  EXPECT_GT(right.out_mm, 20.0);
  EXPECT_LT(right.in_mm, GARMENT_INSPECT_STRAIGHT_MM);
  EXPECT_EQ(right.outline_index, 2);
  ASSERT_EQ(right.seams.size(), 1);
  const GarmentInspectSeam &seam = right.seams[0];
  EXPECT_EQ(seam.side, 0);
  EXPECT_EQ(seam.other, "B 4");
  EXPECT_NEAR(seam.this_length_mm, right.info.length_mm, 1.0e-6);
  EXPECT_NEAR(seam.other_length_mm, 210.0, 1.0e-6);
  EXPECT_NEAR(seam.leftover_mm, std::abs(right.info.length_mm - 210.0) - 3.0, 1.0e-6);
  ASSERT_EQ(right.notches.size(), 1);
  EXPECT_EQ(right.notches[0].pair_id, 7);
  EXPECT_NEAR(right.notches[0].from_start_mm, 40.0, 0.05);

  GarmentInspectEdge left;
  ASSERT_TRUE(BKE_garment_inspect_edge(fixture.document, fixture.a_id, 13, left));
  EXPECT_EQ(left.bend, GARMENT_BEND_CONCAVE);
  EXPECT_GT(left.in_mm, 20.0);
  EXPECT_TRUE(left.seams.is_empty());
  GarmentInspectEdge top;
  ASSERT_TRUE(BKE_garment_inspect_edge(fixture.document, fixture.a_id, 12, top));
  EXPECT_EQ(top.bend, GARMENT_BEND_STRAIGHT);
  EXPECT_FALSE(BKE_garment_inspect_edge(fixture.document, fixture.a_id, 99, top));
}

TEST(garment_inspect, MixedBend)
{
  /* A square whose top runs right to left, out of the piece first and into it after. */
  Sketch *sketch = inspect_sketch(
      "point 0 0\npoint 100 0\npoint 100 100\npoint 0 100\npoint 70 130\npoint 30 70\n"
      "line 0 1\nline 1 2\nspline 4 2 4 5 3\nline 3 0\n",
      10);
  ASSERT_NE(sketch, nullptr);
  GarmentDocument *document = BKE_garment_document_new();
  GarmentPiece *piece = BKE_garment_piece_add(document, nullptr, "S");
  const int piece_id = piece->id;
  for (int i = 0; i < 4; i++) {
    BKE_garment_geometry_ref_add_role(
        document, piece, nullptr, 10 + i, 0, 1, FWD, GARMENT_REF_OUTER);
  }
  BKE_garment_sketch_bind(document, piece_id, sketch);
  GarmentInspectEdge top;
  ASSERT_TRUE(BKE_garment_inspect_edge(document, piece_id, 12, top));
  EXPECT_EQ(top.bend, GARMENT_BEND_MIXED);
  EXPECT_GT(top.out_mm, 5.0);
  EXPECT_GT(top.in_mm, 5.0);
  BKE_garment_document_free(document);
  BKE_sketch_free(sketch);
}

TEST(garment_inspect, DocumentOpenEdgesAndIssues)
{
  InspectFixture fixture;
  GarmentInspectDocument doc;
  BKE_garment_inspect_document(fixture.document, doc);
  /* A: top, left, half the bottom. B: bottom half, right, top. */
  ASSERT_EQ(doc.open_edges.size(), 6);
  for (int i = 1; i < doc.open_edges.size(); i++) {
    EXPECT_GE(doc.open_edges[i - 1].length_mm, doc.open_edges[i].length_mm);
  }
  double half_bottom = 0.0;
  for (const GarmentOpenEdge &edge : doc.open_edges) {
    if (edge.piece_id == fixture.a_id && edge.entity_uid == 10) {
      half_bottom = edge.length_mm;
      EXPECT_EQ(edge.outline_index, 1);
    }
  }
  EXPECT_NEAR(half_bottom, 50.0, 1.0e-6);
  /* The eased seam is off by its leftover; the half bottom seam is even. */
  ASSERT_EQ(doc.seam_issues.size(), 1);
  EXPECT_EQ(doc.seam_issues[0].seam_id, fixture.document->seams.first()->id);
  EXPECT_FALSE(doc.seam_issues[0].pending);
}

}  // namespace blender::bke::tests
