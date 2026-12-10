/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Darts: placed on lines, arcs and splines, the split parts keeping the curve and its fractions,
 * the legs joining the outline and sewn, an allowance carried onto both parts, the clone sewn
 * too, and the refusals.
 */

#include <cmath>

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_vector.hh"

#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_allowance.hh"
#include "BKE_garment_dart.hh"
#include "BKE_garment_mirror.hh"
#include "BKE_garment_sew.hh"
#include "BKE_sketch.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

constexpr int FWD = GARMENT_CURVE_DIRECTION_FORWARD;

static Sketch *dart_sketch(const char *text, const int base)
{
  Sketch *sketch = BKE_sketch_new();
  const char *err = nullptr;
  if (!BKE_sketch_parse(sketch, text, 16, &err) || !BKE_sketch_solve(sketch, nullptr, &err)) {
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

static double2 at(const Sketch *sketch, const int uid, const double f)
{
  double2 p(0.0);
  BKE_garment_net_point(sketch, uid, f, &p.x, &p.y);
  return p;
}

/** One piece over every entity of a sketch, all outer, bound; darts cut into a copy. */
struct DartPiece {
  GarmentDocument *document = nullptr;
  Sketch *sketch = nullptr;
  Sketch *before = nullptr;
  int piece_id = 0;
  int base = 0;

  DartPiece(const char *text, const int base_uid) : base(base_uid)
  {
    sketch = dart_sketch(text, base);
    before = dart_sketch(text, base);
    document = BKE_garment_document_new();
    GarmentPiece *piece = BKE_garment_piece_add(document, nullptr, "P");
    piece_id = piece->id;
    for (int i = 0; sketch != nullptr && i < sketch->entities_num; i++) {
      BKE_garment_geometry_ref_add_role(
          document, piece, nullptr, base + i, 0, 1, FWD, GARMENT_REF_OUTER);
    }
    BKE_garment_sketch_bind(document, piece_id, sketch);
  }

  ~DartPiece()
  {
    BKE_garment_document_free(document);
    BKE_sketch_free(sketch);
    BKE_sketch_free(before);
  }

  /** Plan, cut and commit; the sketch bound is the cut one after. */
  int add(const GarmentDart &dart, GarmentDartPlan &r_plan, GarmentDartCut &r_cut)
  {
    char message[256] = {};
    if (!BKE_garment_dart_plan(document, dart, r_plan, message, sizeof(message))) {
      ADD_FAILURE() << message;
      return -1;
    }
    const char *err = nullptr;
    if (!BKE_garment_sketch_dart(sketch, r_plan, r_cut, &err)) {
      ADD_FAILURE() << err;
      return -1;
    }
    const int seam = BKE_garment_dart_commit(
        document, r_plan, r_cut, before, sketch, message, sizeof(message));
    EXPECT_GE(seam, 0) << message;
    return seam;
  }

  bool refs(const int uid) const
  {
    for (const GarmentGeometryRef &ref : document->pieces.first()->refs) {
      if (ref.entity_uid == uid && ref.role == GARMENT_REF_OUTER &&
          (ref.flags & GARMENT_LINK_INVALID) == 0)
      {
        return true;
      }
    }
    return false;
  }
};

constexpr const char *RECTANGLE =
    "point 0 0 fixed\npoint 200 0 fixed\npoint 200 100 fixed\npoint 0 100 fixed\n"
    "line 0 1\nline 1 2\nline 2 3\nline 3 0\n";

TEST(garment_dart, LineDartIsSewnAndShortensTheEdge)
{
  DartPiece piece(RECTANGLE, 1);
  GarmentDart dart;
  dart.piece_id = piece.piece_id;
  dart.entity_uid = 1;
  dart.centre_mm = 100.0;
  dart.width_mm = 20.0;
  dart.depth_mm = 60.0;
  GarmentDartPlan plan;
  GarmentDartCut cut;
  const int seam_id = piece.add(dart, plan, cut);
  ASSERT_GT(seam_id, 0);
  EXPECT_NEAR(math::distance(plan.apex, double2(100.0, 60.0)), 0.0, 1.0e-9);
  EXPECT_EQ(cut.before_uid, 1);
  EXPECT_NEAR(
      math::distance(at(piece.sketch, cut.before_uid, 1.0), double2(90.0, 0.0)), 0.0, 1e-4);
  EXPECT_NEAR(
      math::distance(at(piece.sketch, cut.after_uid, 0.0), double2(110.0, 0.0)), 0.0, 1e-4);
  EXPECT_TRUE(piece.refs(cut.before_uid) && piece.refs(cut.after_uid));
  EXPECT_TRUE(piece.refs(cut.leg1_uid) && piece.refs(cut.leg2_uid));
  GarmentOutline outline;
  ASSERT_TRUE(BKE_garment_outline(piece.document, piece.piece_id, outline));
  EXPECT_EQ(outline.spans.size(), 7);
  /* The edge's sewn length: 200 less the width; legs as long as each other. */
  double a = 0.0;
  double b = 0.0;
  BKE_garment_entity_length(piece.sketch, cut.before_uid, 0, 1, &a);
  BKE_garment_entity_length(piece.sketch, cut.after_uid, 0, 1, &b);
  EXPECT_NEAR(a + b, 180.0, 1.0e-4);
  const GarmentSeam *seam = piece.document->seams.first();
  ASSERT_NE(seam, nullptr);
  EXPECT_EQ(seam->id, seam_id);
  EXPECT_EQ(seam->side_a.first()->entity_uid, cut.leg1_uid);
  EXPECT_EQ(seam->side_b.first()->entity_uid, cut.leg2_uid);
  EXPECT_EQ(seam->side_b.first()->direction, GARMENT_CURVE_DIRECTION_REVERSE);
  /* Both sides start at the feet. */
  EXPECT_NEAR(math::distance(at(piece.sketch, cut.leg1_uid, 0.0), double2(90.0, 0.0)), 0.0, 1e-4);
  EXPECT_NEAR(math::distance(at(piece.sketch, cut.leg2_uid, 1.0), double2(110.0, 0.0)), 0.0, 1e-4);
}

TEST(garment_dart, ArcAndSplineKeepTheirCurve)
{
  /* A dome: a 100 mm half circle on a 200 mm base, and a cubic spline lid on a box. */
  DartPiece dome(
      "point 0 0 fixed\npoint 200 0 fixed\npoint 100 0 fixed\n"
      "line 0 1\narc 2 1 0 180\n",
      1);
  GarmentDart dart;
  dart.piece_id = dome.piece_id;
  dart.entity_uid = 2;
  double arc_length = 0.0;
  BKE_garment_entity_length(dome.sketch, 2, 0, 1, &arc_length);
  dart.centre_mm = 0.25 * arc_length;
  dart.width_mm = 15.0;
  dart.depth_mm = 40.0;
  GarmentDartPlan plan;
  GarmentDartCut cut;
  ASSERT_GT(dome.add(dart, plan, cut), 0);
  /* Old fraction f on the arc is new fraction f / f1 of the first part, and so on. */
  for (const double f : {0.0, 0.3, 0.7, 1.0}) {
    EXPECT_NEAR(
        math::distance(at(dome.sketch, cut.before_uid, f), at(dome.before, 2, f * plan.f1)),
        0.0,
        1.0e-3);
    EXPECT_NEAR(math::distance(at(dome.sketch, cut.after_uid, f),
                               at(dome.before, 2, plan.f2 + f * (1.0 - plan.f2))),
                0.0,
                1.0e-3);
  }
  /* The apex points at the centre of the dome. */
  EXPECT_NEAR(math::distance(plan.apex, double2(100.0, 0.0)), 100.0 - 40.0, 1.0e-3);

  DartPiece lid(
      "point 0 0 fixed\npoint 200 0 fixed\npoint 200 100 fixed\npoint 0 100 fixed\n"
      "point 150 160 fixed\npoint 50 160 fixed\n"
      "line 0 1\nline 1 2\nspline 4 2 4 5 3\nline 3 0\n",
      10);
  dart.piece_id = lid.piece_id;
  dart.entity_uid = 12;
  double spline_length = 0.0;
  BKE_garment_entity_length(lid.sketch, 12, 0, 1, &spline_length);
  dart.centre_mm = 0.4 * spline_length;
  dart.width_mm = 12.0;
  dart.depth_mm = 50.0;
  ASSERT_GT(lid.add(dart, plan, cut), 0);
  for (const double f : {0.0, 0.25, 0.5, 0.75, 1.0}) {
    EXPECT_NEAR(math::distance(at(lid.sketch, cut.before_uid, f), at(lid.before, 12, f * plan.f1)),
                0.0,
                1.0e-3);
    EXPECT_NEAR(math::distance(at(lid.sketch, cut.after_uid, f),
                               at(lid.before, 12, plan.f2 + f * (1.0 - plan.f2))),
                0.0,
                1.0e-3);
  }
  double a = 0.0;
  double b = 0.0;
  BKE_garment_entity_length(lid.sketch, cut.before_uid, 0, 1, &a);
  BKE_garment_entity_length(lid.sketch, cut.after_uid, 0, 1, &b);
  EXPECT_NEAR(a + b, spline_length - 12.0, 0.05);
}

TEST(garment_dart, AllowanceGoesOnBothParts)
{
  DartPiece piece(RECTANGLE, 1);
  GarmentAllowanceSpec spec;
  spec.piece_id = piece.piece_id;
  spec.entity_uid = 1;
  spec.width_start = 10.0;
  spec.width_end = 30.0;
  spec.corner_start = GARMENT_CORNER_RIGHT_SELF;
  char message[256] = {};
  ASSERT_TRUE(BKE_garment_allowance_set(piece.document, Span(&spec, 1), message, sizeof(message)))
      << message;
  GarmentDart dart;
  dart.piece_id = piece.piece_id;
  dart.entity_uid = 1;
  dart.centre_mm = 100.0;
  dart.width_mm = 20.0;
  dart.depth_mm = 60.0;
  dart.sew = false;
  GarmentDartPlan plan;
  GarmentDartCut cut;
  EXPECT_EQ(piece.add(dart, plan, cut), 0);
  EXPECT_EQ(piece.document->seams.count(), 0);
  GarmentAllowanceSpec head;
  GarmentAllowanceSpec tail;
  ASSERT_TRUE(BKE_garment_allowance_get(piece.document, piece.piece_id, cut.before_uid, head));
  ASSERT_TRUE(BKE_garment_allowance_get(piece.document, piece.piece_id, cut.after_uid, tail));
  EXPECT_NEAR(head.width_start, 10.0, 1e-6);
  EXPECT_NEAR(head.width_end, 19.0, 1e-6);
  EXPECT_NEAR(tail.width_start, 21.0, 1e-6);
  EXPECT_NEAR(tail.width_end, 30.0, 1e-6);
  EXPECT_EQ(head.corner_start, GARMENT_CORNER_RIGHT_SELF);
  EXPECT_EQ(head.corner_end, GARMENT_CORNER_MITER);
  EXPECT_EQ(piece.document->diagnostics.count(), 0);
  GarmentCutLine line;
  Vector<double2> points;
  EXPECT_TRUE(BKE_garment_piece_cut_line(piece.document, piece.piece_id, line, points, false));
}

TEST(garment_dart, Refusals)
{
  DartPiece piece(RECTANGLE, 1);
  GarmentDart dart;
  dart.piece_id = piece.piece_id;
  dart.entity_uid = 1;
  dart.centre_mm = 100.0;
  dart.width_mm = 20.0;
  dart.depth_mm = 60.0;
  GarmentDartPlan plan;
  char message[256] = {};
  /* Too wide for the edge, apex out through the top, on an edge that is not there. */
  dart.width_mm = 199.5;
  EXPECT_FALSE(BKE_garment_dart_plan(piece.document, dart, plan, message, sizeof(message)));
  dart.width_mm = 20.0;
  dart.depth_mm = 120.0;
  EXPECT_FALSE(BKE_garment_dart_plan(piece.document, dart, plan, message, sizeof(message)));
  dart.depth_mm = 60.0;
  dart.entity_uid = 99;
  EXPECT_FALSE(BKE_garment_dart_plan(piece.document, dart, plan, message, sizeof(message)));
  dart.entity_uid = 1;
  /* A sewn edge. */
  GarmentSeam *seam = BKE_garment_seam_add(piece.document, 0.0);
  BKE_garment_seam_interval_add(piece.document, seam, true, piece.piece_id, 1, 0, 1, FWD);
  BKE_garment_seam_interval_add(piece.document, seam, false, piece.piece_id, 3, 0, 1, FWD);
  EXPECT_FALSE(BKE_garment_dart_plan(piece.document, dart, plan, message, sizeof(message)));
  EXPECT_NE(std::string(message).find("sewn"), std::string::npos);
  /* A constrained edge: the plan refuses before the sketch is touched. */
  DartPiece held(
      "point 0 0\npoint 200 0\npoint 200 100 fixed\npoint 0 100 fixed\n"
      "line 0 1\nline 1 2\nline 2 3\nline 3 0\nhorizontal 0\n",
      1);
  dart.piece_id = held.piece_id;
  EXPECT_FALSE(BKE_garment_dart_plan(held.document, dart, plan, message, sizeof(message)));
  EXPECT_NE(std::string(message).find("constraint"), std::string::npos);
}

TEST(garment_dart, CloneIsSewnToo)
{
  DartPiece piece(RECTANGLE, 1);
  char message[256] = {};
  const int clone_id = BKE_garment_piece_clone(piece.document,
                                               piece.piece_id,
                                               nullptr,
                                               "P.L",
                                               false,
                                               nullptr,
                                               nullptr,
                                               message,
                                               sizeof(message));
  ASSERT_NE(clone_id, 0) << message;
  BKE_garment_sketch_bind(piece.document, clone_id, piece.sketch);
  GarmentDart dart;
  dart.piece_id = piece.piece_id;
  dart.entity_uid = 1;
  dart.centre_mm = 60.0;
  dart.width_mm = 16.0;
  dart.depth_mm = 50.0;
  GarmentDartPlan plan;
  GarmentDartCut cut;
  ASSERT_GT(piece.add(dart, plan, cut), 0);
  EXPECT_EQ(piece.document->seams.count(), 2);
  bool clone_sewn = false;
  for (const GarmentSeam &seam : piece.document->seams) {
    clone_sewn |= seam.side_a.first()->piece_id == clone_id &&
                  seam.side_a.first()->entity_uid == cut.leg1_uid;
  }
  EXPECT_TRUE(clone_sewn);
  GarmentOutline outline;
  EXPECT_TRUE(BKE_garment_outline(piece.document, clone_id, outline));
}

}  // namespace blender::bke::tests
