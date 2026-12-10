/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Draw tool geometry: a stroke becomes lines between corners and one spline
 * per run of curve points, a closed stroke runs counter-clockwise, an ellipse
 * is four cubic quarters, and a drawn sketch appends to a piece's sketch
 * without touching what was there.
 */

#include <cmath>
#include <string>

#include "BLI_math_vector.hh"
#include "BLI_vector.hh"

#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_draw.hh"
#include "BKE_garment_sew.hh"
#include "BKE_sketch.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

static Sketch *draw_sketch(const std::string &text)
{
  Sketch *sketch = BKE_sketch_new();
  const char *err = nullptr;
  if (!BKE_sketch_parse(sketch, text.c_str(), 16, &err) ||
      !BKE_sketch_solve(sketch, nullptr, &err))
  {
    ADD_FAILURE() << (err != nullptr ? err : "sketch parse or solve failed") << "\n" << text;
    BKE_sketch_free(sketch);
    return nullptr;
  }
  for (int i = 0; i < sketch->entities_num; i++) {
    sketch->entities[i].uid = 100 + i;
  }
  sketch->next_uid = 100 + sketch->entities_num;
  return sketch;
}

static double2 net(const Sketch *sketch, const int uid, const double t)
{
  double2 p(0.0);
  EXPECT_TRUE(BKE_garment_net_point(sketch, uid, t, &p.x, &p.y));
  return p;
}

TEST(garment_draw, ClosedStrokeRunsCounterClockwise)
{
  /* Clockwise square, drawn from (10, 10). */
  const Vector<GarmentDrawPoint> square = {
      {double2(10, 10)}, {double2(10, 60)}, {double2(60, 60)}, {double2(60, 10)}};
  std::string text;
  ASSERT_TRUE(BKE_garment_draw_definition(square, true, double2(10, 10), text));
  Sketch *sketch = draw_sketch(text);
  ASSERT_NE(sketch, nullptr);
  ASSERT_EQ(sketch->entities_num, 4);
  for (int i = 0; i < 4; i++) {
    EXPECT_EQ(sketch->entities[i].type, SKETCH_ENT_LINE);
  }
  /* Less the origin, and turned round: the reversed stroke starts at (50, 0) and goes up. */
  EXPECT_NEAR(math::distance(net(sketch, 100, 0.0), double2(50, 0)), 0.0, 1.0e-4);
  EXPECT_NEAR(math::distance(net(sketch, 100, 1.0), double2(50, 50)), 0.0, 1.0e-4);
  EXPECT_NEAR(math::distance(net(sketch, 103, 0.0), double2(0, 0)), 0.0, 1.0e-4);
  EXPECT_NEAR(math::distance(net(sketch, 103, 1.0), double2(50, 0)), 0.0, 1.0e-4);
  BKE_sketch_free(sketch);

  /* Too few points, and doubled points dropped. */
  const Vector<GarmentDrawPoint> two = {{double2(0, 0)}, {double2(5, 0)}, {double2(5, 0.001)}};
  EXPECT_FALSE(BKE_garment_draw_definition(two, true, double2(0, 0), text));
  EXPECT_TRUE(BKE_garment_draw_definition(two, false, double2(0, 0), text));
  EXPECT_EQ(text, "point 0.000000 0.000000\npoint 5.000000 0.000000\nline 0 1\n");
}

TEST(garment_draw, CurvePointsMakeOneSpline)
{
  /* Corner, two curve points, corner, curve point, corner, then back to the start. */
  const Vector<GarmentDrawPoint> stroke = {{double2(0, 0), false},
                                           {double2(100, 0), false},
                                           {double2(130, 40), true},
                                           {double2(130, 80), true},
                                           {double2(100, 120), false},
                                           {double2(50, 150), true},
                                           {double2(0, 120), false}};
  std::string text;
  ASSERT_TRUE(BKE_garment_draw_definition(stroke, true, double2(0, 0), text));
  Sketch *sketch = draw_sketch(text);
  ASSERT_NE(sketch, nullptr);
  ASSERT_EQ(sketch->entities_num, 4);
  EXPECT_EQ(sketch->entities[0].type, SKETCH_ENT_LINE);
  EXPECT_EQ(sketch->entities[1].type, SKETCH_ENT_SPLINE);
  EXPECT_EQ(sketch->entities[1]._pad, 4);
  EXPECT_EQ(sketch->entities[2].type, SKETCH_ENT_SPLINE);
  EXPECT_EQ(sketch->entities[2]._pad, 3);
  EXPECT_EQ(sketch->entities[3].type, SKETCH_ENT_LINE);
  /* The splines start and end on their corners. */
  EXPECT_NEAR(math::distance(net(sketch, 101, 0.0), double2(100, 0)), 0.0, 1.0e-4);
  EXPECT_NEAR(math::distance(net(sketch, 101, 1.0), double2(100, 120)), 0.0, 1.0e-4);
  EXPECT_NEAR(math::distance(net(sketch, 102, 1.0), double2(0, 120)), 0.0, 1.0e-4);
  BKE_sketch_free(sketch);

  /* A run of five curve points is one cubic spline that still ends on its corners. */
  const Vector<GarmentDrawPoint> open = {{double2(0, 0), false},
                                         {double2(10, 20), true},
                                         {double2(20, 25), true},
                                         {double2(30, 25), true},
                                         {double2(40, 20), true},
                                         {double2(50, 10), true},
                                         {double2(60, 0), true}};
  ASSERT_TRUE(BKE_garment_draw_definition(open, false, double2(0, 0), text));
  sketch = draw_sketch(text);
  ASSERT_NE(sketch, nullptr);
  ASSERT_EQ(sketch->entities_num, 1);
  EXPECT_EQ(sketch->entities[0]._pad, 4);
  EXPECT_EQ(sketch->entities[0].p1, 7);
  EXPECT_NEAR(math::distance(net(sketch, 100, 0.0), double2(0, 0)), 0.0, 1.0e-4);
  EXPECT_NEAR(math::distance(net(sketch, 100, 1.0), double2(60, 0)), 0.0, 1.0e-4);
  BKE_sketch_free(sketch);
}

TEST(garment_draw, EllipseQuarters)
{
  const Vector<GarmentDrawPoint> ellipse = BKE_garment_draw_ellipse(double2(0, 0),
                                                                    double2(80, 40));
  std::string text;
  ASSERT_TRUE(BKE_garment_draw_definition(ellipse, true, double2(0, 0), text));
  Sketch *sketch = draw_sketch(text);
  ASSERT_NE(sketch, nullptr);
  ASSERT_EQ(sketch->entities_num, 4);
  for (int i = 0; i < 4; i++) {
    EXPECT_EQ(sketch->entities[i].type, SKETCH_ENT_SPLINE);
    for (const double t : {0.0, 0.25, 0.5, 0.75, 1.0}) {
      const double2 p = net(sketch, 100 + i, t);
      const double r = std::sqrt((p.x / 80.0) * (p.x / 80.0) + (p.y / 40.0) * (p.y / 40.0));
      EXPECT_NEAR(r, 1.0, 3.0e-4) << "quarter " << i << " t " << t;
    }
  }
  EXPECT_NEAR(math::distance(net(sketch, 100, 1.0), double2(0, 40)), 0.0, 1.0e-4);
  BKE_sketch_free(sketch);
}

TEST(garment_draw, NextPointLocksAndMeasures)
{
  const double2 prev(10, 10);
  EXPECT_NEAR(
      math::distance(BKE_garment_draw_next(prev, double2(40, 19), false, 0.0), double2(40, 19)),
      0.0,
      1.0e-9);
  /* 16.7 degrees locks to 0, the cursor projected on it. */
  EXPECT_NEAR(
      math::distance(BKE_garment_draw_next(prev, double2(40, 19), true, 0.0), double2(40, 10)),
      0.0,
      1.0e-9);
  EXPECT_NEAR(
      math::distance(BKE_garment_draw_next(prev, double2(40, 19), true, 25.0), double2(35, 10)),
      0.0,
      1.0e-9);
  /* 33.7 degrees locks to 45; a typed length is along the cursor without the lock. */
  const double2 locked = BKE_garment_draw_next(prev, double2(40, 30), true, 20.0);
  EXPECT_NEAR(locked.x - 10.0, 20.0 / std::sqrt(2.0), 1.0e-9);
  EXPECT_NEAR(locked.y - 10.0, 20.0 / std::sqrt(2.0), 1.0e-9);
  EXPECT_NEAR(
      math::distance(BKE_garment_draw_next(prev, double2(40, 30), false, 20.0), prev), 20.0, 1e-9);
}

TEST(garment_draw, OutlineContains)
{
  GarmentOutline outline;
  for (const double2 &p : {double2(0, 0), double2(100, 0), double2(100, 50), double2(0, 50)}) {
    GarmentOutline::Sample sample;
    sample.point = p;
    outline.samples.append(sample);
  }
  EXPECT_TRUE(BKE_garment_outline_contains(outline, double2(50, 25)));
  EXPECT_TRUE(BKE_garment_outline_contains(outline, double2(1, 49)));
  EXPECT_FALSE(BKE_garment_outline_contains(outline, double2(150, 25)));
  EXPECT_FALSE(BKE_garment_outline_contains(outline, double2(50, -1)));
}

TEST(garment_draw, AppendKeepsTheSketch)
{
  Sketch *piece = draw_sketch(
      "point 0 0 fixed\npoint 200 0 fixed\npoint 200 300 fixed\npoint 0 300 fixed\n"
      "line 0 1\nline 1 2\nline 2 3\nline 3 0\n");
  ASSERT_NE(piece, nullptr);
  const int constraints = piece->constraints_num;
  const double2 before = net(piece, 102, 0.5);

  /* An ellipse at (100, 150) in the piece's own millimetres. */
  std::string text;
  ASSERT_TRUE(BKE_garment_draw_definition(
      BKE_garment_draw_ellipse(double2(100, 150), double2(30, 20)), true, double2(0, 0), text));
  Sketch *drawn = BKE_sketch_new();
  const char *err = nullptr;
  ASSERT_TRUE(BKE_sketch_parse(drawn, text.c_str(), 16, &err)) << err;
  Vector<int> added;
  ASSERT_TRUE(BKE_garment_sketch_append(piece, drawn, added));
  ASSERT_EQ(added.size(), 4);
  EXPECT_EQ(piece->entities_num, 8);
  EXPECT_EQ(piece->points_num, 16);
  EXPECT_EQ(piece->constraints_num, constraints);
  EXPECT_EQ(piece->next_uid, 108);
  for (int i = 0; i < 4; i++) {
    EXPECT_EQ(piece->entities[added[i]].uid, 104 + i);
  }
  /* Old entities stay where they were; the new ones are where they were drawn. */
  EXPECT_NEAR(math::distance(net(piece, 102, 0.5), before), 0.0, 1.0e-6);
  EXPECT_NEAR(math::distance(net(piece, 104, 0.0), double2(130, 150)), 0.0, 1.0e-4);
  EXPECT_NEAR(math::distance(net(piece, 105, 1.0), double2(70, 150)), 0.0, 1.0e-4);

  /* A sketch with constraints is refused and leaves the piece alone. */
  Sketch *constrained = BKE_sketch_new();
  ASSERT_TRUE(BKE_sketch_parse(constrained, "point 0 0 fixed\npoint 5 0\nline 0 1\n", 16, &err));
  if (constrained->constraints_num > 0) {
    EXPECT_FALSE(BKE_garment_sketch_append(piece, constrained, added));
    EXPECT_EQ(piece->entities_num, 8);
  }
  BKE_sketch_free(constrained);
  BKE_sketch_free(drawn);
  BKE_sketch_free(piece);
}

}  // namespace blender::bke::tests
