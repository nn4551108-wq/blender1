/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Seam allowances: per-edge widths along the walk, each corner type at a convex corner, a bay
 * narrower than the allowance, corners kept alike on both edges, and mirror images.
 */

#include <algorithm>
#include <cmath>
#include <limits>

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_vector.hh"

#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_allowance.hh"
#include "BKE_garment_mirror.hh"
#include "BKE_sketch.hh"

#include "GEO_garment_offset.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

constexpr int FWD = GARMENT_CURVE_DIRECTION_FORWARD;

static Sketch *allowance_sketch(const char *text, const int base)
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

static bool has_point(const Span<double2> points, const double2 &want, const double tol)
{
  for (const double2 &p : points) {
    if (math::distance(p, want) <= tol) {
      return true;
    }
  }
  return false;
}

static double distance_to_polyline(const Span<double2> loop, const double2 &p)
{
  double best = std::numeric_limits<double>::max();
  for (const int i : loop.index_range()) {
    const double2 a = loop[i];
    const double2 b = loop[(i + 1) % loop.size()];
    const double2 ab = b - a;
    const double len2 = math::dot(ab, ab);
    const double t = len2 > 0.0 ? std::clamp(math::dot(p - a, ab) / len2, 0.0, 1.0) : 0.0;
    best = std::min(best, math::distance(p, a + ab * t));
  }
  return best;
}

/** One piece over every entity of \a sketch, all outer, bound. */
struct OnePiece {
  GarmentDocument *document = nullptr;
  Sketch *sketch = nullptr;
  int piece_id = 0;

  OnePiece(const char *text, const int base)
  {
    sketch = allowance_sketch(text, base);
    document = BKE_garment_document_new();
    GarmentPiece *piece = BKE_garment_piece_add(document, nullptr, "P");
    piece_id = piece->id;
    for (int i = 0; sketch != nullptr && i < sketch->entities_num; i++) {
      BKE_garment_geometry_ref_add_role(
          document, piece, nullptr, base + i, 0, 1, FWD, GARMENT_REF_OUTER);
    }
    BKE_garment_sketch_bind(document, piece_id, sketch);
  }

  ~OnePiece()
  {
    BKE_garment_document_free(document);
    BKE_sketch_free(sketch);
  }

  bool set(const int uid, const double ws, const double we, const int cs, const int ce)
  {
    GarmentAllowanceSpec spec;
    spec.piece_id = piece_id;
    spec.entity_uid = uid;
    spec.width_start = ws;
    spec.width_end = we;
    spec.corner_start = cs;
    spec.corner_end = ce;
    char message[256] = {};
    const bool ok = BKE_garment_allowance_set(document, Span(&spec, 1), message, sizeof(message));
    EXPECT_TRUE(ok) << message;
    return ok;
  }

  Vector<double2> cut()
  {
    GarmentCutLine line;
    Vector<double2> points;
    EXPECT_TRUE(BKE_garment_piece_cut_line(document, piece_id, line, points, false))
        << "code " << line.code;
    return points;
  }
};

/* A hem 30 wide meets a side seam 10 wide that leans in toward the top. */
constexpr const char *TRAPEZOID =
    "point 0 0 fixed\npoint 100 0 fixed\npoint 80 150 fixed\npoint 0 150 fixed\n"
    "line 0 1\nline 1 2\nline 2 3\nline 3 0\n";

TEST(garment_allowance, CornerTypes)
{
  constexpr int KEEP = GARMENT_ALLOWANCE_CORNER_KEEP;
  struct Case {
    int corner;
    Vector<double2> want;
  };
  /* Worked by hand: the side's cut line is x = 109.912 - 0.1333 (y - 1.322). */
  const Case cases[] = {
      {GARMENT_CORNER_MITER, {{114.0886, -30.0}}},
      {GARMENT_CORNER_RIGHT_SELF, {{110.0885, -30.0}, {110.0885, 0.0}}},
      {GARMENT_CORNER_MIRROR_SELF, {{106.0885, -30.0}, {110.0885, 0.0}}},
      {GARMENT_CORNER_RIGHT_OTHER, {{104.0, -30.0}, {113.9123, -28.6784}}},
      {GARMENT_CORNER_MIRROR_OTHER, {{104.0, -30.0}, {113.7361, -27.3567}}},
  };
  for (const Case &c : cases) {
    OnePiece piece(TRAPEZOID, 1);
    ASSERT_TRUE(piece.set(2, 10.0, 10.0, KEEP, KEEP));
    ASSERT_TRUE(piece.set(1, 30.0, 30.0, KEEP, c.corner));
    const Vector<double2> cut = piece.cut();
    for (const double2 &want : c.want) {
      EXPECT_TRUE(has_point(cut, want, 2.0e-3))
          << "corner " << c.corner << " misses (" << want.x << ", " << want.y << ")";
    }
    /* The side sees the same corner from its side. */
    GarmentAllowanceSpec side;
    ASSERT_TRUE(BKE_garment_allowance_get(piece.document, piece.piece_id, 2, side));
    GarmentAllowanceSpec hem;
    ASSERT_TRUE(BKE_garment_allowance_get(piece.document, piece.piece_id, 1, hem));
    EXPECT_EQ(hem.corner_end, c.corner);
    const int seen = c.corner == GARMENT_CORNER_RIGHT_SELF   ? GARMENT_CORNER_RIGHT_OTHER :
                     c.corner == GARMENT_CORNER_RIGHT_OTHER  ? GARMENT_CORNER_RIGHT_SELF :
                     c.corner == GARMENT_CORNER_MIRROR_SELF  ? GARMENT_CORNER_MIRROR_OTHER :
                     c.corner == GARMENT_CORNER_MIRROR_OTHER ? GARMENT_CORNER_MIRROR_SELF :
                                                               c.corner;
    EXPECT_EQ(side.corner_start, seen);
  }
}

TEST(garment_allowance, SetTogetherAndKeep)
{
  constexpr int KEEP = GARMENT_ALLOWANCE_CORNER_KEEP;
  OnePiece piece(TRAPEZOID, 1);
  /* Both edges in one call: the hem's given corner stands over the side's kept one. */
  GarmentAllowanceSpec specs[2];
  specs[0].piece_id = specs[1].piece_id = piece.piece_id;
  specs[0].entity_uid = 2;
  specs[0].width_start = specs[0].width_end = 10.0;
  specs[1].entity_uid = 1;
  specs[1].width_start = specs[1].width_end = 30.0;
  specs[1].corner_end = GARMENT_CORNER_RIGHT_SELF;
  char message[256] = {};
  ASSERT_TRUE(BKE_garment_allowance_set(piece.document, Span(specs, 2), message, sizeof(message)))
      << message;
  GarmentAllowanceSpec side;
  ASSERT_TRUE(BKE_garment_allowance_get(piece.document, piece.piece_id, 2, side));
  EXPECT_EQ(side.corner_start, GARMENT_CORNER_RIGHT_OTHER);
  EXPECT_TRUE(has_point(piece.cut(), double2(110.0885, -30.0), 2.0e-3));

  /* Changing the side's width keeps its corner; a new top edge starts from its neighbour's. */
  ASSERT_TRUE(piece.set(2, 12.0, 12.0, KEEP, GARMENT_CORNER_RIGHT_SELF));
  ASSERT_TRUE(piece.set(3, 10.0, 10.0, KEEP, KEEP));
  ASSERT_TRUE(BKE_garment_allowance_get(piece.document, piece.piece_id, 2, side));
  EXPECT_EQ(side.corner_start, GARMENT_CORNER_RIGHT_OTHER);
  GarmentAllowanceSpec top;
  ASSERT_TRUE(BKE_garment_allowance_get(piece.document, piece.piece_id, 3, top));
  EXPECT_EQ(top.corner_start, GARMENT_CORNER_RIGHT_OTHER);

  /* Widths are along the walk: the left edge runs down, 10 at the top and 30 at the hem. */
  ASSERT_TRUE(piece.set(4, 10.0, 30.0, KEEP, KEEP));
  /* Its cut line leans out 20 in 150, so the miters land past the plain widths. */
  EXPECT_TRUE(has_point(piece.cut(), double2(-34.0, -30.0), 2.0e-3));
  EXPECT_TRUE(has_point(piece.cut(), double2(-8.6667, 160.0), 2.0e-3));

  /* Out of range and off the outline are refused. */
  EXPECT_FALSE(BKE_garment_allowance_get(piece.document, piece.piece_id, 99, top));
  GarmentAllowanceSpec bad;
  bad.piece_id = piece.piece_id;
  bad.entity_uid = 1;
  bad.width_start = -1.0;
  EXPECT_FALSE(BKE_garment_allowance_set(piece.document, Span(&bad, 1), message, sizeof(message)));
  bad.width_start = 5.0;
  bad.entity_uid = 99;
  EXPECT_FALSE(BKE_garment_allowance_set(piece.document, Span(&bad, 1), message, sizeof(message)));

  /* Removing leaves the others. */
  const GarmentAllowanceEdge gone = {piece.piece_id, 4};
  ASSERT_TRUE(
      BKE_garment_allowance_remove(piece.document, Span(&gone, 1), message, sizeof(message)));
  EXPECT_FALSE(BKE_garment_allowance_get(piece.document, piece.piece_id, 4, top));
  EXPECT_EQ(piece.document->allowances.count(), 3);
}

TEST(garment_allowance, BayNarrowerThanTheAllowance)
{
  /* A 200 mm square with a 40 mm wide half-round bay in its top; 30 mm all round fills it. */
  OnePiece piece(
      "point 0 0 fixed\npoint 200 0 fixed\npoint 200 200 fixed\npoint 120 200 fixed\n"
      "point 80 200 fixed\npoint 0 200 fixed\npoint 100 200 fixed\n"
      "line 0 1\nline 1 2\nline 2 3\narc 6 3 4 -180\nline 4 5\nline 5 0\n",
      1);
  for (int uid = 1; uid <= 6; uid++) {
    ASSERT_TRUE(
        piece.set(uid, 30.0, 30.0, GARMENT_ALLOWANCE_CORNER_KEEP, GARMENT_ALLOWANCE_CORNER_KEEP));
  }
  const Vector<double2> cut = piece.cut();
  ASSERT_GE(cut.size(), 4);
  double2 crossing;
  EXPECT_FALSE(geometry::GEO_garment_self_intersects(cut, true, crossing));
  for (const double2 &p : cut) {
    const double out = std::max({-p.x, p.x - 200.0, -p.y, p.y - 200.0});
    EXPECT_NEAR(out, 30.0, 1.0e-3) << p.x << ", " << p.y;
  }
  EXPECT_TRUE(has_point(cut, double2(-30.0, 230.0), 1.0e-3));
  EXPECT_TRUE(has_point(cut, double2(230.0, -30.0), 1.0e-3));

  /* Narrower than the bay is deep: the bay keeps a round cut 10 mm in from its seam line. */
  for (int uid = 1; uid <= 6; uid++) {
    ASSERT_TRUE(
        piece.set(uid, 10.0, 10.0, GARMENT_ALLOWANCE_CORNER_KEEP, GARMENT_ALLOWANCE_CORNER_KEEP));
  }
  const Vector<double2> narrow = piece.cut();
  EXPECT_LT(distance_to_polyline(narrow, double2(100.0, 190.0)), 0.01);
  /* The bay's ends are convex corners: the top's cut line meets the round cut's tangent. */
  EXPECT_TRUE(has_point(narrow, double2(110.0, 210.0), 1.0e-3));
  EXPECT_TRUE(has_point(narrow, double2(90.0, 210.0), 1.0e-3));
}

TEST(garment_allowance, CircleAndOpenOutline)
{
  OnePiece disc("point 0 0 fixed\ncircle 0 40\n", 7);
  ASSERT_TRUE(disc.set(7, 5.0, 5.0, GARMENT_ALLOWANCE_CORNER_KEEP, GARMENT_ALLOWANCE_CORNER_KEEP));
  for (const double2 &p : disc.cut()) {
    EXPECT_NEAR(math::length(p), 45.0, 0.05);
  }

  /* An open run has no inside: no cut line, and a diagnostic says so. */
  OnePiece hook(
      "point 0 0 fixed\npoint 30 0 fixed\npoint 0 6 fixed\npoint 30 6 fixed\n"
      "spline 4 0 1 2 3\n",
      8);
  GarmentCutLine line;
  Vector<double2> points;
  EXPECT_FALSE(BKE_garment_piece_cut_line(hook.document, hook.piece_id, line, points, true));
  EXPECT_TRUE(points.is_empty());
  EXPECT_NE(line.code, GARMENT_DIAG_OK);
  EXPECT_GT(hook.document->diagnostics.count(), 0);
}

/**
 * A half bodice right of x = 0 (hem arc 10, side 11, armhole spline 12, shoulder 13, centre
 * 14). An allowance set before unfolding is carried to the mirrored edge, one set after goes on
 * both, and the unfolded piece's cut line is its own mirror image.
 */
TEST(garment_allowance, MirrorImages)
{
  constexpr int KEEP = GARMENT_ALLOWANCE_CORNER_KEEP;
  Sketch *sketch = allowance_sketch(
      "point 0 0 fixed\npoint 100 -5.012563\npoint 100 150 fixed\npoint 60 200 fixed\n"
      "point 0 200 fixed\npoint 100 180 fixed\npoint 80 200 fixed\npoint 0 -1000 fixed\n"
      "arc 7 0 1 -5.739170\nline 1 2\nspline 4 2 5 6 3\nline 3 4\nline 4 0\n",
      10);
  ASSERT_NE(sketch, nullptr);
  GarmentDocument *document = BKE_garment_document_new();
  GarmentPiece *half = BKE_garment_piece_add(document, nullptr, "Front");
  const int piece_id = half->id;
  for (int i = 0; i < 5; i++) {
    BKE_garment_geometry_ref_add_role(
        document, half, nullptr, 10 + i, 0, 1, FWD, GARMENT_REF_OUTER);
  }
  BKE_garment_sketch_bind(document, piece_id, sketch);
  GarmentAllowanceSpec side;
  side.piece_id = piece_id;
  side.entity_uid = 11;
  side.width_start = 10.0;
  side.width_end = 15.0;
  side.corner_start = GARMENT_CORNER_RIGHT_SELF;
  char message[256] = {};
  ASSERT_TRUE(BKE_garment_allowance_set(document, Span(&side, 1), message, sizeof(message)))
      << message;

  Vector<std::pair<int, int>> pairs;
  const char *err = nullptr;
  const Vector<int> halves = {10, 11, 12, 13};
  ASSERT_TRUE(BKE_garment_sketch_unfold(sketch, 14, halves, pairs, &err)) << err;
  ASSERT_TRUE(BKE_sketch_solve(sketch, nullptr, &err)) << err;
  ASSERT_TRUE(
      BKE_garment_piece_unfold(document, piece_id, 14, nullptr, nullptr, message, sizeof(message)))
      << message;
  const int side_mirror = BKE_garment_mirror_uid(document, piece_id, 11);
  ASSERT_NE(side_mirror, 0);
  GarmentAllowanceSpec carried;
  ASSERT_TRUE(BKE_garment_allowance_get(document, piece_id, side_mirror, carried));
  /* Walked the other way round: its start is the side's end. */
  EXPECT_DOUBLE_EQ(carried.width_start, 15.0);
  EXPECT_DOUBLE_EQ(carried.width_end, 10.0);
  EXPECT_EQ(carried.corner_end, GARMENT_CORNER_RIGHT_SELF);

  GarmentAllowanceSpec rest[3];
  const int uids[3] = {10, 12, 13};
  for (int i = 0; i < 3; i++) {
    rest[i].piece_id = piece_id;
    rest[i].entity_uid = uids[i];
    rest[i].width_start = rest[i].width_end = (i == 0) ? 25.0 : 10.0;
    rest[i].corner_start = rest[i].corner_end = KEEP;
  }
  ASSERT_TRUE(BKE_garment_allowance_set(document, Span(rest, 3), message, sizeof(message)))
      << message;
  /* Four edges and their four mirrors. */
  EXPECT_EQ(document->allowances.count(), 8);

  GarmentCutLine line;
  Vector<double2> cut;
  ASSERT_TRUE(BKE_garment_piece_cut_line(document, piece_id, line, cut, false)) << line.code;
  double worst = 0.0;
  for (const double2 &p : cut) {
    worst = std::max(worst, distance_to_polyline(cut, double2(-p.x, p.y)));
  }
  EXPECT_LT(worst, 0.05);

  BKE_garment_document_free(document);
  BKE_sketch_free(sketch);
}

}  // namespace blender::bke::tests
