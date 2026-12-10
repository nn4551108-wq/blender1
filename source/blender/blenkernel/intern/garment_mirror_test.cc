/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Unfolding: the mirrored half is ordinary geometry with uids, held to the
 * original by symmetric constraints, so a moved point moves its mirror; seams
 * and notch pairs are mirrored once every piece they touch is unfolded.
 */

#include <cmath>

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_vector.hh"

#include "DNA_sketch_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_mirror.hh"
#include "BKE_garment_sew.hh"
#include "BKE_sketch.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

constexpr int FWD = GARMENT_CURVE_DIRECTION_FORWARD;
constexpr int REV = GARMENT_CURVE_DIRECTION_REVERSE;

/**
 * A half bodice right of x = 0, counter-clockwise: hem arc (base), side line (base + 1),
 * armhole spline (base + 2), shoulder line (base + 3), centre line on x = 0 (base + 4).
 */
static Sketch *half_sketch(const int base)
{
  Sketch *sketch = BKE_sketch_new();
  const char *err = nullptr;
  const char *text =
      "point 0 0 fixed\n"
      "point 100 -5.012563\n"
      "point 100 150 fixed\n"
      "point 60 200 fixed\n"
      "point 0 200 fixed\n"
      "point 100 180 fixed\n"
      "point 80 200 fixed\n"
      "point 0 -1000 fixed\n"
      "arc 7 0 1 -5.739170\n"
      "line 1 2\n"
      "spline 4 2 5 6 3\n"
      "line 3 4\n"
      "line 4 0\n";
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

static double2 net(const Sketch *sketch, const int uid, const double t)
{
  double2 p(0.0);
  EXPECT_TRUE(BKE_garment_net_point(sketch, uid, t, &p.x, &p.y)) << "uid " << uid;
  return p;
}

static int point_at(const Sketch *sketch, const double2 &co)
{
  for (int i = 0; i < sketch->points_num; i++) {
    if (math::distance(double2(sketch->points[i].co[0], sketch->points[i].co[1]), co) < 1.0e-3) {
      return i;
    }
  }
  return -1;
}

TEST(garment_mirror, UnfoldWritesAHeldMirror)
{
  Sketch *sketch = half_sketch(10);
  ASSERT_NE(sketch, nullptr);
  const int points = sketch->points_num;
  const Vector<int> uids = {10, 11, 12, 13};
  Vector<std::pair<int, int>> pairs;
  const char *err = nullptr;
  ASSERT_TRUE(BKE_garment_sketch_unfold(sketch, 14, uids, pairs, &err)) << err;
  ASSERT_EQ(pairs.size(), 4);
  EXPECT_EQ(sketch->entities_num, 9);
  EXPECT_EQ(sketch->next_uid, 19);
  /* The centre line's ends and the hem arc's centre are on the centre line, so shared; the
   * other five points are mirrored. */
  EXPECT_EQ(sketch->points_num, points + 5);
  /* One constraint for the spline, one for the arc's end. */
  EXPECT_EQ(sketch->constraints_num, 2);
  EXPECT_NE(sketch->entities[4].flag & SKETCH_ENT_CONSTRUCTION, 0);
  ASSERT_TRUE(BKE_sketch_solve(sketch, nullptr, &err)) << err;

  for (const auto &[uid, mirror] : pairs) {
    EXPECT_EQ(BKE_garment_sketch_mirror_uid(sketch, 14, uid), mirror);
    EXPECT_EQ(BKE_garment_sketch_mirror_uid(sketch, 14, mirror), uid);
    for (const double t : {0.0, 0.3, 1.0}) {
      const double2 p = net(sketch, uid, t);
      EXPECT_NEAR(math::distance(net(sketch, mirror, t), double2(-p.x, p.y)), 0.0, 1.0e-3)
          << "uid " << uid << " t " << t;
    }
  }
  EXPECT_EQ(BKE_garment_sketch_mirror_uid(sketch, 14, 14), 14);

  /* Move a fixed corner of the original half: its mirror follows on the next solve. */
  const int corner = point_at(sketch, double2(100, 150));
  const int mirror = point_at(sketch, double2(-100, 150));
  ASSERT_GE(corner, 0);
  ASSERT_GE(mirror, 0);
  sketch->points[corner].co[0] = 110.0f;
  sketch->points[corner].co[1] = 140.0f;
  ASSERT_TRUE(BKE_sketch_solve(sketch, nullptr, &err)) << err;
  EXPECT_NEAR(sketch->points[mirror].co[0], -110.0f, 1.0e-3f);
  EXPECT_NEAR(sketch->points[mirror].co[1], 140.0f, 1.0e-3f);
  EXPECT_NEAR(sketch->points[corner].co[0], 110.0f, 1.0e-3f);

  /* Unfolding again would reach across the centre line: refused, nothing changed. */
  const Vector<int> all = {10, 11, 12, 13, 15, 16, 17, 18};
  EXPECT_FALSE(BKE_garment_sketch_unfold(sketch, 14, all, pairs, &err));
  EXPECT_EQ(sketch->entities_num, 9);
  EXPECT_FALSE(BKE_garment_sketch_unfold(sketch, 12, uids, pairs, &err));
  BKE_sketch_free(sketch);
}

/** Front and back halves on x = 0 and a sleeve rectangle, sewn and notched. */
struct MirrorFixture {
  GarmentDocument *document = nullptr;
  Sketch *front = nullptr;
  Sketch *back = nullptr;
  Sketch *sleeve = nullptr;
  int front_id = 0;
  int back_id = 0;
  int sleeve_id = 0;

  MirrorFixture()
  {
    front = half_sketch(10);
    back = half_sketch(20);
    sleeve = BKE_sketch_new();
    const char *err = nullptr;
    BKE_sketch_parse(sleeve,
                     "point 0 0 fixed\npoint 200 0 fixed\npoint 200 100 fixed\npoint 0 100 fixed\n"
                     "line 0 1\nline 1 2\nline 2 3\nline 3 0\n",
                     16,
                     &err);
    for (int i = 0; i < sleeve->entities_num; i++) {
      sleeve->entities[i].uid = 30 + i;
    }
    sleeve->next_uid = 34;
    document = BKE_garment_document_new();
    GarmentPiece *f = BKE_garment_piece_add(document, nullptr, "Front");
    GarmentPiece *b = BKE_garment_piece_add(document, nullptr, "Back");
    GarmentPiece *s = BKE_garment_piece_add(document, nullptr, "Sleeve");
    front_id = f->id;
    back_id = b->id;
    sleeve_id = s->id;
    for (int i = 0; i < 5; i++) {
      BKE_garment_geometry_ref_add_role(
          document, f, nullptr, 10 + i, 0, 1, FWD, GARMENT_REF_OUTER);
      BKE_garment_geometry_ref_add_role(
          document, b, nullptr, 20 + i, 0, 1, FWD, GARMENT_REF_OUTER);
    }
    for (int i = 0; i < 4; i++) {
      BKE_garment_geometry_ref_add_role(
          document, s, nullptr, 30 + i, 0, 1, FWD, GARMENT_REF_OUTER);
    }
    add_seam(front_id, 13, back_id, 23, FWD);
    add_seam(front_id, 11, back_id, 21, FWD);
    add_seam(front_id, 12, sleeve_id, 30, REV);
    BKE_garment_notch_add(
        document, front_id, 12, GARMENT_NOTCH_SLIT, GARMENT_ANCHOR_RATIO, FWD, 0, 0.5, 0, 1);
    BKE_garment_notch_add(
        document, sleeve_id, 30, GARMENT_NOTCH_SLIT, GARMENT_ANCHOR_RATIO, FWD, 0, 0.5, 0, 1);
    BKE_garment_notch_add(
        document, front_id, 11, GARMENT_NOTCH_SLIT, GARMENT_ANCHOR_DISTANCE, FWD, 20, 0, 0, 2);
    BKE_garment_notch_add(
        document, back_id, 21, GARMENT_NOTCH_SLIT, GARMENT_ANCHOR_DISTANCE, FWD, 20, 0, 0, 2);
    BKE_garment_notch_add(
        document, front_id, 10, GARMENT_NOTCH_T, GARMENT_ANCHOR_RATIO, FWD, 0, 0.5, 0, 0);
    BKE_garment_sketch_bind(document, front_id, front);
    BKE_garment_sketch_bind(document, back_id, back);
    BKE_garment_sketch_bind(document, sleeve_id, sleeve);
  }

  void add_seam(const int pa, const int ua, const int pb, const int ub, const int direction_b)
  {
    GarmentSeam *seam = BKE_garment_seam_add(document, 0.0);
    BKE_garment_seam_interval_add(document, seam, true, pa, ua, 0.0, 1.0, FWD);
    BKE_garment_seam_interval_add(document, seam, false, pb, ub, 0.0, 1.0, direction_b);
  }

  ~MirrorFixture()
  {
    BKE_garment_document_free(document);
    BKE_sketch_free(front);
    BKE_sketch_free(back);
    BKE_sketch_free(sleeve);
  }

  bool unfold(Sketch *sketch, const int piece_id, const int base, int &r_seams, int &r_notches)
  {
    Vector<std::pair<int, int>> pairs;
    const char *err = nullptr;
    const Vector<int> uids = {base, base + 1, base + 2, base + 3};
    if (!BKE_garment_sketch_unfold(sketch, base + 4, uids, pairs, &err) ||
        !BKE_sketch_solve(sketch, nullptr, &err))
    {
      ADD_FAILURE() << err;
      return false;
    }
    char message[256] = {};
    const bool ok = BKE_garment_piece_unfold(
        document, piece_id, base + 4, &r_seams, &r_notches, message, sizeof(message));
    EXPECT_TRUE(ok) << message;
    return ok;
  }

  const GarmentPiece *piece(const int id) const
  {
    for (const GarmentPiece &p : document->pieces) {
      if (p.id == id) {
        return &p;
      }
    }
    return nullptr;
  }
};

TEST(garment_mirror, PieceUnfoldMirrorsWhatItCan)
{
  MirrorFixture fixture;
  const int depth = BKE_garment_undo_depth(fixture.document);
  int seams = 0;
  int notches = 0;
  ASSERT_TRUE(fixture.unfold(fixture.front, fixture.front_id, 10, seams, notches));
  /* Only the hem's unpaired notch: the back and the sleeve are not unfolded. */
  EXPECT_EQ(seams, 0);
  EXPECT_EQ(notches, 1);
  EXPECT_EQ(BKE_garment_undo_depth(fixture.document), depth + 1);
  const GarmentPiece *front = fixture.piece(fixture.front_id);
  EXPECT_EQ(front->symmetry_entity_uid, 14);
  int outer = 0;
  for (const GarmentGeometryRef &ref : front->refs) {
    if (ref.entity_uid == 14) {
      EXPECT_EQ(ref.role, GARMENT_REF_SYMMETRY);
    }
    outer += ref.role == GARMENT_REF_OUTER ? 1 : 0;
  }
  EXPECT_EQ(outer, 8);
  GarmentOutline half;
  GarmentOutline whole;
  ASSERT_TRUE(BKE_garment_outline(fixture.document, fixture.back_id, half));
  ASSERT_TRUE(BKE_garment_outline(fixture.document, fixture.front_id, whole));
  EXPECT_NEAR(whole.length, 2.0 * (half.length - 200.0), 1.0e-2);
  EXPECT_EQ(BKE_garment_mirror_uid(fixture.document, fixture.front_id, 12),
            BKE_garment_sketch_mirror_uid(fixture.front, 14, 12));
  EXPECT_EQ(BKE_garment_mirror_uid(fixture.document, fixture.back_id, 22), 0);

  char message[256] = {};
  EXPECT_FALSE(BKE_garment_piece_unfold(
      fixture.document, fixture.front_id, 14, nullptr, nullptr, message, sizeof(message)));
  EXPECT_STREQ(message, "The piece is already unfolded");

  /* With the back unfolded too: the shoulder and side seams and the side notch pair. */
  ASSERT_TRUE(fixture.unfold(fixture.back, fixture.back_id, 20, seams, notches));
  EXPECT_EQ(seams, 2);
  EXPECT_EQ(notches, 2);
  EXPECT_EQ(fixture.document->seams.count(), 5);
  const int shoulder_f = BKE_garment_mirror_uid(fixture.document, fixture.front_id, 13);
  const int shoulder_b = BKE_garment_mirror_uid(fixture.document, fixture.back_id, 23);
  bool found = false;
  for (const GarmentSeam &seam : fixture.document->seams) {
    const GarmentSeamInterval *a = seam.side_a.first();
    const GarmentSeamInterval *b = seam.side_b.first();
    if (a->entity_uid == shoulder_f) {
      found = true;
      EXPECT_EQ(a->piece_id, fixture.front_id);
      EXPECT_EQ(b->piece_id, fixture.back_id);
      EXPECT_EQ(b->entity_uid, shoulder_b);
      EXPECT_EQ(a->direction, FWD);
      EXPECT_EQ(b->direction, FWD);
    }
  }
  EXPECT_TRUE(found);
  int pair3 = 0;
  for (const GarmentNotch &notch : fixture.document->notches) {
    pair3 += notch.pair_id == 3 ? 1 : 0;
  }
  EXPECT_EQ(pair3, 2);

  /* One undo step takes back only the back's unfold. */
  ASSERT_TRUE(BKE_garment_undo(fixture.document));
  EXPECT_EQ(fixture.document->seams.count(), 3);
  EXPECT_EQ(fixture.piece(fixture.back_id)->symmetry_entity_uid, 0);
  EXPECT_EQ(fixture.piece(fixture.front_id)->symmetry_entity_uid, 14);
}

/** The seam with \a piece_a / \a uid_a first on side A, or null. */
static const GarmentSeam *seam_from(const GarmentDocument *document,
                                    const int piece_a,
                                    const int uid_a)
{
  for (const GarmentSeam &seam : document->seams) {
    const GarmentSeamInterval *a = seam.side_a.first();
    if (a != nullptr && a->piece_id == piece_a && a->entity_uid == uid_a) {
      return &seam;
    }
  }
  return nullptr;
}

static int notches_on(const GarmentDocument *document, const int piece_id, const int uid)
{
  int count = 0;
  for (const GarmentNotch &notch : document->notches) {
    count += notch.piece_id == piece_id && notch.entity_uid == uid ? 1 : 0;
  }
  return count;
}

/** The sleeve sewn as a sleeve is: underarm 31 to 33, and the cap 30 to the front armhole. */
static void sleeve_seams(MirrorFixture &fixture)
{
  fixture.add_seam(fixture.sleeve_id, 31, fixture.sleeve_id, 33, REV);
  for (GarmentPiece &piece : fixture.document->pieces) {
    if (piece.id == fixture.sleeve_id) {
      piece.body_part = GARMENT_PART_SLEEVE_RIGHT;
    }
  }
}

TEST(garment_mirror, CloneSewsTheOtherSide)
{
  MirrorFixture fixture;
  sleeve_seams(fixture);
  int seams = 0;
  int notches = 0;
  ASSERT_TRUE(fixture.unfold(fixture.front, fixture.front_id, 10, seams, notches));
  ASSERT_TRUE(fixture.unfold(fixture.back, fixture.back_id, 20, seams, notches));
  const int count = fixture.document->seams.count();
  const int depth = BKE_garment_undo_depth(fixture.document);
  char message[256] = {};
  const int clone_id = BKE_garment_piece_clone(fixture.document,
                                               fixture.sleeve_id,
                                               nullptr,
                                               "Sleeve.L",
                                               true,
                                               &seams,
                                               &notches,
                                               message,
                                               sizeof(message));
  ASSERT_NE(clone_id, 0) << message;
  BKE_garment_sketch_bind(fixture.document, clone_id, fixture.sleeve);
  /* The cap and the underarm seam, and the cap notch pair. */
  EXPECT_EQ(seams, 2);
  EXPECT_EQ(notches, 2);
  EXPECT_EQ(fixture.document->seams.count(), count + 2);
  EXPECT_EQ(BKE_garment_undo_depth(fixture.document), depth + 1);

  const GarmentPiece *sleeve = fixture.piece(fixture.sleeve_id);
  const GarmentPiece *clone = fixture.piece(clone_id);
  ASSERT_NE(clone, nullptr);
  EXPECT_EQ(sleeve->mirror_piece_id, clone_id);
  EXPECT_EQ(clone->mirror_piece_id, fixture.sleeve_id);
  EXPECT_EQ(clone->body_part, GARMENT_PART_SLEEVE_LEFT);
  EXPECT_EQ(clone->place_flip_x, 1);
  EXPECT_EQ(clone->refs.count(), sleeve->refs.count());

  /* The cap seam of the clone runs onto the front's mirrored armhole, the same way. */
  const int armhole_l = BKE_garment_mirror_uid(fixture.document, fixture.front_id, 12);
  const GarmentSeam *cap = seam_from(fixture.document, fixture.front_id, armhole_l);
  ASSERT_NE(cap, nullptr);
  const GarmentSeamInterval *b = cap->side_b.first();
  EXPECT_EQ(b->piece_id, clone_id);
  EXPECT_EQ(b->entity_uid, 30);
  EXPECT_EQ(b->direction, REV);
  const GarmentSeam *underarm = seam_from(fixture.document, clone_id, 31);
  ASSERT_NE(underarm, nullptr);
  EXPECT_EQ(underarm->side_b.first()->piece_id, clone_id);
  EXPECT_EQ(underarm->side_b.first()->entity_uid, 33);
  EXPECT_EQ(notches_on(fixture.document, clone_id, 30), 1);
  EXPECT_EQ(notches_on(fixture.document, fixture.front_id, armhole_l), 1);

  /* The clone is the mirror image: it shows the other fabric face from the sleeve, and no
   * seam is twisted. */
  Vector<GarmentPieceFace> faces;
  Vector<GarmentFaceConflict> conflicts;
  ASSERT_TRUE(BKE_garment_piece_faces(fixture.document, faces, conflicts));
  EXPECT_TRUE(conflicts.is_empty());
  int sleeve_face = 0;
  int clone_face = 0;
  for (const GarmentPieceFace &face : faces) {
    sleeve_face = face.piece_id == fixture.sleeve_id ? face.face : sleeve_face;
    clone_face = face.piece_id == clone_id ? face.face : clone_face;
  }
  EXPECT_EQ(sleeve_face, -clone_face);

  /* A second clone, a clone of an unfolded piece, and unfolding a cloned piece are refused. */
  EXPECT_EQ(BKE_garment_piece_clone(fixture.document,
                                    fixture.sleeve_id,
                                    nullptr,
                                    "Again",
                                    true,
                                    nullptr,
                                    nullptr,
                                    message,
                                    sizeof(message)),
            0);
  EXPECT_STREQ(message, "The piece already has a symmetric clone");
  EXPECT_EQ(BKE_garment_piece_clone(fixture.document,
                                    fixture.front_id,
                                    nullptr,
                                    "Front.L",
                                    true,
                                    nullptr,
                                    nullptr,
                                    message,
                                    sizeof(message)),
            0);
  EXPECT_FALSE(BKE_garment_piece_unfold(
      fixture.document, fixture.sleeve_id, 32, nullptr, nullptr, message, sizeof(message)));
  EXPECT_STREQ(message, "The piece has a symmetric clone: it is one side");

  /* One undo step takes the clone and its seams back. */
  ASSERT_TRUE(BKE_garment_undo(fixture.document));
  EXPECT_EQ(fixture.piece(clone_id), nullptr);
  EXPECT_EQ(fixture.piece(fixture.sleeve_id)->mirror_piece_id, 0);
  EXPECT_EQ(fixture.document->seams.count(), count);
}

TEST(garment_mirror, CloneBeforeUnfoldSewsLater)
{
  MirrorFixture fixture;
  sleeve_seams(fixture);
  int seams = 0;
  int notches = 0;
  char message[256] = {};
  const int clone_id = BKE_garment_piece_clone(fixture.document,
                                               fixture.sleeve_id,
                                               nullptr,
                                               "Sleeve.L",
                                               true,
                                               &seams,
                                               &notches,
                                               message,
                                               sizeof(message));
  ASSERT_NE(clone_id, 0) << message;
  BKE_garment_sketch_bind(fixture.document, clone_id, fixture.sleeve);
  /* Only the underarm: the cap's other side, the front, is still a half. */
  EXPECT_EQ(seams, 1);
  EXPECT_EQ(notches, 0);
  /* Unfolding the front now sews the clone's cap to the mirrored armhole. */
  ASSERT_TRUE(fixture.unfold(fixture.front, fixture.front_id, 10, seams, notches));
  EXPECT_EQ(seams, 1);
  EXPECT_EQ(notches, 3);
  const int armhole_l = BKE_garment_mirror_uid(fixture.document, fixture.front_id, 12);
  const GarmentSeam *cap = seam_from(fixture.document, fixture.front_id, armhole_l);
  ASSERT_NE(cap, nullptr);
  EXPECT_EQ(cap->side_b.first()->piece_id, clone_id);
  EXPECT_EQ(cap->side_b.first()->entity_uid, 30);
}

TEST(garment_mirror, SewnCentreIsNotAFold)
{
  MirrorFixture fixture;
  fixture.add_seam(fixture.back_id, 24, fixture.sleeve_id, 32, FWD);
  Vector<std::pair<int, int>> pairs;
  const char *err = nullptr;
  ASSERT_TRUE(BKE_garment_sketch_unfold(fixture.back, 24, {20, 21, 22, 23}, pairs, &err)) << err;
  char message[256] = {};
  EXPECT_FALSE(BKE_garment_piece_unfold(
      fixture.document, fixture.back_id, 24, nullptr, nullptr, message, sizeof(message)));
  EXPECT_STREQ(message, "The centre line is sewn: a sewn centre is a seam, not a fold");
  EXPECT_FALSE(BKE_garment_piece_unfold(
      fixture.document, fixture.back_id, 22, nullptr, nullptr, message, sizeof(message)));
  EXPECT_EQ(fixture.piece(fixture.back_id)->symmetry_entity_uid, 0);
}

}  // namespace blender::bke::tests
