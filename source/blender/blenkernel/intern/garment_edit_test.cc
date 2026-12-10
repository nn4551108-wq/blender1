/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Business edits: each success is one undo step, each refusal leaves the
 * document as it was and names what was wrong.
 */

#include <cmath>
#include <string>

#include "BLI_listbase.hh"
#include "BLI_vector.hh"

#include "BKE_garment.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

constexpr int FWD = GARMENT_CURVE_DIRECTION_FORWARD;
constexpr int REV = GARMENT_CURVE_DIRECTION_REVERSE;

/** Two pieces with outer references: front entities 10..13, back entities 20..23. */
struct EditFixture {
  GarmentDocument *document = nullptr;
  int front_id = 0;
  int back_id = 0;

  EditFixture()
  {
    document = BKE_garment_document_new();
    GarmentPiece *front = BKE_garment_piece_add(document, nullptr, "Front");
    GarmentPiece *back = BKE_garment_piece_add(document, nullptr, "Back");
    front_id = front->id;
    back_id = back->id;
    for (int i = 0; i < 4; i++) {
      BKE_garment_geometry_ref_add_role(
          document, front, nullptr, 10 + i, 0.0, 1.0, FWD, GARMENT_REF_OUTER);
      BKE_garment_geometry_ref_add_role(
          document, back, nullptr, 20 + i, 0.0, 1.0, FWD, GARMENT_REF_OUTER);
    }
  }

  ~EditFixture()
  {
    BKE_garment_document_free(document);
  }

  int seam_count() const
  {
    return document->seams.count();
  }
};

static GarmentSeamSpan span(const int piece_id,
                            const int uid,
                            const double start = 0.0,
                            const double end = 1.0,
                            const int direction = FWD)
{
  GarmentSeamSpan result;
  result.piece_id = piece_id;
  result.entity_uid = uid;
  result.interval_start = start;
  result.interval_end = end;
  result.direction = direction;
  return result;
}

TEST(garment_edit, SeamCreateIsOneUndoStep)
{
  EditFixture fixture;
  const int revision = fixture.document->revision;
  const int depth = BKE_garment_undo_depth(fixture.document);
  const Vector<GarmentSeamSpan> side_a = {span(fixture.front_id, 11),
                                          span(fixture.front_id, 12, 0.0, 0.5)};
  const Vector<GarmentSeamSpan> side_b = {span(fixture.back_id, 22, 0.25, 1.0, REV)};
  char message[256] = {};
  const int seam_id = BKE_garment_seam_create(
      fixture.document, side_a, side_b, 10.0, message, sizeof(message));
  ASSERT_GT(seam_id, 0) << message;
  EXPECT_STREQ(message, "");
  EXPECT_EQ(fixture.document->revision, revision + 1);
  EXPECT_EQ(BKE_garment_undo_depth(fixture.document), depth + 1);

  const GarmentSeam *seam = fixture.document->seams.first();
  ASSERT_NE(seam, nullptr);
  EXPECT_EQ(seam->id, seam_id);
  EXPECT_DOUBLE_EQ(seam->designed_ease_mm, 10.0);
  ASSERT_EQ(seam->side_a.count(), 2);
  ASSERT_EQ(seam->side_b.count(), 1);
  const GarmentSeamInterval *second = seam->side_a.last();
  EXPECT_EQ(second->piece_id, fixture.front_id);
  EXPECT_EQ(second->entity_uid, 12);
  EXPECT_DOUBLE_EQ(second->interval_end, 0.5);
  const GarmentSeamInterval *b = seam->side_b.first();
  EXPECT_EQ(b->entity_uid, 22);
  EXPECT_DOUBLE_EQ(b->interval_start, 0.25);
  EXPECT_EQ(b->direction, REV);

  ASSERT_TRUE(BKE_garment_undo(fixture.document));
  EXPECT_EQ(fixture.seam_count(), 0);
  ASSERT_TRUE(BKE_garment_redo(fixture.document));
  EXPECT_EQ(fixture.seam_count(), 1);
}

TEST(garment_edit, SeamCreateRefusesBadSpans)
{
  EditFixture fixture;
  const int revision = fixture.document->revision;
  const Vector<GarmentSeamSpan> good = {span(fixture.back_id, 21)};
  struct Case {
    GarmentSeamSpan side_a;
    const char *expect;
  };
  const Case cases[] = {
      {span(99, 11), "piece 99 does not exist"},
      {span(fixture.front_id, 21), "does not reference entity 21"},
      {span(fixture.front_id, 11, 0.6, 0.4), "is not inside 0 to 1"},
      {span(fixture.front_id, 11, 0.0, 1.5), "is not inside 0 to 1"},
      {span(fixture.front_id, 11, 0.0, 1.0, 0), "direction must be 1 or -1"},
  };
  for (const Case &item : cases) {
    char message[256] = {};
    const Vector<GarmentSeamSpan> side_a = {item.side_a};
    EXPECT_EQ(
        BKE_garment_seam_create(fixture.document, side_a, good, 0.0, message, sizeof(message)), 0);
    EXPECT_NE(std::string(message).find(item.expect), std::string::npos) << message;
    EXPECT_NE(std::string(message).find("side A span 0"), std::string::npos) << message;
  }
  char message[256] = {};
  EXPECT_EQ(BKE_garment_seam_create(
                fixture.document, good, Span<GarmentSeamSpan>(), 0.0, message, sizeof(message)),
            0);
  EXPECT_STREQ(message, "Seam side B has no span");
  EXPECT_EQ(fixture.seam_count(), 0);
  EXPECT_EQ(fixture.document->revision, revision);
}

TEST(garment_edit, NotchCreateAndRefuse)
{
  EditFixture fixture;
  GarmentNotchSpec spec;
  spec.piece_id = fixture.front_id;
  spec.entity_uid = 12;
  spec.anchor = GARMENT_ANCHOR_DISTANCE;
  spec.direction = REV;
  spec.distance_mm = 40.0;
  spec.type = GARMENT_NOTCH_T;
  spec.pair_id = 2;
  char message[256] = {};
  const int notch_id = BKE_garment_notch_create(fixture.document, spec, message, sizeof(message));
  ASSERT_GT(notch_id, 0) << message;
  const GarmentNotch *notch = fixture.document->notches.first();
  EXPECT_EQ(notch->id, notch_id);
  EXPECT_EQ(notch->entity_uid, 12);
  EXPECT_EQ(notch->direction, REV);
  EXPECT_EQ(notch->pair_id, 2);
  EXPECT_DOUBLE_EQ(notch->distance_mm, 40.0);

  const int revision = fixture.document->revision;
  GarmentNotchSpec bad_ratio = spec;
  bad_ratio.anchor = GARMENT_ANCHOR_RATIO;
  bad_ratio.ratio = 1.5;
  EXPECT_EQ(BKE_garment_notch_create(fixture.document, bad_ratio, message, sizeof(message)), 0);
  EXPECT_STREQ(message, "Garment notch ratio is outside 0 to 1");
  GarmentNotchSpec foreign = spec;
  foreign.entity_uid = 21;
  EXPECT_EQ(BKE_garment_notch_create(fixture.document, foreign, message, sizeof(message)), 0);
  EXPECT_STREQ(message, "Notch piece does not reference the entity");
  EXPECT_EQ(fixture.document->notches.count(), 1);
  EXPECT_EQ(fixture.document->revision, revision);
}

TEST(garment_edit, RefRoleSetAndUndo)
{
  EditFixture fixture;
  char message[256] = {};
  ASSERT_TRUE(BKE_garment_ref_role_set(
      fixture.document, fixture.front_id, 13, GARMENT_REF_INTERNAL, message, sizeof(message)))
      << message;
  auto role_of = [&](const int uid) {
    for (const GarmentPiece &piece : fixture.document->pieces) {
      for (const GarmentGeometryRef &ref : piece.refs) {
        if (ref.entity_uid == uid) {
          return ref.role;
        }
      }
    }
    return -1;
  };
  EXPECT_EQ(role_of(13), GARMENT_REF_INTERNAL);
  EXPECT_EQ(role_of(12), GARMENT_REF_OUTER);
  ASSERT_TRUE(BKE_garment_undo(fixture.document));
  EXPECT_EQ(role_of(13), GARMENT_REF_OUTER);

  EXPECT_FALSE(BKE_garment_ref_role_set(
      fixture.document, fixture.front_id, 23, GARMENT_REF_HOLE, message, sizeof(message)));
  EXPECT_STREQ(message, "Piece does not reference the entity");
  EXPECT_FALSE(BKE_garment_ref_role_set(
      fixture.document, fixture.front_id, 13, 42, message, sizeof(message)));
  EXPECT_STREQ(message, "Reference role is invalid");
}

TEST(garment_edit, PiecePartsSetIsOneUndoStep)
{
  EditFixture fixture;
  char message[256] = {};
  auto part_of = [&](const int piece_id) {
    for (const GarmentPiece &piece : fixture.document->pieces) {
      if (piece.id == piece_id) {
        return piece.body_part;
      }
    }
    return -1;
  };
  const int depth = BKE_garment_undo_depth(fixture.document);
  const Vector<GarmentPiecePart> parts = {{fixture.front_id, GARMENT_PART_FRONT},
                                          {fixture.back_id, GARMENT_PART_BACK}};
  ASSERT_TRUE(BKE_garment_piece_parts_set(fixture.document, parts, message, sizeof(message)))
      << message;
  EXPECT_EQ(part_of(fixture.front_id), GARMENT_PART_FRONT);
  EXPECT_EQ(part_of(fixture.back_id), GARMENT_PART_BACK);
  EXPECT_EQ(BKE_garment_undo_depth(fixture.document), depth + 1);
  ASSERT_TRUE(BKE_garment_undo(fixture.document));
  EXPECT_EQ(part_of(fixture.front_id), GARMENT_PART_NONE);
  EXPECT_EQ(part_of(fixture.back_id), GARMENT_PART_NONE);

  /* A refusal changes no piece, not even the valid entries. */
  const Vector<GarmentPiecePart> bad_part = {{fixture.front_id, GARMENT_PART_COLLAR},
                                             {fixture.back_id, 99}};
  EXPECT_FALSE(BKE_garment_piece_parts_set(fixture.document, bad_part, message, sizeof(message)));
  EXPECT_STREQ(message, "Body part is invalid");
  EXPECT_EQ(part_of(fixture.front_id), GARMENT_PART_NONE);
  const Vector<GarmentPiecePart> bad_piece = {{12345, GARMENT_PART_FRONT}};
  EXPECT_FALSE(BKE_garment_piece_parts_set(fixture.document, bad_piece, message, sizeof(message)));
  EXPECT_STREQ(message, "Piece does not exist");
}

TEST(garment_edit, GrainSetFoldsAndFollowsTheClone)
{
  EditFixture fixture;
  /* The back as the front's symmetric clone. */
  for (GarmentPiece &piece : fixture.document->pieces) {
    piece.mirror_piece_id = piece.id == fixture.front_id ? fixture.back_id : fixture.front_id;
  }
  auto grain = [&](const int piece_id) {
    for (const GarmentPiece &piece : fixture.document->pieces) {
      if (piece.id == piece_id) {
        return piece.grain_angle_deg;
      }
    }
    return -1000.0;
  };
  char message[256] = {};
  const int depth = BKE_garment_undo_depth(fixture.document);
  ASSERT_TRUE(BKE_garment_grain_set(fixture.document, fixture.front_id, 75.0, message, 256));
  EXPECT_DOUBLE_EQ(grain(fixture.front_id), 75.0);
  EXPECT_DOUBLE_EQ(grain(fixture.back_id), 75.0);
  EXPECT_EQ(BKE_garment_undo_depth(fixture.document), depth + 1);
  /* No head: 270 is -90, which is 90; 135 is -45. */
  ASSERT_TRUE(BKE_garment_grain_set(fixture.document, fixture.front_id, 270.0, message, 256));
  EXPECT_DOUBLE_EQ(grain(fixture.front_id), 90.0);
  ASSERT_TRUE(BKE_garment_grain_set(fixture.document, fixture.back_id, 135.0, message, 256));
  EXPECT_DOUBLE_EQ(grain(fixture.front_id), -45.0);
  EXPECT_FALSE(BKE_garment_grain_set(fixture.document, 12345, 0.0, message, 256));
  EXPECT_FALSE(BKE_garment_grain_set(fixture.document, fixture.front_id, NAN, message, 256));
  EXPECT_DOUBLE_EQ(grain(fixture.front_id), -45.0);
}

}  // namespace blender::bke::tests
