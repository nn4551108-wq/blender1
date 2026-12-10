/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <algorithm>
#include <limits>

#include "BLI_listbase.hh"

#include "DNA_object_types.h"

#include "BKE_garment.hh"
#include "BKE_garment_tee.hh"
#include "BKE_sketch.hh"
#include "BKE_sketch_geom.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

struct TeeFixture {
  GarmentTeeSpec spec;
  GarmentTeeRefs refs;
  char message[256] = {};
  GarmentDocument *doc = nullptr;

  TeeFixture()
  {
    doc = BKE_garment_tee_create(spec, refs, message, sizeof(message));
  }
  ~TeeFixture()
  {
    BKE_garment_document_free(doc);
  }
};

TEST(garment_tee, ReferenceDraft)
{
  TeeFixture f;
  ASSERT_NE(f.doc, nullptr) << f.message;
  EXPECT_EQ(f.doc->pieces.count(), 4);
  EXPECT_EQ(f.doc->seams.count(), 8);
  EXPECT_EQ(f.doc->notches.count(), 16);
  Vector<GarmentTeeRule> rules;
  EXPECT_TRUE(BKE_garment_tee_check(f.doc, f.spec, f.refs, rules));
  ASSERT_GE(rules.size(), 29);
  for (const auto &rule : rules) {
    EXPECT_TRUE(rule.passed) << rule.number << " " << rule.label << " " << rule.value;
  }
  EXPECT_NEAR(rules[17].value, 10.0, .001);
  EXPECT_NEAR(rules[18].value, 4.5, .001);
  EXPECT_NEAR(rules[19].value, 5.5, .001);
  EXPECT_NEAR(rules[25].value, 100.0, .001);
  EXPECT_NEAR(rules[26].value, 403.2, .001);
  EXPECT_NEAR(rules[27].value, 1000.0, .001);
  EXPECT_NEAR(rules[28].value, 646.498, .001);
  /* Independent fixture lengths, not values recomputed by the drafting algorithm. */
  constexpr double lengths[3][6] = {
      {260.02541523, 412.97272187, 224.14725394, 104.36647931, 126.53163497, 569.0},
      {260.02541523, 412.97272187, 224.14725394, 104.36647931, 93.81607512, 630.0},
      {228.64724737, 229.64723998, 113.39647261, 0, 113.39647261, 0}};
  for (int p = 0; p < 3; p++) {
    for (int e = 0; e < (p < 2 ? 6 : 5); e++) {
      if (p == 2 && e == 3) {
        continue;
      } /* Sleeve hem has its own reference in integration. */
      double length = 0;
      ASSERT_TRUE(BKE_garment_entity_length(BKE_garment_import_sketch(f.doc, p),
                                            p < 2 ? f.refs.body[p][e] : f.refs.sleeve[e],
                                            0,
                                            1,
                                            &length));
      EXPECT_NEAR(length, lengths[p][e], .02) << p << ":" << e;
    }
  }
}

TEST(garment_tee, RulesReadActualGeometryAndStableUIDs)
{
  TeeFixture f;
  ASSERT_NE(f.doc, nullptr) << f.message;
  Sketch *front = const_cast<Sketch *>(BKE_garment_import_sketch(f.doc, 0));
  std::swap(front->entities[0], front->entities[1]);
  Vector<GarmentTeeRule> rules;
  EXPECT_TRUE(BKE_garment_tee_check(f.doc, f.spec, f.refs, rules));
  /* A control point edit does not change the stored input spec. */
  front->points[7].co[1] += 50;
  EXPECT_FALSE(BKE_garment_tee_check(f.doc, f.spec, f.refs, rules));
  ASSERT_GT(rules.size(), 2);
  EXPECT_FALSE(rules[0].passed);
  EXPECT_EQ(rules[0].piece_id, f.refs.pieces[0]);
  EXPECT_EQ(rules[0].entity_uid, f.refs.body[0][2]);
}

TEST(garment_tee, SeamDirectionAndMiswiringCannotPassByEqualLength)
{
  TeeFixture f;
  ASSERT_NE(f.doc, nullptr) << f.message;
  GarmentSeam *seam = f.doc->seams.first();
  ASSERT_NE(seam, nullptr);
  seam->side_a.first()->direction = -seam->side_a.first()->direction;
  Vector<GarmentTeeRule> rules;
  EXPECT_FALSE(BKE_garment_tee_check(f.doc, f.spec, f.refs, rules));
  seam->side_a.first()->direction = -seam->side_a.first()->direction;
  /* Reversing both seam walks preserves their correspondence. */
  seam->side_a.first()->direction *= -1;
  seam->side_b.first()->direction *= -1;
  EXPECT_TRUE(BKE_garment_tee_check(f.doc, f.spec, f.refs, rules));
  seam->side_a.first()->direction *= -1;
  seam->side_b.first()->direction *= -1;
  /* Both body side seams have equal length, but sewing an edge to itself is not a tee. */
  seam->side_b.first()->piece_id = seam->side_a.first()->piece_id;
  EXPECT_FALSE(BKE_garment_tee_check(f.doc, f.spec, f.refs, rules));
}

TEST(garment_tee, CapTopPairAndCloneDataAreChecked)
{
  TeeFixture f;
  ASSERT_NE(f.doc, nullptr) << f.message;
  GarmentNotch *top = nullptr;
  for (GarmentNotch &n : f.doc->notches) {
    if (n.anchor == GARMENT_ANCHOR_RATIO) {
      top = &n;
      break;
    }
  }
  ASSERT_NE(top, nullptr);
  const int pair = top->pair_id;
  top->pair_id = 0;
  Vector<GarmentTeeRule> rules;
  EXPECT_FALSE(BKE_garment_tee_check(f.doc, f.spec, f.refs, rules));
  top->pair_id = pair;
  EXPECT_TRUE(BKE_garment_tee_check(f.doc, f.spec, f.refs, rules));
  top->interval_start = .5;
  EXPECT_FALSE(BKE_garment_tee_check(f.doc, f.spec, f.refs, rules));
  top->interval_start = 0;
  EXPECT_TRUE(BKE_garment_tee_check(f.doc, f.spec, f.refs, rules));
  BKE_garment_sketch_bind(f.doc, f.refs.pieces[3], BKE_garment_import_sketch(f.doc, 0));
  EXPECT_FALSE(BKE_garment_tee_check(f.doc, f.spec, f.refs, rules));
}

TEST(garment_tee, ExplicitCustomDimensionsAndInvalidInputs)
{
  GarmentTeeSpec spec;
  spec.length_mm += 30;
  spec.sleeve_length_mm += 15;
  spec.cap_ease_mm = 6;
  GarmentTeeRefs refs;
  char message[256] = {};
  GarmentDocument *doc = BKE_garment_tee_create(spec, refs, message, sizeof(message));
  ASSERT_NE(doc, nullptr) << message;
  Vector<GarmentTeeRule> rules;
  EXPECT_TRUE(BKE_garment_tee_check(doc, spec, refs, rules));
  EXPECT_NEAR(rules[17].value, 6, .001);
  EXPECT_NEAR(rules[28].value, 676.498, .001);
  BKE_garment_document_free(doc);
  spec.bust_mm = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(BKE_garment_tee_create(spec, refs, message, sizeof(message)), nullptr);
  EXPECT_EQ(refs.pieces[0], 0);
  spec = {};
  spec.back_width_mm = 480;
  EXPECT_EQ(BKE_garment_tee_create(spec, refs, message, sizeof(message)), nullptr);
  EXPECT_NE(message[0], '\0');
}

TEST(garment_tee, SizedAndStyledDraftsKeepTheirJunctions)
{
  std::array<GarmentTeeSpec, 10> specs;
  for (int i = 0; i < 3; i++) {
    for (const GarmentTeeParameter &p : BKE_garment_tee_parameters()) {
      specs[i].*p.value *= 0.9 + i * 0.1;
    }
  }
  specs[3].hem_flare_mm = 0;
  specs[3].sleeve_taper_mm = 0;
  specs[4].length_mm = 740;
  specs[4].sleeve_length_mm = 300;
  specs[5].length_mm = 500;
  specs[5].sleeve_length_mm = 180;
  specs[6].hem_flare_mm = 25;
  specs[6].sleeve_taper_mm = 25;
  specs[7].cap_ease_mm = 0;
  specs[7].sleeve_width_mm = 390;
  specs[8].cap_ease_mm = 20;
  specs[8].chest_ease_mm = 160;
  specs[9].bust_mm = 840;
  specs[9].neck_mm = 360;
  specs[9].back_width_mm = 330;
  specs[9].armscye_depth_mm = 195;
  specs[9].sleeve_width_mm = 365;
  specs[9].cap_height_mm = 90;
  for (int i = 0; i < specs.size(); i++) {
    SCOPED_TRACE(i);
    GarmentTeeRefs refs;
    char message[256] = {};
    GarmentDocument *doc = BKE_garment_tee_create(specs[i], refs, message, sizeof(message));
    ASSERT_NE(doc, nullptr) << message;
    Vector<GarmentTeeRule> rules;
    EXPECT_TRUE(BKE_garment_tee_check(doc, specs[i], refs, rules));
    ASSERT_EQ(rules.size(), 83);
    for (const GarmentTeeRule &rule : rules) {
      EXPECT_TRUE(rule.passed) << rule.number << " " << rule.label << " " << rule.value;
    }
    EXPECT_NEAR(rules[22].value, 90, .01);
    EXPECT_NEAR(rules[23].value, 90, .01);
    EXPECT_NEAR(rules[17].value, specs[i].cap_ease_mm, .001);
    BKE_garment_document_free(doc);
  }
  /* Zero cap ease needs a compatible width; an impossible chord is still rejected. */
  GarmentTeeSpec impossible;
  impossible.cap_ease_mm = 0;
  GarmentTeeRefs refs;
  char message[256] = {};
  EXPECT_EQ(BKE_garment_tee_create(impossible, refs, message, sizeof(message)), nullptr);
  EXPECT_EQ(refs.pieces[0], 0);
}

TEST(garment_tee, MergeIsOneTransactionAndNotchPairsStayWithinEachTee)
{
  TeeFixture f;
  ASSERT_NE(f.doc, nullptr) << f.message;
  GarmentDocument *doc = BKE_garment_document_new();
  const int revision = doc->revision;
  const std::array<Object *, 4> objects = {};
  GarmentTeeRefs first, second;
  ASSERT_TRUE(BKE_garment_tee_merge(doc, f.doc, objects, first, f.message, sizeof(f.message)))
      << f.message;
  EXPECT_EQ(doc->revision, revision + 1);
  EXPECT_EQ(BKE_garment_undo_depth(doc), 1);
  ASSERT_TRUE(BKE_garment_undo(doc));
  EXPECT_EQ(doc->pieces.count(), 0);
  ASSERT_TRUE(BKE_garment_redo(doc));
  EXPECT_EQ(doc->pieces.count(), 4);
  ASSERT_TRUE(BKE_garment_tee_merge(doc, f.doc, objects, second, f.message, sizeof(f.message)));
  EXPECT_EQ(doc->pieces.count(), 8);
  for (const GarmentNotch &a : doc->notches) {
    int matches = 0;
    for (const GarmentNotch &b : doc->notches) {
      if (a.pair_id == b.pair_id) {
        matches++;
        EXPECT_EQ(a.piece_id <= first.pieces[3], b.piece_id <= first.pieces[3]);
      }
    }
    EXPECT_EQ(matches, 2);
  }
  Vector<uint8_t> bytes;
  BKE_garment_document_serialize(doc, bytes);
  GarmentDocument *loaded = BKE_garment_document_deserialize(bytes);
  ASSERT_NE(loaded, nullptr);
  EXPECT_EQ(loaded->pieces.count(), 8);
  EXPECT_EQ(loaded->seams.count(), 16);
  EXPECT_EQ(loaded->notches.count(), 32);
  for (int p = 0; p < 4; p++) {
    BKE_garment_sketch_bind(loaded, second.pieces[p], BKE_garment_import_sketch(f.doc, p));
  }
  Vector<GarmentTeeRule> rules;
  EXPECT_TRUE(BKE_garment_tee_check(loaded, f.spec, second, rules));
  /* Wrong object count fails without consuming an ID or writing an undo entry. */
  const int count = loaded->next_piece_id;
  EXPECT_FALSE(BKE_garment_tee_merge(
      loaded, f.doc, Span<Object *>(), second, f.message, sizeof(f.message)));
  EXPECT_EQ(loaded->next_piece_id, count);
  EXPECT_EQ(loaded->pieces.count(), 8);
  /* A partially supplied object set must not be treated as a headless fixture. */
  Object object = {};
  const std::array<Object *, 4> partial = {&object, nullptr, nullptr, nullptr};
  EXPECT_FALSE(
      BKE_garment_tee_merge(loaded, f.doc, partial, second, f.message, sizeof(f.message)));
  EXPECT_EQ(loaded->next_piece_id, count);
  EXPECT_EQ(loaded->pieces.count(), 8);
  BKE_garment_document_free(loaded);
  BKE_garment_document_free(doc);
}

}  // namespace blender::bke::tests
