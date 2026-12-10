/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * G0 garment document tests. These call the BKE API and do not go through operators.
 */

#include <cstring>

#include "MEM_guardedalloc.h"

#include "DNA_object_types.h"
#include "DNA_sketch_types.h"

#include "BLI_listbase.hh"
#include "BLI_vector.hh"

#include "BKE_garment.hh"
#include "BKE_sketch.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

static void append_bytes(Vector<uint8_t> &out, const void *data, size_t size)
{
  const uint8_t *bytes = static_cast<const uint8_t *>(data);
  out.extend(Span<uint8_t>(bytes, int64_t(size)));
}

/** Raw persisted bytes, with the runtime pointer cleared so the cache address is not compared. */
static Vector<uint8_t> persisted_snapshot(const GarmentDocument *document)
{
  Vector<uint8_t> out;
  GarmentDocument head = *document;
  head.runtime = nullptr;
  append_bytes(out, &head, sizeof(head));
  for (const GarmentPiece &piece : document->pieces) {
    append_bytes(out, &piece, sizeof(piece));
    for (const GarmentGeometryRef &ref : piece.refs) {
      append_bytes(out, &ref, sizeof(ref));
    }
  }
  for (const GarmentDiagnostic &diag : document->diagnostics) {
    append_bytes(out, &diag, sizeof(diag));
  }
  return out;
}

static bool snapshots_equal(const Vector<uint8_t> &a, const Vector<uint8_t> &b)
{
  if (a.size() != b.size()) {
    return false;
  }
  return memcmp(a.data(), b.data(), size_t(a.size())) == 0;
}

static size_t memory_in_use()
{
  void *warm = MEM_mallocN(32, __func__);
  MEM_freeN(warm);
  return MEM_get_memory_in_use();
}

static const GarmentPiece *find_piece(const GarmentDocument *document, int piece_id)
{
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.id == piece_id) {
      return &piece;
    }
  }
  return nullptr;
}

static const GarmentGeometryRef *find_ref(const GarmentPiece *piece, int entity_uid)
{
  if (piece == nullptr) {
    return nullptr;
  }
  for (const GarmentGeometryRef &ref : piece->refs) {
    if (ref.entity_uid == entity_uid) {
      return &ref;
    }
  }
  return nullptr;
}

TEST(garment_document, CreateCopyFree)
{
  const size_t before = memory_in_use();
  {
    GarmentDocument *document = BKE_garment_document_new();
    EXPECT_EQ(document->schema_version, GARMENT_SCHEMA_VERSION);
    EXPECT_EQ(document->schema_version, 1);
    EXPECT_EQ(document->unit, GARMENT_UNIT_MILLIMETRE);
    EXPECT_EQ(document->revision, 0);
    EXPECT_EQ(document->pieces.count(), 0);

    BKE_garment_piece_add(document, nullptr, "Front");
    GarmentDocument *copy = BKE_garment_document_copy(document);
    copy->revision = document->revision + 7;
    BKE_garment_piece_add(copy, nullptr, "Back");

    EXPECT_EQ(document->revision, 0);
    EXPECT_EQ(copy->revision, 7);
    EXPECT_EQ(document->pieces.count(), 1);
    EXPECT_EQ(copy->pieces.count(), 2);
    EXPECT_EQ(copy->schema_version, 1);
    EXPECT_EQ(copy->unit, GARMENT_UNIT_MILLIMETRE);
    EXPECT_EQ(copy->document_id, document->document_id);
    EXPECT_NE(find_piece(document, 1), nullptr);
    EXPECT_EQ(find_piece(document, 2), nullptr);
    EXPECT_NE(find_piece(copy, 2), nullptr);

    BKE_garment_document_free(copy);
    BKE_garment_document_free(document);
  }
  EXPECT_EQ(memory_in_use(), before);
}

TEST(garment_identity, MissingUidIgnoresIndex)
{
  const size_t before = memory_in_use();
  {
    Sketch *sketch = BKE_sketch_new();
    sketch->entities = MEM_calloc_arrayN<SketchEntity>(2, __func__);
    sketch->entities_num = 2;
    sketch->entities[0].type = SKETCH_ENT_LINE;
    sketch->entities[0].uid = 10;
    sketch->entities[1].type = SKETCH_ENT_LINE;
    sketch->entities[1].uid = 20;

    GarmentGeometryRef ref{};
    ref.entity_uid = 20;
    ref.piece_id = 1;
    ref.direction = GARMENT_CURVE_DIRECTION_FORWARD;
    ref.interval_start = 0.0;
    ref.interval_end = 1.0;

    GarmentDiagnostic found = BKE_garment_geometry_ref_resolve(&ref, sketch);
    EXPECT_EQ(found.code, GARMENT_DIAG_OK);
    EXPECT_EQ(found.entity_uid, 20);
    EXPECT_EQ(ref.entity_uid, 20);

    SketchEntity swapped = sketch->entities[0];
    sketch->entities[0] = sketch->entities[1];
    sketch->entities[1] = swapped;
    found = BKE_garment_geometry_ref_resolve(&ref, sketch);
    EXPECT_EQ(found.code, GARMENT_DIAG_OK);
    EXPECT_EQ(found.entity_uid, 20);
    EXPECT_EQ(sketch->entities[0].uid, 20);
    EXPECT_EQ(sketch->entities[1].uid, 10);

    /* The slot that used to hold UID 20 now holds a different entity. */
    sketch->entities[0].uid = 30;
    int unrelated_index = 1;
    unrelated_index = 0;
    GarmentDiagnostic missing = BKE_garment_geometry_ref_resolve(&ref, sketch);
    EXPECT_EQ(missing.code, GARMENT_DIAG_MISSING_UID);
    EXPECT_EQ(missing.severity, GARMENT_DIAG_ERROR);
    EXPECT_EQ(missing.entity_uid, 20);
    EXPECT_EQ(missing.piece_id, 1);
    EXPECT_GT(strlen(missing.message), 0u);
    EXPECT_NE(missing.entity_uid, sketch->entities[unrelated_index].uid);
    EXPECT_NE(missing.entity_uid, sketch->entities[1].uid);
    EXPECT_EQ(ref.entity_uid, 20);

    BKE_sketch_free(sketch);
  }
  EXPECT_EQ(memory_in_use(), before);
}

TEST(garment_transaction, FailureUndoRedoSave)
{
  const size_t before = memory_in_use();
  {
    GarmentDocument *document = BKE_garment_document_new();
    const Vector<uint8_t> before_fail = persisted_snapshot(document);

    GarmentTransaction transaction;
    ASSERT_TRUE(BKE_garment_transaction_begin(document, &transaction));
    transaction.candidate->revision = 99;
    GarmentPiece *bad = BKE_garment_piece_add(transaction.candidate, nullptr, "Bad");
    ASSERT_NE(bad, nullptr);
    ASSERT_NE(BKE_garment_geometry_ref_add(transaction.candidate,
                                           bad,
                                           nullptr,
                                           5,
                                           0.0,
                                           1.0,
                                           0),
              nullptr);
    char message[256] = {};
    const eGarmentTransactionStatus failed = BKE_garment_transaction_commit(
        &transaction, message, sizeof(message));
    EXPECT_EQ(failed, GARMENT_TXN_VALIDATION_FAILED);
    EXPECT_EQ(transaction.candidate, nullptr);
    EXPECT_TRUE(snapshots_equal(before_fail, persisted_snapshot(document)));
    EXPECT_EQ(document->revision, 0);
    EXPECT_EQ(document->pieces.count(), 0);
    EXPECT_EQ(BKE_garment_undo_depth(document), 0);

    ASSERT_TRUE(BKE_garment_transaction_begin(document, &transaction));
    GarmentPiece *front = BKE_garment_piece_add(transaction.candidate, nullptr, "Front");
    GarmentGeometryRef *front_ref = BKE_garment_geometry_ref_add(transaction.candidate,
                                                                 front,
                                                                 nullptr,
                                                                 11,
                                                                 0.0,
                                                                 1.0,
                                                                 GARMENT_CURVE_DIRECTION_FORWARD);
    ASSERT_NE(front_ref, nullptr);
    EXPECT_EQ(BKE_garment_transaction_commit(&transaction, message, sizeof(message)),
              GARMENT_TXN_OK);
    ASSERT_TRUE(BKE_garment_transaction_begin(document, &transaction));
    GarmentPiece *back = BKE_garment_piece_add(transaction.candidate, nullptr, "Back");
    ASSERT_NE(BKE_garment_geometry_ref_add(transaction.candidate,
                                           back,
                                           nullptr,
                                           22,
                                           0.25,
                                           0.75,
                                           GARMENT_CURVE_DIRECTION_REVERSE),
              nullptr);
    EXPECT_EQ(BKE_garment_transaction_commit(&transaction, message, sizeof(message)),
              GARMENT_TXN_OK);

    EXPECT_EQ(document->pieces.count(), 2);
    EXPECT_EQ(document->revision, 2);
    EXPECT_EQ(BKE_garment_undo_depth(document), 2);
    const int front_id = find_piece(document, 1)->id;
    const int back_id = find_piece(document, 2)->id;
    const int front_uid = find_ref(find_piece(document, front_id), 11)->entity_uid;
    const int back_uid = find_ref(find_piece(document, back_id), 22)->entity_uid;
    EXPECT_EQ(front_id, 1);
    EXPECT_EQ(back_id, 2);
    EXPECT_EQ(front_uid, 11);
    EXPECT_EQ(back_uid, 22);
    EXPECT_EQ(find_ref(find_piece(document, back_id), 22)->direction,
              GARMENT_CURVE_DIRECTION_REVERSE);

    Vector<uint8_t> saved;
    BKE_garment_document_serialize(document, saved);
    const Vector<uint8_t> before_roundtrip = persisted_snapshot(document);
    GarmentDocument *loaded = BKE_garment_document_deserialize(saved);
    ASSERT_NE(loaded, nullptr);
    EXPECT_TRUE(snapshots_equal(before_roundtrip, persisted_snapshot(document)));
    EXPECT_EQ(loaded->schema_version, 1);
    EXPECT_EQ(loaded->unit, GARMENT_UNIT_MILLIMETRE);
    EXPECT_EQ(loaded->revision, document->revision);
    EXPECT_EQ(loaded->document_id, document->document_id);
    EXPECT_EQ(loaded->next_piece_id, document->next_piece_id);
    EXPECT_EQ(find_piece(loaded, front_id)->id, front_id);
    EXPECT_EQ(find_piece(loaded, back_id)->id, back_id);
    EXPECT_EQ(find_ref(find_piece(loaded, front_id), front_uid)->entity_uid, front_uid);
    EXPECT_EQ(find_ref(find_piece(loaded, back_id), back_uid)->entity_uid, back_uid);
    EXPECT_EQ(find_ref(find_piece(loaded, back_id), back_uid)->direction,
              GARMENT_CURVE_DIRECTION_REVERSE);
    EXPECT_EQ(find_ref(find_piece(loaded, front_id), front_uid)->interval_end, 1.0);
    BKE_garment_document_free(loaded);

    EXPECT_TRUE(BKE_garment_cache_is_valid(document));
    const Vector<uint8_t> before_cache = persisted_snapshot(document);
    BKE_garment_cache_clear(document);
    EXPECT_FALSE(BKE_garment_cache_is_valid(document));
    EXPECT_EQ(BKE_garment_undo_depth(document), 2);
    BKE_garment_cache_rebuild(document);
    EXPECT_TRUE(BKE_garment_cache_is_valid(document));
    EXPECT_TRUE(snapshots_equal(before_cache, persisted_snapshot(document)));

    ASSERT_TRUE(BKE_garment_undo(document));
    EXPECT_EQ(document->pieces.count(), 1);
    EXPECT_EQ(find_piece(document, front_id)->id, front_id);
    EXPECT_EQ(find_ref(find_piece(document, front_id), front_uid)->entity_uid, front_uid);
    EXPECT_EQ(find_piece(document, back_id), nullptr);
    EXPECT_EQ(BKE_garment_undo_depth(document), 1);
    EXPECT_EQ(BKE_garment_redo_depth(document), 1);

    ASSERT_TRUE(BKE_garment_redo(document));
    EXPECT_EQ(document->pieces.count(), 2);
    EXPECT_EQ(find_piece(document, front_id)->id, front_id);
    EXPECT_EQ(find_piece(document, back_id)->id, back_id);
    EXPECT_EQ(find_ref(find_piece(document, front_id), front_uid)->entity_uid, front_uid);
    EXPECT_EQ(find_ref(find_piece(document, back_id), back_uid)->entity_uid, back_uid);
    EXPECT_EQ(find_ref(find_piece(document, back_id), back_uid)->interval_start, 0.25);
    EXPECT_EQ(document->revision, 2);
    EXPECT_EQ(BKE_garment_undo_depth(document), 2);
    EXPECT_EQ(BKE_garment_redo_depth(document), 0);

    BKE_garment_document_free(document);
  }
  EXPECT_EQ(memory_in_use(), before);
}

/** The board and the avatar are workspace, not design: edits and undo keep them, the bytes skip them. */
TEST(garment_document, WorkspaceOutsideRevision)
{
  const size_t before = memory_in_use();
  {
    Object board;
    Object avatar;
    GarmentDocument *document = BKE_garment_document_new();
    Vector<uint8_t> bare;
    BKE_garment_document_serialize(document, bare);
    document->board_object = &board;
    document->avatar_object = &avatar;
    Vector<uint8_t> with_workspace;
    BKE_garment_document_serialize(document, with_workspace);
    EXPECT_TRUE(snapshots_equal(bare, with_workspace));

    GarmentTransaction transaction;
    ASSERT_TRUE(BKE_garment_transaction_begin(document, &transaction));
    ASSERT_NE(BKE_garment_piece_add(transaction.candidate, nullptr, "Front"), nullptr);
    transaction.candidate->board_object = nullptr;
    transaction.candidate->avatar_object = nullptr;
    char message[256] = {};
    ASSERT_EQ(BKE_garment_transaction_commit(&transaction, message, sizeof(message)),
              GARMENT_TXN_OK);
    EXPECT_EQ(document->revision, 1);
    EXPECT_EQ(document->board_object, &board);
    EXPECT_EQ(document->avatar_object, &avatar);

    ASSERT_TRUE(BKE_garment_undo(document));
    EXPECT_EQ(document->pieces.count(), 0);
    EXPECT_EQ(document->board_object, &board);
    EXPECT_EQ(document->avatar_object, &avatar);
    ASSERT_TRUE(BKE_garment_redo(document));
    EXPECT_EQ(document->board_object, &board);
    EXPECT_EQ(document->avatar_object, &avatar);

    GarmentDocument *copy = BKE_garment_document_copy(document);
    ASSERT_NE(copy, nullptr);
    EXPECT_EQ(copy->board_object, &board);
    EXPECT_EQ(copy->avatar_object, &avatar);
    BKE_garment_document_free(copy);
    BKE_garment_document_free(document);
  }
  EXPECT_EQ(memory_in_use(), before);
}

}  // namespace blender::bke::tests
