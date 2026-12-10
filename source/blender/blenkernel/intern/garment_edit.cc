/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Business edits on a garment document. Each one is a single transaction:
 * check the input against the candidate, build, commit. Operators and the
 * board tools call these, so a script and a click make the same document.
 */

#include <cmath>

#include "MEM_guardedalloc.h"

#include "BLI_listbase.hh"
#include "BLI_string.hh"

#include "BKE_garment.hh"
#include "BKE_garment_sew.hh"

namespace blender {

static void edit_message(char *r_message, const size_t message_len, const char *text)
{
  if (r_message != nullptr && message_len > 0) {
    BLI_strncpy(r_message, text, message_len);
  }
}

static const GarmentPiece *edit_piece(const GarmentDocument *document, const int piece_id)
{
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.id == piece_id) {
      return &piece;
    }
  }
  return nullptr;
}

static bool edit_piece_references(const GarmentPiece &piece, const int entity_uid)
{
  for (const GarmentGeometryRef &ref : piece.refs) {
    if (ref.entity_uid == entity_uid) {
      return true;
    }
  }
  return false;
}

static bool edit_direction_ok(const int direction)
{
  return direction == GARMENT_CURVE_DIRECTION_FORWARD ||
         direction == GARMENT_CURVE_DIRECTION_REVERSE;
}

/** Names the first bad span of a side, or returns true. */
static bool edit_side_ok(const GarmentDocument *document,
                         const Span<GarmentSeamSpan> side,
                         const char *side_name,
                         char *r_message,
                         const size_t message_len)
{
  if (side.is_empty()) {
    char text[96];
    SNPRINTF(text, "Seam side %s has no span", side_name);
    edit_message(r_message, message_len, text);
    return false;
  }
  for (const int i : side.index_range()) {
    const GarmentSeamSpan &span = side[i];
    char text[160];
    const GarmentPiece *piece = edit_piece(document, span.piece_id);
    if (piece == nullptr) {
      SNPRINTF(text, "Seam side %s span %d: piece %d does not exist", side_name, i, span.piece_id);
      edit_message(r_message, message_len, text);
      return false;
    }
    if (!edit_piece_references(*piece, span.entity_uid)) {
      SNPRINTF(text,
               "Seam side %s span %d: piece %s does not reference entity %d",
               side_name,
               i,
               piece->name,
               span.entity_uid);
      edit_message(r_message, message_len, text);
      return false;
    }
    if (!(span.interval_start >= 0.0 && span.interval_end <= 1.0 &&
          span.interval_start < span.interval_end))
    {
      SNPRINTF(text,
               "Seam side %s span %d: interval %.4f to %.4f is not inside 0 to 1",
               side_name,
               i,
               span.interval_start,
               span.interval_end);
      edit_message(r_message, message_len, text);
      return false;
    }
    if (!edit_direction_ok(span.direction)) {
      SNPRINTF(text, "Seam side %s span %d: direction must be 1 or -1", side_name, i);
      edit_message(r_message, message_len, text);
      return false;
    }
  }
  return true;
}

/** Commits \a transaction; on failure keeps the commit's message unless it is empty. */
static bool edit_commit(GarmentTransaction &transaction,
                        const char *fallback,
                        char *r_message,
                        const size_t message_len)
{
  char message[256] = {};
  if (BKE_garment_transaction_commit(&transaction, message, sizeof(message)) != GARMENT_TXN_OK) {
    edit_message(r_message, message_len, message[0] != '\0' ? message : fallback);
    return false;
  }
  edit_message(r_message, message_len, "");
  return true;
}

/** One transaction adding a seam with \a flags; the sides are checked by the caller. */
static int edit_seam_commit(GarmentDocument *document,
                            const Span<GarmentSeamSpan> side_a,
                            const Span<GarmentSeamSpan> side_b,
                            const double designed_ease_mm,
                            const int flags,
                            char *r_message,
                            const size_t message_len)
{
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    edit_message(r_message, message_len, "Garment document failed precheck");
    return 0;
  }
  GarmentSeam *seam = BKE_garment_seam_add(transaction.candidate, designed_ease_mm);
  if (seam == nullptr) {
    BKE_garment_transaction_cancel(&transaction);
    edit_message(r_message, message_len, "Could not add the seam");
    return 0;
  }
  seam->flags |= flags;
  const int seam_id = seam->id;
  for (const bool is_a : {true, false}) {
    for (const GarmentSeamSpan &span : is_a ? side_a : side_b) {
      if (BKE_garment_seam_interval_add(transaction.candidate,
                                        seam,
                                        is_a,
                                        span.piece_id,
                                        span.entity_uid,
                                        span.interval_start,
                                        span.interval_end,
                                        span.direction) == nullptr)
      {
        BKE_garment_transaction_cancel(&transaction);
        edit_message(r_message, message_len, "Could not add a seam span");
        return 0;
      }
    }
  }
  return edit_commit(transaction, "Seam was not committed", r_message, message_len) ? seam_id : 0;
}

int BKE_garment_seam_create(GarmentDocument *document,
                            const Span<GarmentSeamSpan> side_a,
                            const Span<GarmentSeamSpan> side_b,
                            const double designed_ease_mm,
                            char *r_message,
                            const size_t message_len)
{
  if (document == nullptr) {
    edit_message(r_message, message_len, "Scene has no garment document");
    return 0;
  }
  if (!std::isfinite(designed_ease_mm)) {
    edit_message(r_message, message_len, "Designed ease is not finite");
    return 0;
  }
  if (!edit_side_ok(document, side_a, "A", r_message, message_len) ||
      !edit_side_ok(document, side_b, "B", r_message, message_len))
  {
    return 0;
  }
  return edit_seam_commit(document, side_a, side_b, designed_ease_mm, 0, r_message, message_len);
}

int BKE_garment_notch_create(GarmentDocument *document,
                             const GarmentNotchSpec &spec,
                             char *r_message,
                             const size_t message_len)
{
  if (document == nullptr) {
    edit_message(r_message, message_len, "Scene has no garment document");
    return 0;
  }
  const GarmentPiece *piece = edit_piece(document, spec.piece_id);
  if (piece == nullptr) {
    edit_message(r_message, message_len, "Notch piece does not exist");
    return 0;
  }
  if (!edit_piece_references(*piece, spec.entity_uid)) {
    edit_message(r_message, message_len, "Notch piece does not reference the entity");
    return 0;
  }
  if (spec.type != GARMENT_NOTCH_SLIT && spec.type != GARMENT_NOTCH_T) {
    edit_message(r_message, message_len, "Notch type must be a slit or a T");
    return 0;
  }
  if (spec.anchor != GARMENT_ANCHOR_DISTANCE && spec.anchor != GARMENT_ANCHOR_RATIO &&
      spec.anchor != GARMENT_ANCHOR_FEATURE)
  {
    edit_message(r_message, message_len, "Notch anchor is invalid");
    return 0;
  }
  if (!edit_direction_ok(spec.direction)) {
    edit_message(r_message, message_len, "Notch direction must be 1 or -1");
    return 0;
  }
  if (spec.pair_id < 0) {
    edit_message(r_message, message_len, "Notch pair id is negative");
    return 0;
  }
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    edit_message(r_message, message_len, "Garment document failed precheck");
    return 0;
  }
  GarmentNotch *notch = BKE_garment_notch_add(transaction.candidate,
                                              spec.piece_id,
                                              spec.entity_uid,
                                              spec.type,
                                              spec.anchor,
                                              spec.direction,
                                              spec.distance_mm,
                                              spec.ratio,
                                              spec.feature_uid,
                                              spec.pair_id);
  if (notch == nullptr) {
    BKE_garment_transaction_cancel(&transaction);
    edit_message(r_message, message_len, "Could not add the notch");
    return 0;
  }
  const int notch_id = notch->id;
  /* Ratio, distance, and feature ranges are the document validation's. */
  return edit_commit(transaction, "Notch was not committed", r_message, message_len) ? notch_id :
                                                                                       0;
}

static GarmentNotch *edit_notch(GarmentDocument *document, const int notch_id)
{
  for (GarmentNotch &notch : document->notches) {
    if (notch.id == notch_id) {
      return &notch;
    }
  }
  return nullptr;
}

bool BKE_garment_notch_move(GarmentDocument *document,
                            const int notch_id,
                            const GarmentNotchSpec &spec,
                            char *r_message,
                            const size_t message_len)
{
  if (document == nullptr || edit_notch(document, notch_id) == nullptr) {
    edit_message(r_message, message_len, "Notch does not exist");
    return false;
  }
  const GarmentPiece *piece = edit_piece(document, spec.piece_id);
  if (piece == nullptr || !edit_piece_references(*piece, spec.entity_uid)) {
    edit_message(r_message, message_len, "Notch piece does not reference the entity");
    return false;
  }
  if (!edit_direction_ok(spec.direction) ||
      (spec.anchor != GARMENT_ANCHOR_DISTANCE && spec.anchor != GARMENT_ANCHOR_RATIO))
  {
    edit_message(r_message, message_len, "A moved notch is placed by distance or ratio");
    return false;
  }
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    edit_message(r_message, message_len, "Garment document failed precheck");
    return false;
  }
  GarmentNotch *notch = edit_notch(transaction.candidate, notch_id);
  notch->piece_id = spec.piece_id;
  notch->entity_uid = spec.entity_uid;
  notch->anchor = spec.anchor;
  notch->direction = spec.direction;
  notch->distance_mm = spec.distance_mm;
  notch->ratio = spec.ratio;
  notch->interval_start = 0.0;
  notch->interval_end = 1.0;
  notch->flags &= ~GARMENT_LINK_INVALID;
  BKE_garment_cache_clear(transaction.candidate);
  return edit_commit(transaction, "Notch was not committed", r_message, message_len);
}

bool BKE_garment_notch_delete(GarmentDocument *document,
                              const int notch_id,
                              char *r_message,
                              const size_t message_len)
{
  if (document == nullptr || edit_notch(document, notch_id) == nullptr) {
    edit_message(r_message, message_len, "Notch does not exist");
    return false;
  }
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    edit_message(r_message, message_len, "Garment document failed precheck");
    return false;
  }
  GarmentNotch *notch = edit_notch(transaction.candidate, notch_id);
  BLI_remlink(&transaction.candidate->notches, notch);
  MEM_delete(notch);
  BKE_garment_cache_clear(transaction.candidate);
  return edit_commit(transaction, "Notch was not committed", r_message, message_len);
}

bool BKE_garment_ref_role_set(GarmentDocument *document,
                              const int piece_id,
                              const int entity_uid,
                              const int role,
                              char *r_message,
                              const size_t message_len)
{
  if (document == nullptr) {
    edit_message(r_message, message_len, "Scene has no garment document");
    return false;
  }
  if (role < GARMENT_REF_CURVE || role > GARMENT_REF_CUT) {
    edit_message(r_message, message_len, "Reference role is invalid");
    return false;
  }
  const GarmentPiece *official = edit_piece(document, piece_id);
  if (official == nullptr || !edit_piece_references(*official, entity_uid)) {
    edit_message(r_message, message_len, "Piece does not reference the entity");
    return false;
  }
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    edit_message(r_message, message_len, "Garment document failed precheck");
    return false;
  }
  for (GarmentPiece &piece : transaction.candidate->pieces) {
    if (piece.id != piece_id) {
      continue;
    }
    for (GarmentGeometryRef &ref : piece.refs) {
      if (ref.entity_uid == entity_uid) {
        ref.role = role;
      }
    }
  }
  return edit_commit(transaction, "Role was not committed", r_message, message_len);
}

bool BKE_garment_piece_parts_set(GarmentDocument *document,
                                 const Span<GarmentPiecePart> parts,
                                 char *r_message,
                                 const size_t message_len)
{
  if (document == nullptr) {
    edit_message(r_message, message_len, "Scene has no garment document");
    return false;
  }
  for (const GarmentPiecePart &entry : parts) {
    if (edit_piece(document, entry.piece_id) == nullptr) {
      edit_message(r_message, message_len, "Piece does not exist");
      return false;
    }
    if (entry.part < GARMENT_PART_NONE || entry.part > GARMENT_PART_CUFF_LEFT) {
      edit_message(r_message, message_len, "Body part is invalid");
      return false;
    }
  }
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    edit_message(r_message, message_len, "Garment document failed precheck");
    return false;
  }
  for (GarmentPiece &piece : transaction.candidate->pieces) {
    for (const GarmentPiecePart &entry : parts) {
      if (entry.piece_id == piece.id) {
        piece.body_part = entry.part;
      }
    }
  }
  return edit_commit(transaction, "Body part was not committed", r_message, message_len);
}

bool BKE_garment_grain_set(GarmentDocument *document,
                           const int piece_id,
                           const double angle_deg,
                           char *r_message,
                           const size_t message_len)
{
  const GarmentPiece *official = document != nullptr ? edit_piece(document, piece_id) : nullptr;
  if (official == nullptr) {
    edit_message(r_message, message_len, "Piece does not exist");
    return false;
  }
  if (!std::isfinite(angle_deg)) {
    edit_message(r_message, message_len, "Grain angle is not finite");
    return false;
  }
  /* A grain line has no head: keep it in (-90, 90]. */
  double angle = std::fmod(angle_deg, 180.0);
  angle = angle > 90.0 ? angle - 180.0 : angle <= -90.0 ? angle + 180.0 : angle;
  const int twin_id = official->mirror_piece_id;
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    edit_message(r_message, message_len, "Garment document failed precheck");
    return false;
  }
  for (GarmentPiece &piece : transaction.candidate->pieces) {
    if (piece.id == piece_id || (twin_id != 0 && piece.id == twin_id)) {
      piece.grain_angle_deg = angle;
    }
  }
  return edit_commit(transaction, "Grain was not committed", r_message, message_len);
}

/* -------------------------------------------------------------------- */
/** \name Seam edits for the sewing tools
 * \{ */

static Vector<GarmentSeamSpan> edit_side_spans(const ListBaseT<GarmentSeamInterval> &side)
{
  Vector<GarmentSeamSpan> spans;
  for (const GarmentSeamInterval &interval : side) {
    GarmentSeamSpan span;
    span.piece_id = interval.piece_id;
    span.entity_uid = interval.entity_uid;
    span.interval_start = interval.interval_start;
    span.interval_end = interval.interval_end;
    span.direction = interval.direction;
    spans.append(span);
  }
  return spans;
}

static GarmentSeam *edit_seam(GarmentDocument *document, const int seam_id)
{
  for (GarmentSeam &seam : document->seams) {
    if (seam.id == seam_id) {
      return &seam;
    }
  }
  return nullptr;
}

/** Replace both sides of \a seam_id in \a candidate, keeping its id and place in the list. */
static bool edit_seam_sides(GarmentDocument *candidate,
                            const int seam_id,
                            const Span<GarmentSeamSpan> side_a,
                            const Span<GarmentSeamSpan> side_b)
{
  GarmentSeam *seam = edit_seam(candidate, seam_id);
  if (seam == nullptr) {
    return false;
  }
  seam->side_a.free_no_destruct();
  seam->side_b.free_no_destruct();
  for (const bool is_a : {true, false}) {
    for (const GarmentSeamSpan &span : is_a ? side_a : side_b) {
      if (BKE_garment_seam_interval_add(candidate,
                                        seam,
                                        is_a,
                                        span.piece_id,
                                        span.entity_uid,
                                        span.interval_start,
                                        span.interval_end,
                                        span.direction) == nullptr)
      {
        return false;
      }
    }
  }
  return true;
}

int BKE_garment_seam_sew(GarmentDocument *document,
                         const Span<GarmentSeamSpan> side_a,
                         const Span<GarmentSeamSpan> side_b,
                         double *r_delta_mm,
                         char *r_message,
                         const size_t message_len)
{
  if (document == nullptr) {
    edit_message(r_message, message_len, "Scene has no garment document");
    return 0;
  }
  if (!edit_side_ok(document, side_a, "A", r_message, message_len) ||
      !edit_side_ok(document, side_b, "B", r_message, message_len))
  {
    return 0;
  }
  const double length_a = BKE_garment_spans_length(document, side_a);
  const double length_b = BKE_garment_spans_length(document, side_b);
  if (!(length_a > 0.0) || !(length_b > 0.0)) {
    edit_message(r_message, message_len, "The seam sides could not be measured");
    return 0;
  }
  const double delta = length_a - length_b;
  if (r_delta_mm != nullptr) {
    *r_delta_mm = delta;
  }
  const int flags = std::abs(delta) > GARMENT_SEW_EASE_TOL_MM ? GARMENT_SEAM_PENDING : 0;
  return edit_seam_commit(document, side_a, side_b, 0.0, flags, r_message, message_len);
}

bool BKE_garment_seam_resolve(GarmentDocument *document,
                              const int seam_id,
                              const bool as_ease,
                              char *r_message,
                              const size_t message_len)
{
  GarmentSeam *official = document != nullptr ? edit_seam(document, seam_id) : nullptr;
  if (official == nullptr) {
    edit_message(r_message, message_len, "Seam does not exist");
    return false;
  }
  double ease = 0.0;
  if (as_ease) {
    const Vector<GarmentSeamSpan> a = edit_side_spans(official->side_a);
    const Vector<GarmentSeamSpan> b = edit_side_spans(official->side_b);
    const double length_a = BKE_garment_spans_length(document, a);
    const double length_b = BKE_garment_spans_length(document, b);
    if (!(length_a > 0.0) || !(length_b > 0.0)) {
      edit_message(r_message, message_len, "The seam sides could not be measured");
      return false;
    }
    ease = std::abs(length_a - length_b);
  }
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    edit_message(r_message, message_len, "Garment document failed precheck");
    return false;
  }
  GarmentSeam *seam = edit_seam(transaction.candidate, seam_id);
  seam->flags &= ~GARMENT_SEAM_PENDING;
  seam->designed_ease_mm = ease;
  BKE_garment_cache_clear(transaction.candidate);
  return edit_commit(transaction, "Seam was not committed", r_message, message_len);
}

bool BKE_garment_seam_reverse(GarmentDocument *document,
                              const int seam_id,
                              const int side,
                              char *r_message,
                              const size_t message_len)
{
  GarmentSeam *official = document != nullptr ? edit_seam(document, seam_id) : nullptr;
  if (official == nullptr) {
    edit_message(r_message, message_len, "Seam does not exist");
    return false;
  }
  Vector<GarmentSeamSpan> a = edit_side_spans(official->side_a);
  Vector<GarmentSeamSpan> b = edit_side_spans(official->side_b);
  BKE_garment_spans_reverse(side == 0 ? a : b);
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    edit_message(r_message, message_len, "Garment document failed precheck");
    return false;
  }
  if (!edit_seam_sides(transaction.candidate, seam_id, a, b)) {
    BKE_garment_transaction_cancel(&transaction);
    edit_message(r_message, message_len, "Could not rewrite the seam");
    return false;
  }
  return edit_commit(transaction, "Seam was not committed", r_message, message_len);
}

bool BKE_garment_seam_delete(GarmentDocument *document,
                             const int seam_id,
                             char *r_message,
                             const size_t message_len)
{
  if (document == nullptr || edit_seam(document, seam_id) == nullptr) {
    edit_message(r_message, message_len, "Seam does not exist");
    return false;
  }
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    edit_message(r_message, message_len, "Garment document failed precheck");
    return false;
  }
  GarmentSeam *seam = edit_seam(transaction.candidate, seam_id);
  seam->side_a.free_no_destruct();
  seam->side_b.free_no_destruct();
  BLI_remlink(&transaction.candidate->seams, seam);
  MEM_delete(seam);
  BKE_garment_cache_clear(transaction.candidate);
  return edit_commit(transaction, "Seam was not committed", r_message, message_len);
}

bool BKE_garment_seam_side_set(GarmentDocument *document,
                               const int seam_id,
                               const int side,
                               const Span<GarmentSeamSpan> spans,
                               char *r_message,
                               const size_t message_len)
{
  GarmentSeam *official = document != nullptr ? edit_seam(document, seam_id) : nullptr;
  if (official == nullptr) {
    edit_message(r_message, message_len, "Seam does not exist");
    return false;
  }
  if (!edit_side_ok(document, spans, side == 0 ? "A" : "B", r_message, message_len)) {
    return false;
  }
  const Vector<GarmentSeamSpan> a = side == 0 ? Vector<GarmentSeamSpan>(spans) :
                                                edit_side_spans(official->side_a);
  const Vector<GarmentSeamSpan> b = side == 1 ? Vector<GarmentSeamSpan>(spans) :
                                                edit_side_spans(official->side_b);
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(document, &transaction)) {
    edit_message(r_message, message_len, "Garment document failed precheck");
    return false;
  }
  if (!edit_seam_sides(transaction.candidate, seam_id, a, b)) {
    BKE_garment_transaction_cancel(&transaction);
    edit_message(r_message, message_len, "Could not rewrite the seam");
    return false;
  }
  return edit_commit(transaction, "Seam was not committed", r_message, message_len);
}

/** \} */

}  // namespace blender
