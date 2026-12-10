/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <atomic>
#include <cmath>
#include <cstring>
#include <type_traits>
#include <utility>

#include "MEM_guardedalloc.h"

#include "DNA_ID.h"
#include "DNA_object_types.h"
#include "DNA_sketch_types.h"

#include "BLI_listbase.hh"
#include "BLI_string.hh"

#include "BKE_garment.hh"
#include "BKE_lib_query.hh"
#include "BKE_sketch.hh"

#include "BLO_read_write.hh"

#include "garment_internal.hh"

namespace blender {

static std::atomic<int> garment_next_document_id{1};

static GarmentRuntime *garment_runtime_get(GarmentDocument *document)
{
  return garment_runtime_from(document);
}

static const GarmentRuntime *garment_runtime_get(const GarmentDocument *document)
{
  return garment_runtime_from(document);
}

static void garment_free_persisted_lists(GarmentDocument *document)
{
  for (GarmentPiece &piece : document->pieces) {
    piece.refs.free_no_destruct();
  }
  document->pieces.free_no_destruct();
  document->diagnostics.free_no_destruct();
  for (GarmentSeam &seam : document->seams) {
    seam.side_a.free_no_destruct();
    seam.side_b.free_no_destruct();
  }
  document->seams.free_no_destruct();
  document->notches.free_no_destruct();
  document->drills.free_no_destruct();
  for (GarmentAllowance &allowance : document->allowances) {
    allowance.samples.free_no_destruct();
  }
  document->allowances.free_no_destruct();
  document->hems.free_no_destruct();
  document->measures.free_no_destruct();
}

static void garment_runtime_free(GarmentDocument *document)
{
  GarmentRuntime *runtime = garment_runtime_get(document);
  if (runtime == nullptr) {
    return;
  }
  document->runtime = nullptr;
  for (GarmentOwnedSketch &owned : runtime->owned) {
    BKE_sketch_free(owned.sketch);
    owned.sketch = nullptr;
  }
  runtime->owned.clear();
  for (GarmentDocument *snap : runtime->undo) {
    BKE_garment_document_free(snap);
  }
  for (GarmentDocument *snap : runtime->redo) {
    BKE_garment_document_free(snap);
  }
  runtime->undo.clear();
  runtime->redo.clear();
  MEM_delete(runtime);
}

static void garment_message(char *r_message, size_t message_len, const char *text)
{
  if (r_message != nullptr && message_len > 0) {
    BLI_strncpy(r_message, text, message_len);
  }
}

static bool garment_direction_ok(int direction)
{
  return direction == GARMENT_CURVE_DIRECTION_FORWARD ||
         direction == GARMENT_CURVE_DIRECTION_REVERSE;
}

static GarmentDocument *garment_copy_persisted(const GarmentDocument *src)
{
  GarmentDocument *dst = MEM_new<GarmentDocument>(__func__);
  *dst = *src;
  dst->runtime = nullptr;
  dst->pieces.clear_no_delete();
  dst->diagnostics.clear_no_delete();
  dst->seams.clear_no_delete();
  dst->notches.clear_no_delete();
  dst->drills.clear_no_delete();
  dst->allowances.clear_no_delete();
  dst->hems.clear_no_delete();
  dst->measures.clear_no_delete();

  for (const GarmentPiece &src_piece : src->pieces) {
    GarmentPiece *piece = MEM_new<GarmentPiece>(__func__);
    *piece = src_piece;
    piece->next = nullptr;
    piece->prev = nullptr;
    piece->refs.clear_no_delete();
    for (const GarmentGeometryRef &src_ref : src_piece.refs) {
      GarmentGeometryRef *ref = MEM_new<GarmentGeometryRef>(__func__);
      *ref = src_ref;
      ref->next = nullptr;
      ref->prev = nullptr;
      BLI_addtail(&piece->refs, ref);
    }
    BLI_addtail(&dst->pieces, piece);
  }

  for (const GarmentDiagnostic &src_diag : src->diagnostics) {
    GarmentDiagnostic *diag = MEM_new<GarmentDiagnostic>(__func__);
    *diag = src_diag;
    diag->next = nullptr;
    diag->prev = nullptr;
    BLI_addtail(&dst->diagnostics, diag);
  }

  for (const GarmentSeam &src_seam : src->seams) {
    GarmentSeam *seam = MEM_new<GarmentSeam>(__func__);
    *seam = src_seam;
    seam->next = nullptr;
    seam->prev = nullptr;
    seam->side_a.clear_no_delete();
    seam->side_b.clear_no_delete();
    for (const GarmentSeamInterval &src_iv : src_seam.side_a) {
      GarmentSeamInterval *iv = MEM_new<GarmentSeamInterval>(__func__);
      *iv = src_iv;
      iv->next = nullptr;
      iv->prev = nullptr;
      BLI_addtail(&seam->side_a, iv);
    }
    for (const GarmentSeamInterval &src_iv : src_seam.side_b) {
      GarmentSeamInterval *iv = MEM_new<GarmentSeamInterval>(__func__);
      *iv = src_iv;
      iv->next = nullptr;
      iv->prev = nullptr;
      BLI_addtail(&seam->side_b, iv);
    }
    BLI_addtail(&dst->seams, seam);
  }

  for (const GarmentNotch &src_notch : src->notches) {
    GarmentNotch *notch = MEM_new<GarmentNotch>(__func__);
    *notch = src_notch;
    notch->next = nullptr;
    notch->prev = nullptr;
    BLI_addtail(&dst->notches, notch);
  }
  for (const GarmentDrill &src_drill : src->drills) {
    GarmentDrill *drill = MEM_new<GarmentDrill>(__func__);
    *drill = src_drill;
    drill->next = nullptr;
    drill->prev = nullptr;
    BLI_addtail(&dst->drills, drill);
  }
  for (const GarmentAllowance &src_allow : src->allowances) {
    GarmentAllowance *allowance = MEM_new<GarmentAllowance>(__func__);
    *allowance = src_allow;
    allowance->next = nullptr;
    allowance->prev = nullptr;
    allowance->samples.clear_no_delete();
    for (const GarmentAllowanceSample &src_sample : src_allow.samples) {
      GarmentAllowanceSample *sample = MEM_new<GarmentAllowanceSample>(__func__);
      *sample = src_sample;
      sample->next = nullptr;
      sample->prev = nullptr;
      BLI_addtail(&allowance->samples, sample);
    }
    BLI_addtail(&dst->allowances, allowance);
  }
  for (const GarmentHem &src_hem : src->hems) {
    GarmentHem *hem = MEM_new<GarmentHem>(__func__);
    *hem = src_hem;
    hem->next = nullptr;
    hem->prev = nullptr;
    BLI_addtail(&dst->hems, hem);
  }
  for (const GarmentMeasure &src_measure : src->measures) {
    GarmentMeasure *measure = MEM_new<GarmentMeasure>(__func__);
    *measure = src_measure;
    measure->next = nullptr;
    measure->prev = nullptr;
    BLI_addtail(&dst->measures, measure);
  }
  return dst;
}

static void garment_take_persisted(GarmentDocument *dst, GarmentDocument *src)
{
  garment_free_persisted_lists(dst);
  dst->schema_version = src->schema_version;
  dst->unit = src->unit;
  dst->revision = src->revision;
  dst->next_piece_id = src->next_piece_id;
  dst->active_piece_id = src->active_piece_id;
  dst->document_id = src->document_id;
  dst->next_seam_id = src->next_seam_id;
  dst->next_notch_id = src->next_notch_id;
  dst->next_drill_id = src->next_drill_id;
  dst->next_allowance_id = src->next_allowance_id;
  dst->next_hem_id = src->next_hem_id;
  dst->next_measure_id = src->next_measure_id;
  dst->simulation_state = src->simulation_state;
  dst->marker_state = src->marker_state;
  dst->consumption_state = src->consumption_state;
  dst->release_state = src->release_state;
  memcpy(dst->name, src->name, sizeof(dst->name));
  dst->fabric = src->fabric;
  dst->pieces = src->pieces;
  dst->diagnostics = src->diagnostics;
  dst->seams = src->seams;
  dst->notches = src->notches;
  dst->drills = src->drills;
  dst->allowances = src->allowances;
  dst->hems = src->hems;
  dst->measures = src->measures;
  src->pieces.clear_no_delete();
  src->diagnostics.clear_no_delete();
  src->seams.clear_no_delete();
  src->notches.clear_no_delete();
  src->drills.clear_no_delete();
  src->allowances.clear_no_delete();
  src->hems.clear_no_delete();
  src->measures.clear_no_delete();
}

static bool garment_piece_in_document(const GarmentDocument *document, const GarmentPiece *piece)
{
  if (document == nullptr || piece == nullptr) {
    return false;
  }
  for (const GarmentPiece &iter : document->pieces) {
    if (&iter == piece) {
      return true;
    }
  }
  return false;
}

static void garment_cache_invalidate(GarmentDocument *document)
{
  GarmentRuntime *runtime = garment_runtime_get(document);
  if (runtime == nullptr) {
    return;
  }
  runtime->cache_valid = false;
  runtime->cache_revision = -1;
  runtime->cache.clear();
  runtime->ease.clear();
  runtime->cuts.clear();
}

void BKE_garment_cache_clear(GarmentDocument *document)
{
  garment_cache_invalidate(document);
}

void BKE_garment_cache_rebuild(GarmentDocument *document)
{
  if (document == nullptr) {
    return;
  }
  if (document->runtime == nullptr) {
    document->runtime = MEM_new<GarmentRuntime>(__func__);
  }
  GarmentRuntime *runtime = garment_runtime_get(document);
  runtime->cache.clear();
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.refs.is_empty()) {
      GarmentCacheEntry entry;
      entry.piece_id = piece.id;
      runtime->cache.append(entry);
    }
    for (const GarmentGeometryRef &ref : piece.refs) {
      GarmentCacheEntry entry;
      entry.piece_id = piece.id;
      entry.entity_uid = ref.entity_uid;
      entry.direction = ref.direction;
      runtime->cache.append(entry);
    }
  }
  garment_cache_derive(document);
  runtime->cache_valid = true;
  runtime->cache_revision = document->revision;
}

bool BKE_garment_cache_is_valid(const GarmentDocument *document)
{
  const GarmentRuntime *runtime = garment_runtime_get(document);
  if (runtime == nullptr || !runtime->cache_valid) {
    return false;
  }
  return runtime->cache_revision == document->revision;
}

GarmentDocument *BKE_garment_document_new()
{
  GarmentDocument *document = MEM_new<GarmentDocument>(__func__);
  document->schema_version = GARMENT_SCHEMA_VERSION;
  document->unit = GARMENT_UNIT_MILLIMETRE;
  document->revision = 0;
  document->next_piece_id = 1;
  document->active_piece_id = 0;
  document->document_id = garment_next_document_id.fetch_add(1);
  document->next_seam_id = 1;
  document->next_notch_id = 1;
  document->next_drill_id = 1;
  document->next_allowance_id = 1;
  document->next_hem_id = 1;
  document->next_measure_id = 1;
  document->simulation_state = GARMENT_PRODUCT_NONE;
  document->marker_state = GARMENT_PRODUCT_NONE;
  document->consumption_state = GARMENT_PRODUCT_NONE;
  document->release_state = GARMENT_PRODUCT_NONE;
  STRNCPY(document->name, "Garment");
  document->fabric.areal_density = 0.20;
  document->fabric.thickness_mm = 0.40;
  document->fabric.warp = 4000.0;
  document->fabric.weft = 1000.0;
  document->fabric.shear = 400.0;
  document->fabric.bend = 1.0e-3;
  document->fabric.friction = 0.30;
  document->fabric.source = GARMENT_FABRIC_SOURCE_SYNTHETIC_UNCALIBRATED;
  document->fabric.calibration_version = 0;
  STRNCPY(document->fabric.applicability, "synthetic linear; uncalibrated");
  BKE_garment_cache_rebuild(document);
  return document;
}

GarmentDocument *BKE_garment_document_copy(const GarmentDocument *document)
{
  if (document == nullptr) {
    return nullptr;
  }
  GarmentDocument *copy = garment_copy_persisted(document);
  BKE_garment_cache_rebuild(copy);
  return copy;
}

void BKE_garment_document_free(GarmentDocument *document)
{
  if (document == nullptr) {
    return;
  }
  garment_runtime_free(document);
  garment_free_persisted_lists(document);
  MEM_delete(document);
}

GarmentPiece *BKE_garment_piece_add(GarmentDocument *document,
                                    Object *sketch_object,
                                    const char *name)
{
  if (document == nullptr) {
    return nullptr;
  }
  GarmentPiece *piece = MEM_new<GarmentPiece>(__func__);
  piece->id = document->next_piece_id;
  document->next_piece_id++;
  if (name != nullptr && name[0] != '\0') {
    STRNCPY(piece->name, name);
  }
  else {
    SNPRINTF(piece->name, "Piece %d", piece->id);
  }
  piece->sketch_object = sketch_object;
  BLI_addtail(&document->pieces, piece);
  document->active_piece_id = piece->id;
  garment_cache_invalidate(document);
  return piece;
}

GarmentGeometryRef *BKE_garment_geometry_ref_add_role(GarmentDocument *document,
                                                      GarmentPiece *piece,
                                                      Object *sketch_object,
                                                      int entity_uid,
                                                      double interval_start,
                                                      double interval_end,
                                                      int direction,
                                                      int role)
{
  if (!garment_piece_in_document(document, piece)) {
    return nullptr;
  }
  GarmentGeometryRef *ref = MEM_new<GarmentGeometryRef>(__func__);
  ref->sketch_object = sketch_object != nullptr ? sketch_object : piece->sketch_object;
  ref->entity_uid = entity_uid;
  ref->piece_id = piece->id;
  ref->direction = direction;
  ref->role = role;
  ref->interval_start = interval_start;
  ref->interval_end = interval_end;
  BLI_addtail(&piece->refs, ref);
  garment_cache_invalidate(document);
  return ref;
}

GarmentGeometryRef *BKE_garment_geometry_ref_add(GarmentDocument *document,
                                                 GarmentPiece *piece,
                                                 Object *sketch_object,
                                                 int entity_uid,
                                                 double interval_start,
                                                 double interval_end,
                                                 int direction)
{
  return BKE_garment_geometry_ref_add_role(document,
                                           piece,
                                           sketch_object,
                                           entity_uid,
                                           interval_start,
                                           interval_end,
                                           direction,
                                           GARMENT_REF_CURVE);
}

void BKE_garment_piece_set_placement(GarmentPiece *piece,
                                     const double x,
                                     const double y,
                                     const double rotation_deg,
                                     const bool flip_x,
                                     const bool flip_y)
{
  if (piece == nullptr) {
    return;
  }
  piece->place_x = x;
  piece->place_y = y;
  piece->place_rotation_deg = rotation_deg;
  piece->place_flip_x = flip_x ? 1 : 0;
  piece->place_flip_y = flip_y ? 1 : 0;
}

static bool garment_sketch_has_uid(const Sketch *sketch, int entity_uid)
{
  if (sketch == nullptr || sketch->entities == nullptr || entity_uid <= 0) {
    return false;
  }
  for (int i = 0; i < sketch->entities_num; i++) {
    if (sketch->entities[i].uid == entity_uid) {
      return true;
    }
  }
  return false;
}

GarmentDiagnostic BKE_garment_geometry_ref_resolve(const GarmentGeometryRef *ref,
                                                   const Sketch *sketch)
{
  GarmentDiagnostic diag{};
  if (ref == nullptr) {
    diag.code = GARMENT_DIAG_INVALID_REFERENCE;
    diag.severity = GARMENT_DIAG_ERROR;
    STRNCPY(diag.message, "Geometry reference is missing");
    return diag;
  }

  diag.piece_id = ref->piece_id;
  diag.entity_uid = ref->entity_uid;
  diag.sketch_object = ref->sketch_object;

  if (sketch == nullptr) {
    diag.code = GARMENT_DIAG_MISSING_SKETCH;
    diag.severity = GARMENT_DIAG_ERROR;
    STRNCPY(diag.message, "Sketch is missing for this geometry reference");
    return diag;
  }

  if (!garment_sketch_has_uid(sketch, ref->entity_uid)) {
    diag.code = GARMENT_DIAG_MISSING_UID;
    diag.severity = GARMENT_DIAG_ERROR;
    SNPRINTF(diag.message, "Sketch entity UID %d was not found", ref->entity_uid);
    return diag;
  }

  diag.code = GARMENT_DIAG_OK;
  diag.severity = GARMENT_DIAG_INFO;
  SNPRINTF(diag.message, "Sketch entity UID %d is present", ref->entity_uid);
  return diag;
}

bool BKE_garment_document_validate(const GarmentDocument *document,
                                   char *r_message,
                                   size_t message_len)
{
  if (document == nullptr) {
    garment_message(r_message, message_len, "Garment document is missing");
    return false;
  }
  if (document->schema_version != GARMENT_SCHEMA_VERSION) {
    garment_message(r_message, message_len, "Garment schema version is not 1");
    return false;
  }
  if (document->unit != GARMENT_UNIT_MILLIMETRE) {
    garment_message(r_message, message_len, "Garment document unit is not millimetres");
    return false;
  }
  if (document->next_piece_id < 1) {
    garment_message(r_message, message_len, "Garment piece id counter is invalid");
    return false;
  }

  bool active_found = document->active_piece_id == 0;
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.id <= 0 || piece.id >= document->next_piece_id) {
      garment_message(r_message, message_len, "Garment piece id is outside the stable range");
      return false;
    }
    for (const GarmentPiece &other : document->pieces) {
      if (&piece != &other && piece.id == other.id) {
        garment_message(r_message, message_len, "Garment piece id is duplicated");
        return false;
      }
    }
    if (piece.id == document->active_piece_id) {
      active_found = true;
    }
    for (const GarmentGeometryRef &ref : piece.refs) {
      if (ref.piece_id != piece.id) {
        garment_message(r_message, message_len, "Geometry reference piece id does not match");
        return false;
      }
      if (ref.entity_uid <= 0) {
        garment_message(r_message, message_len, "Geometry reference is missing an entity UID");
        return false;
      }
      if (!garment_direction_ok(ref.direction)) {
        garment_message(
            r_message, message_len, "Geometry reference direction must be forward or reverse");
        return false;
      }
      if (!std::isfinite(ref.interval_start) || !std::isfinite(ref.interval_end)) {
        garment_message(r_message, message_len, "Geometry reference interval is not finite");
        return false;
      }
    }
  }
  if (!active_found) {
    garment_message(r_message, message_len, "Active garment piece id does not exist");
    return false;
  }

  auto piece_exists = [&](const int piece_id) {
    if (piece_id <= 0) {
      return false;
    }
    for (const GarmentPiece &piece : document->pieces) {
      if (piece.id == piece_id) {
        return true;
      }
    }
    return false;
  };
  auto product_ok = [](const int state) {
    return state == GARMENT_PRODUCT_NONE || state == GARMENT_PRODUCT_CURRENT ||
           state == GARMENT_PRODUCT_EXPIRED;
  };
  if (document->next_seam_id < 1 || document->next_notch_id < 1 || document->next_drill_id < 1 ||
      document->next_allowance_id < 1 || document->next_hem_id < 1 || document->next_measure_id < 1)
  {
    garment_message(r_message, message_len, "Garment id counter is invalid");
    return false;
  }
  if (!product_ok(document->simulation_state) || !product_ok(document->marker_state) ||
      !product_ok(document->consumption_state) || !product_ok(document->release_state))
  {
    garment_message(r_message, message_len, "Garment derived-product state is invalid");
    return false;
  }

  for (const GarmentPiece &piece : document->pieces) {
    if (piece.quantity < 0) {
      garment_message(r_message, message_len, "Garment piece quantity is negative");
      return false;
    }
    if (piece.side < GARMENT_SIDE_NONE || piece.side > GARMENT_SIDE_MIRROR ||
        piece.face < GARMENT_FACE_EITHER || piece.face > GARMENT_FACE_BACK)
    {
      garment_message(r_message, message_len, "Garment piece side or face is invalid");
      return false;
    }
    if (piece.body_part < GARMENT_PART_NONE || piece.body_part > GARMENT_PART_CUFF_LEFT) {
      garment_message(r_message, message_len, "Garment piece body part is invalid");
      return false;
    }
    if (!std::isfinite(piece.grain_angle_deg) || !std::isfinite(piece.place_x) ||
        !std::isfinite(piece.place_y) || !std::isfinite(piece.place_rotation_deg))
    {
      garment_message(r_message, message_len, "Garment placement is not finite");
      return false;
    }
    if (piece.mirror_piece_id != 0) {
      /* The clone and its original name each other. */
      const GarmentPiece *twin = nullptr;
      for (const GarmentPiece &other : document->pieces) {
        if (other.id == piece.mirror_piece_id) {
          twin = &other;
        }
      }
      if (twin == nullptr || twin == &piece || twin->mirror_piece_id != piece.id) {
        garment_message(r_message, message_len, "Garment symmetric clone link is broken");
        return false;
      }
    }
    for (const GarmentGeometryRef &ref : piece.refs) {
      if (ref.role < GARMENT_REF_CURVE || ref.role > GARMENT_REF_CUT) {
        garment_message(r_message, message_len, "Garment geometry role is invalid");
        return false;
      }
    }
  }

  for (const GarmentSeam &seam : document->seams) {
    if (seam.id <= 0 || seam.id >= document->next_seam_id || !std::isfinite(seam.designed_ease_mm)) {
      garment_message(r_message, message_len, "Garment seam id or ease is invalid");
      return false;
    }
    for (const GarmentSeam &other : document->seams) {
      if (&seam != &other && seam.id == other.id) {
        garment_message(r_message, message_len, "Garment seam id is duplicated");
        return false;
      }
    }
    auto check_side = [&](const ListBaseT<GarmentSeamInterval> &side) {
      for (const GarmentSeamInterval &iv : side) {
        if (!piece_exists(iv.piece_id) || iv.entity_uid <= 0 || !garment_direction_ok(iv.direction) ||
            !std::isfinite(iv.interval_start) || !std::isfinite(iv.interval_end))
        {
          return false;
        }
      }
      return true;
    };
    if (!check_side(seam.side_a) || !check_side(seam.side_b)) {
      garment_message(r_message, message_len, "Garment seam interval is invalid");
      return false;
    }
  }

  for (const GarmentNotch &notch : document->notches) {
    if (notch.id <= 0 || notch.id >= document->next_notch_id || !piece_exists(notch.piece_id) ||
        notch.entity_uid <= 0 || !garment_direction_ok(notch.direction))
    {
      garment_message(r_message, message_len, "Garment notch identity is invalid");
      return false;
    }
    if (notch.anchor == GARMENT_ANCHOR_RATIO &&
        !(notch.ratio >= 0.0 && notch.ratio <= 1.0 && std::isfinite(notch.ratio)))
    {
      garment_message(r_message, message_len, "Garment notch ratio is outside 0 to 1");
      return false;
    }
    if (notch.anchor == GARMENT_ANCHOR_DISTANCE &&
        !(notch.distance_mm >= 0.0 && std::isfinite(notch.distance_mm)))
    {
      garment_message(r_message, message_len, "Garment notch distance is invalid");
      return false;
    }
    if (notch.anchor == GARMENT_ANCHOR_FEATURE && notch.feature_uid <= 0) {
      garment_message(r_message, message_len, "Garment notch feature point is missing");
      return false;
    }
  }

  for (const GarmentDrill &drill : document->drills) {
    if (drill.id <= 0 || drill.id >= document->next_drill_id || !piece_exists(drill.piece_id) ||
        !std::isfinite(drill.x) || !std::isfinite(drill.y))
    {
      garment_message(r_message, message_len, "Garment drill is invalid");
      return false;
    }
  }

  for (const GarmentAllowance &allowance : document->allowances) {
    if (allowance.id <= 0 || allowance.id >= document->next_allowance_id ||
        !piece_exists(allowance.piece_id) || allowance.entity_uid <= 0 ||
        !garment_direction_ok(allowance.direction) || allowance.width_start < 0.0 ||
        allowance.width_end < 0.0 || !std::isfinite(allowance.width_start) ||
        !std::isfinite(allowance.width_end) || allowance.corner_start < GARMENT_CORNER_MITER ||
        allowance.corner_start > GARMENT_CORNER_MIRROR_OTHER ||
        allowance.corner_end < GARMENT_CORNER_MITER ||
        allowance.corner_end > GARMENT_CORNER_MIRROR_OTHER)
    {
      garment_message(r_message, message_len, "Garment allowance is invalid");
      return false;
    }
  }

  for (const GarmentHem &hem : document->hems) {
    if (hem.id <= 0 || hem.id >= document->next_hem_id || !piece_exists(hem.piece_id) ||
        hem.entity_uid <= 0 || !garment_direction_ok(hem.direction) || !(hem.fold_depth_mm >= 0.0) ||
        !std::isfinite(hem.fold_depth_mm))
    {
      garment_message(r_message, message_len, "Garment hem is invalid");
      return false;
    }
  }

  for (const GarmentMeasure &measure : document->measures) {
    if (!std::isfinite(measure.value_mm)) {
      garment_message(r_message, message_len, "Garment measure is not finite");
      return false;
    }
  }

  garment_message(r_message, message_len, "");
  return true;
}

bool BKE_garment_transaction_begin(GarmentDocument *official, GarmentTransaction *transaction)
{
  if (transaction == nullptr) {
    return false;
  }
  transaction->official = nullptr;
  transaction->candidate = nullptr;
  if (official == nullptr || official->schema_version != GARMENT_SCHEMA_VERSION ||
      official->unit != GARMENT_UNIT_MILLIMETRE)
  {
    return false;
  }
  transaction->official = official;
  transaction->candidate = garment_copy_persisted(official);
  return transaction->candidate != nullptr;
}

eGarmentTransactionStatus BKE_garment_transaction_commit(GarmentTransaction *transaction,
                                                         char *r_message,
                                                         size_t message_len)
{
  if (transaction == nullptr || transaction->official == nullptr ||
      transaction->candidate == nullptr)
  {
    garment_message(r_message, message_len, "Garment transaction is not open");
    return GARMENT_TXN_PRECHECK_FAILED;
  }

  GarmentDocument *official = transaction->official;
  GarmentDocument *candidate = transaction->candidate;
  if (!BKE_garment_document_validate(candidate, r_message, message_len)) {
    BKE_garment_document_free(candidate);
    transaction->candidate = nullptr;
    return GARMENT_TXN_VALIDATION_FAILED;
  }

  if (official->runtime == nullptr) {
    official->runtime = MEM_new<GarmentRuntime>(__func__);
  }
  BKE_garment_redo_clear(official);

  GarmentDocument *snap = garment_copy_persisted(official);
  const int revision = official->revision + 1;
  garment_take_persisted(official, candidate);
  official->revision = revision;
  BKE_garment_document_free(candidate);
  transaction->candidate = nullptr;

  garment_runtime_get(official)->undo.append(snap);
  BKE_garment_cache_rebuild(official);
  garment_message(r_message, message_len, "");
  return GARMENT_TXN_OK;
}

void BKE_garment_transaction_cancel(GarmentTransaction *transaction)
{
  if (transaction == nullptr) {
    return;
  }
  if (transaction->candidate != nullptr) {
    BKE_garment_document_free(transaction->candidate);
    transaction->candidate = nullptr;
  }
}

bool BKE_garment_undo(GarmentDocument *document)
{
  GarmentRuntime *runtime = garment_runtime_get(document);
  if (runtime == nullptr || runtime->undo.is_empty()) {
    return false;
  }
  GarmentDocument *current = garment_copy_persisted(document);
  GarmentDocument *previous = runtime->undo.pop_last();
  garment_take_persisted(document, previous);
  BKE_garment_document_free(previous);
  runtime->redo.append(current);
  BKE_garment_cache_rebuild(document);
  return true;
}

bool BKE_garment_redo(GarmentDocument *document)
{
  GarmentRuntime *runtime = garment_runtime_get(document);
  if (runtime == nullptr || runtime->redo.is_empty()) {
    return false;
  }
  GarmentDocument *current = garment_copy_persisted(document);
  GarmentDocument *next = runtime->redo.pop_last();
  garment_take_persisted(document, next);
  BKE_garment_document_free(next);
  runtime->undo.append(current);
  BKE_garment_cache_rebuild(document);
  return true;
}

int BKE_garment_undo_depth(const GarmentDocument *document)
{
  const GarmentRuntime *runtime = garment_runtime_get(document);
  if (runtime == nullptr) {
    return 0;
  }
  return int(runtime->undo.size());
}

int BKE_garment_redo_depth(const GarmentDocument *document)
{
  const GarmentRuntime *runtime = garment_runtime_get(document);
  if (runtime == nullptr) {
    return 0;
  }
  return int(runtime->redo.size());
}

void BKE_garment_redo_clear(GarmentDocument *document)
{
  GarmentRuntime *runtime = garment_runtime_get(document);
  if (runtime == nullptr) {
    return;
  }
  for (GarmentDocument *snap : runtime->redo) {
    BKE_garment_document_free(snap);
  }
  runtime->redo.clear();
}

/* -------------------------------------------------------------------- */
/** \name Buffer round-trip
 * \{ */

constexpr uint32_t GARMENT_BUFFER_MAGIC = 0x31444D47;
constexpr int32_t GARMENT_BUFFER_VERSION = 5;

struct GarmentByteWriter {
  Vector<uint8_t> bytes;

  template<typename T> void write_pod(const T &value)
  {
    static_assert(std::is_trivially_copyable_v<T>);
    const uint8_t *raw = reinterpret_cast<const uint8_t *>(&value);
    bytes.extend(Span<uint8_t>(raw, int64_t(sizeof(T))));
  }

  void write_raw(const void *data, int64_t len)
  {
    if (len <= 0) {
      return;
    }
    bytes.extend(Span<uint8_t>(static_cast<const uint8_t *>(data), len));
  }
};

struct GarmentByteReader {
  Span<uint8_t> bytes;
  int64_t offset = 0;
  bool ok = true;

  template<typename T> T read_pod()
  {
    T value{};
    if (!ok || offset + int64_t(sizeof(T)) > bytes.size()) {
      ok = false;
      return value;
    }
    memcpy(&value, bytes.data() + offset, sizeof(T));
    offset += int64_t(sizeof(T));
    return value;
  }

  bool read_raw(void *dst, int64_t len)
  {
    if (!ok || offset + len > bytes.size()) {
      ok = false;
      return false;
    }
    if (len > 0) {
      memcpy(dst, bytes.data() + offset, size_t(len));
    }
    offset += len;
    return true;
  }
};

static uint32_t garment_object_session(const Object *object)
{
  if (object == nullptr) {
    return 0;
  }
  return object->id.session_uid;
}

void BKE_garment_document_serialize(const GarmentDocument *document, Vector<uint8_t> &r_bytes)
{
  r_bytes.clear();
  if (document == nullptr) {
    return;
  }
  GarmentByteWriter writer;
  writer.write_pod(GARMENT_BUFFER_MAGIC);
  writer.write_pod(GARMENT_BUFFER_VERSION);
  writer.write_pod(int32_t(document->schema_version));
  writer.write_pod(int32_t(document->unit));
  writer.write_pod(int32_t(document->revision));
  writer.write_pod(int32_t(document->next_piece_id));
  writer.write_pod(int32_t(document->active_piece_id));
  writer.write_pod(int32_t(document->document_id));
  writer.write_pod(int32_t(document->next_seam_id));
  writer.write_pod(int32_t(document->next_notch_id));
  writer.write_pod(int32_t(document->next_drill_id));
  writer.write_pod(int32_t(document->next_allowance_id));
  writer.write_pod(int32_t(document->next_hem_id));
  writer.write_pod(int32_t(document->next_measure_id));
  writer.write_pod(int32_t(document->simulation_state));
  writer.write_pod(int32_t(document->marker_state));
  writer.write_pod(int32_t(document->consumption_state));
  writer.write_pod(int32_t(document->release_state));
  writer.write_raw(document->name, sizeof(document->name));
  writer.write_pod(int32_t(document->pieces.count()));
  for (const GarmentPiece &piece : document->pieces) {
    writer.write_pod(int32_t(piece.id));
    writer.write_pod(garment_object_session(piece.sketch_object));
    writer.write_raw(piece.name, sizeof(piece.name));
    writer.write_pod(int32_t(piece.quantity));
    writer.write_pod(int32_t(piece.side));
    writer.write_pod(int32_t(piece.face));
    writer.write_pod(int32_t(piece.symmetry_entity_uid));
    writer.write_pod(piece.grain_angle_deg);
    writer.write_pod(piece.place_x);
    writer.write_pod(piece.place_y);
    writer.write_pod(piece.place_rotation_deg);
    writer.write_pod(int32_t(piece.place_flip_x));
    writer.write_pod(int32_t(piece.place_flip_y));
    writer.write_pod(int32_t(piece.body_part));
    writer.write_pod(int32_t(piece.mirror_piece_id));
    writer.write_pod(int32_t(piece.refs.count()));
    for (const GarmentGeometryRef &ref : piece.refs) {
      writer.write_pod(int32_t(ref.entity_uid));
      writer.write_pod(int32_t(ref.piece_id));
      writer.write_pod(int32_t(ref.direction));
      writer.write_pod(int32_t(ref.role));
      writer.write_pod(int32_t(ref.flags));
      writer.write_pod(ref.interval_start);
      writer.write_pod(ref.interval_end);
      writer.write_pod(garment_object_session(ref.sketch_object));
    }
  }
  writer.write_pod(int32_t(document->diagnostics.count()));
  for (const GarmentDiagnostic &diag : document->diagnostics) {
    writer.write_pod(int32_t(diag.code));
    writer.write_pod(int32_t(diag.severity));
    writer.write_pod(int32_t(diag.piece_id));
    writer.write_pod(int32_t(diag.entity_uid));
    writer.write_pod(garment_object_session(diag.sketch_object));
    writer.write_raw(diag.message, sizeof(diag.message));
    writer.write_pod(int32_t(diag.seam_id));
    writer.write_pod(int32_t(diag.notch_id));
    writer.write_pod(diag.interval_start);
    writer.write_pod(diag.interval_end);
    writer.write_pod(diag.loc_x);
    writer.write_pod(diag.loc_y);
  }
  auto write_interval = [&](const GarmentSeamInterval &iv) {
    writer.write_pod(int32_t(iv.entity_uid));
    writer.write_pod(int32_t(iv.piece_id));
    writer.write_pod(int32_t(iv.direction));
    writer.write_pod(int32_t(iv.flags));
    writer.write_pod(iv.interval_start);
    writer.write_pod(iv.interval_end);
    writer.write_pod(garment_object_session(iv.sketch_object));
  };
  writer.write_pod(int32_t(document->seams.count()));
  for (const GarmentSeam &seam : document->seams) {
    writer.write_pod(int32_t(seam.id));
    writer.write_pod(int32_t(seam.flags));
    writer.write_pod(seam.designed_ease_mm);
    writer.write_pod(int32_t(seam.side_a.count()));
    for (const GarmentSeamInterval &iv : seam.side_a) {
      write_interval(iv);
    }
    writer.write_pod(int32_t(seam.side_b.count()));
    for (const GarmentSeamInterval &iv : seam.side_b) {
      write_interval(iv);
    }
  }
  writer.write_pod(int32_t(document->notches.count()));
  for (const GarmentNotch &notch : document->notches) {
    writer.write_pod(int32_t(notch.id));
    writer.write_pod(int32_t(notch.piece_id));
    writer.write_pod(int32_t(notch.entity_uid));
    writer.write_pod(int32_t(notch.pair_id));
    writer.write_pod(int32_t(notch.type));
    writer.write_pod(int32_t(notch.anchor));
    writer.write_pod(int32_t(notch.direction));
    writer.write_pod(int32_t(notch.feature_uid));
    writer.write_pod(int32_t(notch.flags));
    writer.write_pod(notch.distance_mm);
    writer.write_pod(notch.ratio);
    writer.write_pod(notch.interval_start);
    writer.write_pod(notch.interval_end);
    writer.write_pod(garment_object_session(notch.sketch_object));
  }
  writer.write_pod(int32_t(document->drills.count()));
  for (const GarmentDrill &drill : document->drills) {
    writer.write_pod(int32_t(drill.id));
    writer.write_pod(int32_t(drill.piece_id));
    writer.write_pod(int32_t(drill.entity_uid));
    writer.write_pod(int32_t(drill.flags));
    writer.write_pod(drill.x);
    writer.write_pod(drill.y);
  }
  writer.write_pod(int32_t(document->allowances.count()));
  for (const GarmentAllowance &allowance : document->allowances) {
    writer.write_pod(int32_t(allowance.id));
    writer.write_pod(int32_t(allowance.piece_id));
    writer.write_pod(int32_t(allowance.entity_uid));
    writer.write_pod(int32_t(allowance.direction));
    writer.write_pod(int32_t(allowance.corner_start));
    writer.write_pod(int32_t(allowance.corner_end));
    writer.write_pod(int32_t(allowance.flags));
    writer.write_pod(allowance.interval_start);
    writer.write_pod(allowance.interval_end);
    writer.write_pod(allowance.width_start);
    writer.write_pod(allowance.width_end);
    writer.write_pod(garment_object_session(allowance.sketch_object));
    writer.write_pod(int32_t(allowance.samples.count()));
    for (const GarmentAllowanceSample &sample : allowance.samples) {
      writer.write_pod(sample.param);
      writer.write_pod(sample.width_mm);
    }
  }
  writer.write_pod(int32_t(document->hems.count()));
  for (const GarmentHem &hem : document->hems) {
    writer.write_pod(int32_t(hem.id));
    writer.write_pod(int32_t(hem.piece_id));
    writer.write_pod(int32_t(hem.entity_uid));
    writer.write_pod(int32_t(hem.direction));
    writer.write_pod(int32_t(hem.corner_start));
    writer.write_pod(int32_t(hem.corner_end));
    writer.write_pod(int32_t(hem.flags));
    writer.write_pod(hem.interval_start);
    writer.write_pod(hem.interval_end);
    writer.write_pod(hem.fold_depth_mm);
    writer.write_pod(garment_object_session(hem.sketch_object));
  }
  writer.write_pod(int32_t(document->measures.count()));
  for (const GarmentMeasure &measure : document->measures) {
    writer.write_pod(int32_t(measure.key));
    writer.write_pod(int32_t(measure.flags));
    writer.write_pod(measure.value_mm);
    writer.write_raw(measure.name, sizeof(measure.name));
  }
  writer.write_pod(document->fabric.areal_density);
  writer.write_pod(document->fabric.thickness_mm);
  writer.write_pod(document->fabric.warp);
  writer.write_pod(document->fabric.weft);
  writer.write_pod(document->fabric.shear);
  writer.write_pod(document->fabric.bend);
  writer.write_pod(document->fabric.friction);
  writer.write_pod(int32_t(document->fabric.source));
  writer.write_pod(int32_t(document->fabric.calibration_version));
  writer.write_raw(document->fabric.applicability, sizeof(document->fabric.applicability));
  r_bytes = std::move(writer.bytes);
}

GarmentDocument *BKE_garment_document_deserialize(Span<uint8_t> bytes)
{
  GarmentByteReader reader;
  reader.bytes = bytes;
  const uint32_t magic = reader.read_pod<uint32_t>();
  const int32_t buffer_version = reader.read_pod<int32_t>();
  if (!reader.ok || magic != GARMENT_BUFFER_MAGIC || buffer_version != GARMENT_BUFFER_VERSION) {
    return nullptr;
  }

  GarmentDocument *document = MEM_new<GarmentDocument>(__func__);
  document->schema_version = int(reader.read_pod<int32_t>());
  document->unit = int(reader.read_pod<int32_t>());
  document->revision = int(reader.read_pod<int32_t>());
  document->next_piece_id = int(reader.read_pod<int32_t>());
  document->active_piece_id = int(reader.read_pod<int32_t>());
  document->document_id = int(reader.read_pod<int32_t>());
  document->next_seam_id = int(reader.read_pod<int32_t>());
  document->next_notch_id = int(reader.read_pod<int32_t>());
  document->next_drill_id = int(reader.read_pod<int32_t>());
  document->next_allowance_id = int(reader.read_pod<int32_t>());
  document->next_hem_id = int(reader.read_pod<int32_t>());
  document->next_measure_id = int(reader.read_pod<int32_t>());
  document->simulation_state = int(reader.read_pod<int32_t>());
  document->marker_state = int(reader.read_pod<int32_t>());
  document->consumption_state = int(reader.read_pod<int32_t>());
  document->release_state = int(reader.read_pod<int32_t>());
  reader.read_raw(document->name, sizeof(document->name));
  document->name[sizeof(document->name) - 1] = '\0';

  const int32_t piece_count = reader.read_pod<int32_t>();
  if (!reader.ok || piece_count < 0 || piece_count > 100000) {
    BKE_garment_document_free(document);
    return nullptr;
  }
  for (int32_t i = 0; i < piece_count; i++) {
    GarmentPiece *piece = MEM_new<GarmentPiece>(__func__);
    piece->id = int(reader.read_pod<int32_t>());
    reader.read_pod<uint32_t>();
    reader.read_raw(piece->name, sizeof(piece->name));
    piece->name[sizeof(piece->name) - 1] = '\0';
    piece->quantity = int(reader.read_pod<int32_t>());
    piece->side = int(reader.read_pod<int32_t>());
    piece->face = int(reader.read_pod<int32_t>());
    piece->symmetry_entity_uid = int(reader.read_pod<int32_t>());
    piece->grain_angle_deg = reader.read_pod<double>();
    piece->place_x = reader.read_pod<double>();
    piece->place_y = reader.read_pod<double>();
    piece->place_rotation_deg = reader.read_pod<double>();
    piece->place_flip_x = int(reader.read_pod<int32_t>());
    piece->place_flip_y = int(reader.read_pod<int32_t>());
    piece->body_part = int(reader.read_pod<int32_t>());
    piece->mirror_piece_id = int(reader.read_pod<int32_t>());
    const int32_t ref_count = reader.read_pod<int32_t>();
    if (!reader.ok || ref_count < 0 || ref_count > 100000) {
      MEM_delete(piece);
      BKE_garment_document_free(document);
      return nullptr;
    }
    BLI_addtail(&document->pieces, piece);
    for (int32_t r = 0; r < ref_count; r++) {
      GarmentGeometryRef *ref = MEM_new<GarmentGeometryRef>(__func__);
      ref->entity_uid = int(reader.read_pod<int32_t>());
      ref->piece_id = int(reader.read_pod<int32_t>());
      ref->direction = int(reader.read_pod<int32_t>());
      ref->role = int(reader.read_pod<int32_t>());
      ref->flags = int(reader.read_pod<int32_t>());
      ref->interval_start = reader.read_pod<double>();
      ref->interval_end = reader.read_pod<double>();
      reader.read_pod<uint32_t>();
      if (!reader.ok) {
        MEM_delete(ref);
        BKE_garment_document_free(document);
        return nullptr;
      }
      BLI_addtail(&piece->refs, ref);
    }
  }

  const int32_t diag_count = reader.read_pod<int32_t>();
  if (!reader.ok || diag_count < 0 || diag_count > 100000) {
    BKE_garment_document_free(document);
    return nullptr;
  }
  for (int32_t i = 0; i < diag_count; i++) {
    GarmentDiagnostic *diag = MEM_new<GarmentDiagnostic>(__func__);
    diag->code = int(reader.read_pod<int32_t>());
    diag->severity = int(reader.read_pod<int32_t>());
    diag->piece_id = int(reader.read_pod<int32_t>());
    diag->entity_uid = int(reader.read_pod<int32_t>());
    reader.read_pod<uint32_t>();
    reader.read_raw(diag->message, sizeof(diag->message));
    diag->message[sizeof(diag->message) - 1] = '\0';
    diag->seam_id = int(reader.read_pod<int32_t>());
    diag->notch_id = int(reader.read_pod<int32_t>());
    diag->interval_start = reader.read_pod<double>();
    diag->interval_end = reader.read_pod<double>();
    diag->loc_x = reader.read_pod<double>();
    diag->loc_y = reader.read_pod<double>();
    if (!reader.ok) {
      MEM_delete(diag);
      BKE_garment_document_free(document);
      return nullptr;
    }
    BLI_addtail(&document->diagnostics, diag);
  }

  auto read_interval = [&](GarmentSeamInterval *iv) {
    iv->entity_uid = int(reader.read_pod<int32_t>());
    iv->piece_id = int(reader.read_pod<int32_t>());
    iv->direction = int(reader.read_pod<int32_t>());
    iv->flags = int(reader.read_pod<int32_t>());
    iv->interval_start = reader.read_pod<double>();
    iv->interval_end = reader.read_pod<double>();
    reader.read_pod<uint32_t>();
  };
  const int32_t seam_count = reader.read_pod<int32_t>();
  if (!reader.ok || seam_count < 0 || seam_count > 100000) {
    BKE_garment_document_free(document);
    return nullptr;
  }
  for (int32_t i = 0; i < seam_count; i++) {
    GarmentSeam *seam = MEM_new<GarmentSeam>(__func__);
    seam->id = int(reader.read_pod<int32_t>());
    seam->flags = int(reader.read_pod<int32_t>());
    seam->designed_ease_mm = reader.read_pod<double>();
    const int32_t a_count = reader.read_pod<int32_t>();
    if (!reader.ok || a_count < 0 || a_count > 100000) {
      MEM_delete(seam);
      BKE_garment_document_free(document);
      return nullptr;
    }
    BLI_addtail(&document->seams, seam);
    for (int32_t k = 0; k < a_count; k++) {
      GarmentSeamInterval *iv = MEM_new<GarmentSeamInterval>(__func__);
      read_interval(iv);
      if (!reader.ok) {
        MEM_delete(iv);
        BKE_garment_document_free(document);
        return nullptr;
      }
      BLI_addtail(&seam->side_a, iv);
    }
    const int32_t b_count = reader.read_pod<int32_t>();
    if (!reader.ok || b_count < 0 || b_count > 100000) {
      BKE_garment_document_free(document);
      return nullptr;
    }
    for (int32_t k = 0; k < b_count; k++) {
      GarmentSeamInterval *iv = MEM_new<GarmentSeamInterval>(__func__);
      read_interval(iv);
      if (!reader.ok) {
        MEM_delete(iv);
        BKE_garment_document_free(document);
        return nullptr;
      }
      BLI_addtail(&seam->side_b, iv);
    }
  }

  const int32_t notch_count = reader.read_pod<int32_t>();
  if (!reader.ok || notch_count < 0 || notch_count > 100000) {
    BKE_garment_document_free(document);
    return nullptr;
  }
  for (int32_t i = 0; i < notch_count; i++) {
    GarmentNotch *notch = MEM_new<GarmentNotch>(__func__);
    notch->id = int(reader.read_pod<int32_t>());
    notch->piece_id = int(reader.read_pod<int32_t>());
    notch->entity_uid = int(reader.read_pod<int32_t>());
    notch->pair_id = int(reader.read_pod<int32_t>());
    notch->type = int(reader.read_pod<int32_t>());
    notch->anchor = int(reader.read_pod<int32_t>());
    notch->direction = int(reader.read_pod<int32_t>());
    notch->feature_uid = int(reader.read_pod<int32_t>());
    notch->flags = int(reader.read_pod<int32_t>());
    notch->distance_mm = reader.read_pod<double>();
    notch->ratio = reader.read_pod<double>();
    notch->interval_start = reader.read_pod<double>();
    notch->interval_end = reader.read_pod<double>();
    reader.read_pod<uint32_t>();
    if (!reader.ok) {
      MEM_delete(notch);
      BKE_garment_document_free(document);
      return nullptr;
    }
    BLI_addtail(&document->notches, notch);
  }

  const int32_t drill_count = reader.read_pod<int32_t>();
  if (!reader.ok || drill_count < 0 || drill_count > 100000) {
    BKE_garment_document_free(document);
    return nullptr;
  }
  for (int32_t i = 0; i < drill_count; i++) {
    GarmentDrill *drill = MEM_new<GarmentDrill>(__func__);
    drill->id = int(reader.read_pod<int32_t>());
    drill->piece_id = int(reader.read_pod<int32_t>());
    drill->entity_uid = int(reader.read_pod<int32_t>());
    drill->flags = int(reader.read_pod<int32_t>());
    drill->x = reader.read_pod<double>();
    drill->y = reader.read_pod<double>();
    if (!reader.ok) {
      MEM_delete(drill);
      BKE_garment_document_free(document);
      return nullptr;
    }
    BLI_addtail(&document->drills, drill);
  }

  const int32_t allowance_count = reader.read_pod<int32_t>();
  if (!reader.ok || allowance_count < 0 || allowance_count > 100000) {
    BKE_garment_document_free(document);
    return nullptr;
  }
  for (int32_t i = 0; i < allowance_count; i++) {
    GarmentAllowance *allowance = MEM_new<GarmentAllowance>(__func__);
    allowance->id = int(reader.read_pod<int32_t>());
    allowance->piece_id = int(reader.read_pod<int32_t>());
    allowance->entity_uid = int(reader.read_pod<int32_t>());
    allowance->direction = int(reader.read_pod<int32_t>());
    allowance->corner_start = int(reader.read_pod<int32_t>());
    allowance->corner_end = int(reader.read_pod<int32_t>());
    allowance->flags = int(reader.read_pod<int32_t>());
    allowance->interval_start = reader.read_pod<double>();
    allowance->interval_end = reader.read_pod<double>();
    allowance->width_start = reader.read_pod<double>();
    allowance->width_end = reader.read_pod<double>();
    reader.read_pod<uint32_t>();
    const int32_t sample_count = reader.read_pod<int32_t>();
    if (!reader.ok || sample_count < 0 || sample_count > 100000) {
      MEM_delete(allowance);
      BKE_garment_document_free(document);
      return nullptr;
    }
    BLI_addtail(&document->allowances, allowance);
    for (int32_t s = 0; s < sample_count; s++) {
      GarmentAllowanceSample *sample = MEM_new<GarmentAllowanceSample>(__func__);
      sample->param = reader.read_pod<double>();
      sample->width_mm = reader.read_pod<double>();
      if (!reader.ok) {
        MEM_delete(sample);
        BKE_garment_document_free(document);
        return nullptr;
      }
      BLI_addtail(&allowance->samples, sample);
    }
  }

  const int32_t hem_count = reader.read_pod<int32_t>();
  if (!reader.ok || hem_count < 0 || hem_count > 100000) {
    BKE_garment_document_free(document);
    return nullptr;
  }
  for (int32_t i = 0; i < hem_count; i++) {
    GarmentHem *hem = MEM_new<GarmentHem>(__func__);
    hem->id = int(reader.read_pod<int32_t>());
    hem->piece_id = int(reader.read_pod<int32_t>());
    hem->entity_uid = int(reader.read_pod<int32_t>());
    hem->direction = int(reader.read_pod<int32_t>());
    hem->corner_start = int(reader.read_pod<int32_t>());
    hem->corner_end = int(reader.read_pod<int32_t>());
    hem->flags = int(reader.read_pod<int32_t>());
    hem->interval_start = reader.read_pod<double>();
    hem->interval_end = reader.read_pod<double>();
    hem->fold_depth_mm = reader.read_pod<double>();
    reader.read_pod<uint32_t>();
    if (!reader.ok) {
      MEM_delete(hem);
      BKE_garment_document_free(document);
      return nullptr;
    }
    BLI_addtail(&document->hems, hem);
  }

  const int32_t measure_count = reader.read_pod<int32_t>();
  if (!reader.ok || measure_count < 0 || measure_count > 100000) {
    BKE_garment_document_free(document);
    return nullptr;
  }
  for (int32_t i = 0; i < measure_count; i++) {
    GarmentMeasure *measure = MEM_new<GarmentMeasure>(__func__);
    measure->key = int(reader.read_pod<int32_t>());
    measure->flags = int(reader.read_pod<int32_t>());
    measure->value_mm = reader.read_pod<double>();
    reader.read_raw(measure->name, sizeof(measure->name));
    measure->name[sizeof(measure->name) - 1] = '\0';
    if (!reader.ok) {
      MEM_delete(measure);
      BKE_garment_document_free(document);
      return nullptr;
    }
    BLI_addtail(&document->measures, measure);
  }

  document->fabric.areal_density = reader.read_pod<double>();
  document->fabric.thickness_mm = reader.read_pod<double>();
  document->fabric.warp = reader.read_pod<double>();
  document->fabric.weft = reader.read_pod<double>();
  document->fabric.shear = reader.read_pod<double>();
  document->fabric.bend = reader.read_pod<double>();
  document->fabric.friction = reader.read_pod<double>();
  document->fabric.source = int(reader.read_pod<int32_t>());
  document->fabric.calibration_version = int(reader.read_pod<int32_t>());
  reader.read_raw(document->fabric.applicability, sizeof(document->fabric.applicability));
  document->fabric.applicability[sizeof(document->fabric.applicability) - 1] = '\0';

  if (!reader.ok || reader.offset != bytes.size()) {
    BKE_garment_document_free(document);
    return nullptr;
  }
  char message[256];
  if (!BKE_garment_document_validate(document, message, sizeof(message))) {
    BKE_garment_document_free(document);
    return nullptr;
  }
  BKE_garment_cache_rebuild(document);
  return document;
}

/** \} */

void BKE_garment_blend_write(BlendWriter *writer, GarmentDocument *document)
{
  if (document == nullptr) {
    return;
  }
  GarmentDocument head = *document;
  head.runtime = nullptr;
  writer->write_struct_at_address(document, &head);
  for (GarmentPiece &piece : document->pieces) {
    writer->write_struct(&piece);
    for (GarmentGeometryRef &ref : piece.refs) {
      writer->write_struct(&ref);
    }
  }
  for (GarmentDiagnostic &diag : document->diagnostics) {
    writer->write_struct(&diag);
  }
  for (GarmentSeam &seam : document->seams) {
    writer->write_struct(&seam);
    for (GarmentSeamInterval &iv : seam.side_a) {
      writer->write_struct(&iv);
    }
    for (GarmentSeamInterval &iv : seam.side_b) {
      writer->write_struct(&iv);
    }
  }
  for (GarmentNotch &notch : document->notches) {
    writer->write_struct(&notch);
  }
  for (GarmentDrill &drill : document->drills) {
    writer->write_struct(&drill);
  }
  for (GarmentAllowance &allowance : document->allowances) {
    writer->write_struct(&allowance);
    for (GarmentAllowanceSample &sample : allowance.samples) {
      writer->write_struct(&sample);
    }
  }
  for (GarmentHem &hem : document->hems) {
    writer->write_struct(&hem);
  }
  for (GarmentMeasure &measure : document->measures) {
    writer->write_struct(&measure);
  }
}

void BKE_garment_blend_read_data(BlendDataReader *reader, GarmentDocument *document)
{
  if (document == nullptr) {
    return;
  }
  BLO_read_struct_list(reader, GarmentPiece, &document->pieces);
  for (GarmentPiece &piece : document->pieces) {
    BLO_read_struct_list(reader, GarmentGeometryRef, &piece.refs);
  }
  BLO_read_struct_list(reader, GarmentDiagnostic, &document->diagnostics);
  BLO_read_struct_list(reader, GarmentSeam, &document->seams);
  for (GarmentSeam &seam : document->seams) {
    BLO_read_struct_list(reader, GarmentSeamInterval, &seam.side_a);
    BLO_read_struct_list(reader, GarmentSeamInterval, &seam.side_b);
  }
  BLO_read_struct_list(reader, GarmentNotch, &document->notches);
  BLO_read_struct_list(reader, GarmentDrill, &document->drills);
  BLO_read_struct_list(reader, GarmentAllowance, &document->allowances);
  for (GarmentAllowance &allowance : document->allowances) {
    BLO_read_struct_list(reader, GarmentAllowanceSample, &allowance.samples);
  }
  BLO_read_struct_list(reader, GarmentHem, &document->hems);
  BLO_read_struct_list(reader, GarmentMeasure, &document->measures);
  document->runtime = nullptr;
  BKE_garment_cache_rebuild(document);
}

void BKE_garment_foreach_id(GarmentDocument *document, LibraryForeachIDData *data)
{
  if (document == nullptr) {
    return;
  }
  for (GarmentPiece &piece : document->pieces) {
    BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, piece.sketch_object, IDWALK_CB_NOP);
    for (GarmentGeometryRef &ref : piece.refs) {
      BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, ref.sketch_object, IDWALK_CB_NOP);
    }
  }
  for (GarmentDiagnostic &diag : document->diagnostics) {
    BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, diag.sketch_object, IDWALK_CB_NOP);
  }
  for (GarmentSeam &seam : document->seams) {
    for (GarmentSeamInterval &iv : seam.side_a) {
      BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, iv.sketch_object, IDWALK_CB_NOP);
    }
    for (GarmentSeamInterval &iv : seam.side_b) {
      BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, iv.sketch_object, IDWALK_CB_NOP);
    }
  }
  for (GarmentNotch &notch : document->notches) {
    BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, notch.sketch_object, IDWALK_CB_NOP);
  }
  for (GarmentAllowance &allowance : document->allowances) {
    BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, allowance.sketch_object, IDWALK_CB_NOP);
  }
  for (GarmentHem &hem : document->hems) {
    BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, hem.sketch_object, IDWALK_CB_NOP);
  }
  BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, document->board_object, IDWALK_CB_NOP);
  BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, document->avatar_object, IDWALK_CB_NOP);
}

const Sketch *garment_bound_sketch(const GarmentDocument *document, const int piece_id)
{
  const GarmentRuntime *runtime = garment_runtime_get(document);
  if (runtime == nullptr) {
    return nullptr;
  }
  for (const GarmentOwnedSketch &owned : runtime->owned) {
    if (owned.piece_id == piece_id && owned.sketch != nullptr) {
      return owned.sketch;
    }
  }
  for (const GarmentSketchBind &bind : runtime->binds) {
    if (bind.piece_id == piece_id) {
      return bind.sketch;
    }
  }
  return nullptr;
}

void garment_own_sketch(GarmentDocument *document, const int piece_id, Sketch *sketch)
{
  if (document == nullptr || sketch == nullptr) {
    return;
  }
  if (document->runtime == nullptr) {
    document->runtime = MEM_new<GarmentRuntime>(__func__);
  }
  GarmentRuntime *runtime = garment_runtime_get(document);
  for (GarmentOwnedSketch &owned : runtime->owned) {
    if (owned.piece_id == piece_id) {
      BKE_sketch_free(owned.sketch);
      owned.sketch = sketch;
      BKE_garment_sketch_bind(document, piece_id, sketch);
      return;
    }
  }
  GarmentOwnedSketch owned;
  owned.piece_id = piece_id;
  owned.sketch = sketch;
  runtime->owned.append(owned);
  BKE_garment_sketch_bind(document, piece_id, sketch);
}

void BKE_garment_sketch_bind(GarmentDocument *document, const int piece_id, const Sketch *sketch)
{
  if (document == nullptr) {
    return;
  }
  if (document->runtime == nullptr) {
    document->runtime = MEM_new<GarmentRuntime>(__func__);
  }
  GarmentRuntime *runtime = garment_runtime_get(document);
  for (GarmentSketchBind &bind : runtime->binds) {
    if (bind.piece_id == piece_id) {
      bind.sketch = sketch;
      return;
    }
  }
  GarmentSketchBind bind;
  bind.piece_id = piece_id;
  bind.sketch = sketch;
  runtime->binds.append(bind);
}

bool BKE_garment_cache_ease(const GarmentDocument *document, const int seam_id, GarmentEaseReport &r_report)
{
  const GarmentRuntime *runtime = garment_runtime_get(document);
  if (runtime == nullptr) {
    return false;
  }
  for (const GarmentEaseReport &report : runtime->ease) {
    if (report.seam_id == seam_id) {
      r_report = report;
      return true;
    }
  }
  return false;
}

bool BKE_garment_cache_cut(const GarmentDocument *document, const int piece_id, GarmentCutLine &r_cut)
{
  const GarmentRuntime *runtime = garment_runtime_get(document);
  if (runtime == nullptr) {
    return false;
  }
  for (const GarmentCutCache &cut : runtime->cuts) {
    if (cut.piece_id == piece_id) {
      r_cut.piece_id = cut.piece_id;
      r_cut.ok = cut.ok;
      r_cut.code = cut.code;
      r_cut.loc_x = cut.loc_x;
      r_cut.loc_y = cut.loc_y;
      r_cut.error = cut.error;
      return true;
    }
  }
  return false;
}

bool BKE_garment_cache_cut_points(const GarmentDocument *document,
                                  const int piece_id,
                                  Vector<double2> &r_points)
{
  r_points.clear();
  const GarmentRuntime *runtime = garment_runtime_get(document);
  if (runtime == nullptr) {
    return false;
  }
  for (const GarmentCutCache &cut : runtime->cuts) {
    if (cut.piece_id == piece_id) {
      r_points = cut.points;
      return cut.ok != 0;
    }
  }
  return false;
}

}  // namespace blender
