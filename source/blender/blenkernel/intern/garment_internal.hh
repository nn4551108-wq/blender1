/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#pragma once

#include "BKE_garment.hh"

namespace blender {

struct GarmentCacheEntry {
  int piece_id = 0;
  int entity_uid = 0;
  int direction = 0;
};

struct GarmentCutCache {
  int piece_id = 0;
  int ok = 0;
  int code = GARMENT_DIAG_OK;
  double loc_x = 0.0;
  double loc_y = 0.0;
  double error = 0.0;
  Vector<double2> points;
};

struct GarmentSketchBind {
  int piece_id = 0;
  const Sketch *sketch = nullptr;
};

struct GarmentOwnedSketch {
  int piece_id = 0;
  Sketch *sketch = nullptr;
};

struct GarmentRuntime {
  bool cache_valid = false;
  int cache_revision = -1;
  Vector<GarmentCacheEntry> cache;
  Vector<GarmentEaseReport> ease;
  Vector<GarmentCutCache> cuts;
  Vector<GarmentSketchBind> binds;
  Vector<GarmentOwnedSketch> owned;
  Vector<GarmentDocument *> undo;
  Vector<GarmentDocument *> redo;
};

inline GarmentRuntime *garment_runtime_from(GarmentDocument *document)
{
  if (document == nullptr) {
    return nullptr;
  }
  return static_cast<GarmentRuntime *>(document->runtime);
}

inline const GarmentRuntime *garment_runtime_from(const GarmentDocument *document)
{
  if (document == nullptr) {
    return nullptr;
  }
  return static_cast<const GarmentRuntime *>(document->runtime);
}

const Sketch *garment_bound_sketch(const GarmentDocument *document, int piece_id);
void garment_cache_derive(GarmentDocument *document);
void garment_own_sketch(GarmentDocument *document, int piece_id, Sketch *sketch);

}  // namespace blender
