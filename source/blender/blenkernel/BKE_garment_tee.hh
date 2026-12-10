/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Reference-based jersey drafting, in millimetres. Defaults reproduce the Aldrich size-12
 * fixture in tests/garment/tee_block.py. Custom dimensions are an explicit style adaptation,
 * not a size chart or a fabric/fit calibration. Avatar girths alone do not define a draft:
 * back width and armscye depth must be supplied separately.
 */

#pragma once

#include <array>
#include <cstddef>
#include <string>

#include "BLI_span.hh"
#include "BLI_vector.hh"

namespace blender {

struct GarmentDocument;
struct Object;

struct GarmentTeeSpec {
  double bust_mm = 920.0;
  double neck_mm = 380.0;
  double back_width_mm = 354.0;
  double armscye_depth_mm = 214.0;
  double chest_ease_mm = 80.0;
  double length_mm = 646.498;
  /** Actual centre sleeve length of the frozen draft, not its nominal 200 mm description. */
  double sleeve_length_mm = 212.4;
  double cap_height_mm = 100.0;
  double sleeve_width_mm = 403.2;
  double cap_ease_mm = 10.0;
  double hem_flare_mm = 10.0;
  double sleeve_taper_mm = 15.0;
};

struct GarmentTeeParameter {
  const char *identifier;
  const char *label;
  double GarmentTeeSpec::*value;
  double min;
  double max;
};

Span<GarmentTeeParameter> BKE_garment_tee_parameters();
bool BKE_garment_tee_spec_validate(const GarmentTeeSpec &spec,
                                   char *r_message,
                                   size_t message_len);

/** Stable identities, also used after renaming or reordering entities. */
struct GarmentTeeRefs {
  /** Front, back, left sleeve, linked right sleeve. */
  std::array<int, 4> pieces = {};
  /** Hem, side, armhole, shoulder, neck, centre line, on the original half. */
  std::array<std::array<int, 6>, 2> body = {};
  /** Front cap, back cap, back underarm, hem, front underarm. */
  std::array<int, 5> sleeve = {};
};

struct GarmentTeeRule {
  /** 1..29 map to tee_block.check(); higher numbers check the complete garment structure. */
  int number = 0;
  int piece_id = 0;
  int entity_uid = 0;
  int seam_id = 0;
  std::string label;
  std::string unit;
  double value = 0.0;
  double lower = 0.0;
  double upper = 0.0;
  bool passed = false;
};

/**
 * A temporary four-piece document with owned sketches, eight seams and sixteen notches.
 * Free with BKE_garment_document_free; read sketches with BKE_garment_import_sketch.
 * Failure returns null and never mutates a scene or an existing document.
 */
GarmentDocument *BKE_garment_tee_create(const GarmentTeeSpec &spec,
                                        GarmentTeeRefs &r_refs,
                                        char *r_message,
                                        size_t message_len);

/**
 * Append the draft on four matching sketch objects in one document transaction. Pair ids are
 * rebased, so adding a second tee does not pair its notches with the first. Objects are owned
 * by the caller; the right sleeve must share the left sleeve's sketch data. Null objects are
 * allowed for headless document fixtures. No sketch bindings are retained from the draft.
 */
bool BKE_garment_tee_merge(GarmentDocument *document,
                           const GarmentDocument *draft,
                           Span<Object *> objects,
                           GarmentTeeRefs &r_refs,
                           char *r_message,
                           size_t message_len);

/**
 * Read actual bound sketches, seams and notches. Missing or invalid semantic identities fail;
 * the checker never substitutes the generator's original geometry. No persistent mutation.
 */
bool BKE_garment_tee_check(const GarmentDocument *document,
                           const GarmentTeeSpec &spec,
                           const GarmentTeeRefs &refs,
                           Vector<GarmentTeeRule> &r_rules);

}  // namespace blender
