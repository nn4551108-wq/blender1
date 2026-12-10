/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Seam allowances and the cut line. An allowance is stored per outline edge; seen along its
 * piece's outline walk (counter-clockwise), its width may run from one value at the edge's
 * start to another at its end, and each end carries the join of the corner there
 * (#eGarmentCorner). Where two allowances meet, the corner is stored on both edges, each seen
 * from itself. The cut line offsets every outline edge by its own width, joins convex corners
 * as their corner says, and keeps the outer boundary of the result.
 * Pieces' sketches must be bound.
 */

#pragma once

#include "BLI_span.hh"

namespace blender {

struct GarmentDocument;

/** Width a click adds, in millimetres. */
constexpr double GARMENT_ALLOWANCE_DEFAULT_MM = 10.0;
/** Widest allowance accepted, in millimetres. */
constexpr double GARMENT_ALLOWANCE_MAX_MM = 200.0;
/** In #GarmentAllowanceSpec: keep the corner the edge has, or take its neighbour's. */
constexpr int GARMENT_ALLOWANCE_CORNER_KEEP = -1;

/** One edge's allowance, seen along its piece's outline walk. */
struct GarmentAllowanceSpec {
  int piece_id = 0;
  int entity_uid = 0;
  /** Where the walk enters the edge, and where it leaves it. */
  double width_start = GARMENT_ALLOWANCE_DEFAULT_MM;
  double width_end = GARMENT_ALLOWANCE_DEFAULT_MM;
  int corner_start = GARMENT_ALLOWANCE_CORNER_KEEP;
  int corner_end = GARMENT_ALLOWANCE_CORNER_KEEP;
};

struct GarmentAllowanceEdge {
  int piece_id = 0;
  int entity_uid = 0;
};

/** The allowance on edge \a entity_uid of \a piece_id, along the walk. False when it has none. */
bool BKE_garment_allowance_get(const GarmentDocument *document,
                               int piece_id,
                               int entity_uid,
                               GarmentAllowanceSpec &r_spec);

/**
 * Add or change the allowance of each edge in \a specs, in one transaction. Each edge must be
 * on its piece's closed outline. Each corner is written on the neighbour across it too, when
 * that neighbour has an allowance; a corner left at #GARMENT_ALLOWANCE_CORNER_KEEP keeps the
 * edge's own, or takes the neighbour's, or is a miter. Each edge's mirror image (see
 * #BKE_garment_mirror_edge) gets the same allowance, unless it is in \a specs itself.
 */
bool BKE_garment_allowance_set(GarmentDocument *document,
                               Span<GarmentAllowanceSpec> specs,
                               char *r_message,
                               size_t message_len);

/** Remove the allowance of each edge and of its mirror image, in one transaction. */
bool BKE_garment_allowance_remove(GarmentDocument *document,
                                  Span<GarmentAllowanceEdge> edges,
                                  char *r_message,
                                  size_t message_len);

/**
 * Allowance width at arc length \a from_start_mm along entity \a entity_uid from its start, 0
 * without an allowance. A hem counts with its fold depth.
 */
double BKE_garment_allowance_width_at(const GarmentDocument *document,
                                      int piece_id,
                                      int entity_uid,
                                      double from_start_mm);

}  // namespace blender
