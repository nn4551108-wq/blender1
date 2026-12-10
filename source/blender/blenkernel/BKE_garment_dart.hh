/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Darts on a piece's outline. A dart is a V cut into an outline edge: its centre on the edge,
 * its width the arc length it takes out of the edge, its depth how far its apex lies into the
 * piece, square to the edge at the centre. The edge is split at the dart's two feet, two legs run
 * from the feet to the apex, and the legs are sewn together from the feet to the apex, so the
 * edge comes out shorter by the width once sewn.
 *
 * Three steps, so the editor can write the sketch back between them:
 * #BKE_garment_dart_plan checks the dart against the piece; #BKE_garment_sketch_dart cuts it into
 * a copy of the piece's sketch; #BKE_garment_dart_commit carries the piece's references, notches
 * and allowance onto the new edges and sews the legs, in one transaction.
 */

#pragma once

#include "BLI_math_vector_types.hh"
#include "BLI_vector.hh"

#include "BKE_garment_remap.hh"

/* DNA_sketch_types.h keeps the sketch outside the blender namespace. */
struct Sketch;

namespace blender {

struct GarmentDocument;

/** Narrowest dart, and how close its feet may come to the edge's ends, in millimetres. */
constexpr double GARMENT_DART_MIN_MM = 1.0;

struct GarmentDart {
  int piece_id = 0;
  int entity_uid = 0;
  /** Centre along the edge from its start, width taken out of the edge, depth into the piece. */
  double centre_mm = 0.0;
  double width_mm = 0.0;
  double depth_mm = 0.0;
  /** Sew the legs together. */
  bool sew = true;
};

/** Where a planned dart lies, in the piece's sketch millimetres. */
struct GarmentDartPlan {
  GarmentDart dart;
  /** Entity fractions of the first foot, the centre, and the second foot, in rising order. */
  double f1 = 0.0;
  double fc = 0.0;
  double f2 = 0.0;
  double2 foot1;
  double2 centre;
  double2 foot2;
  double2 apex;
};

/**
 * Check \a dart against its piece and place it: on a closed outline edge with no seam over it
 * and no sketch constraint on it, of a piece that is not unfolded (dart the half before
 * unfolding); both feet on the edge clear of its ends; the apex inside the piece; the legs
 * crossing no other edge. The piece's sketch must be bound.
 */
bool BKE_garment_dart_plan(const GarmentDocument *document,
                           const GarmentDart &dart,
                           GarmentDartPlan &r_plan,
                           char *r_message,
                           size_t message_len);

/** What #BKE_garment_sketch_dart made. */
struct GarmentDartCut {
  /** The edge's part before the dart keeps its uid; the part after gets a new one. */
  int before_uid = 0;
  int after_uid = 0;
  /** Foot 1 to the apex, and the apex to foot 2. */
  int leg1_uid = 0;
  int leg2_uid = 0;
  /** The split edge's map, for #BKE_garment_dart_commit. */
  Vector<GarmentEdgeMap> maps;
};

/**
 * Cut \a plan's dart into \a sketch: split its edge at the feet, drop the stretch between them,
 * add the apex and the two legs. Lines, arcs and open splines (rational too) are split; a spline
 * part keeps the original's parameter, so fractions map linearly. False with \a r_err for other
 * curves or a constraint on the edge.
 */
bool BKE_garment_sketch_dart(::Sketch *sketch,
                             const GarmentDartPlan &plan,
                             GarmentDartCut &r_cut,
                             const char **r_err);

/**
 * One transaction: the piece, and its symmetric clone which shares the sketch, follow \a cut from
 * \a before to \a after (see #BKE_garment_piece_remap); the legs join the outline; an allowance
 * the edge had goes on both its parts; the legs are sewn when the plan says so. Returns the leg
 * seam's id on the piece, 0 when not sewn, -1 on failure.
 */
int BKE_garment_dart_commit(GarmentDocument *document,
                            const GarmentDartPlan &plan,
                            const GarmentDartCut &cut,
                            const ::Sketch *before,
                            const ::Sketch *after,
                            char *r_message,
                            size_t message_len);

}  // namespace blender
