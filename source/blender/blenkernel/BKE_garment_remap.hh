/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Keeping a piece's references, seams and notches on its edges when its
 * sketch is edited. Moving points keeps every uid, and fractions along an
 * edge stay fractions, so nothing needs to change. Splitting, trimming or
 * deleting changes uids: the sketch kernel hands the old uid to one of the
 * new edges and gives the others new ones. Here each old edge is followed
 * onto the new edges that now cover it, by geometry within the new sketch,
 * and anything that lands nowhere is marked invalid with a diagnostic rather
 * than moved onto a guess.
 */

#pragma once

#include "BLI_span.hh"
#include "BLI_vector.hh"

/* DNA_sketch_types.h keeps the sketch outside the blender namespace. */
struct Sketch;

namespace blender {

struct GarmentDocument;

/** How far a point of an old edge may lie off the new edge that takes it, in millimetres. */
constexpr double GARMENT_REMAP_TOL_MM = 0.05;

/** One piece of an old edge on a new edge: old fractions [old_a, old_b] are new [new_a, new_b]. */
struct GarmentEdgeImage {
  int uid = 0;
  double old_a = 0.0;
  double old_b = 1.0;
  double new_a = 0.0;
  double new_b = 1.0;
};

/** Where one old edge went. Empty #images: it is gone. */
struct GarmentEdgeMap {
  int old_uid = 0;
  Vector<GarmentEdgeImage> images;
  /** The edge kept its uid and its whole span, so nothing on it changes. */
  bool same = false;
};

/**
 * Follow each edge \a uids of the \a before sketch into the \a after sketch, for one step of an
 * edit. An edge whose uid is still there and that did not become part of other edges is the same
 * edge: moving its points changes neither its uid nor its fractions. Otherwise its images are the
 * stretches of it that new edges now cover, cut where a new edge ends on it, each mapped linearly
 * between the fractions of its two ends on either edge; where two new edges cover one stretch,
 * the one with the old uid wins. What no new edge covers is a gap.
 *
 * Moves and splits are told apart per step, so a whole session is followed step by step with
 * #BKE_garment_edges_follow_steps.
 */
void BKE_garment_edges_follow(const ::Sketch *before,
                              const ::Sketch *after,
                              Span<int> uids,
                              Vector<GarmentEdgeMap> &r_maps);

/** Follow \a uids of the first of \a steps to the last, one step at a time, composing the maps. */
void BKE_garment_edges_follow_steps(Span<const ::Sketch *> steps,
                                    Span<int> uids,
                                    Vector<GarmentEdgeMap> &r_maps);

/** What #BKE_garment_piece_remap did. */
struct GarmentRemapReport {
  /** Old edges that went to other edges, and those that are gone. */
  int moved_edges = 0;
  int gone_edges = 0;
  /** Seam spans and notches carried over, and those marked invalid. */
  int spans_moved = 0;
  int spans_lost = 0;
  int notches_moved = 0;
  int notches_lost = 0;
  /** New outer edges referenced: an edge the edit added to the outline. */
  int refs_added = 0;
};

/**
 * Rewrite piece \a piece_id, and its symmetric clone which shares the sketch, after the sketch
 * changed from \a before to \a after along \a maps (from #BKE_garment_edges_follow_steps):
 * - references go to the new edges that cover them;
 * - a seam span goes to the new edges in the order it walks, keeping its direction along the
 *   cloth; a span only partly covered is marked #GARMENT_LINK_INVALID with its seam, because
 *   carrying the rest would change the seam's length unseen;
 * - a notch moves with the point it marks, measured from the same end as before;
 * - an allowance follows an edge that went whole onto one new edge.
 * What lands nowhere is marked invalid with a dangling-reference diagnostic. Unreferenced edges of
 * \a after whose two ends both meet loose ends of the outline are referenced as outer edges, so a
 * segment replaced in place closes the outline again. One transaction; nothing is committed when
 * every edge stayed the same.
 */
bool BKE_garment_piece_remap(GarmentDocument *document,
                             int piece_id,
                             Span<GarmentEdgeMap> maps,
                             const ::Sketch *before,
                             const ::Sketch *after,
                             GarmentRemapReport &r_report,
                             char *r_message,
                             size_t message_len);

/** What #BKE_garment_piece_remap does, into a transaction's \a candidate the caller commits. */
void BKE_garment_piece_remap_candidate(GarmentDocument *candidate,
                                       int piece_id,
                                       Span<GarmentEdgeMap> maps,
                                       const ::Sketch *before,
                                       const ::Sketch *after,
                                       GarmentRemapReport &r_report);

}  // namespace blender
