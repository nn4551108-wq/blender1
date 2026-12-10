/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * What the inspection panel shows. For one piece edge: its shape, which way it
 * bends seen from the piece, its length, its role, and for every seam over it
 * the other side, both sides' lengths, the designed ease and what is left over;
 * its notches by position. For the whole document: the outline edges no seam
 * covers, and the seams whose length difference is not their designed ease.
 * Pieces' sketches must be bound.
 */

#pragma once

#include <string>

#include "BLI_vector.hh"

#include "BKE_garment_board.hh"

namespace blender {

struct GarmentDocument;

/** Which way an outline edge bends, seen from inside its piece. */
enum eGarmentEdgeBend {
  GARMENT_BEND_STRAIGHT = 0,
  /** Bulges out of the piece, as a cap top does. */
  GARMENT_BEND_CONVEX = 1,
  /** Bows into the piece, as an armhole does. */
  GARMENT_BEND_CONCAVE = 2,
  /** Out at some places and in at others, as a sleeve cap turning in at the underarm. */
  GARMENT_BEND_MIXED = 3,
};

/** Sagitta under which an edge counts as straight, in millimetres. */
constexpr double GARMENT_INSPECT_STRAIGHT_MM = 0.5;
/** Leftover (|length difference| - designed ease) over which a seam is reported. */
constexpr double GARMENT_INSPECT_SEAM_TOL_MM = 1.0;

/** One seam over the inspected edge, with everything on the other side. */
struct GarmentInspectSeam {
  int seam_id = 0;
  /** The side the inspected edge is on, 0 for A. */
  int side = 0;
  /** "Front 2, Back 2" style list of the other side's piece names and edge numbers. */
  std::string other;
  double this_length_mm = 0.0;
  double other_length_mm = 0.0;
  double designed_ease_mm = 0.0;
  /** |length A - length B| - designed ease. Zero for a seam sewn as designed. */
  double leftover_mm = 0.0;
  bool pending = false;
  bool invalid = false;
};

/** A notch on the inspected edge, at its distance from the edge's start. */
struct GarmentInspectNotch {
  int notch_id = 0;
  int pair_id = 0;
  double from_start_mm = 0.0;
};

struct GarmentInspectEdge {
  GarmentEntityInfo info;
  int bend = GARMENT_BEND_STRAIGHT;
  /** Largest distance of the edge from its chord out of the piece and into it, in millimetres. */
  double out_mm = 0.0;
  double in_mm = 0.0;
  /** The edge's number in its piece's outline walk, from 1; 0 when not on the outline. */
  int outline_index = 0;
  Vector<GarmentInspectSeam> seams;
  Vector<GarmentInspectNotch> notches;
};

/** Describe edge \a entity_uid of \a piece_id. */
bool BKE_garment_inspect_edge(const GarmentDocument *document,
                              int piece_id,
                              int entity_uid,
                              GarmentInspectEdge &r_edge);

/** A stretch of a piece's outline no seam covers. */
struct GarmentOpenEdge {
  int piece_id = 0;
  int entity_uid = 0;
  /** Outline walk number, from 1. */
  int outline_index = 0;
  double length_mm = 0.0;
};

/** A seam that needs attention: pending, invalid, or with leftover length. */
struct GarmentSeamIssue {
  int seam_id = 0;
  double length_a_mm = 0.0;
  double length_b_mm = 0.0;
  double designed_ease_mm = 0.0;
  double leftover_mm = 0.0;
  bool pending = false;
  bool invalid = false;
};

struct GarmentInspectDocument {
  Vector<GarmentOpenEdge> open_edges;
  Vector<GarmentSeamIssue> seam_issues;
  /** Outline length no seam covers, over all pieces. */
  double open_mm = 0.0;
};

/**
 * The open outline edges of every piece, longest first, and every seam with an issue. An edge
 * only partly sewn counts with its unsewn length. Hem, neck and cuff edges are open on purpose:
 * this lists, it does not judge.
 */
void BKE_garment_inspect_document(const GarmentDocument *document, GarmentInspectDocument &r_doc);

}  // namespace blender
