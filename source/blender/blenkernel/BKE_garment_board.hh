/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * What the pattern board shows of a garment document, in pattern millimetres:
 * outline spans by role and seam, seam walk arrows, notches, grain, and the
 * cut line. The 2D board overlay and the 3D seam lines draw from this, so the
 * marks follow the document and a seam has one colour on both.
 */

#pragma once

#include "BLI_math_vector_types.hh"
#include "BLI_vector.hh"

#include "DNA_garment_types.h"

namespace blender {

/** What an outline span is. */
enum eGarmentBoardSpan {
  /** Outer edge not on any seam. */
  GARMENT_BOARD_OPEN = 0,
  /** Outer edge, or a part of one, on a seam side. */
  GARMENT_BOARD_SEWN = 1,
  GARMENT_BOARD_INTERNAL = 2,
  GARMENT_BOARD_HOLE = 3,
  /** The centre line of an unfolded piece. */
  GARMENT_BOARD_SYMMETRY = 4,
};

/** One drawn span of a piece edge, sampled in its seam walk direction when sewn. */
struct GarmentBoardSpan {
  int piece_id = 0;
  int entity_uid = 0;
  int kind = GARMENT_BOARD_OPEN;
  /** 0 when not sewn. */
  int seam_id = 0;
  /** 0 for side A, 1 for side B. */
  int seam_side = 0;
  /** The seam is #GARMENT_SEAM_PENDING. */
  bool pending = false;
  Vector<double2> points;
};

/** A chevron on a sewn span, pointing the way the seam side walks. */
struct GarmentBoardArrow {
  int piece_id = 0;
  int seam_id = 0;
  double2 tip;
  double2 left;
  double2 right;
};

struct GarmentBoardNotch {
  int piece_id = 0;
  int notch_id = 0;
  int pair_id = 0;
  int type = GARMENT_NOTCH_SLIT;
  /** On the net line, where #BKE_garment_notch_locate puts it; on the cut line when the edge
   * has an allowance there. */
  double2 base;
  /** Out of the piece into the seam allowance; with an allowance, in from the cut line toward
   * the seam line, no deeper than the allowance. */
  double2 tip;
  /** Ends of a T notch's bar at #tip; equal to #tip for a slit. */
  double2 bar_a;
  double2 bar_b;
};

struct GarmentBoardGrain {
  int piece_id = 0;
  double2 from;
  double2 to;
};

/** First and last point of a seam side on one piece, for the start dot and the side label. */
struct GarmentBoardSeamEnd {
  int piece_id = 0;
  int seam_id = 0;
  int seam_side = 0;
  double2 start;
  double2 middle;
};

struct GarmentBoardMarks {
  Vector<GarmentBoardSpan> spans;
  Vector<GarmentBoardArrow> arrows;
  Vector<GarmentBoardNotch> notches;
  Vector<GarmentBoardGrain> grains;
  Vector<GarmentBoardSeamEnd> seam_ends;
  /** Closed cut line per piece, only where it differs from the net line. */
  Vector<std::pair<int, Vector<double2>>> cut_lines;
};

/** Mark sizes in pattern millimetres. */
constexpr double GARMENT_BOARD_ARROW_STEP_MM = 40.0;
constexpr double GARMENT_BOARD_ARROW_SIZE_MM = 7.0;
constexpr double GARMENT_BOARD_NOTCH_MM = 8.0;
constexpr double GARMENT_BOARD_NOTCH_BAR_MM = 6.0;

/**
 * Build the marks of every piece with a bound sketch (#BKE_garment_sketch_bind).
 * Pieces without one are skipped. Reads the document only.
 */
void BKE_garment_board_marks(const GarmentDocument *document, GarmentBoardMarks &r_marks);

/** What a board pick hit: one drawn piece reference, and where along it. */
struct GarmentBoardPick {
  int piece_id = 0;
  int entity_uid = 0;
  int role = GARMENT_REF_CURVE;
  /** Fraction of the entity's drawn span, 0 at the entity's own start. */
  double t = 0.0;
  /** From the query point, pattern millimetres. */
  double distance_mm = 0.0;
  double2 point;
};

/**
 * The outline, internal, or hole reference of \a piece_id nearest \a point_mm,
 * if it is within \a max_mm. The piece's sketch must be bound.
 */
bool BKE_garment_board_pick(const GarmentDocument *document,
                            int piece_id,
                            const double2 &point_mm,
                            double max_mm,
                            GarmentBoardPick &r_pick);

enum eGarmentEntityShape {
  GARMENT_SHAPE_OTHER = 0,
  GARMENT_SHAPE_LINE = 1,
  GARMENT_SHAPE_ARC = 2,
  GARMENT_SHAPE_CIRCLE = 3,
  GARMENT_SHAPE_ELLIPSE = 4,
  GARMENT_SHAPE_SPLINE = 5,
};

/** One seam side that runs over an entity. */
struct GarmentEntitySeam {
  int seam_id = 0;
  /** 0 for side A, 1 for side B. */
  int side = 0;
  double interval_start = 0.0;
  double interval_end = 1.0;
  int direction = GARMENT_CURVE_DIRECTION_FORWARD;
};

/** What one piece edge is, for the board's inspect readout. */
struct GarmentEntityInfo {
  int shape = GARMENT_SHAPE_OTHER;
  double length_mm = 0.0;
  int role = GARMENT_REF_CURVE;
  Vector<GarmentEntitySeam> seams;
  int notches = 0;
};

/** Describe \a entity_uid of \a piece_id. The piece's sketch must be bound. */
bool BKE_garment_entity_info(const GarmentDocument *document,
                             int piece_id,
                             int entity_uid,
                             GarmentEntityInfo &r_info);

/**
 * Colour of a seam, the same on the board and on the body. Seam ids walk a
 * fixed palette, so a seam keeps its colour while others are added or removed.
 */
float3 BKE_garment_seam_color(int seam_id);

}  // namespace blender
