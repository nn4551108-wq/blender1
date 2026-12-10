/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Geometry for the sewing tools, in pattern millimetres on bound sketches.
 *
 * Segment sewing takes one segment of an edge per click: the part between the
 * edge's ends and its notches, walked from the end nearer the click. Free
 * sewing takes any stretch of a piece's outline between two clicked points,
 * across corners, walked the way the cursor went. Either way a seam side is a
 * chain of directed spans (#GarmentSeamSpan), and sewing pairs side A's start
 * with side B's start, A's end with B's end, by arc length between.
 */

#pragma once

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "BKE_garment.hh"

namespace blender {

/** Length difference, in millimetres, under which a new seam is sewn with no ease. */
constexpr double GARMENT_SEW_EASE_TOL_MM = 1.0;
/** Two span ends this close are one point, in millimetres. */
constexpr double GARMENT_SEW_JOIN_MM = 0.05;

/** A piece's closed outer outline, walked counter-clockwise, sampled by arc length. */
struct GarmentOutline {
  int piece_id = 0;
  /** Whole outer references in walk order, each directed along the walk. */
  Vector<GarmentSeamSpan> spans;
  struct Sample {
    /** Arc length from the outline's start. */
    double s = 0.0;
    int span = 0;
    /** Fraction of the span's entity. */
    double t = 0.0;
    double2 point;
  };
  Vector<Sample> samples;
  double length = 0.0;
};

/**
 * Chain \a piece_id's outer references into one closed outline. Fails when they do not
 * close into a single loop. The piece's sketch must be bound.
 */
bool BKE_garment_outline(const GarmentDocument *document, int piece_id, GarmentOutline &r_outline);
/** Arc length along the outline of entity \a entity_uid at fraction \a t. */
bool BKE_garment_outline_locate(const GarmentOutline &outline,
                                int entity_uid,
                                double t,
                                double &r_s);
/** Entity, fraction, and point at arc length \a s, wrapped round the outline. */
void BKE_garment_outline_at(
    const GarmentOutline &outline, double s, int &r_entity_uid, double &r_t, double2 &r_point);
/**
 * The spans walked from arc length \a s0 for \a length along the outline: forward when
 * positive, backward when negative, at most once round. Across a corner the walk becomes
 * a second span.
 */
Vector<GarmentSeamSpan> BKE_garment_outline_walk(const GarmentOutline &outline,
                                                 double s0,
                                                 double length);

/**
 * The segment sewing span under entity \a entity_uid at fraction \a t of \a piece_id:
 * bounded by the entity's referenced interval and the notches on it, and walked from the
 * end nearer \a t by arc length.
 */
bool BKE_garment_sew_segment(const GarmentDocument *document,
                             int piece_id,
                             int entity_uid,
                             double t,
                             GarmentSeamSpan &r_span);
/**
 * As #BKE_garment_sew_segment, for a span added to a side that ends at \a previous:
 * when the segment has an end within #GARMENT_SEW_JOIN_MM of \a previous's end, it is
 * walked on from there, so the side stays one chain.
 */
bool BKE_garment_sew_segment_after(const GarmentDocument *document,
                                   const GarmentSeamSpan &previous,
                                   int piece_id,
                                   int entity_uid,
                                   double t,
                                   GarmentSeamSpan &r_span);

/** Point at fraction \a f of \a span's walk, by entity parameter. */
double2 BKE_garment_span_point(const GarmentDocument *document,
                               const GarmentSeamSpan &span,
                               double f);
double BKE_garment_span_length(const GarmentDocument *document, const GarmentSeamSpan &span);
double BKE_garment_spans_length(const GarmentDocument *document, Span<GarmentSeamSpan> spans);
/** The piece and point at arc length \a s along a chain of spans, clamped to its ends. */
double2 BKE_garment_spans_point_at(const GarmentDocument *document,
                                   Span<GarmentSeamSpan> spans,
                                   double s,
                                   int &r_piece_id);
/** Points along each span, in walk order, for drawing. */
Vector<double2> BKE_garment_span_polyline(const GarmentDocument *document,
                                          const GarmentSeamSpan &span);
/** Walk a chain the other way: reversed order, each span reversed. */
void BKE_garment_spans_reverse(Vector<GarmentSeamSpan> &spans);
/**
 * Join neighbours that walk on along the same entity the same way, end to start, into one
 * span. Segments between notches, chained, become the edge they make up.
 */
void BKE_garment_spans_merge(Vector<GarmentSeamSpan> &spans);

/* -------------------------------------------------------------------- */
/** \name Seam edits
 *
 * Each is one transaction and one undo step, as #BKE_garment_seam_create.
 * \{ */

/**
 * Sew \a side_a to \a side_b as the tools do. Both sides are measured on the bound
 * sketches. Within #GARMENT_SEW_EASE_TOL_MM the seam is sewn with no ease; above it the
 * seam is #GARMENT_SEAM_PENDING until #BKE_garment_seam_resolve. \a r_delta_mm is
 * length A minus length B. Returns the new seam id, or 0.
 */
int BKE_garment_seam_sew(GarmentDocument *document,
                         Span<GarmentSeamSpan> side_a,
                         Span<GarmentSeamSpan> side_b,
                         double *r_delta_mm,
                         char *r_message,
                         size_t message_len);
/**
 * Settle a pending seam. \a as_ease stores the measured length difference as designed
 * ease; otherwise the ease stays 0 and the difference is kept as an error the checks
 * report. Sketches must be bound to measure.
 */
bool BKE_garment_seam_resolve(
    GarmentDocument *document, int seam_id, bool as_ease, char *r_message, size_t message_len);
/** Walk side \a side (0 = A, 1 = B) of a seam the other way. */
bool BKE_garment_seam_reverse(
    GarmentDocument *document, int seam_id, int side, char *r_message, size_t message_len);
bool BKE_garment_seam_delete(GarmentDocument *document,
                             int seam_id,
                             char *r_message,
                             size_t message_len);
/** Replace side \a side of a seam, as the endpoint drag does. */
bool BKE_garment_seam_side_set(GarmentDocument *document,
                               int seam_id,
                               int side,
                               Span<GarmentSeamSpan> spans,
                               char *r_message,
                               size_t message_len);

/** \} */

}  // namespace blender
